# Design conventions

Use these rules when adding a public type or operation. **Planned** marks an
agreed change that the current API does not yet fully support. Remove the
marker and its issue link when the change lands. Keep open questions in issues.

## Where to document a decision

Document a decision as close as possible to the code it governs. Keep it
here when contributors could reasonably choose different conventions and
the project or a family of types needs one consistent choice.

- Document a type or operation at its [declaration](building.md#document-a-public-symbol).
  Its units, formulas, tolerances and failure cases belong in the [API reference](../reference.rst).
- Teach workflows in the [guide](../guide/index.rst). Keep C++ formatting and
  spelling rules in [Coding style](coding_style.md).

Illustrate each rule with a short example. Add a counterexample only when
the intended boundary is still unclear.

For example, document frame order here and component order on `Quaternion`.
Show how to use a quaternion from a sensor in the guide.

## Architecture and representations

**Planned** ([#40], [#42]) — The first three layers form the core. Each layer
may use the public APIs listed below. Applications can add representations
and their conversions without changing the core.

| Layer | Depends on | Examples | Responsibility |
| --- | --- | --- | --- |
| Algebra | None | `Vec<2>`, `Matrix<3, 3>`, `Quaternion` | Provide editable, unframed values and numerical checks. |
| Geometry | Algebra | `Point<World>`, `Dir<Body>` | Describe objects in one frame and preserve their invariants. |
| Transforms | Algebra, geometry | `Rotation<Body, World>`, `Rigid<Body, World>` | Map objects between frames and preserve the guarantees of each mapping. |
| Optional representations | Public core APIs | `Heading<World>`, `RotationMatrix<Body, World>` | Expose editable, frame-aware fields. Validate them when constructing geometry or transforms. |

For example, define `dir(h)` and `heading(d)` alongside `Heading`.
The header for `Dir` can then stand alone.

## Frames and orientation

- Order frame parameters as `<From, To>`, as in `Rotation<Body, World>`.
  Infer frames from typed arguments and require missing frames explicitly.
  Reject conflicting frames at compile time.
- Matrices act on column vectors. The columns of a rotation are the source
  axes expressed in the destination frame. Positive turns follow the
  [right-hand rule](../guide/transformations.md#rotations-about-the-coordinate-axes) in 3D and take +X toward +Y in 2D.
  For example, a +90° turn in 2D has first column `(0, 1)`.
- Express the source origin as a point in the destination frame. For a
  `Rigid<Body, World>`, the origin of Body is a `Point<World>`. Orientation
  describes the axes alone. A rotation that maps points assumes a shared origin.

**Planned** ([#33], [#43]) — Give pose factories the origin first, then
orientation data and any uniform scale. A complete rotation already fixes the
origin, so accept it only when preserving that mapping. For example,
`similarity(origin, axes, 2)` places the source origin at `origin` and maps
one source unit to two destination units. In `rigid(r)` the origins coincide.

## Construction and conversion

**Prefer named free factory functions** for geometry and transforms.
Treat public constructors that take input data as exceptions. For example,
in `dir_of(Vector<Body>{1, 0})`, the vector takes coordinates directly
and the factory constructs the direction.

**Planned** ([#33], [#49]) — Keep storage constructors private. Allow direct
coordinate construction for points and vectors, meaningful default
construction, copying and moving.

**Planned** ([#14], [#18], [#42]) — Name the result first in
snake_case. Add a qualifier only when it clarifies a geometric relation.
These examples show the target API as `make_*` and `to_*` functions migrate.

| Intent | Naming pattern (*placeholders*) | Examples | Contract |
| --- | --- | --- | --- |
| Construct from geometry | *result*(…) | `rigid(origin, axes)`, `similarity(origin, axes, 2)` | Build a new object from its defining parts. |
| Construct from algebra | *result*(…) | `rotation<Camera, World>(q)` | Give raw data a geometric meaning and explicit frames. |
| Widen | *result*(…) | `rigid(r)`, `affine(pose)` | Preserve the mapping in a more general family. |
| Change representation | *result*(…) | `rotation_matrix(r)`, `rotation(axes)` | Preserve geometric meaning and frame tags. |
| Export raw data | *result*(…) | `matrix(r)`, `quaternion(camera_rotation)` | Explicitly drop frame tags. |
| Construct by relation | *result*\_*relation*(…) | `line_through(a, b)`, `rotation_around_x(roll)` | State how the inputs define the result. |
| Extract a component | *component*\_of(x) | `origin_of(pose)`, `orientation_of(pose)` | Return only the named part. |
| Checked narrowing, throwing | as\_*result*(x) | `as_rotation(pose)` | Return `T` on success. Throw `std::invalid_argument` on failure. |
| Checked narrowing, optional | try\_as\_*result*(x) | `try_as_rotation(pose)` | Return `std::optional<T>` containing the result or `std::nullopt` on failure. |

Both narrowing forms check whether the **whole** mapping fits the target
type `T` within the same tolerance.

Change representations through the geometric object. In 3D,
`euler_zyx(rotation(camera_axes))` converts a framed matrix to Euler angles.
Require explicit export to drop frame tags. For example,
`matrix(rotation<Camera, World>(q))` gives the quaternion a geometric
interpretation before exporting an unframed matrix.

**Planned** ([#18], [#43]) — An offset changes whether a pose qualifies
as a rotation. Its orientation can always be extracted.

```cpp
auto r = rotation<Body, World>(90_deg);
auto axes = rotation_matrix(r);
auto pose = rigid(Point<World>{10, 20}, axes);

orientation_of(pose);        // The axes still describe a quarter turn.
try_as_rotation(pose);       // std::nullopt because the origin moved.
as_rotation(rigid(r));       // Succeeds because widening r kept the shared origin.
as_rotation(pose);           // Throws std::invalid_argument because the origin moved.
```

## Transforms and composition

### What is a transform?

A **transform** is a callable that maps a source value to a destination
value. A custom functor provides one or more overloads of `operator()`.
With a single non-template `operator()`, spatia infers the source from
the first argument and the destination from the return type. The same
rule applies to free functions and non-generic lambdas.

```cpp
struct World : CoordinateSystem<World, 2> {};

struct Offset {
    World::Vector operator()(const World::Point& p) const {
        return p - World::Point{};
    }
};

World::Point p{3, 4};
auto v = Offset{}(p);  // World::Vector{3, 4}
```

### Declaring several conversions

For an overloaded or templated call operator, tell the graph which conversions
are available through a public `Transformations` alias. Each
`TransformSpec<Destination, Source>` names the result first. An explicit
list takes precedence over inference.

When one input has several possible results, use `Tag<Destination>` to
select one. Here `f(p)` returns a displacement. Giving both overloads a
default tag would make `f(p)` ambiguous.

```cpp
struct FromOrigin {
    using Transformations = TransformList<
        TransformSpec<World::Vector, World::Point>,
        TransformSpec<World::Dir, World::Point>>;

    World::Vector operator()(const World::Point& p, Tag<World::Vector> = {}) const {
        return Offset{}(p);
    }

    World::Dir operator()(const World::Point& p, Tag<World::Dir>) const {
        return dir_to(p);
    }
};

FromOrigin f;
auto offset = f(p);                        // (3, 4)
auto direction = f(p, Tag<World::Dir>{});  // (0.6, 0.8)
auto graph = combine(f);
auto same = graph.to<World::Dir>(p);       // Same direction
```

### Composing transforms

- Keep the order of operations explicit. For compatible maps, `ab | bc` and
  `bc * ab` both apply `ab` first.
  For built-in maps, choose the narrowest concrete family that covers all
  products of the operand types. A rotation followed by a translation yields
  a rigid map.
- A one-way transform can have an inverse. A `Bi` transform accepts both
  directions. For example, `BiRotation<A, B>` accepts points in A or B.
- If a projection loses information, specify what the reverse operation
  recovers. Unprojecting a pixel gives a viewing direction because the
  depth is unknown.

Composition with `|` or `*` needs at least one declared transform, such
as `FromOrigin`. For two plain callables, wrap one in `Transform`.
A [transform graph](../guide/transform_graphs.md) built with `combine`
accepts both directly and exposes every reachable conversion.

```cpp
auto unit = [](World::Vector v) { return dir_of(v); };
auto bearing = Offset{} | Transform{unit};
auto paths = combine(Offset{}, unit);
auto d = bearing(p);                      // (0.6, 0.8)
auto u = paths.to<World::Dir>(p);         // Same result via World::Vector
auto delta = paths.to<World::Vector>(p);  // (3, 4)
```

**Planned** ([#14], [#44]) — Use the same noun for a step and a complete
transform. For example, `rotation_around_x(roll)` is a step, while
`rotation_around_x<A, B>(roll)` binds both frames. Only complete maps can
transform objects or enter a graph.

The pipe sets the execution order. Endpoints only bind frames, so every
translation appears explicitly.

```cpp
auto pose = from<Body>() | rotation(90_deg) | translation(10, 20) | to<World>();

auto attitude = rotation_around_x(roll) | rotation_around_y(pitch) | rotation_around_z(yaw);
```

In the 2D pose, `(1, 0)` turns to `(0, 1)` and ends at `(10, 21)`.
Swapping the two steps gives `(-20, 11)`.

## Validation and numerical invariants

Annotate internal algebraic requirements with
`Constrained`. The initial alias erases its properties. Check them explicitly
with `satisfies`. For example, `Constrained<Quaternion, invariant::unit_length>`
records the requirement and `satisfies<invariant::unit_length>(q)` tests it.

Use `std::invalid_argument` for all errors thrown by spatia, including a
zero direction input and a projection with no finite image. Code that
caught `std::domain_error` for projection failures must update its handlers.
A dedicated exception type remains an open question in [#25].

Define one non-throwing `bool is_valid(const T&) noexcept` alongside each
type. The generic `validate` finds it by argument-dependent lookup and
throws `std::invalid_argument` on failure. Basic algebra checks finiteness.
Operations can require more. A zero quaternion passes `is_valid` but cannot
be normalized.

Reject non-finite inputs when constructing a transform, even after earlier
validation. Keep assertions for internal preconditions. For example, after
editing an Euler angle, `is_valid(angles)` can flag a bad sample and
`make_rotation(angles)` must still check the angles it receives.

For raw matrix constructors, finiteness alone cannot establish orthogonality.
Until [#30], callers must supply the required matrix properties.
For example, check `satisfies<invariant::special_orthogonal>(m)` before
constructing a rotation.

**Planned** ([#30], [#37], [#48]) — Use one criterion per invariant across
validation, construction and operations. Each operation must preserve the
invariants of its result, correcting roundoff internally when necessary.
For example, composing two rotations may require correcting a small loss
of orthogonality. Fitting an arbitrary measured matrix to a rotation requires
an explicit request.

## Before adding a type

Identify its layer and frames, who maintains each invariant and which
conversions preserve information. Test incompatible frames, numerical
boundaries and failure cases. Document the contract at the declaration.

For example, when adding a direction representation, check that converting
to a direction and back preserves the frame and direction even if the
angle wraps. Test a full turn, a mismatched frame and a non-finite angle.

[#14]: https://github.com/peper0/spatia/issues/14
[#18]: https://github.com/peper0/spatia/issues/18
[#25]: https://github.com/peper0/spatia/issues/25
[#30]: https://github.com/peper0/spatia/issues/30
[#33]: https://github.com/peper0/spatia/issues/33
[#37]: https://github.com/peper0/spatia/issues/37
[#40]: https://github.com/peper0/spatia/issues/40
[#42]: https://github.com/peper0/spatia/issues/42
[#43]: https://github.com/peper0/spatia/issues/43
[#44]: https://github.com/peper0/spatia/issues/44
[#48]: https://github.com/peper0/spatia/issues/48
[#49]: https://github.com/peper0/spatia/issues/49
