# Conventions

See also [Coding style](coding_style.md).

## Design conventions

### Transforms

A **transform** is a functor with one or more `operator()` overloads. A transform with more than
one overload additionally declares a `Transformations` typedef listing the
conversion edges it provides, because those cannot be inferred from a single
signature.

Two operations build new transforms out of existing ones:

- `bc * ab` takes two transforms and returns their composition: given
  `A -> B` and `B -> C` it yields `A -> C`. Following the matrix convention,
  the right operand is applied first. When both operands are the same kind of
  geometric transform, the result is a single object of that kind (two
  `Rotation`s collapse into one `Rotation`); when both provide exactly one
  conversion, the result chains the two calls.
- `combine(...)` takes any number of transforms and returns one transform
  providing all of their conversions plus every conversion reachable by
  chaining them. Conversions are requested by destination type, either as
  `to<Destination>(object)` or `transform(object, Tag<Destination>{})`.

Each conversion is a single `operator()` overload taking the destination tag
as a defaulted argument, so `transform(object)` and
`transform(object, Tag<Destination>{})` are the same function. The tag is
spelled out only where one source type has several destinations and the plain
call would be ambiguous, or where naming the destination is the point.
For example, `Rigid` maps a `Dir` to a `Dir` by default; producing the line
through the transformed origin instead needs `Tag<Line<To>>`.

### Naming and conversions

- Use free `make_*` functions for built-in geometric transformations. Constructors
  taking the internal representation are private. Existing default constructors,
  copying and moving retain ordinary C++ syntax.
  - `make_rotation` takes an angle, a quaternion, Euler angles or a matrix with an explicit import policy.
  - `make_translation` takes the origin of `From` expressed in `To`.
  - `make_rigid` takes that origin and an orientation, including an existing `Rotation<From, To>`.
  - `make_similarity` adds a positive scale. Its checked matrix form also accepts reflections.
  - `make_scaling` takes a uniform factor. `make_axis_scaling` returns an `Affine` with one factor per axis.
  - `make_reflection` takes a line, a plane or a unit normal and signed offset.
  - `make_affine` takes the source origin and linear part. `make_projective` takes a homogeneous matrix.
  - `make_perspective_projection` and `make_perspective_unprojection` take the two focal lengths and image centre.
  - `to_bidirectional` adds the reverse direction to an existing transformation.

  The destination frame follows from the point, so `make_rigid<From>(origin, angle)`
  is enough. An existing rotation also supplies the source frame.
- Types have no public static factories. When construction needs a name, use a
  free function, such as `from_degrees`, `dir_of` or `line_through`. It infers
  the frame from typed arguments. Raw components are given a frame explicitly,
  as in `dir_of(Vector<Map>{components})`. A constructor that cannot check its
  invariant stays private, and the class documentation names the functions to use.
- No function takes a `Rotation` and a `Translation`, because their order
  would be implicit. Compose them through an intermediate system, for example
  `Translation<Mid, To> * Rotation<From, Mid>`. The rotation shares an origin
  with `Mid`, and the translation shares axes with `To`.
- Whenever possible a conversion is a free function, so the source type does
  not have to know every representation it can convert to. When a member
  implementation is more efficient, the same function may additionally be
  provided as a method (`Rotation::to_matrix`, `Rotation::to_quaternion`).

The table describes the target API tracked in [issue #18](https://github.com/peper0/spatia/issues/18).
Until migration, checked conversions use `as_*`, and the `try_to_*` and
transform component helpers are planned.

| Wildcard | Meaning | Examples |
|---|---|---|
| `make_*` | Build an object from ingredients. | `make_rotation<From, To>(angle)`, `make_rigid<From>(origin, angle)`, `make_transform<Destination, Source>(f)` |
| `from_*` | Build an object from a scalar in the named unit. | `from_degrees(measured)`, `from_radians(measured)` |
| `to_*` | Convert the whole object. Checked conversions throw `std::invalid_argument` on failure. | `to_matrix(rotation)`, `to_affine(rigid)`, `to_rotation(rigid)` |
| `try_to_*` | Like `to_*` but return a `std::nullopt` on failure. | `try_to_rotation(rigid)`, `try_to_rigid(affine)` |
| `*_of` | Extract one component regardless of the others. | `dir_of(line)`, `rotation_of(rigid)`, `translation_of(affine)` |

For a rigid motion with translation beyond tolerance, `rotation_of(rigid)`
returns the rotation component, `to_rotation(rigid)` throws, and
`try_to_rotation(rigid)` returns `std::nullopt`.

The `to_*` prefix says which representation the caller wants. Whether
`rotation.to_matrix()` reads stored data or computes the matrix depends on
the implementation. When the input admits several interpretations, name the
intended one explicitly. For a general quaternion, use
`auto m = to_matrix(make_rotation<From, To>(q));` to obtain a rotation matrix.
Store the result by value because the temporary rotation owns the matrix.
`EulerZYX` already describes a rotation, so `to_matrix(angles)` is unambiguous.

## Mathematical conventions and decisions

This section is the precise contract for representation conversions.

### Coordinate systems

Any type with a static constexpr `dimension` can serve as a coordinate system. Deriving from `CoordinateSystem<Derived, Dimension>` is optional. It provides the dimension and the aliases `Derived::Point`, `Derived::Vector`, `Derived::Dir` and `Derived::Line`, and in 3D also `Derived::Plane`. The scalar type is not configurable.

### Rotation convention

`Rotation<From, To>` stores the matrix that maps coordinates expressed in `From` to coordinates of the same object expressed in `To`. The matrix acts on column vectors, and its columns are the axes of `From` expressed in `To`. Read as an active rotation within `To`, the same matrix turns the axes of `To` onto the axes of `From`. It transforms in that direction only; `inverse()` returns the opposite direction, and `BiRotation<A, B>` derives from both `Rotation<A, B>` and `Rotation<B, A>` so one object serves both directions (the same pattern exists for the other kinds of transforms).

For a matrix, choose the import policy explicitly. `make_rotation<From, To>(m, checked)`
preserves the entries if every element of the Gram matrix differs from the identity by at most
`default_narrowing_tolerance` and the determinant is positive. Use `checked(tolerance)` to
set the absolute tolerance. The inverse uses the transpose, so the accepted error also affects
round trips. `make_rotation<From, To>(m, nearest)` minimizes the Frobenius distance over
proper rotations. A nonunique fit returns one minimizer, with identity for zero input.
Both policies reject non-finite matrices with `std::invalid_argument`.

For compatible transforms `ab: A -> B` and `bc: B -> C`:

```text
ac = bc * ab
v_c = bc(ab(v_a))
```

### Euler Z-Y-X

`EulerZYX<From, To>{z, y, x}` uses intrinsic Z-Y-prime-X-double-prime Tait-Bryan angles. The equivalent matrix and extrinsic description are:

```text
R = Rz(z) * Ry(y) * Rx(x)
extrinsic X-Y-Z, with X applied first
```

Positive angles follow the <a href="../api/group__angle.html#rotation_signs">right-hand rule</a>. Conversion from a matrix returns:

- `y` in `[-pi/2, pi/2]`;
- `z` and `x` in `[-pi, pi]` away from numerical boundary equivalences;
- at gimbal lock, `x = 0` and `z` stores the remaining observable rotation.

### Euler Z-Y directions and NED

`EulerZY<System>{z, y}` parameterizes the direction obtained by applying `Rz(z) * Ry(y)` to the positive X axis:

```text
dir = (cos(z) cos(y), sin(z) cos(y), -sin(y))
```

For a conventional NED system `(X north, Y east, Z down)`, positive `z` turns north toward east and positive `y` points above the horizontal plane because it produces negative Z. This makes a domain facade named `AziElev` read naturally: positive elevation means up.

`to_euler_zy` returns `y` in `[-pi/2, pi/2]` and `z` in `[-pi, pi]`. At either vertical pole azimuth is undefined, so the canonical result chooses `z = 0`.

### Angle

`Angle` stores radians internally, but this is not exposed through an ambiguous scalar constructor. The free functions `from_degrees(value)` and `from_radians(value)` name the unit of the argument and return an `Angle`. The literals `90_deg` and `0.5_rad` are the preferred spelling for constants. They live in the inline namespace `spatia::literals`. The members `to_degrees()` and `to_radians()` convert back. Arithmetic does not normalize automatically.

- `normalized_unsigned()` returns `[0, 2pi)`.
- `normalized_signed()` returns `[-pi, pi)`.

### Quaternion

`Quaternion` is untagged algebra. Components and constructor arguments are scalar-first `(w, x, y, z)`. Multiplication is the Hamilton product. A unit quaternion acts as:

```text
v_rotated = q * (0, v) * conjugated(q)
```

Therefore `q_left * q_right` applies `q_right` first. Both `q` and `-q` represent the same rotation. Matrix-to-quaternion conversion normalizes the result and chooses the sign for which the first non-zero component in `(w, x, y, z)` is positive.

### Direction representation

`Dir<System>` stores a normalized Cartesian vector, not two angles. One component is mathematically redundant, but the representation has no angular seam, applies a matrix directly, and requires no trigonometry during ordinary transformations. Construction normalizes and rejects a zero vector. The coordinates are read through `to_vector(direction)`, so the invariant cannot be broken.

### Rotation and points

`Rotation<From, To>` assumes that the two coordinate systems share an origin. It provides ordinary `rotation(object)` calls for `Point`, `Vector`, `Dir`, `Line` and 3D `Plane`, with an optional destination tag. Use `Rigid` or `Affine` when the transformation also includes an offset between origins.

### Transform hierarchy

`Rotation` and `Translation`, then `Rigid`, `Similarity`, `Affine` and `Projective` are separate value types with progressively weaker invariants. `Scaling` and `Reflection` are special cases of `Similarity`. There is no common base class: this avoids virtual dispatch and keeps composition results concrete.

Products yield the narrowest kind that can represent every combination of their operand types, so `Rotation * Rotation` is a `Rotation`, `Translation * Rotation` is a `Rigid`, `Scaling * Rotation` is a `Similarity` and `Affine * Rigid` is an `Affine`. Two reflections restore the handedness, so `Reflection * Reflection` is a `Rigid`. `Projective` is the closure of the family: it stores a homogeneous matrix with one extra row and column, so it also covers `PerspectiveProjection`, which is projective but not affine. Any product involving a projective operand is projective.

A **narrowing conversion** checks that the whole transform satisfies the
target invariant within an absolute tolerance on matrix entries and coordinates.
The tolerance is `default_narrowing_tolerance` unless the caller supplies another. Widening a rotation or translation to a rigid motion,
or a rigid motion to an affine or projective transform, always succeeds and
takes no tolerance.

`as_rigid` and `as_rotation` reject reflections, which are orthonormal but have determinant −1. A reflection
reverses handedness, so no angle, quaternion or Euler angles can describe it, and reading the orientation
would silently return a wrong result. Use `Reflection` or `Similarity` to convert between left-handed and right-handed frames.

### Scale factors

`Scaling` and `Similarity` require a positive finite scale and throw `std::invalid_argument` otherwise, so they always have an inverse of the same kind. In 2D a negative uniform scale is a half turn and in 3D it reverses handedness, so a signed scale would hide a rotation or a reflection. `Similarity` stores an orthogonal matrix instead, which may include a reflection. `reverses_orientation()` reports it.

Per-axis factors do not preserve angles, so `make_axis_scaling` returns an `Affine`. It accepts any factor. A negative one reverses its axis. A zero one leaves points and vectors defined, while planes, the inverse and any direction or line that collapses throw `std::invalid_argument`.

There is no function for scaling about a fixed point. Compose `Scaling` with two translations, which names every frame involved.

### Invertible homographies

`BiProjective` accepts only frames of equal dimension and rejects a matrix that is singular up to rounding. The test does not depend on the overall scale of the matrix, because a homogeneous matrix and its nonzero multiples describe the same map.

### Projection direction

`PerspectiveProjection<Space, Image>` maps 3D points and directions to image points, and 3D lines to image lines.
`PerspectiveUnprojection<Image, Space>` maps an image point to a direction and an image line to a plane through the projection centre.
`BiPerspectiveProjection<Space, Image>` supports both directions.
