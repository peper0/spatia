# Transform graphs

Use a transform graph when an application needs conversions across several connected frames.

## Find a path with combine

A *transform* can be a lambda, a `Rotation`, or a `PerspectiveProjection`.
`combine(...)` accepts any number of transforms
and returns one transform providing all of their conversions plus every
conversion reachable by chaining them. `to<Destination>()` finds a shortest
path of edges from the argument's type to the destination at compile time and
applies the transforms along it. A missing path is a compile-time error.

Here the camera has the same axis orientation as the world. The rigid
transform places its origin at `(10, 20, 30)`.

```cpp
struct View    { static constexpr std::size_t dimension = 2; };
struct Picture { static constexpr std::size_t dimension = 2; };
struct Camera  { static constexpr std::size_t dimension = 3; };
struct World   { static constexpr std::size_t dimension = 3; };

const Rotation<Camera, World> camera_to_world_rotation{};

auto transforms = combine(
    BiAffine<View, Picture>{Matrix<2, 2>{2.0, 0.0, 0.0, 2.0},
                            Vector<Picture>{320.0, 240.0}},
    BiPerspectiveProjection<Camera, Picture>{100.0, 100.0, 320.0, 240.0},
    BiRigid<Camera, World>{camera_to_world_rotation.to_matrix(),
                           Point<World>{10.0, 20.0, 30.0}});

// View pixel -> Picture pixel -> Camera direction -> World line:
Line<World> ray = transforms.to<Line<World>>(Point<View>{0.0, 0.0});

// The reverse direction traverses the Bi* edges:
Point<View> back = transforms.to<Point<View>>(Point<World>{10.0, 20.0, 35.0});
```

## Select the destination in a pipeline

When several destinations are reachable, use a tag or supply the destination
through a variable declaration or function parameter.

```cpp
auto pending = Point<View>{0.0, 0.0} | transforms;
auto picture = pending | to<Point<Picture>>;
Line<World> world_line = pending;
```

A pending conversion stores the input and graph by value. Creating a pending conversion
copies an lvalue graph or moves a temporary. With exactly one reachable
destination other than the source, the pipe returns that value directly.
Use `transforms.to<T>(value)` to avoid copying a graph.

## Choose which edges the graph can traverse

- One-directional transforms contribute only their `From -> To` edges. Use the
  `Bi*` variants (`BiRotation`, `BiRigid`, `BiAffine`,
  `BiTranslation`) when the graph should traverse a transform both
  ways.
- Rotations move points through the graph with the same shared-origin
  assumption as an ordinary `rotation(point)` call.
- The search minimizes the number of edges. A path through a lossy operation
  such as a projection can be selected if it uses fewer edges.

## Compose and apply transforms left to right

Use `ab | bc` to build a transform from A to C. It has the same meaning as
`bc * ab`. Use `value | ab` to apply a transform to a value.

```cpp
const Translation<View, Picture> crop{Point<Picture>{100, 50}};
const Point<View> click{20, 10};
auto pixel = click | crop;  // Point<Picture>{120, 60}
```

Wrap a free function or a non-generic lambda in `Transform{f}` to opt it into
composition. The adapter stores the callable by value and infers the source
and destination from its signature.

```cpp
const PerspectiveUnprojection<Picture, Camera> projection{100.0, 100.0, 320.0, 240.0};
const auto view_to_picture = [](const Point<View>& p) {
    return Point<Picture>{p.x() * 2.0, p.y() * 2.0};
};
const auto picture_to_ray = Transform{[projection](const Point<Picture>& p) {
    return projection(p, Tag<Dir<Camera>>{});
}};

auto view_to_ray = view_to_picture | picture_to_ray;
Dir<Camera> ray = click | view_to_ray;
Dir<Camera> same_ray = click | view_to_picture | picture_to_ray;
```

- **Application** requires a spatia value on the left or a declared transform
  on the right. The callable must accept the value.
- **Composition** with `|` or `*` requires at least one declared transform.
  Built-in transforms, adapters and types with a `Transformations` list qualify.
  When migrating `g * f` with two plain lambdas, write `Transform{g} * f`.
  The free function `combine(f, g)` still accepts both directly.
- **Matching** uses the intermediate type. Built-in products keep their
  specialized result types. For a custom chain, one side must expose a single
  conversion and the other must have a unique matching edge. If the choice is
  ambiguous, select a conversion in a lambda as above or use `combine`.
- For a generic lambda, supply the signature explicitly with
  `make_transform<Destination, Source>(f)`.

## Provide the reverse conversion

`Transform{forward, backward}` exposes only the forward conversion. Use
`inverse` to reverse it. When the input types differ, `BiTransform` can
select a direction from the argument type and contribute both edges to a graph.

```cpp
const auto picture_to_view = [](Point<Picture> p) {
    return Point<View>{p.x() / 2.0, p.y() / 2.0};
};
auto scale = Transform{view_to_picture, picture_to_view};
auto original = Point<View>{2, 3} | scale | inverse(scale);

auto both = BiTransform{view_to_picture, picture_to_view};
auto equivalent = to_bidirectional(scale);
```

## Complete project

[`examples/guide`](https://github.com/peper0/spatia/tree/main/examples/guide) is a standalone CMake project containing four coordinate systems, domain angle facades, direction conversions, rotations, composition, inversion, a quaternion, a rigid transform, 2D types, and commented compile-time failures.
