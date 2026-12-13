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

## Choose which edges the graph can traverse

- One-directional transforms contribute only their `From -> To` edges. Use the
  `Bi*` variants (`BiRotation`, `BiRigid`, `BiAffine`,
  `BiTranslation`) when the graph should traverse a transform both
  ways.
- Rotations move points through the graph with the same shared-origin
  assumption as an ordinary `rotation(point)` call.
- The search minimizes the number of edges. A path through a lossy operation
  such as a projection can be selected if it uses fewer edges.

## Compose individual conversions

`bc * ab` is the two-operand counterpart: it returns the single composed
`A -> C` transform. For two transforms of the same geometric kind that is one
object of that kind (two `Rotation`s give a `Rotation<A, C>`); for transforms
that provide exactly one conversion each, it chains the two calls:

```cpp
const PerspectiveUnprojection<Picture, Camera> projection{100.0, 100.0, 320.0, 240.0};

const auto view_to_picture = [](const Point<View>& p) {
    return Point<Picture>{p.x() * 2.0, p.y() * 2.0};
};
const auto picture_to_ray = [&](const Point<Picture>& p) {
    return projection(p, Tag<Dir<Camera>>{});
};

auto view_to_ray = picture_to_ray * view_to_picture;
Dir<Camera> ray = view_to_ray(Point<View>{0.0, 0.0});
```

A transform that provides several conversions (like `PerspectiveProjection` or any
`Bi*` type) cannot be composed this way, because the intermediate conversion
would be ambiguous. Either pick one conversion with a `Tag`, as the lambda
above does, or use `combine`.

## Complete project

[`examples/guide`](https://github.com/peper0/spatia/tree/main/examples/guide) is a standalone CMake project containing four coordinate systems, domain angle facades, direction conversions, rotations, composition, inversion, a quaternion, a rigid transform, 2D types, and commented compile-time failures.
