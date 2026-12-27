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

// The Camera axes are aligned with the World axes.
auto camera_to_world = rigid(Point<World>{10.0, 20.0, 30.0}, EulerZYX<Camera, World>{});

PerspectiveIntrinsics<Picture> intrinsics{
    .focal_length_x = 100.0,
    .focal_length_y = 100.0,
    .principal_point = Point<Picture>{320.0, 240.0},
};

auto transforms = combine(
    bidirectional(affine<View>(Point<Picture>{320.0, 240.0},
                               Matrix<2, 2>{2.0, 0.0, 0.0, 2.0})),
    bidirectional(perspective_projection<Camera>(intrinsics)),
    bidirectional(camera_to_world));

// View pixel -> Picture pixel -> Camera direction -> World line:
Line<World> ray = transforms.to<Line<World>>(Point<View>{0.0, 0.0});

// The reverse direction traverses the Bi* edges:
Point<View> back = transforms.to<Point<View>>(Point<World>{10.0, 20.0, 35.0});
```

Each focal length is given in pixels, as its ratio to the pixel pitch. A
negative value flips the image along that axis.

## Select the destination in a pipeline

When several destinations are reachable, use a tag or supply the destination
through a variable declaration or function parameter.

```cpp
auto pending = Point<View>{0.0, 0.0} | transforms;
auto picture = pending | to<Point<Picture>>;
Line<World> world_line = pending;
```

A pending conversion stores a snapshot of the input. It borrows a named graph
by const reference, so the graph must outlive the conversion. Changes to the
graph before evaluation affect the result. A temporary graph is owned by the
conversion. To transfer ownership of a local graph, use `std::move(graph)`.

```cpp
auto saved = Point<View>{0.0, 0.0} | std::move(transforms);  // Owns the graph.
```

With only one reachable destination other than the source, the pipe returns
the converted value immediately. An explicit `value | graph | to<T>` or
`graph.to<T>(value)` also gives you a value you can safely return from a
function that builds a local graph.

## Choose which edges the graph can traverse

- One-directional transforms contribute only their `From -> To` edges. Use the
  `Bi*` variants (`BiRotation`, `BiTranslation`, `BiRigid`, `BiScaling`,
  `BiReflection`, `BiSimilarity`, `BiAffine`, `BiProjective`,
  `BiPerspectiveProjection`, or `BiTransform` for your own functions) when the
  graph should traverse a transform both ways.
- Rotations move points through the graph with the same shared-origin
  assumption as an ordinary `rotation(point)` call.
- The search minimizes the number of edges. A path through a lossy operation
  such as a projection can be selected if it uses fewer edges.

## Compose and apply transforms left to right

Use `ab | bc` to build a transform from A to C. It has the same meaning as
`bc * ab`. Use `value | ab` to apply a transform to a value.

```cpp
const auto crop = translation<View>(Point<Picture>{100, 50});
const Point<View> click{20, 10};
auto pixel = click | crop;  // Point<Picture>{120, 60}
```

Wrap a free function or a non-generic lambda in `Transform{f}` to opt it into
composition. The adapter stores the callable by value and infers the source
and destination from its signature.

```cpp
const auto projection = perspective_unprojection<Camera>(intrinsics);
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
  To compose two plain lambdas, wrap one of them, as in `Transform{g} * f`.
  The function `combine(f, g)` accepts both directly.
- **Matching** uses the intermediate type. Built-in products keep their
  specialized result types. For a custom chain, one side must expose a single
  conversion and the other must have a unique matching edge. If the choice is
  ambiguous, select a conversion in a lambda as above or use `combine`.
- For a generic lambda, supply the signature explicitly with
  `make_transform<Destination, Source>(f)`.

## Pass optional values through a pipeline

`intersection` returns a `std::optional`. Pipe it onward without unwrapping it at every step.

```cpp
auto world_to_camera = inverse(camera_to_world);
auto project = perspective_projection<Camera>(intrinsics);

auto path = line_through(Point<World>{10, 20, 45}, Point<World>{11, 20, 44});
auto wall = xy_plane<World>(40);  // z = 40

auto hit = intersection(path, wall);             // std::optional<Point<World>>, (15, 20, 40)
auto pixel = hit | world_to_camera | project;    // std::optional<Point<Picture>>, (370, 240)

if (pixel) {
    auto u = pixel->x();  // 370
}
```

If the input is empty, the remaining stages are not called and the result is
empty. The frames are still checked at compile time, and exceptions thrown by a
transformation reach the caller.

A stage can return an optional too. The result stays a single
`std::optional`, with no nesting. Here a lambda keeps only pixels inside a
640 × 480 picture.

```cpp
auto inside = [](const Point<Picture>& p) -> std::optional<Point<Picture>> {
    if (p.x() < 0 || p.x() >= 640 || p.y() < 0 || p.y() >= 480) return std::nullopt;
    return p;
};
auto visible = hit | world_to_camera | project | inside;  // std::optional<Point<Picture>>
```

Graphs work the same way. Select the destination with `to`, or declare an
optional of the destination type.

```cpp
auto in_camera = hit | transforms | to<Point<Camera>>;  // std::optional<Point<Camera>>
std::optional<Point<View>> in_view = hit | transforms;
```

Inside a graph, types match exactly. A conversion returning `std::optional<U>`
leads to that type and does not continue along the conversions from `U`.

## Provide the reverse conversion

Pass a second callable to `Transform` to define how to go back. The transform
still exposes only the forward conversion. Use `inverse` to reverse it.

```cpp
const auto picture_to_view = [](const Point<Picture>& p) {
    return Point<View>{p.x() / 2.0, p.y() / 2.0};
};
auto scale = Transform{view_to_picture, picture_to_view};
auto original = Point<View>{2, 3} | scale | inverse(scale);  // Point<View>{2, 3}
```

Use `BiTransform` when a graph should traverse the conversion both ways. The
input type selects the direction, so the two types must differ.

```cpp
auto both = BiTransform{view_to_picture, picture_to_view};
auto equivalent = bidirectional(scale);
```

## Complete project

[`examples/guide`](https://github.com/peper0/spatia/tree/main/examples/guide) is a standalone CMake project containing five coordinate systems, domain angle facades, direction conversions, rotations, composition, inversion, a quaternion, a rigid transform, 2D types, and commented compile-time failures.
