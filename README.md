# spatia

**Type-safe 2D and 3D geometry and coordinate transformations for C++23.**

spatia encodes both the geometric object and its coordinate system in the type. The compiler catches errors such as adding two points, mixing coordinate systems or composing incompatible transformations.

Header-only · [Getting started](docs/getting_started.md) · [3D example](#transformations-between-2d-and-3d) · [Guide](docs/guide.md) · [Reference](docs/reference.md)

## Points and vectors

Points and vectors are distinct types. Subtracting two points yields a vector. Adding a vector to a point yields a point.

```cpp
#include <spatia/spatia.hpp>
using namespace spatia;

struct World { static constexpr std::size_t dimension = 2; };

Point<World> q{15, 12};
Point<World> p{18, 9};

auto v = p - q;  // Vector<World>{3, -3}
auto r = q + v;  // Point<World>{18, 9}

// p + q;        // Compile-time error
```

## Coordinate systems

The compiler rejects subtraction of points in different coordinate systems.

```cpp
struct Robot { static constexpr std::size_t dimension = 2; };

Point<World> p_world{18, 9};
Point<Robot> p_robot{10, 3};

// p_world - p_robot;  // Compile-time error
```

## Transformations

Consider two coordinate frames, `World` and `Robot`.

![P is (18, 9) in World and (10, 3) in Robot. The displacement from Q to P is (3, −3).](docs/images/robot.svg)

For frames with aligned axes, construct `Translation<From, To>` with the origin of `From` expressed in `To`.

```cpp
Point<World> robot_origin_in_world{8, 6};
Translation<Robot, World> robot_to_world{robot_origin_in_world};
```

Call a transform like a function. A translation shifts point coordinates and leaves vector components unchanged.

```cpp
auto point  = robot_to_world(p_robot);               // Point<World>{18, 9}
auto vector = robot_to_world(Vector<Robot>{3, -3});  // Vector<World>{3, -3}

auto difference = p_world - point;                   // Vector<World>{0, 0}
```

You can also apply a transform with the pipe operator `|`.

```cpp
auto position = p_robot | robot_to_world;  // Point<World>{18, 9}
```

## Inverse transformations

`inverse` swaps the source and destination frames.

```cpp
auto world_to_robot = inverse(robot_to_world);  // Translation<World, Robot>

auto local1 = world_to_robot(p_world);   // Point<Robot>{10, 3}
auto local2 = p_world | world_to_robot;  // Point<Robot>{10, 3}
```

## Composition

Now add a third frame, `Gripper`.

![The Gripper origin is (6, 2) in Robot. P is (4, 1) in Gripper, (10, 3) in Robot and (18, 9) in World.](docs/images/gripper.svg)

Use `|` to compose transforms from left to right. The compiler checks that intermediate frames match.

```cpp
struct Gripper { static constexpr std::size_t dimension = 2; };

Point<Robot> gripper_origin_in_robot{6, 2};
Translation<Gripper, Robot> gripper_to_robot{gripper_origin_in_robot};

auto gripper_to_world = gripper_to_robot | robot_to_world;

// robot_to_world | gripper_to_robot;  // Compile-time error
```

Apply the composed transform to a point.

```cpp
Point<Gripper> p_gripper{4, 1};

auto direct = p_gripper | gripper_to_world;  // Point<World>{18, 9}
```

Applying the two translations in sequence gives the same result.

```cpp
auto stepwise = p_gripper | gripper_to_robot | robot_to_world;  // Point<World>{18, 9}
```

## Bidirectional transformations

A single transform can provide multiple conversions. For example, a bidirectional transform uses the input type to select the direction.

```cpp
BiTranslation<Robot, World> robot_world{robot_origin_in_world};

auto forward = p_robot | robot_world;  // Point<World>{18, 9}
auto reverse = p_world | robot_world;  // Point<Robot>{10, 3}
```

## Transform graphs

The same three frames form a transform graph.

![Gripper ↔ Robot ↔ World](docs/images/transform-graph.svg)

Use `combine` to build the graph from individual transforms.

```cpp
BiTranslation<Gripper, Robot> gripper_robot{gripper_origin_in_robot};

auto frames = combine(gripper_robot, robot_world);
```

Use `to<T>` to select the destination type. With `auto`, omitting `to<T>` leaves the conversion pending.

```cpp
auto in_robot   = p_world | frames | to<Point<Robot>>;    // Point<Robot>{10, 3}
auto in_gripper = p_world | frames | to<Point<Gripper>>;  // Point<Gripper>{4, 1}
```

spatia finds a shortest path at compile time. An unreachable destination is a compile-time error.

A variable declaration or function parameter can also specify the destination.

```cpp
Point<Gripper> target = p_world | frames;

void plot(Point<World>);
plot(p_gripper | frames);
```

## Transformations between 2D and 3D

Consider two 3D points viewed by a camera.

![Points A and B lie on the same ray from the camera centre and project to pixel (140, 20).](docs/images/projection.svg)

A transform can connect coordinate systems of different dimensions.

```cpp
struct Camera { static constexpr std::size_t dimension = 3; };
struct Image  { static constexpr std::size_t dimension = 2; };

PerspectiveProjection<Camera, Image> project{200, 200, 100, 60};  // fx, fy, cx, cy
```

Perspective projection discards depth. Projecting a 3D point and then unprojecting the pixel recovers only the viewing direction.

```cpp
Point<Camera> a{2, -2, 10};
Point<Camera> b{4, -4, 20};

auto pixel_a = a | project;  // Point<Image>{140, 20}
auto pixel_b = b | project;  // Point<Image>{140, 20}

auto direction = pixel_a | inverse(project);  // Dir<Camera>
```

`line_through_origin` constructs the line through the camera centre. All points on its forward ray project to the same pixel.

```cpp
auto sightline = line_through_origin(direction);  // Line<Camera> through A and B
```

The camera sits two units above the ground and looks 45° below the horizon. Its y-axis points down in the image, while the world z-axis points up.

```cpp
struct World3D { static constexpr std::size_t dimension = 3; };

Rigid<Camera, World3D> camera_to_world{
    rotation_x(degrees(-135)),
    Point<World3D>{3, 1, 2}
};
```

In world coordinates, the transformed line still contains every possible 3D position of the point observed at this pixel.

```cpp
auto world_line = sightline | camera_to_world;  // Line<World3D>
```

Now suppose the point we see at pixel `(140, 20)` lies on the ground.

![The line of sight through pixel (140, 20) meets the ground at approximately (3.707, 4, 0) in World3D.](docs/images/ground.svg)

Intersect the line of sight with the world XY plane at `z = 0` to recover the point’s 3D position.

```cpp
auto ground = Plane<World3D>::xy();
auto hit = intersection(world_line, ground);  // ≈ (3.707, 4, 0)
```

`intersection` returns an empty `std::optional` when there is no unique intersection.

## Custom transformations

Wrap a function or lambda in `Transform` to use it alongside built-in transformations. This one maps a pixel to the 16 × 16 tile that contains it.

```cpp
#include <cmath>

struct TileGrid { static constexpr std::size_t dimension = 2; };

auto tile_of = Transform{[](Point<Image> pixel) {
    return Point<TileGrid>{
        std::floor(pixel.x() / 16),
        std::floor(pixel.y() / 16)
    };
}};

auto tile = Point<Camera>{2, -2, 10} | project | tile_of;  // Point<TileGrid>{8, 1}
```

The same transform works in a graph. Only the conversions you provide are available.

```cpp
auto mapping = combine(project, tile_of);

Point<TileGrid> cell = a | mapping;  // {8, 1}

// cell | mapping | to<Point<Image>>;  // Compile-time error
```

### Invertible custom transformations

When a conversion is reversible, pass both functions to `Transform`. Here we normalize image coordinates to the unit square.

```cpp
struct UV { static constexpr std::size_t dimension = 2; };

auto to_uv = [](Point<Image> p) {
    return Point<UV>{p.x() / 640, p.y() / 480};
};

auto from_uv = [](Point<UV> p) {
    return Point<Image>{p.x() * 640, p.y() * 480};
};

auto normalize = Transform{to_uv, from_uv};
```

Use `inverse` to go back to pixel coordinates.

```cpp
auto uv = Point<Image>{320, 240} | normalize;  // Point<UV>{0.5, 0.5}
auto pixel = uv | inverse(normalize);          // Point<Image>{320, 240}
```

Use `BiTransform` to make both directions available in a graph.

```cpp
auto image_uv = BiTransform{to_uv, from_uv};
auto conversions = combine(image_uv, tile_of);

auto centre_tile = uv | conversions | to<Point<TileGrid>>;  // Point<TileGrid>{20, 15}
```

## Getting started

Add the `include/` directory to your include path and enable C++23. For an installed copy, link the CMake target.

```cmake
find_package(spatia CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE spatia::spatia)
```

<details>
<summary>Build the tests and documentation</summary>

### Build and test

```sh
# CMake target: spatia::spatia. Tests default to ON; documentation defaults to OFF.
# Use -S examples/guide for the standalone example.
cmake -S . -B build
cmake --build build
ctest --test-dir build
```

### Build the documentation

Install Doxygen and the Python dependencies, then build the site.

```sh
python -m pip install -r docs/requirements.txt
cmake -S . -B build/docs-preview -DBUILD_DOCS=ON -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF
cmake --build build/docs-preview --target spatia_docs
python -m http.server --directory build/docs-preview/docs/html
```

Open [the local preview](http://localhost:8000).

</details>

## Further reading

- [Installation](docs/installation.md)
- [Coordinate systems and geometry](docs/guide.md)
- [Rotations, rigid transforms and affine maps](docs/transformations.md)
- [Euler angles and quaternions](docs/representations.md)
- [Transform graphs](docs/transform_graphs.md)
- [API reference](docs/reference.md)

## License

[MIT](LICENSE)
