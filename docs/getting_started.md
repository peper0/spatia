# Get started

## Your first coordinate conversion

`Body` and `World` are distinct 3D coordinate systems. In this example their axes are aligned, and the origin of `Body` is at `(10, 20, 30)` in `World`. A `Translation<Body, World>` converts a position in `Body` into a position in `World`.

```cpp
#include <cstddef>
#include <iostream>
#include <spatia/spatia.hpp>

using namespace spatia;

struct Body {
    static constexpr std::size_t dimension = 3;
};

struct World {
    static constexpr std::size_t dimension = 3;
};

int main() {
    const Point<Body> sensor_in_body{1, 2, 3};
    const Point<World> body_origin_in_world{10, 20, 30};

    const Translation<Body, World> body_to_world{body_origin_in_world};
    const Point<World> sensor_in_world = body_to_world(sensor_in_body);

    const Translation<World, Body> world_to_body = body_to_world.inverse();
    const Point<Body> restored = world_to_body(sensor_in_world);

    std::cout << sensor_in_world.x() << ' ' << sensor_in_world.y() << ' '
              << sensor_in_world.z() << '\n';
    std::cout << restored.x() << ' ' << restored.y() << ' ' << restored.z() << '\n';
}
```

Save the program as `main.cpp` in a checkout of [spatia](https://github.com/peper0/spatia). Build and run it with a C++23 compiler.

```sh
c++ -std=c++23 -I include main.cpp -o spatia-example
./spatia-example
```

```text
11 22 33
1 2 3
```

The coordinate system is part of each point's type. Subtracting two points in `Body` gives a `Vector<Body>`. Subtracting a `Point<World>` from a `Point<Body>` fails at compile time. Translation moves points between systems and changes their coordinates. Vectors represent displacements, so translation preserves their components.

## Use spatia with CMake

Install the headers and CMake package from the repository root.

```sh
cmake -S . -B build -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF
cmake --install build --prefix "$PWD/build/install"
```

In your project, link the exported target. It provides the include directory and C++23 requirement.

```cmake
find_package(spatia CONFIG REQUIRED)
target_link_libraries(my_target PRIVATE spatia::spatia)
```

Set `CMAKE_PREFIX_PATH` to the installation prefix when configuring your project. Continue with the [step-by-step guide](guide.md) to rotate points and compose transforms.
