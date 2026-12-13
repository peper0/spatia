# Use spatia with CMake

Install the headers and CMake package from the repository root.

```sh
cmake -S . -B build -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF
cmake --install build --prefix "$PWD/build/install"
```

In your project, link the exported target. It provides the include directory and requires at least C++20.

```cmake
find_package(spatia CONFIG REQUIRED)
target_link_libraries(my_target PRIVATE spatia::spatia)
```

Set `CMAKE_PREFIX_PATH` to the installation prefix when configuring your project. Continue with [Coordinate systems and geometry](guide.md) to learn how points and vectors carry their frame.
