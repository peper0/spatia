# Getting started

spatia is a header-only C++20 library for geometry and coordinate transformations. The compiler can tell points from vectors and check that their coordinate systems match.

Let’s start with two points on a map. Subtracting the starting point from the destination gives us the displacement from A to B.

```cpp
#include <spatia/spatia.hpp>
#include <iostream>

using namespace spatia;

struct Map { static constexpr std::size_t dimension = 2; };

int main() {
    Point<Map> a{1, 1};
    Point<Map> b{7, 9};

    Vector<Map> v = b - a;
    std::cout << v.dx() << ", " << v.dy() << '\n';
}
```

Save this as `displacement.cpp`. From the root of the spatia repository, compile and run it with C++20.

```sh
c++ -std=c++20 -Iinclude displacement.cpp -o displacement
./displacement
# 6, 8
```

The result means six units along X and eight along Y. Continue with
[Geometry](geometry.md) to see how points and vectors work together, or see
[Installation](../installation.md) to use spatia in a CMake project.
