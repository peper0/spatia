# Getting started

spatia is a header-only library. You only need a C++20 compiler and the spatia headers.

To check your setup, save this program as `main.cpp` in the root of the
[spatia repository](https://github.com/peper0/spatia).

```cpp
#include <spatia/spatia.hpp>
#include <iostream>

using namespace spatia;

struct Image { static constexpr std::size_t dimension = 2; };

int main() {
    Point<Image> a{1, 1};
    Point<Image> b{7, 9};

    Vector<Image> v = b - a;
    std::cout << v.dx() << ", " << v.dy() << '\n';
}
```

Compile and run the program from the same directory. The `-Iinclude` option tells the compiler where to find the headers.

```sh
c++ -std=c++20 -Iinclude main.cpp -o main
./main
```

If your setup works, you should see the following output.

```text
6, 8
```

Continue with [Geometry](geometry.md) or see [Installation](../installation.md) for CMake integration.
