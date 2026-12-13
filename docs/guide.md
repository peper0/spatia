# Coordinate systems and geometry

A coordinate system gives each geometric object a frame of reference. These examples use `<spatia/spatia.hpp>` and the `spatia` namespace.

## Define two coordinate systems

A coordinate system is only a type with a compile-time dimension. It carries no runtime state.

```cpp
struct Body {
    static constexpr std::size_t dimension = 3;
};

struct World {
    static constexpr std::size_t dimension = 3;
};

Vector<Body> body_forward{1.0, 0.0, 0.0};
Point<World> landmark{10.0, 20.0, 2.0};
```

The system controls the dimension and participates in the type.

```cpp
static_assert(dimension_v<Body> == 3);
// body_forward + Vector<World>{};  // error: different systems
```

## Points, vectors, directions, and lines

A `Point<Body>` is a position and a `Vector<Body>` is a displacement. Subtract two points to get a vector. Add a vector to a point to get another point in the same frame.

```cpp
Point<Body> sensor{1.0, 0.0, 0.0};
Point<Body> target{1.0, 3.0, 0.0};
Vector<Body> delta = target - sensor;
Point<Body> recovered = sensor + delta;
```

A `Dir<Body>` stores a unit direction. Use `Dir::from_vector` with a nonzero vector. A `Line<Body>` can be constructed from a point and a direction in that frame.

```cpp
Dir<Body> aim = Dir<Body>::from_vector(delta);
Line<Body> sightline = line_through(sensor, aim);
Line<Body> through_origin = line_through_origin(aim);
```

## Intersect a line with a plane

In 3D, use `plane_through(point, normal)` to define a plane by a point and a unit normal. For a plane
parallel to a coordinate plane, specify the missing coordinate with
`xy_plane<World>(z)`, `xz_plane<World>(y)` or `yz_plane<World>(x)`. Each
coordinate defaults to zero. The normal points along the positive missing axis.

```cpp
auto ground = xy_plane<World>();
auto wall = yz_plane<World>(3);
auto line = line_through(Point<World>{0, 0, 3}, Point<World>{1, 0, 2});

auto hit = intersection(line, ground);  // std::optional<Point<World>>
auto same_hit = intersection(wall, line);
```

Both intersections give `(3, 0, 0)`. The operands must share a frame.
A parallel line or a line contained in the plane gives `std::nullopt`.
The optional third argument sets the tolerance on the absolute dot product
of the unit normal and line direction. The default is eight times machine epsilon.

A line extends in both directions. For a camera, also check that the hit
has positive depth in the camera frame before treating it as visible.

## Convert to and from algebra types

The algebra layer supplies types like `Vec<2>` and `Matrix<2, 2>`. Use the explicit constructors and `to_vec()` to attach or drop the frame.

```cpp
struct Image { static constexpr std::size_t dimension = 2; };

Vec<2> raw{3.0, 4.0};
Point<Image> position{raw};
Vector<Image> offset{raw};
Vec<2> exported = offset.to_vec();
```
