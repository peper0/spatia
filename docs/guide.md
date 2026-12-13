# Geometry

## Geometric types

The examples use `<spatia/spatia.hpp>` and `using namespace spatia;`.
A frame needs only a name and a dimension.

```cpp
struct Map { static constexpr std::size_t dimension = 2; };
```

### Points and vectors

A `Point` marks a location. A `Vector` tells you how far to move and in which direction.

In the `Map` frame, the arrow `v` takes you from A to B.

![In Map, the arrow from A (1, 1) to B (7, 9) has dx = 6 and dy = 8.](images/map-frame.svg)

These three points specify positions in that frame.

```cpp
Point<Map> origin{0, 0};
Point<Map> a{1, 1};
Point<Map> b{7, 9};
```

A vector stores displacements along the axes as `dx` and `dy`.

```cpp
Vector<Map> v{6, 8};
auto dx = v.dx();  // 6
auto dy = v.dy();  // 8
```

### Coordinate systems

A coordinate system, or frame, gives you an origin and axes to measure coordinates along.

Declare `Image` just like `Map`. Both frames have two dimensions.

```cpp
struct Image { static constexpr std::size_t dimension = 2; };
```

You can subtract two image points. Mixing frames is a compile-time error even when the coordinates match.

```cpp
Point<Image> pixel{7, 9};
Point<Image> corner{0, 0};
Point<Map>   landmark{7, 9};

auto offset = pixel - corner;    // Vector<Image>{7, 9}
// auto delta = pixel - landmark; // Compile-time error
```

### Shorthand names

In place of the previous definition, declare `Image` by deriving from `CoordinateSystem`. It supplies `dimension` and aliases for the geometric types in that frame.

```cpp
struct Image : CoordinateSystem<Image, 2> {};

Image::Point pixel{7, 9};    // Point<Image>
Image::Point corner{0, 0};   // Point<Image>
Image::Vector offset = pixel - corner; // Vector<Image>
```

Both forms give you the same frame checks. The aliases also include `Dir` and `Line`, plus `Plane` in 3D.

### Directions, lines and planes

Take two points in a room, one directly above the other.

```cpp
struct Room : CoordinateSystem<Room, 3> {};

Room::Point start{2, 1, 0};
Room::Point end{2, 1, 3};
```

A `Dir` tells you which way to go. Picture a unit vector drawn as an arrow from the origin. You can slide it anywhere without changing its direction.

Use `dir_of` to get the direction of the displacement from `start` to `end`.

```cpp
auto rise = end - start; // Vector<Room>{0, 0, 3}
auto up = dir_of(rise);  // Dir<Room>{0, 0, 1}
```

A `Line` has a direction and a position in space. Imagine a straight line through a chosen point, extending forever in both directions.

These two vertical lines share the direction `up`. One passes through `start`, the other through the origin.

```cpp
auto post = line_through(start, up); // Line<Room>
auto z_axis = line_through_origin(up);
```

A `Plane` is a flat surface that extends forever. To define it, choose a point on the surface and a direction perpendicular to it, called its normal.

The floor passes through the base of the post, with `up` as its normal.

```cpp
auto floor_plane = plane_through(start, up); // Plane<Room>
```

### Algebra and geometry

Geometric types such as `Point` and `Vector` in `<spatia/geometry.hpp>` tell you what the numbers mean and which frame they belong to. Algebraic types such as `Vec`, `Matrix` and `Quaternion` in `<spatia/algebra.hpp>` carry no frame information.

Prefer geometric types in your calculations. Use algebraic types when exchanging data with a file, a device or a numerical routine.

#### Reading and writing coordinates

A file contains three numbers. The file format tells you whether they describe a position or a displacement. Choose the corresponding type when you read them.

```cpp
Vec<3> raw{2, 1, 3};

Point<Room> position{raw};      // A location in the room
Vector<Room> displacement{raw}; // A change in position
```

To pass the result to a numerical routine, extract its coordinates with `to_vec()`. The resulting `Vec<3>` no longer identifies the frame.

```cpp
auto destination = position + displacement; // Point<Room>{4, 2, 6}
auto coordinates = destination.to_vec();    // Vec<3>{4, 2, 6}
```

### Angles

An angle measures how far you turn. spatia uses a single type, `Angle`, whether you measure that turn in degrees or radians.

```cpp
Angle alpha = degrees(30);
```

Read the value in either unit.

```cpp
auto deg = alpha.to_degrees(); // 30
auto rad = alpha.to_radians(); // ≈ 0.5236
```

### Types at a glance

| Type | Meaning |
| --- | --- |
| Frame `S` | An origin and a set of axes for expressing coordinates. |
| `Point<S>` | A location in the frame. |
| `Vector<S>` | A displacement. Its length tells you how far to move. |
| `Dir<S>` | A direction represented by a unit vector, with no fixed position. |
| `Line<S>` | A straight line through a point, with a chosen direction. It extends infinitely both ways. |
| `Plane<S>` | A flat surface extending infinitely in 3D, defined by a point and a normal direction. |
| `Angle` | A measure of a turn, independent of the unit used to express it. |
| `Vec<N>` | A sequence of N numbers with no frame or geometric meaning attached. |

## Basic operations

### Displacements and midpoints

Start a new example with the same Map and Room types. Subtract the starting point from the destination to get the displacement.

```cpp
Point<Map> a{1, 1};
Point<Map> b{7, 9};

auto ab = b - a;       // Vector<Map>{6, 8}
auto length = norm(ab); // 10
```

To reach the midpoint, add half the displacement to A.

```cpp
auto middle = a + ab / 2; // Point<Map>{4, 5}
// auto sum = a + b;      // Compile-time error
```

### Moving a fixed distance

To move two units towards B, keep the direction of AB and choose a new length.

![A two-unit step towards B ends at (2.2, 2.6), one fifth of the way along AB.](images/map-step.svg)

Use `dir_of` to keep the direction of travel. Multiply it by the length of the step.

```cpp
auto heading = dir_of(ab);  // Dir<Map>
auto step = heading * 2;    // Vector<Map>{1.2, 1.6}
auto next = a + step;       // Point<Map>{2.2, 2.6}
```

If A and B can coincide, check the distance first. Calling `dir_of` on a zero vector throws `std::invalid_argument`.

Move the destination twice as far along the same line. The first step still ends at the same point.

```cpp
auto farther = a + ab * 2;                 // Point<Map>{13, 17}
auto again = a + dir_of(farther - a) * 2;  // Point<Map>{2.2, 2.6}
```

To retrace the step, reverse the direction.

```cpp
auto back = next + reversed(heading) * 2; // Point<Map> ≈ (1, 1)
```

### Where does the direction start?

A direction has no position. To find the direction towards B, you need to choose a starting point. Use `dir_to(b)` when that point is the origin.

```cpp
auto from_origin = dir_to(b);     // Same as dir_of(b - Point<Map>{})
auto from_a = dir_of(b - a);
```

Use `to_vector` to inspect the unit vectors. The two starting points give slightly different headings.

```cpp
auto ob_unit = to_vector(from_origin); // ≈ (0.614, 0.789)
auto ab_unit = to_vector(from_a);      //   (0.600, 0.800)
```

### Measuring along an axis

How much of the two-unit step was eastward? Take the dot product with a unit vector pointing east.

```cpp
auto east = dir_of(Vector<Map>{1, 0});
auto eastward = dot(step, to_vector(east)); // 1.2
```

The sign tells you which way you moved along the axis.

```cpp
auto westward = dot(step, to_vector(reversed(east))); // −1.2
```

### Measuring the angle between directions

For two directions, `dot` gives the cosine of the angle between them. Use `angle_between` to get the angle itself.

```cpp
auto cosine = dot(east, heading);            // 0.6
Angle angle = angle_between(east, heading);
auto tilt = angle.to_degrees();              // ≈ 53.13°
```

The angle lies between 0° and 180°. It tells you how far apart the directions are. Swapping them gives the same angle.

```cpp
auto other_way = angle_between(heading, east); // ≈ 53.13°
```

### Crossing the 0° boundary

If you already have two bearings measured from the same axis, their order matters. Subtract the starting bearing from the final bearing to get a signed change.

```cpp
Angle before = degrees(359);
Angle after = degrees(1);
auto change = after - before; // −358°
```

Use `normalized_signed()` for the shortest turn. Use `normalized_unsigned()` to express a bearing within one positive turn.

```cpp
auto turn = change.normalized_signed();              // +2°
auto bearing = (before + turn).normalized_unsigned(); // 1°
```

### Parallel lines and distances

Return to the room example. The two vertical lines pass through (2, 1, 0) and the origin.
Reversing one direction leaves the lines parallel.

```cpp
auto up = dir_of(Room::Vector{0, 0, 1});
auto post = line_through(Room::Point{2, 1, 0}, up);
auto down_axis = line_through_origin(reversed(up));
auto parallel = are_parallel(post, down_axis); // true
auto gap = distance(post, down_axis);          // ≈ 2.236
```

You can also measure the distance between skew lines. These lines run along X and Y at different heights.

```cpp
auto lower = line_through(Room::Point{0, 0, 0}, Room::Point{1, 0, 0});
auto upper = line_through(Room::Point{0, 0, 2}, Room::Point{0, 1, 2});
auto separation = distance(lower, upper); // 2
```

### Intersecting a line with a plane

A line descends one unit for each unit it travels along X. Where does it meet the floor?

```cpp
auto path = line_through(Room::Point{0, 0, 3}, Room::Point{1, 0, 2});
auto ground = xy_plane<Room>(); // z = 0
```

The result is a `std::optional<Point<Room>>`. Check for a unique intersection before using the point.

```cpp
if (auto hit = intersection(path, ground)) {
    auto x = hit->x(); // 3
    auto z = hit->z(); // 0
}
```

For a plane parallel to a coordinate plane, specify the missing coordinate. It defaults to zero. The normal points along the positive missing axis.

```cpp
auto wall = yz_plane<Room>(3); // x = 3
auto same_hit = intersection(wall, path); // (3, 0, 0)
```

A line can miss the plane entirely or lie in it. Neither case gives a unique point.

```cpp
auto misses = intersection(upper, ground); // std::nullopt
auto lies_in = intersection(lower, ground); // std::nullopt
```

A line extends both ways, so the intersection can lie behind the first point. For nearly parallel lines the optional third argument sets the tolerance on the absolute dot product of the line direction and plane normal.

## Operations by result type

Choose the result you need. This index uses a fresh set of values in the same `Room` frame.

```cpp
Point<Room> a{2, 1, 1};
Point<Room> b{2, 1, 4};
Vec<3> raw{0, 0, 3};

auto v = b - a;
auto up = dir_of(v);
auto line = line_through(a, b);
auto plane = xy_plane<Room>(1);
```

### `Vector<Room>`

| Expression | Result |
| --- | --- |
| `b - a` | Displacement from A to B, (0, 0, 3). |
| `to_vector(up)` | Unit vector pointing up, (0, 0, 1). |
| `up * 3` | Three units upwards. |
| `3 * up` | Three units upwards. |
| `Vector<Room>{raw}` | From raw components or individual coordinates. |
| `Vector<Room>{0, 0, 3}` | From raw components or individual coordinates. |

### `Point<Room>`

| Expression | Result |
| --- | --- |
| `Point<Room>{}` | The origin. |
| `Point<Room>{raw}` | Position with the given coordinates. |
| `Point<Room>{0, 0, 3}` | Position with the given coordinates. |
| `a + v` | Move A by v to reach B. |
| `v + a` | Move A by v to reach B. |
| `b - v` | Undo the displacement to return to A. |
| `closest_point_to_origin(line)` | Nearest point on the line, (2, 1, 0). |
| `closest_point_to_origin(plane)` | Nearest point on the plane, (0, 0, 1). |

### `Dir<Room>`

| Expression | Result |
| --- | --- |
| `dir_of(v)` | Direction of a nonzero vector. |
| `Dir<Room>::from_vector(v)` | Direction of a nonzero vector. |
| `Dir<Room>::from_vec(raw)` | Direction from nonzero raw components. |
| `dir_to(b)` | Direction from the origin to B. |
| `dir_of(line)` | Direction along the line, from A towards B. |
| `plane.normal()` | Direction perpendicular to the plane. |
| `reversed(up)` | The opposite direction. |
| `to_dir(EulerZY<Room>{degrees(0), degrees(-90)})` | Direction from two angles, here along +Z. |

### `Line<Room>`

| Expression | Result |
| --- | --- |
| `line_through(a, b)` | Directed line through two distinct points, from A towards B. |
| `line_through(a, up)` | Vertical line through A. |
| `Line<Room>::through(a, up)` | Vertical line through A. |
| `line_through_origin(up)` | Vertical line through the origin, the Z axis. |

### `Plane<Room>`

| Expression | Result |
| --- | --- |
| `plane_through(a, up)` | Plane through A with upward normal. |
| `Plane<Room>{up, 1}` | Plane with upward normal and signed offset 1. |
| `xy_plane<Room>(1)` | Plane at z = 1. |
| `xz_plane<Room>(2)` | Plane at y = 2. |
| `yz_plane<Room>(3)` | Plane at x = 3. |

### `std::optional<Point<Room>>`

| Expression | Result |
| --- | --- |
| `intersection(line, plane)` | The unique intersection, here A. If the line misses the plane or lies in it, the result is std::nullopt. |
| `intersection(plane, line)` | The unique intersection, here A. If the line misses the plane or lies in it, the result is std::nullopt. |

### `Angle`

| Expression | Result |
| --- | --- |
| `degrees(90)` | A quarter turn. |
| `angle_between(up, reversed(up))` | Angle between opposite directions, 180°. |

### `EulerZY<Room>`

| Expression | Result |
| --- | --- |
| `to_euler_zy(up)` | A pair of angles describing the direction. |

### `Vec<3>`

| Expression | Result |
| --- | --- |
| `a.to_vec()` | Raw coordinates of a point or components of a vector. |
| `v.to_vec()` | Raw coordinates of a point or components of a vector. |

### `Scalar`

| Expression | Result |
| --- | --- |
| `norm(v)` | Length of the displacement, 3. |
| `dot(v, to_vector(up))` | Signed component along the upward axis, 3. |
| `dot(up, reversed(up))` | Cosine of the angle between opposite directions, −1. |
| `plane.offset()` | Signed plane offset, 1. |
| `distance(line, line_through_origin(up))` | Distance between the two vertical lines, √5. |

Next, [Transformations](transformations.md) shows how to express the same geometry in another frame.
