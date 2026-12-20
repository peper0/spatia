# Geometry

All examples on this page assume the following setup.

```cpp
#include <spatia/spatia.hpp>

using namespace spatia;
```

## Geometric types

### Coordinate systems

A coordinate system, or *frame*, gives you an origin and axes for measuring
coordinates. In spatia, most geometric types include the frame as a template
argument.

For the 2D examples, use an image with its origin at the bottom left.
The X axis points right and the Y axis points up. To define the frame in
spatia, give it a name and a dimension.

```cpp
struct Image { static constexpr std::size_t dimension = 2; };
```

A cropped image can have its own origin. To define this second frame, we
can also derive from `CoordinateSystem`. It supplies the dimension and
shorthand names for geometric types.

```cpp
struct CroppedImage : CoordinateSystem<CroppedImage, 2> {};

CroppedImage::Point center{32, 24}; // Point<CroppedImage>
CroppedImage::Vector right{1, 0};   // Vector<CroppedImage>
```

Both ways of defining a frame give you the same compile-time checks.

### Point

A `Point` marks a location in a frame. Here, A and B are two locations in `Image`.

![In the Image frame, the arrow from A (1, 1) to B (7, 9) has dx = 6 and dy = 8.](images/image-frame.svg)

These three points specify positions in that frame.

```cpp
Point<Image> origin{0, 0};
Point<Image> a{1, 1};
Point<Image> b{7, 9};
```

### Vector

A `Vector` tells you how far to move and in which direction.

The arrow from A to B moves six units to the right and eight units up.
Read these components with `dx()` and `dy()`.

```cpp
Vector<Image> v{6, 8};
auto dx = v.dx();  // 6
auto dy = v.dy();  // 8
```

Subtract two points to get a vector. Add that vector to the starting point
to recover the destination.

```cpp
auto offset = b - a;      // Vector<Image>{6, 8}
auto target = a + offset; // Point<Image>{7, 9}
```

The same coordinates can identify different positions in the full image and
the cropped image. The compiler rejects subtraction across frames.

```cpp
Point<Image> pixel{7, 9};
Point<CroppedImage> local_pixel{7, 9};

// auto delta = pixel - local_pixel; // Compile-time error
```

### Dir

A `Dir` tells you which way to go. Picture a unit vector drawn as an arrow from the origin. You can slide it anywhere without changing its direction.

For the 3D examples, use a single frame, `World`, with Z pointing up. Take two points on a vertical post, one directly above the other.

```cpp
struct World : CoordinateSystem<World, 3> {};

World::Point start{2, 1, 0};
World::Point end{2, 1, 3};
```

Use `dir_of` to get the direction of the displacement from `start` to `end`.

```cpp
auto rise = end - start; // Vector<World>{0, 0, 3}
auto up = dir_of(rise);  // Dir<World>{0, 0, 1}
```

A `Dir` looks like a unit `Vector`, but it represents only a direction, a distinction that matters when a transformation [scales distances](transformations.md#scale).

### Line

A `Line` has a direction and a position in space. Imagine a straight line through a chosen point, extending forever in both directions.

These two vertical lines share the direction `up`. One passes through `start`, the other through the origin.

```cpp
auto post = line_through(start, up); // Line<World>
auto z_axis = line_through_origin(up);
```

### Plane

A `Plane` is a flat surface that extends forever. To define it, choose a point on the surface and a direction perpendicular to it, called its normal.

The floor passes through the base of the post, with `up` as its normal.

```cpp
auto floor_plane = plane_through(start, up); // Plane<World>
```

### Angle

An angle measures how far you turn. spatia uses a single type, `Angle`, whether you measure that turn in degrees or radians.

```cpp
Angle alpha = 30_deg;
```

Use `from_degrees` or `from_radians` when the value is not a constant.

```cpp
Angle tilt = from_degrees(measured_degrees);
Angle heading = from_radians(measured_radians);
```

Read the value in either unit.

```cpp
auto deg = alpha.to_degrees(); // 30
auto rad = alpha.to_radians(); // ≈ 0.5236
```

Pass an angle directly to `sin` and `cos` to get the coordinates on the unit circle.

```cpp
Angle theta = 30_deg;
Scalar x = cos(theta); // ≈ 0.866
Scalar y = sin(theta); // ≈ 0.5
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
| `EulerZY<S>` | A 3D direction given by angles about Z and the rotated Y axis. |
| `Vec<N>` | A sequence of N numbers with no frame or geometric meaning attached. |

### Algebra and geometry

Geometric types such as `Point` and `Vector` in `<spatia/geometry.hpp>` tell you what the numbers mean and which frame they belong to. Algebraic types such as `Vec`, `Matrix` and `Quaternion` in `<spatia/algebra.hpp>` carry no frame information.

Prefer geometric types in your calculations. Use algebraic types when exchanging data with a file, a device or a numerical routine.

#### Reading and writing coordinates

Use `to_vec()` to extract a point’s coordinates. The resulting `Vec<2>`
contains just the numbers, with no record of the frame.

```cpp
Point<Image> image_pixel{7, 9};
auto raw = image_pixel.to_vec(); // Vec<2>{7, 9}
```

You can now use those numbers to construct a point in a different frame.

```cpp
Point<CroppedImage> copy{raw}; // Legal, but is this the same pixel?
```

If the cropped image starts at (2, 3) in the image, the original pixel is at (5, 6)
in `CroppedImage`. The copy is at (7, 9) in `CroppedImage`, a different pixel.
To express the same point in another frame, use a [transformation](transformations.md).

## Basic operations

### Displacement and distance

Subtract A from B to get the displacement vector. Its length, given by `norm`,
is the distance between the two points.

```cpp
Point<Image> a{1, 1};
Point<Image> b{7, 9};

auto ab = b - a;        // Vector<Image>{6, 8}
auto length = norm(ab); // 10
```

You can scale a displacement before adding it to a point. For example,
adding half of `ab` to A gives the midpoint of the segment.

```cpp
auto middle = a + ab / 2; // Point<Image>{4, 5}
// auto sum = a + b;      // Compile-time error
```

### Moving a fixed distance

To move two units towards B, keep the direction of AB and choose a new length.

![A two-unit step towards B ends at (2.2, 2.6), one fifth of the way along AB.](images/image-step.svg)

Use `dir_of` to keep the direction of travel. Multiply it by the length of the step.

```cpp
auto heading = dir_of(ab);  // Dir<Image>
auto step = heading * 2;    // Vector<Image>{1.2, 1.6}
auto next = a + step;       // Point<Image>{2.2, 2.6}
```

If A and B can coincide, check the distance first. Calling `dir_of` on a zero vector throws `std::invalid_argument`.

Move the destination twice as far along the same line. The first step still ends at the same point.

```cpp
auto farther = a + ab * 2;                 // Point<Image>{13, 17}
auto again = a + dir_of(farther - a) * 2;  // Point<Image>{2.2, 2.6}
```

To retrace the step, reverse the direction.

```cpp
auto back = next + reversed(heading) * 2; // Point<Image> ≈ (1, 1)
```

### Where does the direction start?

A direction has no position. To find the direction towards B, you need to choose a starting point. Use `dir_to(b)` when that point is the origin.

```cpp
auto from_origin = dir_to(b);     // Same as dir_of(b - Point<Image>{})
auto from_a = dir_of(b - a);
```

Use `to_vector` to inspect the unit vectors. The two starting points give slightly different headings.

```cpp
auto ob_unit = to_vector(from_origin); // ≈ (0.614, 0.789)
auto ab_unit = to_vector(from_a);      //   (0.600, 0.800)
```

### Measuring along an axis

How far did the step move us to the right? Take the dot product with a unit vector along the positive X axis.

```cpp
auto positive_x = dir_of(Vector<Image>{1, 0});
auto along_x = dot(step, to_vector(positive_x)); // 1.2
```

The sign tells you which way you moved along the axis.

```cpp
auto against_x = dot(step, to_vector(reversed(positive_x))); // −1.2
```

### Measuring the angle between directions

For two directions, `dot` gives the cosine of the angle between them. Use `angle_between` to get the angle itself.

```cpp
auto cosine = dot(positive_x, heading);            // 0.6
Angle angle = angle_between(positive_x, heading);
auto tilt = angle.to_degrees();              // ≈ 53.13°
```

The angle lies between 0° and 180°. It tells you how far apart the directions are. Swapping them gives the same angle.

```cpp
auto other_way = angle_between(heading, positive_x); // ≈ 53.13°
```

### Crossing the 0° boundary

If you already have two bearings measured from the same axis, their order matters. Subtract the starting bearing from the final bearing to get a signed change.

```cpp
Angle before = 359_deg;
Angle after = 1_deg;
auto change = after - before; // −358°
```

Use `normalized_signed()` for the shortest turn. Use `normalized_unsigned()` to express a bearing within one positive turn.

```cpp
auto turn = change.normalized_signed();              // +2°
auto bearing = (before + turn).normalized_unsigned(); // 1°
```

### Parallel lines and distances

Return to the post in `World`. The two vertical lines pass through (2, 1, 0) and the origin.
Reversing one direction leaves the lines parallel.

```cpp
auto up = dir_of(World::Vector{0, 0, 1});
auto post = line_through(World::Point{2, 1, 0}, up);
auto down_axis = line_through_origin(reversed(up));
auto parallel = are_parallel(post, down_axis); // true
auto gap = distance(post, down_axis);          // ≈ 2.236
```

You can also measure the distance between skew lines. These lines run along X and Y at different heights.

```cpp
auto lower = line_through(World::Point{0, 0, 0}, World::Point{1, 0, 0});
auto upper = line_through(World::Point{0, 0, 2}, World::Point{0, 1, 2});
auto separation = distance(lower, upper); // 2
```

### Intersecting a line with a plane

A line descends one unit for each unit it travels along X. Where does it meet the floor?

```cpp
auto path = line_through(World::Point{0, 0, 3}, World::Point{1, 0, 2});
auto ground = xy_plane<World>(); // z = 0
```

The result is of type `std::optional<Point<World>>`. Check for a unique intersection before using the point.

```cpp
if (auto hit = intersection(path, ground)) {
    auto x = hit->x(); // 3
    auto z = hit->z(); // 0
}
```

To keep transforming the point without checking first, [pipe the optional result](transform_graphs.md#pass-optional-values-through-a-pipeline) through the transformations.

For a plane parallel to a coordinate plane, specify the missing coordinate. It defaults to zero. The normal points along the positive missing axis.

```cpp
auto wall = yz_plane<World>(3); // x = 3
auto same_hit = intersection(wall, path); // (3, 0, 0)
```

A line can miss the plane entirely or lie in it. Neither case gives a unique point.

```cpp
auto misses = intersection(upper, ground); // std::nullopt
auto lies_in = intersection(lower, ground); // std::nullopt
```

A line extends both ways, so the intersection can lie behind the first point. For nearly parallel lines the optional third argument sets the tolerance on the absolute dot product of the line direction and plane normal.

## Operations by result type

Start with the object you want to obtain. `S` stands for any coordinate system
and `N` for its dimension. Planes and `EulerZY` require a 3D frame.

All geometric inputs in an expression share the same frame.

### `Vector<S>`

| Expression | Result |
| --- | --- |
| `b - a` | Displacement from point *a* to point *b*. |
| `to_vector(dir)` | Unit vector pointing in the direction *dir*. |
| `vector1 + vector2`, `vector1 - vector2` | Sum or difference of two displacements. |
| `vector * scalar`, `scalar * vector`, `vector / scalar` | Scaled displacement. A negative *scalar* reverses it. |
| `dir * scalar`, `scalar * dir` | Vector of length abs(*scalar*). A positive *scalar* preserves *dir*, a negative one reverses it, and zero gives the zero vector. |
| `Vector<S>{components}` | Vector with components taken from the `Vec<N>` *components*. |
| `Vector<S>{dx, dy, dz}` | 3D vector with components *dx*, *dy* and *dz*. |

### `Point<S>`

| Expression | Result |
| --- | --- |
| `Point<S>{}` | Origin of the frame *S*. |
| `Point<S>{coordinates}` | Point with coordinates taken from the `Vec<N>` *coordinates*. |
| `Point<S>{x, y, z}` | 3D point with coordinates *x*, *y* and *z*. |
| `a + vector`, `vector + a` | Point obtained by shifting point *a* by the *vector*. |
| `a - vector` | Point obtained by shifting point *a* by the negative of the *vector*. |
| `closest_point_to_origin(line)` | Point on the *line* nearest the origin. |
| `closest_point_to_origin(plane)` | Point on the *plane* nearest the origin. |
| `intersection(line, plane)`, `intersection(plane, line)` | Point where the *line* meets the *plane*, if unique. |

`intersection` returns `std::optional<Point<S>>`. If the line misses the plane
or lies in it, the result is `std::nullopt`.

### `Dir<S>`

| Expression | Result |
| --- | --- |
| `dir_of(vector)` | Direction of the *vector*, which must be nonzero. |
| `dir_of(Vector<S>{components})` | Direction obtained by normalizing the nonzero `Vec<N>` *components*. |
| `dir_to(a)` | Direction from the origin to point *a*. Throws `std::invalid_argument` at the origin. |
| `dir_of(line)` | Direction along the *line*. |
| `plane.normal()` | Unit normal to the *plane*. |
| `reversed(dir)` | Direction opposite to direction *dir*. |
| `to_dir<S>(angle)` | 2D direction at the signed *angle* from +X toward +Y. |
| `to_dir(angles)` | 3D direction specified by *angles* of type `EulerZY<S>`. |

### `Line<S>`

| Expression | Result |
| --- | --- |
| `line_through(a, b)` | Line through distinct points *a* and *b*, directed from *a* to *b*. |
| `line_through(a, dir)` | Line through point *a* in the direction *dir*. |
| `line_through_origin(dir)` | Line through the origin in the direction *dir*. |

### `Plane<S>`

| Expression | Result |
| --- | --- |
| `plane_through(a, normal)` | Plane through point *a* perpendicular to the direction *normal*. |
| `Plane<S>{normal, offset}` | Plane perpendicular to *normal* at signed distance *offset* from the origin. |
| `xy_plane<S>(z)` | Plane parallel to XY at Z coordinate *z*. |
| `xz_plane<S>(y)` | Plane parallel to XZ at Y coordinate *y*. |
| `yz_plane<S>(x)` | Plane parallel to YZ at X coordinate *x*. |

### `Angle`

| Expression | Result |
| --- | --- |
| `30_deg`, `0.5_rad` | Constant angle in degrees or radians. |
| `from_degrees(degree_count)` | Angle of *degree_count* degrees. |
| `from_radians(radian_count)` | Angle of *radian_count* radians. |
| `angle_between(dir1, dir2)` | Unsigned angle between directions *dir1* and *dir2*. |
| `angle1 + angle2`, `angle1 - angle2` | Sum or signed difference, without wrapping. |
| `angle.normalized_signed()` | The same angle wrapped to the range from −180° up to, but excluding, 180°. |
| `angle.normalized_unsigned()` | The same angle wrapped to the range from 0° up to, but excluding, 360°. |

### `EulerZY<S>`

| Expression | Result |
| --- | --- |
| `to_euler_zy(dir)` | Pair of angles describing the 3D direction *dir*. |

### `Vec<N>`

| Expression | Result |
| --- | --- |
| `a.to_vec()` | Coordinates of point *a*. |
| `vector.to_vec()` | Components of the *vector*. |

### `Scalar`

| Expression | Result |
| --- | --- |
| `norm(vector)` | Length of the *vector*. |
| `dot(vector, to_vector(dir))` | Signed component of the *vector* along direction *dir*. |
| `dot(dir1, dir2)` | Cosine of the angle between directions *dir1* and *dir2*. |
| `plane.offset()` | Signed offset of the *plane* from the origin. |
| `distance(line1, line2)` | Shortest distance between lines *line1* and *line2*. |

Next, [Transformations](transformations.md) shows how to express the same geometry in another frame.
