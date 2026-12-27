# Transformations

A transformation expresses geometry in a different coordinate system. The template arguments `<From, To>` give the input and output frames in that order. As in [Geometry](geometry.md), the examples use `<spatia/spatia.hpp>` and the `spatia` namespace.

The first sections work in 2D with a cropped image and the image it comes from. They start with a simple shift and add rotation, scale and composition. The [second part](#rotations-in-3d) covers what is different in 3D.

```cpp
struct CroppedImage : CoordinateSystem<CroppedImage, 2> {};
struct Image { static constexpr std::size_t dimension = 2; };
```

## Translations

Suppose the axes of the two frames are aligned and the cropped image starts at (2, 3) in the image. `translation<From>` takes the origin of `From` expressed in `To`.

```cpp
// Translation<CroppedImage, Image>
auto crop_to_image = translation<CroppedImage>(Point<Image>{2, 3});
```

Call the transformation like a function, or pipe a value into it with `|`. The result is expressed in the other frame.

```cpp
Point<CroppedImage> p_crop{5, 6};

auto p_image = crop_to_image(p_crop);      // Point<Image>{7, 9}
auto p_image_2 = p_crop | crop_to_image;   // The same point
```

A vector is a displacement, so a shift between the origins leaves its components unchanged.

```cpp
auto step = crop_to_image(Vector<CroppedImage>{1, 0}); // Vector<Image>{1, 0}
```

## Going back

`inverse` returns the transformation in the opposite direction.

```cpp
auto image_to_crop = inverse(crop_to_image); // Translation<Image, CroppedImage>
auto p_back = image_to_crop(p_image);        // Point<CroppedImage>{5, 6}
```

To handle both directions with one object, use `bidirectional`. The input type selects the direction.

```cpp
auto crop_image = bidirectional(crop_to_image); // BiTranslation<CroppedImage, Image>

auto forward = crop_image(p_crop);  // Point<Image>{7, 9}
auto reverse = crop_image(p_image); // Point<CroppedImage>{5, 6}
```

Both functions also work with the rotations, rigid transforms, scalings, reflections, similarities and affine maps described below.

## Rotations in 2D

Now consider a cropped image rotated 30° about the lower-left corner of the image. The two frames share that corner as their origin.

Measure α from the positive X axis of Image to the positive X axis of CroppedImage.
A positive angle turns toward +Y of Image. With +X pointing right, that turn appears counterclockwise
if +Y points up and clockwise if +Y points down.

![CroppedImage rotated 30 degrees counterclockwise relative to Image.](images/rotation-2d.svg)

`rotation<From, To>` takes the orientation of `From` expressed in `To`.

```cpp
// Rotation<CroppedImage, Image>
auto rotated_crop_to_image = rotation<CroppedImage, Image>(30_deg);
```

Name the variable after its role. `auto rotation = rotation<A, B>(30_deg)` does not compile because the variable hides the function.

Express the unit vector along the X axis of `CroppedImage` in image coordinates.

```cpp
Vector<CroppedImage> crop_x{1, 0};
auto v = rotated_crop_to_image(crop_x); // Vector<Image> ≈ (0.866, 0.5)
```

A rotation accepts points, vectors, directions and lines, and in 3D also planes. Use it for points only when the frames share an origin, as they do here.

## Rotation and offset together

When the cropped image is rotated and also starts away from the corner of the image, use a `Rigid` transform. `rigid` takes the origin of `From` expressed in `To`, followed by the orientation of `From`.

```cpp
// Rigid<CroppedImage, Image>
auto tilted_crop_to_image = rigid<CroppedImage>(Point<Image>{2, 3}, 90_deg);

auto corner = tilted_crop_to_image(Point<CroppedImage>{0, 0}); // Point<Image>{2, 3}
auto pixel = tilted_crop_to_image(Point<CroppedImage>{4, 0});  // Point<Image> ≈ (2, 7)
auto side = tilted_crop_to_image(Vector<CroppedImage>{4, 0});  // Vector<Image> ≈ (0, 4)
```

The offset changes the point coordinates and leaves the vector unaffected.

## Scale

Translations, rotations and rigid transforms preserve distances. A `Scaling` changes the units. Its factor is the length of one `From` unit measured in `To` units.

A thumbnail shows the cropped image at half the size, so each unit in `Thumbnail` spans two units in `CroppedImage`. Both frames have the same origin.

```cpp
struct Thumbnail : CoordinateSystem<Thumbnail, 2> {};

auto thumbnail_to_crop = scaling<Thumbnail, CroppedImage>(2);
Point<Thumbnail> p_thumbnail{10, 20};
auto enlarged = thumbnail_to_crop(p_thumbnail); // Point<CroppedImage>{20, 40}
```

The map doubles the length of a unit vector and leaves its direction unchanged.

```cpp
Vector<Thumbnail> unit{1, 0};
auto scaled = thumbnail_to_crop(unit);          // Vector<CroppedImage>{2, 0}
auto heading = thumbnail_to_crop(dir_of(unit)); // Dir<CroppedImage>{1, 0}
```

The factor must be positive, so a scaling always has an inverse. A `Scaling` keeps the origin in place. To scale about another point, compose it with translations.

When the frames also differ in orientation and origin, use a `Similarity`. `similarity` takes the same arguments as `rigid`, followed by the scale.

```cpp
// Similarity<Thumbnail, Image>
auto tilted_thumbnail_to_image = similarity<Thumbnail>(Point<Image>{2, 3}, from_degrees(90), 2);

auto tilted = tilted_thumbnail_to_image(Point<Thumbnail>{4, 0}); // Point<Image> ≈ (2, 11)
```

### A different factor for each axis

`axis_scaling` takes one factor per axis and returns an `Affine` map, which combines any matrix with an offset expressed in the destination frame.

```cpp
struct Stretched : CoordinateSystem<Stretched, 2> {};

// Affine<Stretched, CroppedImage>
auto stretched_to_crop = axis_scaling<Stretched, CroppedImage>(2, 3);
auto wide = stretched_to_crop(Point<Stretched>{10, 20}); // Point<CroppedImage>{20, 60}
```

Here a negative factor reverses its axis. A zero factor flattens the axis. The result still maps points and vectors, but `inverse` and `bidirectional` throw `std::invalid_argument`.

## Reflections

`reflection_across<From>` takes the mirror, which is a line in 2D and a plane in 3D. The mirror can lie anywhere. Points on it have the same coordinates in both frames.

```cpp
struct Mirrored : CoordinateSystem<Mirrored, 2> {};

auto mirror = line_through(Point<Image>{2, 0}, Point<Image>{2, 1}); // The line x = 2

// Reflection<Mirrored, Image>
auto mirrored_to_image = reflection_across<Mirrored>(mirror);
auto reflected = mirrored_to_image(Point<Mirrored>{5, 7}); // Point<Image>{-1, 7}
```

The same formula undoes a reflection, so its inverse uses the same mirror and swaps the frames.

## Projective maps

A `Projective` map is defined by a homogeneous matrix, for example a homography between a photo and the ground. If the matrix is invertible and both frames have the same dimension, `bidirectional` returns a `BiProjective`. A singular matrix throws `std::invalid_argument`.

```cpp
struct Ground : CoordinateSystem<Ground, 2> {};

auto image_ground = bidirectional(
    projective<Image, Ground>(Matrix<3, 3>{2, 0, 0, 0, 2, 0, 0, 0.5, 1}));

auto on_ground = image_ground(Point<Image>{3, 2});  // Point<Ground>{3, 2}
auto in_image = image_ground(Point<Ground>{3, 2});  // Point<Image>{3, 2}
```

## Compose transformations

Connect transformations with `|` in the order you apply them. The destination of each one must match the source of the next.

```cpp
auto thumbnail_to_image = thumbnail_to_crop | crop_to_image; // Similarity<Thumbnail, Image>
auto original = thumbnail_to_image(p_thumbnail);             // Point<Image>{22, 43}
```

The result is a single transformation. The equivalent product is `crop_to_image * thumbnail_to_crop`, with the right operand applied first.

The operand types determine the type of the result.

| Operands | Result |
| --- | --- |
| Two translations | `Translation` |
| Two rotations | `Rotation` |
| Other combinations of `Translation`, `Rotation` and `Rigid` | `Rigid` |
| Two scalings | `Scaling` |
| Two reflections | `Rigid` |
| Other combinations of the types above and `Similarity` | `Similarity` |
| `Affine` with any of these types | `Affine` |
| `Projective` or `PerspectiveProjection` with any of these types | `Projective` |

### Steps without named intermediate frames

Often only the first and last frame matter. Name them with `from` and `to`, and leave the frames out of the steps between them.

```cpp
struct Robot : CoordinateSystem<Robot, 2> {};
struct Floor : CoordinateSystem<Floor, 2> {};

Rigid<Robot, Floor> pose = from<Robot> | rotation(90_deg) | translation(10, 20) | to<Floor>;

auto front = pose(Point<Robot>{1, 0}); // Point<Floor> ≈ (10, 21)
```

The steps act from left to right on the coordinates. With the translation first, the rotation also turns the offset and the same point goes to (-20, 11). A scaling likewise multiplies the offsets before it.

The result has the same type as in the table above. Choose from these steps.

| Step | Effect |
| --- | --- |
| `translation(x, y)`, `translation(x, y, z)` | Add an offset. |
| `rotation(angle)` | Turn in 2D. |
| `rotation_around_x(angle)`, also `_y` and `_z` | Turn in 3D about a coordinate axis. |
| `rotation(quaternion)`, `rotation(matrix)` | Turn by a given orientation. |
| `scaling<2>(factor)`, `scaling<3>(factor)` | Multiply all coordinates in the given dimension. |
| `axis_scaling(x, y)`, `axis_scaling(x, y, z)` | Multiply each coordinate by its own factor. |

To turn or scale about a chosen point, move it to the origin and back.

```cpp
auto turn = from<Robot> | translation(-3, -4) | rotation(90_deg) | translation(3, 4) | to<Floor>; // Rigid
auto zoom = from<Robot> | translation(-3, -4) | scaling<2>(1.5) | translation(3, 4) | to<Floor>;       // Similarity
```

Both leave the coordinates (3, 4) unchanged.

Each step is an ordinary transformation whose frames have no name yet. For example, `rotation(90_deg)` is a `Rotation<Unbound<2>, Unbound<2>>`. It can be stored, reused and inverted. An unnamed frame does not match a named one, so name both ends before you transform a `Point<Robot>` or join the result with other named transformations.

```cpp
auto quarter_turn_and_shift = rotation(90_deg) | translation(10, 20);

auto there = from<Robot> | quarter_turn_and_shift | to<Floor>;
auto back = from<Floor> | inverse(quarter_turn_and_shift) | to<Robot>;
```

## Rotations in 3D

Use `World` as the reference frame and `Body` for the moving object. Include `<numbers>` for the quaternion example.

```cpp
struct Body : CoordinateSystem<Body, 3> {};
struct World : CoordinateSystem<World, 3> {};
```

A 3D orientation has three degrees of freedom. Two common ways to describe it are three successive rotations and a unit quaternion.

### Rotations about the coordinate axes

Positive rotations follow the <a href="../api/group__angle.html#rotation_signs">right-hand rule</a>. Point your right thumb along the positive axis. Your fingers curl in the direction of rotation.

![Positive rotations about X, Y and Z.](images/rotation-axes.svg)

Each rotation uses an axis shared by `Body` and `World`.

```cpp
auto rx = rotation_around_x<Body, World>(40_deg); // About the X axis, from Y toward Z
auto ry = rotation_around_y<Body, World>(30_deg); // About the Y axis, from Z toward X
auto rz = rotation_around_z<Body, World>(35_deg); // About the Z axis, from X toward Y
```

### Composing rotations

The pipe applies rotations from left to right.

First rotate about X, then about Z.

```cpp
auto x_then_z = from<Body> | rotation_around_x(90_deg) | rotation_around_z(90_deg) | to<World>;
```

Now reverse the order.

```cpp
auto z_then_x = from<Body> | rotation_around_z(90_deg) | rotation_around_x(90_deg) | to<World>;
```

The two rotations send the positive Y axis of `Body` to different axes of `World`.

```cpp
Vector<Body> body_y{0, 1, 0};

auto after_xz = body_y | x_then_z; // +Z in World ≈ ( 0, 0, 1)
auto after_zx = body_y | z_then_x; // −X in World ≈ (-1, 0, 0)
```

### Euler angles

`EulerZYX` uses the [intrinsic Z–Y′–X″ convention for Tait–Bryan angles](https://en.wikipedia.org/wiki/Euler_angles#Tait%E2%80%93Bryan_angles). Start with the frames aligned. Rotate about Z, then about the rotated Y axis (Y′), then about the twice-rotated X axis (X″). The fields `angle_z`, `angle_y` and `angle_x` hold those angles in the same order.

```cpp
EulerZYX<Body, World> angles{.angle_z = 35_deg, .angle_y = 30_deg, .angle_x = 40_deg};
auto body_to_world = rotation(angles);
```

The matrix product is $R_z(z) R_y(y) R_x(x)$. The rightmost matrix acts first on a column vector, so the equivalent pipeline turns about X, Y and Z in that order.

```cpp
auto body_to_world_2 =
    from<Body> |
    rotation_around_x(angles.angle_x) |
    rotation_around_y(angles.angle_y) |
    rotation_around_z(angles.angle_z) |
    to<World>;
```

### Quaternions

spatia uses scalar-first quaternions `(w, x, y, z)` and the Hamilton product. A positive angle θ about a unit axis **u** follows the right-hand rule.

$$q = (\cos(\theta/2),\; \mathbf{u}\sin(\theta/2))$$

For a +90° rotation about Z, the half-angle is 45°. Both the scalar and Z components equal √2/2.

```cpp
constexpr double s = std::numbers::sqrt2 / 2;
Quaternion q{s, 0, 0, s}; // w, x, y, z
```

A quaternion carries no frame information. Here, `q` describes the orientation of `Body` in `World`.

```cpp
auto turn = rotation<Body, World>(q);

Point<Body> p_body{1, 0, 0};
auto p_world = p_body | turn; // Point<World> ≈ (0, 1, 0)
```

The frames share an origin. Write the coordinates of the same point in each frame as a pure quaternion with zero scalar part. For a unit quaternion q, spatia uses

$$(0, \mathbf{p}_{\mathrm{World}}) = q (0, \mathbf{p}_{\mathrm{Body}}) \overline{q}$$

Here $\overline{q} = (w, -x, -y, -z)$ is the conjugate of $q$. Swapping $q$ and $\overline{q}$ gives the inverse transformation.

$$(0, \mathbf{p}_{\mathrm{Body}}) = \overline{q} (0, \mathbf{p}_{\mathrm{World}}) q$$

The equivalent calculation using the <a href="../api/group__quaternion.html#hamilton_product">Hamilton product</a> is

```cpp
Quaternion p{0, p_body.x(), p_body.y(), p_body.z()};
auto result = q * p * conjugated(q); // ≈ (0, 0, 1, 0)
```

`rotation` normalizes its input and rejects a zero or near-zero quaternion. When using the product directly, normalize the quaternion first.

Both `q` and `-q` represent the same rotation. To obtain a unit quaternion from the Euler example above, use `to_quaternion`.

```cpp
auto attitude = to_quaternion(body_to_world);
auto restored = rotation<Body, World>(attitude);
```

## Rigid transforms in 3D

In 3D, `rigid` takes the origin of `Body` in `World` and the orientation of `Body`. Here, reuse the angles from the Euler example.

```cpp
Rigid<Body, World> pose = rigid(Point<World>{100, 50, -10}, angles);

Point<World> sensor = pose(Point<Body>{1, 0, 0});
Vector<World> velocity = pose(Vector<Body>{5, 0, 0});
```

The orientation can also be a quaternion. It carries no frame information, so name the source frame, as in `rigid<Body>(origin, attitude)`, or attach both frames with a
[`RotationQuaternion`](parameters.md#describe-an-orientation).

Inverting and composing work as in 2D. For example, add a camera mounted on the body.

```cpp
struct Camera : CoordinateSystem<Camera, 3> {};

EulerZYX<Camera, Body> camera_angles{.angle_z = 2_deg};
auto camera_to_body = rigid(Point<Body>{0.5, 0, 0}, camera_angles);

auto camera_to_world = camera_to_body | pose;    // Rigid<Camera, World>
auto world_to_camera = inverse(camera_to_world); // Rigid<World, Camera>
```

## Reading a calibration

A calibration file might supply a rotation matrix. The matrix alone cannot tell you whether it maps camera coordinates to world coordinates or the other way around.

```cpp
Matrix<3, 3> calibration{0, -1, 0,
                         1,  0, 0,
                         0,  0, 1};
```

If the file specifies a valid rotation from `Camera` to `World`, give it those frames. The compiler can now check which vectors you pass in.

```cpp
RotationMatrix<Camera, World> axes{.matrix = calibration};
auto calibrated = rotation(axes);

Vector<Camera> right{1, 0, 0};
auto in_world = calibrated(right); // Vector<World>{0, 1, 0}
// calibrated(in_world);           // Compile-time error
```

`rotation` throws `std::invalid_argument` if the matrix is not a proper rotation. A matrix saved with only a few decimals usually fails this check. Use `nearest_rotation_matrix` to replace it with the closest rotation.

```cpp
Matrix<3, 3> rounded{0.866, -0.5,   0,
                     0.5,    0.866, 0,
                     0,      0,     1};

auto fitted = rotation<Camera, World>(nearest_rotation_matrix(rounded));
```

A large difference between the input and the result usually means that the file uses a different convention.

An orientation sensor might report a `Quaternion` instead. Once you know its convention and the two frames, you can use the same `Rotation<Camera, World>` type. The same frame checks apply.

Continue with [Transform graphs](transform_graphs.md) to work with multiple connected frames.
