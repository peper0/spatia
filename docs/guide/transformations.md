# Transformations

A transformation expresses geometry in a different coordinate system. The template arguments `<From, To>` give the input and output frames in that order. As in [Geometry](geometry.md), the examples use `<spatia/spatia.hpp>` and the `spatia` namespace.

## Rotations in 2D

Consider a cropped image rotated 30° about the lower-left corner of the image. In this example the two frames share that corner as their origin.

```cpp
struct CroppedImage : CoordinateSystem<CroppedImage, 2> {};
struct Image { static constexpr std::size_t dimension = 2; };
```

Measure α from the positive X axis of `Image` to the positive X axis of `CroppedImage`.

![CroppedImage rotated 30 degrees counterclockwise relative to Image.](images/rotation-2d.svg)

`to_rotation<From, To>` takes the orientation of `From` expressed in `To`.

```cpp
auto crop_to_image = to_rotation<CroppedImage, Image>(degrees(30));
```

Express the unit vector along the X axis of `CroppedImage` in image coordinates.

```cpp
Vector<CroppedImage> crop_x{1, 0};
auto v = crop_to_image(crop_x); // Vector<Image> ≈ (0.866, 0.5)
```

## Rotations in 3D

In 3D, use `World` as the reference frame and `Body` for the moving object. Include `<numbers>` for the quaternion example.

```cpp
struct Body : CoordinateSystem<Body, 3> {};
struct World : CoordinateSystem<World, 3> {};
```

A 3D orientation has three degrees of freedom. Two common ways to describe it are three successive rotations and a unit quaternion.

### Rotations about the coordinate axes

Positive rotations follow the right-hand rule. Point your right thumb along the positive axis. Your fingers curl in the direction of rotation.

![Positive rotations about X, Y and Z.](images/rotation-axes.svg)

Each rotation uses an axis shared by `Body` and `World`. The axis functions return matrices. Wrap each one in `Rotation` to specify the frames.

```cpp
auto rx = Rotation<Body, World>{rotation_x(degrees(40))}; // About the X axis, from Y toward Z
auto ry = Rotation<Body, World>{rotation_y(degrees(30))}; // About the Y axis, from Z toward X
auto rz = Rotation<Body, World>{rotation_z(degrees(35))}; // About the Z axis, from X toward Y
```

### Composing rotations

The pipe applies rotations from left to right. In each example, `Intermediate` names the frame between the two steps.

```cpp
struct Intermediate : CoordinateSystem<Intermediate, 3> {};
```

First rotate about X, then about Z.

```cpp
auto x_then_z =
    Rotation<Body, Intermediate>{rotation_x(degrees(90))} |
    Rotation<Intermediate, World>{rotation_z(degrees(90))};
```

Now reverse the order.

```cpp
auto z_then_x =
    Rotation<Body, Intermediate>{rotation_z(degrees(90))} |
    Rotation<Intermediate, World>{rotation_x(degrees(90))};
```

The two rotations send the positive Y axis of `Body` to different axes of `World`.

```cpp
Vector<Body> body_y{0, 1, 0};

auto after_xz = body_y | x_then_z; // +Z in World ≈ ( 0, 0, 1)
auto after_zx = body_y | z_then_x; // −X in World ≈ (-1, 0, 0)
```

### Euler angles

`EulerZYX` uses the [intrinsic Z–Y′–X″ convention for Tait–Bryan angles](https://en.wikipedia.org/wiki/Euler_angles#Tait%E2%80%93Bryan_angles). Pass yaw, pitch and roll in that order.

```cpp
Angle yaw   = degrees(35);
Angle pitch = degrees(30);
Angle roll  = degrees(40);

auto body_to_world = to_rotation(EulerZYX<Body, World>{yaw, pitch, roll});
```

Applying roll, pitch and yaw in that order gives `body_to_world_2`, the same transformation as `body_to_world`.

```cpp
struct AfterZ  : CoordinateSystem<AfterZ, 3> {};
struct AfterZY : CoordinateSystem<AfterZY, 3> {};

auto body_to_world_2 =
    Rotation<Body, AfterZY>{rotation_x(roll)} |
    Rotation<AfterZY, AfterZ>{rotation_y(pitch)} |
    Rotation<AfterZ, World>{rotation_z(yaw)};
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
auto turn = to_rotation<Body, World>(q);

Point<Body> p_body{1, 0, 0};
auto p_world = p_body | turn; // Point<World> ≈ (0, 1, 0)
```

The frames share an origin. Write the coordinates of the same point in each frame as a pure quaternion with zero scalar part. For a unit quaternion q, spatia uses

$$(0, \mathbf{p}_{\mathrm{World}}) = q (0, \mathbf{p}_{\mathrm{Body}}) q^{*}$$

Here $q^{*} = (w, -x, -y, -z)$ is the conjugate of $q$. Swapping $q$ and $q^{*}$ gives the inverse transformation.

$$(0, \mathbf{p}_{\mathrm{Body}}) = q^{*} (0, \mathbf{p}_{\mathrm{World}}) q$$

The equivalent calculation using the Hamilton product is

```cpp
Quaternion p{0, p_body.x(), p_body.y(), p_body.z()};
auto result = q * p * conjugated(q); // ≈ (0, 0, 1, 0)
```

`to_rotation` normalizes its input and rejects a zero or near-zero quaternion. When using the product directly, normalize the quaternion first.

Both `q` and `-q` represent the same rotation. To obtain a unit quaternion from the Euler example above, use `to_quaternion`.

```cpp
auto attitude = to_quaternion(body_to_world);
auto restored = to_rotation<Body, World>(attitude);
```

## Translate between aligned systems

In a separate example, let the axes of `Body` and `World` be aligned. Place the origin of `Body` at (10, 20, 30) in `World`.

```cpp
Translation<Body, World> shift{Point<World>{10, 20, 30}};
Point<World> sensor_in_world = shift(Point<Body>{1, 2, 3});
Vector<World> forward = shift(Vector<Body>{1, 0, 0});
```

The sensor is at `(11, 22, 33)` in `World`. The forward vector keeps its components.

## Reverse a translation or use both directions

Use `inverse(shift)` to obtain the reverse translation. The member function
`shift.inverse()` remains available.

```cpp
auto world_to_local = inverse(shift);  // Translation<World, Body>
auto local = world_to_local(sensor_in_world);  // Point<Body>{1, 2, 3}
```

A one-directional translation converts both points and vectors from the
source frame to the destination frame. To handle both directions with one
object, use `to_bidirectional`. The input type selects the direction.

```cpp
auto frames = to_bidirectional(shift);  // BiTranslation<Body, World>
auto world = frames(Point<Body>{1, 2, 3});  // Point<World>{11, 22, 33}
auto body = frames(Point<World>{11, 22, 33});  // Point<Body>{1, 2, 3}
```

## Invert and compose transformations

`inverse(body_to_world)` swaps the system order. Use the rotation from the Euler example to convert a vector and then recover its original coordinates.

```cpp
Rotation<World, Body> world_to_body = inverse(body_to_world);
auto world_forward = Vector<Body>{1, 0, 0} | body_to_world;
auto original = world_to_body(world_forward);
```

Compose transformations with `|` in the order you apply them.

```cpp
struct Camera : CoordinateSystem<Camera, 3> {};
Rotation<Camera, Body> camera_to_body = to_rotation(
    EulerZYX<Camera, Body>{degrees(2), Angle{}, Angle{}});

auto camera_to_world = camera_to_body | body_to_world;
```

The result is a single `Rotation<Camera, World>`. The equivalent product is `body_to_world * camera_to_body`, with the right operand applied first.

## Move points with a rigid transform

A rotation transforms points, vectors, directions, and lines between systems with a shared origin. A rigid transform also supplies an offset between origins.

```cpp
struct WorldAtBodyOrigin : CoordinateSystem<WorldAtBodyOrigin, 3> {};

Rotation<Body, WorldAtBodyOrigin> align_body{body_to_world.to_matrix()};
Translation<WorldAtBodyOrigin, World> place_body{Point<World>{100.0, 50.0, -10.0}};
Rigid<Body, World> pose = align_body | place_body;

Point<World> sensor = pose(Point<Body>{1.0, 0.0, 0.0});
Vector<World> velocity = pose(Vector<Body>{5.0, 0.0, 0.0});
```

The intermediate system shares `Body`'s origin and `World`'s axes, so each
transform satisfies its contract. Translation changes the point coordinates and preserves the
vector components. Constructing `Rigid` directly takes a rotation `Matrix` and a
`Point<To>` giving the origin of `From` expressed in `To`.

## Scale and translate in 2D

In a separate 2D example, the axes of `CroppedImage` and `Image` are aligned.
Each unit in `CroppedImage` spans two units in `Image`, and its origin lies at
(320, 240) in the image. An `Affine` combines the scale and translation.

```cpp
Affine<CroppedImage, Image> place_crop{
    Matrix<2, 2>{2.0, 0.0, 0.0, 2.0},
    Vector<Image>{320.0, 240.0}
};
auto pixel = place_crop(Point<CroppedImage>{10, 20}); // Point<Image>{340, 280}
```

The same transformation doubles the length of a unit vector and leaves its direction unchanged.

```cpp
Vector<CroppedImage> step{1, 0};
auto scaled = place_crop(step);          // Vector<Image>{2, 0}
auto heading = place_crop(dir_of(step)); // Dir<Image>{1, 0}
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
Rotation<Camera, World> calibrated{calibration};

Vector<Camera> right{1, 0, 0};
auto in_world = calibrated(right); // Vector<World>{0, 1, 0}
// calibrated(in_world);           // Compile-time error
```

An orientation sensor might report a `Quaternion` instead. Once you know its convention and the two frames, you can use the same `Rotation<Camera, World>` type. The same frame checks apply.

Continue with [Transform graphs](transform_graphs.md) to work with multiple connected frames.
