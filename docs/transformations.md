# Transformations

These examples use the `Body` and `World` types from [Coordinate systems and geometry](guide.md). A transform is parameterized by its source and destination systems, in that order.

## Translate between aligned systems

A translation changes the origin. Use it when both systems have aligned axes.

```cpp
Translation<Body, World> shift{Point<World>{10, 20, 30}};
Point<World> sensor_in_world = shift(Point<Body>{1, 2, 3});
Vector<World> forward = shift(body_forward);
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

## Rotate between systems with a shared origin

Angles never accept an unlabelled scalar. Use `degrees(value)` or `Angle::from_radians(value)` to specify the input unit explicitly. `EulerZYX<From, To>` also carries the direction of the transformation.

```cpp
EulerZYX<Body, World> attitude{
    degrees(30.0),  // Z: yaw
    degrees(5.0),   // Y: pitch
    degrees(1.0)    // X: roll
};

Rotation<Body, World> body_to_world = to_rotation(attitude);
Vector<World> world_forward = body_to_world(body_forward);
```

## Invert and compose transformations

`inverse(body_to_world)` swaps the system order. Compose transforms with `*`. The right operand is applied first.

```cpp
Rotation<World, Body> world_to_body = inverse(body_to_world);
Vector<Body> restored = world_to_body(world_forward);

struct Camera { static constexpr std::size_t dimension = 3; };
Rotation<Camera, Body> camera_to_body = to_rotation(
    EulerZYX<Camera, Body>{degrees(2), Angle{}, Angle{}});

Rotation<Camera, World> camera_to_world = body_to_world * camera_to_body;
```

The camera-to-body rotation runs first. The result is a single `Rotation<Camera, World>`.

## Move points with a rigid transform

A rotation transforms points, vectors, directions, and lines between systems with a shared origin. A rigid transform also supplies an offset between origins.

```cpp
struct WorldAtBodyOrigin { static constexpr std::size_t dimension = 3; };

Rotation<Body, WorldAtBodyOrigin> align_body{to_matrix(attitude)};
Translation<WorldAtBodyOrigin, World> place_body{Point<World>{100.0, 50.0, -10.0}};
Rigid<Body, World> pose = place_body * align_body;

Point<World> sensor = pose(Point<Body>{1.0, 0.0, 0.0});
Vector<World> velocity = pose(Vector<Body>{5.0, 0.0, 0.0});
```

The intermediate system shares `Body`'s origin and `World`'s axes, so each
transform satisfies its contract. Translation changes the point coordinates and preserves the
vector components. Constructing `Rigid` directly takes a rotation `Matrix` and a
`Point<To>` giving the origin of `From` expressed in `To`.

## Scale and rotate in 2D

An `Affine` can combine a scale and a translation.

```cpp
struct Image  { static constexpr std::size_t dimension = 2; };
struct Screen { static constexpr std::size_t dimension = 2; };

Affine<Image, Screen> image_to_screen{
    Matrix<2, 2>{2.0, 0.0, 0.0, 2.0},
    Vector<Screen>{320.0, 240.0}
};
Point<Screen> pixel = image_to_screen(Point<Image>{10.0, 20.0});
```

A rotation in the plane is a two-dimensional `Rotation` parameterized by a
single angle:

```cpp
Rotation<Image, Screen> upright = to_rotation<Image, Screen>(
    degrees(90.0));
Angle recovered = to_angle(upright);
```
