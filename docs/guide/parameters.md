# Geometric parameters

Describe directions and orientations with angles, name axes in domain terms, or exchange rotations with another library.

## Parameterize a direction with two angles

`EulerZY<System>` describes a direction by a turn about Z followed by a turn about the rotated Y axis.
A positive second angle tilts the direction toward −Z. In a north-east-down frame the two angles are
therefore azimuth and elevation, with positive elevation pointing up.

```cpp
struct Ned : CoordinateSystem<Ned, 3> {};  // X north, Y east, Z down

EulerZY<Ned> look_angles{
    .angle_z = 45.0_deg,
    .angle_y = 10.0_deg,
};

Dir<Ned> look = dir(look_angles);
EulerZY<Ned> restored_angles = to_euler_zy(look);
```

`Dir` stores normalized Cartesian components. This is redundant by one scalar but makes application of matrices cheap and avoids angular seams during ordinary calculations. The coordinates are read through `to_vector(direction)`, so the unit-length invariant cannot be broken.

## Describe an orientation

Each type below describes the axes of `From` in `To` and carries both frames.
Fill in its field from an algebraic value, which has none.

| Parameters | Field | Dimension |
| --- | --- | --- |
| `RotationAngle<From, To>` | `angle` | 2D |
| `EulerZYX<From, To>` | `angle_z`, `angle_y`, `angle_x` | 3D |
| `RotationQuaternion<From, To>` | `quaternion` | 3D |
| `RotationMatrix<From, To>` | `matrix` | 2D and 3D |

For example, a sensor reports the orientation of `Body` in `World` as a quaternion.

```cpp
struct Body : CoordinateSystem<Body, 3> {};
struct World : CoordinateSystem<World, 3> {};

Quaternion measured{1, 0, 0, 1};  // w, x, y, z
RotationQuaternion<Body, World> attitude{.quaternion = measured};

auto body_to_world = rotation(attitude);                  // Rotation<Body, World>
auto pose = rigid(Point<World>{100, 50, -10}, attitude);  // Rigid<Body, World>
```

Change the description by going through the rotation.

```cpp
EulerZYX<Body, World> angles = to_euler_zyx(body_to_world);  // angle_z is 90°
RotationMatrix<Body, World> axes = to_rotation_matrix(body_to_world);
```

The values can differ after a round trip even though the rotation stays the same.
A quaternion comes back normalized, and an angle loses its complete turns.

Fields can be edited at any time. `rotation`, `rigid` and `similarity` check the values they receive
and throw `std::invalid_argument` if they do not describe a rotation. Use `is_valid` to check without an exception.

To work without frames, export with `to_quaternion` or `to_matrix`, and name both frames on the way back.

```cpp
Quaternion q = to_quaternion(body_to_world);
auto restored = rotation<Body, World>(q);
```

### Your own parameters

A type of your own works with `rigid` and `similarity` when it names its frames and has a `rotation` function.

```cpp
struct Tilt {
    using FromSystem = Body;
    using ToSystem = World;
    Angle about_y;
};

Rotation<Body, World> rotation(const Tilt& tilt) {
    return rotation(EulerZYX<Body, World>{.angle_y = tilt.about_y});
}

auto tilted = rigid(Point<World>{0, 0, 5}, Tilt{10_deg});
```

## Name angles for your domain

Applications can derive a light facade and rename neutral axes. A non-explicit base-value constructor is appropriate when it changes no signs, order, ranges, or validation.

```cpp
class AziElev final : public EulerZY<Ned> {
    using Base = EulerZY<Ned>;
public:
    AziElev(Base value) : Base{std::move(value)} {}
    Angle& azimuth() noexcept { return angle_z; }
    Angle const& azimuth() const noexcept { return angle_z; }
    Angle& elevation() noexcept { return angle_y; }
    Angle const& elevation() const noexcept { return angle_y; }
};

AziElev named = to_euler_zy(look);
```

Use composition and an explicit conversion instead if a domain type changes semantics.
