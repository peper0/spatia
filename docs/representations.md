# Directions and rotation representations

Use different representations when you need to express directions as angles, name axes in domain terms, or exchange rotations with another library.

## Parameterize a direction with two angles

`EulerZY<System>` uses Z for azimuth-like rotation and Y for elevation-like rotation.

```cpp
EulerZY<World> look_angles{
    degrees(45.0),
    degrees(10.0)
};

Dir<World> look = to_dir(look_angles);
EulerZY<World> restored_angles = to_euler_zy(look);
```

`Dir` stores normalized Cartesian components. This is redundant by one scalar but makes application of matrices cheap and avoids angular seams during ordinary calculations. The coordinates are read through `to_vector(direction)`, so the unit-length invariant cannot be broken.

## Convert between rotations and quaternions

The typed `Rotation` owns the `From -> To` relation. A quaternion is intentionally algebraic and untagged.

```cpp
// body_to_world is the Rotation<Body, World> from the transformations chapter.
Quaternion q = to_quaternion(body_to_world);
Rotation<Body, World> from_q = to_rotation<Body, World>(q);
EulerZYX<Body, World> restored_attitude = to_euler_zyx(from_q);
```

The explicit template arguments on quaternion-to-rotation conversion attach the missing systems.

## Name angles for your domain

Applications can derive a light facade and rename neutral axes. A non-explicit base-value constructor is appropriate when it changes no signs, order, ranges, or validation.

```cpp
class AziElev final : public EulerZY<World> {
    using Base = EulerZY<World>;
public:
    AziElev(Base value) : Base{std::move(value)} {}
    Angle& azimuth() noexcept { return z(); }
    Angle const& azimuth() const noexcept { return z(); }
    Angle& elevation() noexcept { return y(); }
    Angle const& elevation() const noexcept { return y(); }
};

AziElev named = to_euler_zy(look);
```

Use composition and an explicit conversion instead if a domain type changes semantics.
