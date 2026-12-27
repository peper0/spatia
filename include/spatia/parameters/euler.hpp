#pragma once

#include <cmath>
#include <limits>
#include <numbers>

#include "spatia/algebra/angle.hpp"
#include "spatia/algebra/validation.hpp"
#include "spatia/config.hpp"
#include "spatia/geometry/dir.hpp"
#include "spatia/transforms/conversions.hpp"
#include "spatia/transforms/pipe.hpp"

namespace spatia {

/// @addtogroup parameters
/// @{

/// A 3D direction defined by rotations about Z and then the rotated Y axis.
///
/// Start along +X and apply the @ref rotation_signs "right-hand rule" at each step.
/// The final +X axis gives the direction.
///
/// @par Example — sighting a target
/// In a north-east-down frame, azimuth increases from north toward east and elevation increases upward.
/// @snippet{trimleft} examples.cpp direction_zy
template <class System>
    requires(dimension_v<System> == 3)
struct EulerZY {
    /// Frame in which the direction is expressed.
    using SystemType = System;

    /// Angle about Z. A positive angle turns +X toward +Y.
    Angle angle_z{};
    /// Angle about the rotated Y axis. A positive angle turns the new +X toward −Z.
    Angle angle_y{};

    /// Compare both angles exactly.
    constexpr bool operator==(const EulerZY&) const = default;
};

/// A 3D rotation between frames defined by intrinsic rotations about Z, Y′ and X″.
///
/// Start with From aligned with To. Rotate the axes of From using the @ref rotation_signs "right-hand rule".
///
/// @par Example — aircraft attitude
/// In this convention, yaw sets the heading, pitch raises or lowers the nose,
/// and roll banks the aircraft about its forward axis.
/// @snippet{trimleft} examples.cpp attitude_angles
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
struct EulerZYX {
    /// Source frame of the rotation.
    using FromSystem = From;
    /// Destination frame of the rotation.
    using ToSystem = To;

    /// Angle about Z. A positive angle turns +X toward +Y.
    Angle angle_z{};
    /// Angle about Y′, the Y axis after the first rotation. A positive angle turns +X′ toward −Z.
    Angle angle_y{};
    /// Angle about X″, the X axis after both rotations. A positive angle turns +Y′ toward +Z″.
    Angle angle_x{};

    /// Compare all three angles exactly, even when other triples give the same rotation.
    constexpr bool operator==(const EulerZYX&) const = default;
};

/// Rotate +X by `angle_z` about Z, then by `angle_y` about the rotated Y axis, using the @ref rotation_signs
/// "right-hand rule".
/// @throws std::invalid_argument If an angle is non-finite.
///
/// Write @f$z@f$ and @f$y@f$ for the two angles.
/// @f[
/// d=(\cos z\cos y,\ \sin z\cos y,\ -\sin y).
/// @f]
template <class System>
Dir<System> dir(const EulerZY<System>& angles);

/// Recover the angles about Z and the rotated Y axis using the @ref rotation_signs "right-hand rule".
/// For direction (dx, dy, dz), `angle_z` is atan2(dy, dx) in [−pi, pi] and
/// `angle_y` is atan2(−dz, hypot(dx, dy)) in [−pi/2, pi/2].
/// The result has `angle_z = 0` when the horizontal projection is within machine epsilon of zero.
template <class System>
EulerZY<System> to_euler_zy(const Dir<System>& direction);

/// Construct the rotation described by the intrinsic angles.
/// The matrix is the product of the Z, Y and X rotation matrices, in that order.
/// @throws std::invalid_argument If an angle is non-finite.
/// @snippet{trimleft} examples.cpp attitude_angles
template <class From, class To>
Rotation<From, To> rotation(const EulerZYX<From, To>& angles);

/// Recover the intrinsic angles about Z, Y′ and X″ using the @ref rotation_signs "right-hand rule".
/// Write @f$z@f$, @f$y@f$ and @f$x@f$ for the three angles. With zero-based matrix indices, let
/// @f$h=\sqrt{R_{00}^2+R_{10}^2}@f$.
/// @f[
/// \begin{aligned}
/// z &= \operatorname{atan2}(R_{10},R_{00}),\\[2pt]
/// y &= \operatorname{atan2}(-R_{20},h),\\[2pt]
/// x &= \operatorname{atan2}(R_{21},R_{22}).
/// \end{aligned}
/// @f]
/// The angles `angle_z` and `angle_x` lie in [−pi, pi] and `angle_y` in [−pi/2, pi/2].
/// When h is at most the square root of machine epsilon, `angle_x` is zero, `angle_y` is the signed
/// quarter turn indicated by −R(2,0) and `angle_z` is atan2(−R(0,1), R(1,1)).
template <class From, class To>
EulerZYX<From, To> to_euler_zyx(const Rotation<From, To>& transform);

/// Return the rotation matrix acting on column vectors, the product of the Z, Y and X rotation matrices in that order.
/// @throws std::invalid_argument If an angle is non-finite.
template <class From, class To>
Matrix<3, 3> to_matrix(const EulerZYX<From, To>& angles);

/// @ingroup validation
/// Both direction angles must be finite.
template <class S>
constexpr bool is_valid(const EulerZY<S>& angles) noexcept {
    return is_valid(angles.angle_z) && is_valid(angles.angle_y);
}

/// @ingroup validation
/// All orientation angles must be finite, including at a singularity.
template <class From, class To>
constexpr bool is_valid(const EulerZYX<From, To>& angles) noexcept {
    return is_valid(angles.angle_z) && is_valid(angles.angle_y) && is_valid(angles.angle_x);
}

/// @}

namespace detail {

template <class S>
inline constexpr bool is_value<EulerZY<S>> = true;
template <class A, class B>
inline constexpr bool is_value<EulerZYX<A, B>> = true;

}  // namespace detail

// Implementation ======================================================================================================

template <class System>
Dir<System> dir(const EulerZY<System>& angles) {
    validate(angles);
    const Scalar cos_y = cos(angles.angle_y);
    return dir_of(Vector<System>{cos(angles.angle_z) * cos_y, sin(angles.angle_z) * cos_y, -sin(angles.angle_y)});
}

template <class System>
EulerZY<System> to_euler_zy(const Dir<System>& direction) {
    const Vector<System>& unit = to_vector(direction);
    const Scalar horizontal = std::hypot(unit.dx(), unit.dy());
    const Scalar z = horizontal > std::numeric_limits<Scalar>::epsilon() ? std::atan2(unit.dy(), unit.dx()) : Scalar{};
    const Scalar y = std::atan2(-unit.dz(), horizontal);
    return {from_radians(z), from_radians(y)};
}

template <class From, class To>
Rotation<From, To> rotation(const EulerZYX<From, To>& angles) {
    return rotation<From, To>(rotation_z(angles.angle_z) * rotation_y(angles.angle_y) * rotation_x(angles.angle_x));
}

template <class From, class To>
EulerZYX<From, To> to_euler_zyx(const Rotation<From, To>& transform) {
    const auto rotation = to_matrix(transform);
    const Scalar horizontal = std::hypot(rotation(0, 0), rotation(1, 0));
    const Scalar gimbal_lock_threshold = std::sqrt(std::numeric_limits<Scalar>::epsilon());

    if (horizontal > gimbal_lock_threshold) {
        return {from_radians(std::atan2(rotation(1, 0), rotation(0, 0))),
                from_radians(std::atan2(-rotation(2, 0), horizontal)),
                from_radians(std::atan2(rotation(2, 1), rotation(2, 2)))};
    }

    return {from_radians(std::atan2(-rotation(0, 1), rotation(1, 1))),
            from_radians(std::copysign(std::numbers::pi_v<Scalar> / Scalar{2}, -rotation(2, 0))), Angle{}};
}

template <class From, class To>
Matrix<3, 3> to_matrix(const EulerZYX<From, To>& angles) {
    return to_matrix(rotation(angles));
}

}  // namespace spatia
