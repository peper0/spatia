#pragma once

#include <cmath>
#include <limits>

#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/angle.hpp"
#include "spatia/geometry/dir.hpp"
#include "spatia/geometry/euler.hpp"

namespace spatia {

/// @addtogroup dir
/// @{

/// Return the opposite unit direction.
template <class System>
Dir<System> reversed(const Dir<System>& direction);

/// Return the cosine of the angle between two directions.
template <class System>
constexpr Scalar dot(const Dir<System>& left, const Dir<System>& right);

/// Return the unsigned separation in [0, pi] radians. Exchanging the directions gives the same angle.
///
/// Perpendicular directions give a quarter turn and opposite directions give a half turn.
/// @f[
/// \theta=\arccos(u\cdot v).
/// @f]
/// @snippet{trimleft} examples.cpp separation
/// @see @ref spatia::dot(const Dir<System>&,const Dir<System>&) "dot"
template <class System>
Angle angle_between(const Dir<System>& left, const Dir<System>& right);

/// Return the 2D direction at a signed angle from +X toward +Y.
/// Specify the frame explicitly, for example `to_dir<Map>(30_deg)`.
/// @throws std::invalid_argument If an angle is non-finite.
/// @f[
/// d=(\cos\theta,\ \sin\theta).
/// @f]
template <class System>
    requires(dimension_v<System> == 2)
Dir<System> to_dir(Angle angle);

/// Rotate +X by z about Z, then by y about the rotated Y axis, using the @ref rotation_signs "right-hand rule".
/// @throws std::invalid_argument If an angle is non-finite.
/// @f[
/// d=(\cos z\cos y,\ \sin z\cos y,\ -\sin y).
/// @f]
template <class System>
Dir<System> to_dir(const EulerZY<System>& angles);

/// Recover the angles about Z and the rotated Y axis using the @ref rotation_signs "right-hand rule".
/// For direction (dx, dy, dz), `z()` is atan2(dy, dx) in [−pi, pi] and
/// `y()` is atan2(−dz, hypot(dx, dy)) in [−pi/2, pi/2].
/// The result has `z() = 0` when the horizontal projection is within machine epsilon of zero.
template <class System>
EulerZY<System> to_euler_zy(const Dir<System>& direction);

/// @}

// Implementation ======================================================================================================

template <class System>
Dir<System> reversed(const Dir<System>& direction) {
    return dir_of(-to_vector(direction));
}

template <class System>
constexpr Scalar dot(const Dir<System>& left, const Dir<System>& right) {
    return dot(to_vector(left), to_vector(right));
}

template <class System>
Angle angle_between(const Dir<System>& left, const Dir<System>& right) {
    // The arccosine of the dot product loses small angles, because the cosine is flat around zero.
    // The difference and sum of unit vectors are twice the sine and cosine of half the angle.
    const auto difference = to_vector(left) - to_vector(right);
    const auto sum = to_vector(left) + to_vector(right);
    return from_radians(Scalar{2} * std::atan2(norm(difference), norm(sum)));
}

template <class System>
    requires(dimension_v<System> == 2)
Dir<System> to_dir(Angle angle) {
    validate(angle.to_radians());
    return dir_of(Vector<System>{cos(angle), sin(angle)});
}

template <class System>
Dir<System> to_dir(const EulerZY<System>& angles) {
    validate(angles.z().to_radians());
    validate(angles.y().to_radians());
    const Scalar cos_y = cos(angles.y());
    return dir_of(Vector<System>{cos(angles.z()) * cos_y, sin(angles.z()) * cos_y, -sin(angles.y())});
}

template <class System>
EulerZY<System> to_euler_zy(const Dir<System>& direction) {
    const Vector<System>& unit = to_vector(direction);
    const Scalar horizontal = std::hypot(unit.dx(), unit.dy());
    const Scalar z = horizontal > std::numeric_limits<Scalar>::epsilon() ? std::atan2(unit.dy(), unit.dx()) : Scalar{};
    const Scalar y = std::atan2(-unit.dz(), horizontal);
    return {from_radians(z), from_radians(y)};
}

}  // namespace spatia
