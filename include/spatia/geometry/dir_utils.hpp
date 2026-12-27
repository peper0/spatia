#pragma once

#include <cmath>
#include <limits>

#include "spatia/algebra/angle.hpp"
#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/dir.hpp"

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
/// Specify the frame explicitly, for example `dir<Map>(30_deg)`.
/// @throws std::invalid_argument If an angle is non-finite.
/// @f[
/// d=(\cos\theta,\ \sin\theta).
/// @f]
template <class System>
    requires(dimension_v<System> == 2)
Dir<System> dir(Angle angle);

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
Dir<System> dir(Angle angle) {
    validate(angle.to_radians());
    return dir_of(Vector<System>{cos(angle), sin(angle)});
}

}  // namespace spatia
