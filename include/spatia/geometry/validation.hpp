#pragma once

#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/euler.hpp"
#include "spatia/geometry/plane.hpp"

namespace spatia {

/// @addtogroup validation
/// @{

/// Any finite angle is valid, including angles spanning multiple turns.
constexpr bool is_valid(Angle angle) noexcept { return is_valid(angle.to_radians()); }

/// Both direction angles must be finite.
template <class S>
constexpr bool is_valid(const EulerZY<S>& angles) noexcept {
    return is_valid(angles.z()) && is_valid(angles.y());
}

/// All orientation angles must be finite, including at a singularity.
template <class From, class To>
constexpr bool is_valid(const EulerZYX<From, To>& angles) noexcept {
    return is_valid(angles.z()) && is_valid(angles.y()) && is_valid(angles.x());
}

/// A point must have finite coordinates.
template <class S>
constexpr bool is_valid(const Point<S>& point) noexcept {
    return is_valid(point.to_vec());
}

/// A displacement must have finite components. Zero length is allowed.
template <class S>
constexpr bool is_valid(const Vector<S>& vector) noexcept {
    return is_valid(vector.to_vec());
}

/// A direction must be a finite unit vector.
template <class S>
constexpr bool is_valid(const Dir<S>& direction) noexcept {
    return satisfies<invariant::unit_length>(to_vector(direction).to_vec());
}

/// Check the line's stored point and unit direction.
template <class S>
bool is_valid(const Line<S>& line) noexcept {
    return is_valid(closest_point_to_origin(line)) && is_valid(dir_of(line));
}

/// A plane requires a unit normal and a finite signed offset.
template <class S>
constexpr bool is_valid(const Plane<S>& plane) noexcept {
    return is_valid(plane.normal()) && is_valid(plane.offset());
}

/// @}

}  // namespace spatia
