#pragma once

#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/plane.hpp"

namespace spatia {

/// @addtogroup validation
/// @{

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
    return is_valid(origin_projection_on(line)) && is_valid(dir_of(line));
}

/// A plane requires a unit normal and a finite signed offset.
template <class S>
constexpr bool is_valid(const Plane<S>& plane) noexcept {
    return is_valid(plane.normal()) && is_valid(plane.offset());
}

/// @}

}  // namespace spatia
