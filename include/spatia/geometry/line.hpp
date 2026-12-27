#pragma once

#include <utility>

#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/dir.hpp"
#include "spatia/geometry/point.hpp"

namespace spatia {

/// @addtogroup line
/// @{

/// An infinite line with a positive direction in a named frame.
///
/// For a point @f$p@f$ on the line and unit direction @f$u@f$, the points
/// @f$p+tu@f$ span the line. Positive @f$t@f$ moves along @f$u@f$.
///
/// @par Intersecting a line with a plane
/// The intersection can lie beyond both points used to define the line.
/// @snippet{trimleft} examples.cpp intersection
///
/// @par Related functions
/// There is no public constructor, because the line stores its point closest to the origin.
/// - Create with @ref spatia::line_through "line_through" or @ref spatia::line_through_origin "line_through_origin".
/// - Read with @ref line_direction "dir_of" and
///   @ref spatia::closest_point_to_origin(const Line<System>&) "closest_point_to_origin".
template <class System>
class Line {
   public:
    /// Compare unit directions and closest points with a tolerance of 1e-12 scaled for point distance.
    constexpr bool operator==(const Line& other) const;

   private:
    constexpr Line(Point<System> closest, Dir<System> direction)
        : closest_(std::move(closest)), direction_(std::move(direction)) {}

    Point<System> closest_;
    Dir<System> direction_;

    template <class S>
    friend Line<S> line_through(const Point<S>&, const Dir<S>&);

    template <class S>
    friend Point<S> closest_point_to_origin(const Line<S>&);

    template <class S>
    friend Dir<S> dir_of(const Line<S>&);
};

/// @name Directed lines (line_through)
/// Construct an infinite line through a point. Supply either a direction or a second point toward which the
/// line is oriented.
/// @throws std::invalid_argument If points coincide or coordinates are non-finite.
/// @{
template <class System>
Line<System> line_through(const Point<System>& point, const Dir<System>& direction);

template <class System>
Line<System> line_through(const Point<System>& first, const Point<System>& second);
/// @}

/// Construct the directed line through the origin of the direction's frame.
template <class System>
Line<System> line_through_origin(const Dir<System>& direction);

/// Return the orthogonal projection of the frame origin onto the line.
template <class System>
Point<System> closest_point_to_origin(const Line<System>& line);

/// Return the unit direction that orients the line.
///
/// @anchor line_direction
template <class System>
Dir<System> dir_of(const Line<System>& line);

/// @}

// Implementation ======================================================================================================

template <class System>
constexpr bool Line<System>::operator==(const Line& other) const {
    // Both objects are canonical, but building the same directed line from
    // different anchors leaves floating-point rounding differences, so the
    // comparison asks "do the two objects describe the same line" within a
    // relative tolerance instead of comparing members exactly.
    constexpr Scalar tolerance = Scalar{1e-12};
    const auto direction_difference = to_vector(direction_) - to_vector(other.direction_);
    const auto offset = closest_ - other.closest_;
    const auto from_origin = closest_ - Point<System>{};
    const Scalar point_scale = Scalar{1} + dot(from_origin, from_origin);
    return dot(direction_difference, direction_difference) <= tolerance * tolerance &&
           dot(offset, offset) <= tolerance * tolerance * point_scale;
}

template <class System>
Line<System> line_through(const Point<System>& point, const Dir<System>& direction) {
    const auto from_origin = point - Point<System>{};
    const auto closest = point - direction * dot(from_origin, to_vector(direction));
    validate(closest.to_vec());
    return Line<System>{closest, direction};
}

template <class System>
Line<System> line_through(const Point<System>& first, const Point<System>& second) {
    return line_through(first, dir_of(second - first));
}

template <class System>
Line<System> line_through_origin(const Dir<System>& direction) {
    return line_through(Point<System>{}, direction);
}

template <class System>
Point<System> closest_point_to_origin(const Line<System>& line) {
    return line.closest_;
}

template <class System>
Dir<System> dir_of(const Line<System>& line) {
    return line.direction_;
}

}  // namespace spatia
