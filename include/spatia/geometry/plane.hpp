#pragma once

#include <cmath>
#include <limits>
#include <optional>

#include "spatia/geometry/line.hpp"

namespace spatia {

/// An oriented 3D plane in unit-normal form, n dot x = offset.
template <class System>
class Plane {
    static_assert(dimension_v<System> == 3, "A plane requires a 3D coordinate system");

   public:
    constexpr Plane(Dir<System> normal, Scalar offset) : normal_(normal), offset_(offset) {}

    constexpr Dir<System> normal() const { return normal_; }
    constexpr Scalar offset() const { return offset_; }

   private:
    Dir<System> normal_;
    Scalar offset_;
};

/// Plane parallel to XY at the given z coordinate, with normal +Z.
template <class S>
Plane<S> xy_plane(Scalar z = 0);

/// Plane parallel to XZ at the given y coordinate, with normal +Y.
template <class S>
Plane<S> xz_plane(Scalar y = 0);

/// Plane parallel to YZ at the given x coordinate, with normal +X.
template <class S>
Plane<S> yz_plane(Scalar x = 0);

/// Construct a plane from any point on it and a unit normal.
template <class S>
constexpr Plane<S> plane_through(const Point<S>& point, const Dir<S>& normal);

template <class S>
constexpr Point<S> closest_point_to_origin(const Plane<S>& plane);

/// The unique intersection of an infinite line and a plane in the same frame.
/// Parallel and contained lines have no unique hit. The tolerance applies
/// to the absolute dot product of the unit direction and unit normal.
template <class S>
[[nodiscard]] std::optional<Point<S>> intersection(const Line<S>& line, const Plane<S>& plane,
                                                   Scalar tolerance = 8 * std::numeric_limits<Scalar>::epsilon());

template <class S>
[[nodiscard]] std::optional<Point<S>> intersection(const Plane<S>& plane, const Line<S>& line,
                                                   Scalar tolerance = 8 * std::numeric_limits<Scalar>::epsilon());

// Implementation ======================================================================================================

template <class S>
Plane<S> xy_plane(Scalar z) {
    return {dir_of(Vector<S>{0, 0, 1}), z};
}

template <class S>
Plane<S> xz_plane(Scalar y) {
    return {dir_of(Vector<S>{0, 1, 0}), y};
}

template <class S>
Plane<S> yz_plane(Scalar x) {
    return {dir_of(Vector<S>{1, 0, 0}), x};
}

template <class S>
constexpr Plane<S> plane_through(const Point<S>& point, const Dir<S>& normal) {
    return {normal, dot(point - Point<S>{}, to_vector(normal))};
}

template <class S>
constexpr Point<S> closest_point_to_origin(const Plane<S>& plane) {
    return Point<S>{} + plane.normal() * plane.offset();
}

template <class S>
std::optional<Point<S>> intersection(const Line<S>& line, const Plane<S>& plane, Scalar tolerance) {
    const auto direction = dir_of(line);
    const auto normal = to_vector(plane.normal());
    const Scalar denominator = dot(normal, to_vector(direction));
    if (std::abs(denominator) <= std::abs(tolerance)) {
        return std::nullopt;
    }
    const auto anchor = closest_point_to_origin(line);
    const Scalar distance = plane.offset() - dot(normal, anchor - Point<S>{});
    return anchor + direction * (distance / denominator);
}

template <class S>
std::optional<Point<S>> intersection(const Plane<S>& plane, const Line<S>& line, Scalar tolerance) {
    return intersection(line, plane, tolerance);
}

}  // namespace spatia
