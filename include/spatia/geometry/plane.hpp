#pragma once

#include <cmath>
#include <limits>
#include <optional>

#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/line.hpp"

namespace spatia {

/// @addtogroup plane
/// @{

/// An oriented plane in 3D defined by a unit normal and a signed offset.
///
/// The plane consists of all points satisfying n dot x = offset. A point p lies on the positive side
/// when n dot p exceeds the offset. The signed distance of p is n dot p minus the offset.
/// At the origin this is the negative of the offset.
///
/// Negating both the normal and offset reverses the orientation and preserves
/// the set of points. The closest point to the origin has position vector
/// offset * n. Three-dimensional CoordinateSystem frames expose this type
/// through their Plane alias.
///
/// Translation, Rotation and Rigid map the plane's anchor and unit normal.
/// Affine transforms the normal by the inverse transpose of its linear part.
/// A 3D Projective transform applies the inverse transpose of the homogeneous
/// matrix to (n, -offset) and normalizes the resulting coefficients.
/// Singular affine and projective matrices raise std::invalid_argument.
/// A plane mapped to infinity raises std::invalid_argument.
/// @see spatia::Line for an example of intersecting a line with a horizontal plane.
template <class System>
class Plane {
    static_assert(dimension_v<System> == 3, "A plane requires a 3D coordinate system");

   public:
    /// Return the positive normal direction.
    constexpr Dir<System> normal() const { return normal_; }
    /// Return the signed offset in the unit-normal equation.
    constexpr Scalar offset() const { return offset_; }

   private:
    constexpr Plane(const Dir<System>& normal, Scalar offset) : normal_(normal), offset_(offset) { validate(offset_); }

    template <class S>
    friend constexpr Plane<S> plane(const Dir<S>&, Scalar);

    Dir<System> normal_;
    Scalar offset_;
};

/// Construct a plane from its unit normal and the signed distance along it from the origin.
/// @throws std::invalid_argument If the offset is non-finite.
template <class S>
constexpr Plane<S> plane(const Dir<S>& normal, Scalar offset);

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

/// Project the frame origin orthogonally onto the plane.
template <class S>
constexpr Point<S> origin_projection_on(const Plane<S>& plane);

/// @name Line–plane intersection (intersection)
/// Find where an infinite line meets a plane in the same frame. Return std::nullopt without a unique hit.
/// Parallel and contained lines have no unique hit. The tolerance applies
/// to the absolute dot product of the unit direction and unit normal. Only its magnitude matters.
/// Positive t follows the line direction from p. Negative t goes backward. Reversing the direction
/// negates t and leaves the hit unchanged.
///
/// For a line through @f$p@f$ along @f$u@f$ and a plane @f$n\cdot x=d@f$, a unique hit satisfies
/// @f[
/// t=\frac{d-n\cdot p}{n\cdot u},\qquad x=p+tu.
/// @f]
/// @snippet{trimleft} examples.cpp intersection
/// @see @ref spatia::plane_through "plane_through", @ref spatia::line_through "line_through"
/// @{
template <class S>
[[nodiscard]] std::optional<Point<S>> intersection(const Line<S>& line, const Plane<S>& plane,
                                                   Scalar tolerance = 8 * std::numeric_limits<Scalar>::epsilon());

template <class S>
[[nodiscard]] std::optional<Point<S>> intersection(const Plane<S>& plane, const Line<S>& line,
                                                   Scalar tolerance = 8 * std::numeric_limits<Scalar>::epsilon());
/// @}

/// @}

// Implementation ======================================================================================================

template <class S>
constexpr Plane<S> plane(const Dir<S>& normal, Scalar offset) {
    return Plane<S>(normal, offset);
}

template <class S>
Plane<S> xy_plane(Scalar z) {
    return plane(dir_of(Vector<S>{0, 0, 1}), z);
}

template <class S>
Plane<S> xz_plane(Scalar y) {
    return plane(dir_of(Vector<S>{0, 1, 0}), y);
}

template <class S>
Plane<S> yz_plane(Scalar x) {
    return plane(dir_of(Vector<S>{1, 0, 0}), x);
}

template <class S>
constexpr Plane<S> plane_through(const Point<S>& point, const Dir<S>& normal) {
    return plane(normal, dot(point - Point<S>{}, to_vector(normal)));
}

template <class S>
constexpr Point<S> origin_projection_on(const Plane<S>& plane) {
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
    const auto anchor = origin_projection_on(line);
    const Scalar distance = plane.offset() - dot(normal, anchor - Point<S>{});
    return anchor + direction * (distance / denominator);
}

template <class S>
std::optional<Point<S>> intersection(const Plane<S>& plane, const Line<S>& line, Scalar tolerance) {
    return intersection(line, plane, tolerance);
}

}  // namespace spatia
