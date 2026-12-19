#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>

#include "spatia/geometry/dir.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"

namespace spatia {

template <class FromPlane, class ToSpace>
class PerspectiveUnprojection;

/// Central perspective projection of a three-dimensional system onto the
/// two-dimensional system of a projection surface: a point is divided by its
/// third coordinate, then scaled and offset. The classic use is a camera and
/// its image, but nothing here is camera-specific.
///
/// The projection direction is `FromSpace -> To` only, because projecting
/// discards the distance along the projection axis. `PerspectiveUnprojection`
/// travels the other way and recovers a direction instead of a point;
/// `BiPerspectiveProjection` bundles both.
template <class From, class To>
class PerspectiveProjection {
    static_assert(dimension_v<From> == 3 && dimension_v<To> == 2);

   public:
    /// Input frame of the forward mapping.
    using FromSystem = From;
    /// Output frame of the forward mapping.
    using ToSystem = To;
    /// Conversion edges available to the transform graph.
    using Transformations = TransformList<TransformSpec<Point<To>, Point<From>>, TransformSpec<Point<To>, Dir<From>>,
                                          TransformSpec<Line<To>, Line<From>>>;

    /// `scale_x` and `scale_y` are the projection distances measured in the
    /// units of `To`; `center_x` and `center_y` locate the projection
    /// axis on the plane.
    /// A zero scale on either axis throws std::invalid_argument.
    PerspectiveProjection(Scalar scale_x, Scalar scale_y, Scalar center_x, Scalar center_y);

    // The destination tag defaults, so each conversion is a single overload
    // that both plain calls and the transform graph can use.
    /// Project a position using its signed depth. A depth within machine epsilon of zero throws std::domain_error.
    Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return project(point.x(), point.y(), point.z());
    }
    /// Project the ray along the direction. A Z component within machine epsilon of zero throws std::domain_error.
    Point<To> operator()(const Dir<From>& direction, Tag<Point<To>> = {}) const {
        const Vector<From>& unit = to_vector(direction);
        return project(unit.dx(), unit.dy(), unit.dz());
    }

    /// Project a directed line. Lines through the centre or contained in z = 0
    /// have no unique finite image line and raise std::domain_error.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;

    /// Horizontal projection scale in image units.
    constexpr Scalar scale_x() const noexcept { return scale_x_; }
    /// Vertical projection scale in image units.
    constexpr Scalar scale_y() const noexcept { return scale_y_; }
    /// Horizontal coordinate of the projection axis on the image.
    constexpr Scalar center_x() const noexcept { return center_x_; }
    /// Vertical coordinate of the projection axis on the image.
    constexpr Scalar center_y() const noexcept { return center_y_; }

    /// The opposite direction recovers only the direction towards the
    /// projected point, never the point itself.
    PerspectiveUnprojection<To, From> inverse() const;

   private:
    Point<To> project(Scalar x, Scalar y, Scalar z) const;

    Scalar scale_x_;
    Scalar scale_y_;
    Scalar center_x_;
    Scalar center_y_;
};

/// The `FromPlane -> ToSpace` direction of a perspective projection: a point
/// of the plane names the direction in space that projects onto it. The
/// distance is unrecoverable, which is why the result is a `Dir`.
template <class FromPlane, class ToSpace>
class PerspectiveUnprojection {
    static_assert(dimension_v<FromPlane> == 2 && dimension_v<ToSpace> == 3);

   public:
    /// Input frame of the forward mapping.
    using FromSystem = FromPlane;
    /// Output frame of the forward mapping.
    using ToSystem = ToSpace;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Dir<ToSpace>, Point<FromPlane>>, TransformSpec<Plane<ToSpace>, Line<FromPlane>>>;

    /// Use the forward projection scales and centre. A zero scale throws std::invalid_argument.
    PerspectiveUnprojection(Scalar scale_x, Scalar scale_y, Scalar center_x, Scalar center_y);

    /// Recover the unit viewing direction with positive Z through the image point.
    Dir<ToSpace> operator()(const Point<FromPlane>& point, Tag<Dir<ToSpace>> = {}) const;

    /// The plane through the projection centre swept out by the viewing
    /// directions along the image line.
    Plane<ToSpace> operator()(const Line<FromPlane>& line, Tag<Plane<ToSpace>> = {}) const;

    /// Horizontal projection scale in image units.
    constexpr Scalar scale_x() const noexcept { return scale_x_; }
    /// Vertical projection scale in image units.
    constexpr Scalar scale_y() const noexcept { return scale_y_; }
    /// Horizontal coordinate of the projection axis on the image.
    constexpr Scalar center_x() const noexcept { return center_x_; }
    /// Vertical coordinate of the projection axis on the image.
    constexpr Scalar center_y() const noexcept { return center_y_; }

    /// Reconstruct the forward projection with the same scales and centre.
    PerspectiveProjection<ToSpace, FromPlane> inverse() const;

   private:
    Scalar scale_x_;
    Scalar scale_y_;
    Scalar center_x_;
    Scalar center_y_;
    // Precomputed because unprojecting divides by the scales on every call.
    Scalar inverse_scale_x_;
    Scalar inverse_scale_y_;
};

/// A perspective projection usable in both directions: it is a
/// `PerspectiveProjection<Space, Image>` and a
/// `PerspectiveUnprojection<Image, Space>` at the same time, so the transform
/// graph can traverse it either way.
template <class Space, class Image>
class BiPerspectiveProjection : public PerspectiveProjection<Space, Image>,
                                public PerspectiveUnprojection<Image, Space> {
   public:
    /// Input frame of the forward mapping.
    using FromSystem = Space;
    /// Output frame of the forward mapping.
    using ToSystem = Image;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Point<Image>, Point<Space>>, TransformSpec<Point<Image>, Dir<Space>>,
                      TransformSpec<Dir<Space>, Point<Image>>, TransformSpec<Line<Image>, Line<Space>>,
                      TransformSpec<Plane<Space>, Line<Image>>>;

    /// Share nonzero scales and a common image centre between projection and unprojection.
    BiPerspectiveProjection(Scalar scale_x, Scalar scale_y, Scalar center_x, Scalar center_y)
        : PerspectiveProjection<Space, Image>(scale_x, scale_y, center_x, center_y),
          PerspectiveUnprojection<Image, Space>(scale_x, scale_y, center_x, center_y) {}

    using PerspectiveProjection<Space, Image>::operator();
    using PerspectiveUnprojection<Image, Space>::operator();
    using PerspectiveProjection<Space, Image>::scale_x;
    using PerspectiveProjection<Space, Image>::scale_y;
    using PerspectiveProjection<Space, Image>::center_x;
    using PerspectiveProjection<Space, Image>::center_y;

    /// Disabled because reversing projection recovers directions, not original 3D points.
    BiPerspectiveProjection<Image, Space> inverse() const = delete;
};

// Implementation ======================================================================================================

template <class FromSpace, class ToPlane>
PerspectiveProjection<FromSpace, ToPlane>::PerspectiveProjection(Scalar scale_x, Scalar scale_y, Scalar center_x,
                                                                 Scalar center_y)
    : scale_x_(scale_x), scale_y_(scale_y), center_x_(center_x), center_y_(center_y) {
    if (scale_x == Scalar{} || scale_y == Scalar{}) {
        throw std::invalid_argument("Perspective projection scale cannot be zero");
    }
}

template <class FromSpace, class ToPlane>
Point<ToPlane> PerspectiveProjection<FromSpace, ToPlane>::project(Scalar x, Scalar y, Scalar z) const {
    if (std::abs(z) <= std::numeric_limits<Scalar>::epsilon()) {
        throw std::domain_error("Cannot project a point lying in the plane through the projection centre");
    }
    // One reciprocal instead of two divisions. Nothing more can be hoisted
    // into the object: `z` only becomes known here, so a stored `scale_x / z`
    // is not possible.
    const Scalar inverse_z = Scalar{1} / z;
    return Point<ToPlane>{scale_x_ * x * inverse_z + center_x_, scale_y_ * y * inverse_z + center_y_};
}

template <class From, class To>
Line<To> PerspectiveProjection<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    const auto p = closest_point_to_origin(line);
    const auto d = to_vector(dir_of(line));
    // Differentiate the projection of p + t*d and drop the positive depth
    // squared denominator. This also works when p itself has zero depth.
    const Scalar u = scale_x_ * (p.z() * d.dx() - p.x() * d.dz());
    const Scalar v = scale_y_ * (p.z() * d.dy() - p.y() * d.dz());
    const Scalar length = std::hypot(u, v);
    if (length == 0 || norm(p - Point<From>{}) <= std::numeric_limits<Scalar>::epsilon()) {
        throw std::domain_error("The line does not project to a finite line");
    }
    const auto direction = dir_of(Vector<To>{u / length, v / length});
    // Signed perpendicular distance from the principal point to the line.
    const Scalar distance = scale_x_ * scale_y_ * (d.dx() * p.y() - d.dy() * p.x()) / length;
    return line_through(Point<To>{center_x_ - v / length * distance, center_y_ + u / length * distance}, direction);
}

template <class FromSpace, class ToPlane>
PerspectiveUnprojection<ToPlane, FromSpace> PerspectiveProjection<FromSpace, ToPlane>::inverse() const {
    return {scale_x_, scale_y_, center_x_, center_y_};
}

template <class FromPlane, class ToSpace>
PerspectiveUnprojection<FromPlane, ToSpace>::PerspectiveUnprojection(Scalar scale_x, Scalar scale_y, Scalar center_x,
                                                                     Scalar center_y)
    : scale_x_(scale_x),
      scale_y_(scale_y),
      center_x_(center_x),
      center_y_(center_y),
      inverse_scale_x_(Scalar{1} / scale_x),
      inverse_scale_y_(Scalar{1} / scale_y) {
    if (scale_x == Scalar{} || scale_y == Scalar{}) {
        throw std::invalid_argument("Perspective projection scale cannot be zero");
    }
}

template <class FromPlane, class ToSpace>
Dir<ToSpace> PerspectiveUnprojection<FromPlane, ToSpace>::operator()(const Point<FromPlane>& point,
                                                                     Tag<Dir<ToSpace>>) const {
    // The reciprocals of the scales are stored, so unprojecting needs no
    // division at all. Both forms are kept: the accessors report the scales
    // the caller passed in, without a lossy round trip through 1/x.
    return dir_of(Vector<ToSpace>{(point[0] - center_x_) * inverse_scale_x_, (point[1] - center_y_) * inverse_scale_y_,
                                  Scalar{1}});
}

template <class FromPlane, class ToSpace>
Plane<ToSpace> PerspectiveUnprojection<FromPlane, ToSpace>::operator()(const Line<FromPlane>& line,
                                                                       Tag<Plane<ToSpace>>) const {
    const auto p = closest_point_to_origin(line);
    const auto d = to_vector(dir_of(line));
    // Substitute the projection equations into the image line equation
    // a*(u - p.x) + b*(v - p.y) = 0 and multiply through by depth.
    const Scalar a = -d.dy();
    const Scalar b = d.dx();
    return {dir_of(Vector<ToSpace>{a * scale_x_, b * scale_y_, a * (center_x_ - p.x()) + b * (center_y_ - p.y())}), 0};
}

template <class FromPlane, class ToSpace>
PerspectiveProjection<ToSpace, FromPlane> PerspectiveUnprojection<FromPlane, ToSpace>::inverse() const {
    return {scale_x_, scale_y_, center_x_, center_y_};
}

}  // namespace spatia
