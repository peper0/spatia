#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>

#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/dir.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"

namespace spatia {

namespace detail {

constexpr bool valid_intrinsics(Scalar sx, Scalar sy, Scalar cx, Scalar cy) noexcept {
    // The reverse mapping stores reciprocals. Reject zero and unrepresentable reciprocals before division.
    constexpr Scalar limit = Scalar{1} / std::numeric_limits<Scalar>::max();
    return is_valid(sx) && is_valid(sy) && (sx < -limit || sx > limit) && (sy < -limit || sy > limit) && is_valid(cx) &&
           is_valid(cy);
}

inline void check_intrinsics(Scalar sx, Scalar sy, Scalar cx, Scalar cy) {
    if (!valid_intrinsics(sx, sy, cx, cy)) {
        throw std::invalid_argument("Perspective projection requires finite centres, scales and reciprocal scales");
    }
}

}  // namespace detail

/// @addtogroup transforms
/// @{

template <class FromPlane, class ToSpace>
class PerspectiveUnprojection;

/// A central projection from a 3D frame onto a 2D image plane.
///
/// Every point on the same viewing ray has the same image. Use @ref spatia::PerspectiveUnprojection
/// to recover the viewing direction from an image point.
/// The signed scales are @f$s_x,s_y@f$ and the principal point is @f$(c_x,c_y)@f$.
/// At positive depth, a negative scale reverses its image axis. For example, use a negative
/// vertical scale if camera +Y points up and image +Y points down. Negative depths are accepted.
/// Opposite directions project to the same pixel.
/// For a point at nonzero depth, divide the first two outputs by the third to obtain the pixel.
/// @f[
/// \begin{pmatrix}zu\\zv\\z\end{pmatrix}=
/// \begin{pmatrix}s_x&0&c_x&0\\[2pt]
/// 0&s_y&c_y&0\\[2pt]
/// 0&0&1&0\end{pmatrix}
/// \begin{pmatrix}x\\y\\z\\1\end{pmatrix}.
/// @f]
/// @f[
/// u=s_x\frac{x}{z}+c_x,\qquad v=s_y\frac{y}{z}+c_y.
/// @f]
/// @snippet{trimleft} examples.cpp projection
///
/// @par Related functions
/// - Convert with @ref spatia::to_projective "to_projective".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::to_bidirectional "to_bidirectional".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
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
    /// @throws std::invalid_argument If a centre, scale or reciprocal scale is non-finite, or a scale is zero.
    PerspectiveProjection(Scalar scale_x, Scalar scale_y, Scalar center_x, Scalar center_y);

    // The destination tag defaults, so each conversion is a single overload
    // that both plain calls and the transform graph can use.
    /// Project a position using its signed depth.
    /// @throws std::invalid_argument If a coordinate is non-finite or depth is within machine epsilon of zero.
    Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return project(point.x(), point.y(), point.z());
    }
    /// Project the ray along the direction.
    /// @throws std::invalid_argument If the Z component is within machine epsilon of zero.
    Point<To> operator()(const Dir<From>& direction, Tag<Point<To>> = {}) const {
        const Vector<From>& unit = to_vector(direction);
        return project(unit.dx(), unit.dy(), unit.dz());
    }

    /// Orient the image line along increasing source line parameter, on either side of z = 0.
    /// Reversing the input reverses the output.
    /// @throws std::invalid_argument If the line has no unique finite image.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;

    /// Horizontal projection scale in image units.
    constexpr Scalar scale_x() const noexcept { return scale_x_; }
    /// Vertical projection scale in image units.
    constexpr Scalar scale_y() const noexcept { return scale_y_; }
    /// Horizontal coordinate of the projection axis on the image.
    constexpr Scalar center_x() const noexcept { return center_x_; }
    /// Vertical coordinate of the projection axis on the image.
    constexpr Scalar center_y() const noexcept { return center_y_; }

    /// Recover viewing directions and planes from image points and lines.
    /// Depth information is lost during projection.
    PerspectiveUnprojection<To, From> inverse() const;

   private:
    Point<To> project(Scalar x, Scalar y, Scalar z) const;

    Scalar scale_x_;
    Scalar scale_y_;
    Scalar center_x_;
    Scalar center_y_;
};

/// A mapping from image points to viewing directions and from image lines to viewing planes.
///
/// For a pixel @f$(u,v)@f$, the ray starts at the projection centre and points toward
/// positive Z. The pixel alone cannot determine depth.
/// The inverse camera matrix gives a ray with Z component 1. Its unit direction is @f$d@f$.
/// @f[
/// r=
/// \begin{pmatrix}1/s_x&0&-c_x/s_x\\[2pt]
/// 0&1/s_y&-c_y/s_y\\[2pt]
/// 0&0&1\end{pmatrix}
/// \begin{pmatrix}u\\v\\1\end{pmatrix},\qquad d=\frac{r}{\lVert r\rVert}.
/// @f]
/// @snippet{trimleft} examples.cpp unproject
///
/// @par Related functions
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::to_bidirectional "to_bidirectional".
/// - Connect with other mappings using @ref spatia::combine "combine".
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

    /// Use the forward projection scales and centre. The same input checks apply in both directions.
    /// To reverse an existing projection, use @ref spatia::inverse "inverse" instead.
    PerspectiveUnprojection(Scalar scale_x, Scalar scale_y, Scalar center_x, Scalar center_y);

    /// Recover the unit viewing direction with positive Z through the image point.
    /// The original depth sign cannot be recovered.
    Dir<ToSpace> operator()(const Point<FromPlane>& point, Tag<Dir<ToSpace>> = {}) const;

    /// The plane through the projection centre swept out by the viewing
    /// directions along the image line. For a line through (u, v) with direction (du, dv),
    /// set a = −dv and b = du. The plane normal is the normalized vector
    /// @f$(a s_x,b s_y,a(c_x-u)+b(c_y-v))@f$. Reversing the line reverses this normal.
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

/// @}

/// @addtogroup transforms
/// @{

/// A perspective projection paired with its unprojection from pixels to viewing directions.
///
/// The signed scales @f$s_x,s_y@f$ and principal point @f$(c_x,c_y)@f$ define both mappings.
///
/// @par From a 3D point to a pixel
/// Divide the first two outputs by the depth @f$z@f$.
/// @f[
/// \begin{pmatrix}zu\\zv\\z\end{pmatrix}=
/// \begin{pmatrix}s_x&0&c_x&0\\[2pt]
/// 0&s_y&c_y&0\\[2pt]
/// 0&0&1&0\end{pmatrix}
/// \begin{pmatrix}x\\y\\z\\1\end{pmatrix}.
/// @f]
///
/// @par From a pixel to a viewing direction
/// Depth cannot be recovered. The pixel determines a ray through the projection centre.
/// @f[
/// r=
/// \begin{pmatrix}1/s_x&0&-c_x/s_x\\[2pt]
/// 0&1/s_y&-c_y/s_y\\[2pt]
/// 0&0&1\end{pmatrix}
/// \begin{pmatrix}u\\v\\1\end{pmatrix},\qquad d=\frac{r}{\lVert r\rVert}.
/// @f]
/// The return direction @f$d@f$ always has positive Z.
///
/// @par Related functions
/// - Create with @ref spatia::to_bidirectional "to_bidirectional".
/// - Connect with other mappings using @ref spatia::combine "combine".
/// @see @ref spatia::PerspectiveProjection, @ref spatia::PerspectiveUnprojection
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
    /// To add the reverse direction to an existing projection, use @ref spatia::to_bidirectional "to_bidirectional"
    /// instead.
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

/// @}

// Implementation ======================================================================================================

template <class FromSpace, class ToPlane>
PerspectiveProjection<FromSpace, ToPlane>::PerspectiveProjection(Scalar scale_x, Scalar scale_y, Scalar center_x,
                                                                 Scalar center_y)
    : scale_x_(scale_x), scale_y_(scale_y), center_x_(center_x), center_y_(center_y) {
    detail::check_intrinsics(scale_x, scale_y, center_x, center_y);
}

template <class FromSpace, class ToPlane>
Point<ToPlane> PerspectiveProjection<FromSpace, ToPlane>::project(Scalar x, Scalar y, Scalar z) const {
    if (!is_valid(x) || !is_valid(y) || !is_valid(z))
        throw std::invalid_argument("Projection requires finite coordinates");
    if (std::abs(z) <= std::numeric_limits<Scalar>::epsilon()) {
        throw std::invalid_argument("Cannot project a point lying in the plane through the projection centre");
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
    if (!satisfies<invariant::positive>(length) || norm(p - Point<From>{}) <= std::numeric_limits<Scalar>::epsilon()) {
        throw std::invalid_argument("The line does not project to a finite line");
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
    : scale_x_(scale_x), scale_y_(scale_y), center_x_(center_x), center_y_(center_y) {
    detail::check_intrinsics(scale_x, scale_y, center_x, center_y);
    inverse_scale_x_ = Scalar{1} / scale_x;
    inverse_scale_y_ = Scalar{1} / scale_y;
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
