#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>

#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/dir.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/geometry/validation.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"

namespace spatia {

namespace detail {

constexpr bool is_valid_focal_length(Scalar length) noexcept {
    // The reverse mapping stores reciprocals. Reject zero and unrepresentable reciprocals before division.
    constexpr Scalar limit = Scalar{1} / std::numeric_limits<Scalar>::max();
    return is_valid(length) && (length < -limit || length > limit);
}

template <class Picture>
constexpr bool is_valid_projection(Scalar focal_length_x, Scalar focal_length_y,
                                   const Point<Picture>& principal_point) noexcept {
    return is_valid_focal_length(focal_length_x) && is_valid_focal_length(focal_length_y) && is_valid(principal_point);
}

template <class Picture>
void check_projection(Scalar focal_length_x, Scalar focal_length_y, const Point<Picture>& principal_point) {
    if (!is_valid_projection(focal_length_x, focal_length_y, principal_point)) {
        throw std::invalid_argument(
            "A perspective projection requires a finite principal point, and finite focal lengths with finite "
            "reciprocals");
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
/// The focal lengths in pixels are @f$f_x,f_y@f$ and the principal point is @f$(c_x,c_y)@f$.
/// At positive depth, a negative focal length flips the image along its axis. For example, use a negative
/// @f$f_y@f$ if camera +Y points up and image +Y points down. Negative depths are accepted.
/// Opposite directions project to the same pixel.
/// For a point at nonzero depth, divide the first two outputs by the third to obtain the pixel.
/// @f[
/// \begin{pmatrix}zu\\zv\\z\end{pmatrix}=
/// \begin{pmatrix}f_x&0&c_x&0\\[2pt]
/// 0&f_y&c_y&0\\[2pt]
/// 0&0&1&0\end{pmatrix}
/// \begin{pmatrix}x\\y\\z\\1\end{pmatrix}.
/// @f]
/// @f[
/// u=f_x\frac{x}{z}+c_x,\qquad v=f_y\frac{y}{z}+c_y.
/// @f]
/// @snippet{trimleft} examples.cpp projection
///
/// @par Related functions
/// - Create with @ref spatia::perspective_projection "perspective_projection".
/// - Describe it with @ref spatia::to_perspective_intrinsics "to_perspective_intrinsics".
/// - Convert with @ref spatia::projective "projective".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::bidirectional "bidirectional".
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

    /// Return the ratio of the focal length to the horizontal pixel pitch.
    constexpr Scalar focal_length_x() const noexcept { return focal_length_x_; }
    /// Return the ratio of the focal length to the vertical pixel pitch.
    constexpr Scalar focal_length_y() const noexcept { return focal_length_y_; }
    /// Return the image of the optical axis.
    constexpr const Point<To>& principal_point() const noexcept { return principal_point_; }

    /// Recover viewing directions and planes from image points and lines.
    /// Depth information is lost during projection.
    PerspectiveUnprojection<To, From> inverse() const;

   private:
    template <class Space, class Picture>
    friend PerspectiveProjection<Space, Picture> perspective_projection(Scalar, Scalar, const Point<Picture>&);

    PerspectiveProjection(Scalar focal_length_x, Scalar focal_length_y, const Point<To>& principal_point)
        : focal_length_x_(focal_length_x), focal_length_y_(focal_length_y), principal_point_(principal_point) {
        detail::check_projection(focal_length_x_, focal_length_y_, principal_point_);
    }

    Point<To> project(Scalar x, Scalar y, Scalar z) const;

    Scalar focal_length_x_;
    Scalar focal_length_y_;
    Point<To> principal_point_;
};

/// A mapping from image points to viewing directions and from image lines to viewing planes.
///
/// For a pixel @f$(u,v)@f$, the ray starts at the projection centre and points toward
/// positive Z. The pixel alone cannot determine depth.
/// The inverse camera matrix gives a ray with Z component 1. Its unit direction is @f$d@f$.
/// @f[
/// r=
/// \begin{pmatrix}1/f_x&0&-c_x/f_x\\[2pt]
/// 0&1/f_y&-c_y/f_y\\[2pt]
/// 0&0&1\end{pmatrix}
/// \begin{pmatrix}u\\v\\1\end{pmatrix},\qquad d=\frac{r}{\lVert r\rVert}.
/// @f]
/// @snippet{trimleft} examples.cpp unproject
///
/// @par Related functions
/// - Create with @ref spatia::perspective_unprojection "perspective_unprojection".
/// - Describe it with @ref spatia::to_perspective_intrinsics "to_perspective_intrinsics".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::bidirectional "bidirectional".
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

    /// Recover the unit viewing direction with positive Z through the image point.
    /// The original depth sign cannot be recovered.
    Dir<ToSpace> operator()(const Point<FromPlane>& point, Tag<Dir<ToSpace>> = {}) const;

    /// The plane through the projection centre swept out by the viewing
    /// directions along the image line. For a line through (u, v) with direction (du, dv),
    /// set a = −dv and b = du. The plane normal is the normalized vector
    /// @f$(a f_x,b f_y,a(c_x-u)+b(c_y-v))@f$. Reversing the line reverses this normal.
    Plane<ToSpace> operator()(const Line<FromPlane>& line, Tag<Plane<ToSpace>> = {}) const;

    /// Return the ratio of the focal length to the horizontal pixel pitch.
    constexpr Scalar focal_length_x() const noexcept { return focal_length_x_; }
    /// Return the ratio of the focal length to the vertical pixel pitch.
    constexpr Scalar focal_length_y() const noexcept { return focal_length_y_; }
    /// Return the image of the optical axis.
    constexpr const Point<FromPlane>& principal_point() const noexcept { return principal_point_; }

    /// Reconstruct the forward projection with the same parameters.
    PerspectiveProjection<ToSpace, FromPlane> inverse() const;

   private:
    template <class Space, class Picture>
    friend PerspectiveUnprojection<Picture, Space> perspective_unprojection(Scalar, Scalar, const Point<Picture>&);

    PerspectiveUnprojection(Scalar focal_length_x, Scalar focal_length_y, const Point<FromPlane>& principal_point)
        : focal_length_x_(focal_length_x), focal_length_y_(focal_length_y), principal_point_(principal_point) {
        detail::check_projection(focal_length_x_, focal_length_y_, principal_point_);
        inverse_focal_length_x_ = Scalar{1} / focal_length_x_;
        inverse_focal_length_y_ = Scalar{1} / focal_length_y_;
    }

    Scalar focal_length_x_;
    Scalar focal_length_y_;
    Point<FromPlane> principal_point_;
    // Precomputed because unprojecting divides by the focal lengths on every call.
    Scalar inverse_focal_length_x_;
    Scalar inverse_focal_length_y_;
};

/// @name Constructing a perspective projection (perspective_projection, perspective_unprojection)
/// Project a 3D camera frame onto an image, or recover viewing directions from the image. Both functions take the
/// focal lengths of the forward projection in pixels and the image of the optical axis. The image frame follows from
/// that point, so only the camera frame is given.
///
/// Supply the values by name with @ref spatia::PerspectiveIntrinsics "PerspectiveIntrinsics".
/// @throws std::invalid_argument If a value is non-finite, or a focal length is zero or has no finite reciprocal.
/// @{
template <class Space, class Picture>
PerspectiveProjection<Space, Picture> perspective_projection(Scalar focal_length_x, Scalar focal_length_y,
                                                             const Point<Picture>& principal_point);

template <class Space, class Picture>
PerspectiveUnprojection<Picture, Space> perspective_unprojection(Scalar focal_length_x, Scalar focal_length_y,
                                                                 const Point<Picture>& principal_point);
/// @}

/// @}

/// @addtogroup transforms
/// @{

/// A perspective projection paired with its unprojection from pixels to viewing directions.
///
/// The focal lengths @f$f_x,f_y@f$ and principal point @f$(c_x,c_y)@f$ define both mappings.
///
/// @par From a 3D point to a pixel
/// Divide the first two outputs by the depth @f$z@f$.
/// @f[
/// \begin{pmatrix}zu\\zv\\z\end{pmatrix}=
/// \begin{pmatrix}f_x&0&c_x&0\\[2pt]
/// 0&f_y&c_y&0\\[2pt]
/// 0&0&1&0\end{pmatrix}
/// \begin{pmatrix}x\\y\\z\\1\end{pmatrix}.
/// @f]
///
/// @par From a pixel to a viewing direction
/// Depth cannot be recovered. The pixel determines a ray through the projection centre.
/// @f[
/// r=
/// \begin{pmatrix}1/f_x&0&-c_x/f_x\\[2pt]
/// 0&1/f_y&-c_y/f_y\\[2pt]
/// 0&0&1\end{pmatrix}
/// \begin{pmatrix}u\\v\\1\end{pmatrix},\qquad d=\frac{r}{\lVert r\rVert}.
/// @f]
/// The return direction @f$d@f$ always has positive Z.
///
/// @par Related functions
/// - Create with @ref spatia::perspective_projection "perspective_projection" followed by
///   @ref spatia::bidirectional "bidirectional".
/// - Describe it with @ref spatia::to_perspective_intrinsics "to_perspective_intrinsics".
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

    /// Make the given projection available in both directions.
    BiPerspectiveProjection(PerspectiveProjection<Space, Image> forward)
        : PerspectiveProjection<Space, Image>(forward), PerspectiveUnprojection<Image, Space>(forward.inverse()) {}

    using PerspectiveProjection<Space, Image>::operator();
    using PerspectiveUnprojection<Image, Space>::operator();
    using PerspectiveProjection<Space, Image>::focal_length_x;
    using PerspectiveProjection<Space, Image>::focal_length_y;
    using PerspectiveProjection<Space, Image>::principal_point;

    /// Disabled because reversing projection recovers directions, not original 3D points.
    BiPerspectiveProjection<Image, Space> inverse() const = delete;
};

/// @}

// Implementation ======================================================================================================

template <class Space, class Picture>
PerspectiveProjection<Space, Picture> perspective_projection(Scalar focal_length_x, Scalar focal_length_y,
                                                             const Point<Picture>& principal_point) {
    return PerspectiveProjection<Space, Picture>(focal_length_x, focal_length_y, principal_point);
}

template <class Space, class Picture>
PerspectiveUnprojection<Picture, Space> perspective_unprojection(Scalar focal_length_x, Scalar focal_length_y,
                                                                 const Point<Picture>& principal_point) {
    return PerspectiveUnprojection<Picture, Space>(focal_length_x, focal_length_y, principal_point);
}

template <class FromSpace, class ToPlane>
Point<ToPlane> PerspectiveProjection<FromSpace, ToPlane>::project(Scalar x, Scalar y, Scalar z) const {
    if (!is_valid(x) || !is_valid(y) || !is_valid(z))
        throw std::invalid_argument("Projection requires finite coordinates");
    if (std::abs(z) <= std::numeric_limits<Scalar>::epsilon()) {
        throw std::invalid_argument("Cannot project a point lying in the plane through the projection centre");
    }
    // One reciprocal instead of two divisions. Nothing more can be hoisted
    // into the object: `z` only becomes known here, so a stored `focal_length_x / z`
    // is not possible.
    const Scalar inverse_z = Scalar{1} / z;
    return Point<ToPlane>{focal_length_x_ * x * inverse_z + principal_point_.x(),
                          focal_length_y_ * y * inverse_z + principal_point_.y()};
}

template <class From, class To>
Line<To> PerspectiveProjection<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    const auto p = origin_projection_on(line);
    const auto d = to_vector(dir_of(line));
    // Differentiate the projection of p + t*d and drop the positive depth
    // squared denominator. This also works when p itself has zero depth.
    const Scalar u = focal_length_x_ * (p.z() * d.dx() - p.x() * d.dz());
    const Scalar v = focal_length_y_ * (p.z() * d.dy() - p.y() * d.dz());
    const Scalar length = std::hypot(u, v);
    if (!satisfies<invariant::positive>(length) || norm(p - Point<From>{}) <= std::numeric_limits<Scalar>::epsilon()) {
        throw std::invalid_argument("The line does not project to a finite line");
    }
    const auto direction = dir_of(Vector<To>{u / length, v / length});
    // Signed perpendicular distance from the principal point to the line.
    const Scalar distance = focal_length_x_ * focal_length_y_ * (d.dx() * p.y() - d.dy() * p.x()) / length;
    return line_through(
        Point<To>{principal_point_.x() - v / length * distance, principal_point_.y() + u / length * distance},
        direction);
}

template <class FromSpace, class ToPlane>
PerspectiveUnprojection<ToPlane, FromSpace> PerspectiveProjection<FromSpace, ToPlane>::inverse() const {
    return perspective_unprojection<FromSpace>(focal_length_x_, focal_length_y_, principal_point_);
}

template <class FromPlane, class ToSpace>
Dir<ToSpace> PerspectiveUnprojection<FromPlane, ToSpace>::operator()(const Point<FromPlane>& point,
                                                                     Tag<Dir<ToSpace>>) const {
    // The reciprocals of the focal lengths are stored, so unprojecting needs no
    // division at all. Both forms are kept: the accessors report the values
    // the caller passed in, without a lossy round trip through 1/x.
    return dir_of(Vector<ToSpace>{(point[0] - principal_point_.x()) * inverse_focal_length_x_,
                                  (point[1] - principal_point_.y()) * inverse_focal_length_y_, Scalar{1}});
}

template <class FromPlane, class ToSpace>
Plane<ToSpace> PerspectiveUnprojection<FromPlane, ToSpace>::operator()(const Line<FromPlane>& line,
                                                                       Tag<Plane<ToSpace>>) const {
    const auto p = origin_projection_on(line);
    const auto d = to_vector(dir_of(line));
    // Substitute the projection equations into the image line equation
    // a*(u - p.x) + b*(v - p.y) = 0 and multiply through by depth.
    const Scalar a = -d.dy();
    const Scalar b = d.dx();
    return plane(dir_of(Vector<ToSpace>{a * focal_length_x_, b * focal_length_y_,
                                        a * (principal_point_.x() - p.x()) + b * (principal_point_.y() - p.y())}),
                 0);
}

template <class FromPlane, class ToSpace>
PerspectiveProjection<ToSpace, FromPlane> PerspectiveUnprojection<FromPlane, ToSpace>::inverse() const {
    return perspective_projection<ToSpace>(focal_length_x_, focal_length_y_, principal_point_);
}

}  // namespace spatia
