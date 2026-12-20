#pragma once

#include <cstddef>
#include <stdexcept>

#include "spatia/algebra/matrix.hpp"
#include "spatia/algebra/matrix_utils.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/transforms/detail/homogeneous_coordinates.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"

namespace spatia {

/// @addtogroup transforms
/// @{

/// A mapping between frames defined by a matrix acting on homogeneous coordinates.
///
/// The last row determines the homogeneous weight @f$w@f$. Divide each other output
/// by @f$w@f$ to obtain the image point. A finite image requires nonzero weight.
///
/// The image of a displacement depends on its starting point, so map both endpoints
/// to find the displacement in the destination frame.
///
/// @par 2D to 2D
/// @f[
/// \begin{pmatrix}q_x\\q_y\\w\end{pmatrix}=
/// \begin{pmatrix}h_{00}&h_{01}&h_{02}\\[2pt]
/// h_{10}&h_{11}&h_{12}\\[2pt]
/// h_{20}&h_{21}&h_{22}\end{pmatrix}
/// \begin{pmatrix}x\\y\\1\end{pmatrix}.
/// @f]
///
/// @par 3D to 2D
/// @f[
/// \begin{pmatrix}q_x\\q_y\\w\end{pmatrix}=
/// \begin{pmatrix}h_{00}&h_{01}&h_{02}&h_{03}\\[2pt]
/// h_{10}&h_{11}&h_{12}&h_{13}\\[2pt]
/// h_{20}&h_{21}&h_{22}&h_{23}\end{pmatrix}
/// \begin{pmatrix}x\\y\\z\\1\end{pmatrix}.
/// @f]
///
/// @par 3D to 3D
/// @f[
/// \begin{pmatrix}q_x\\q_y\\q_z\\w\end{pmatrix}=
/// \begin{pmatrix}h_{00}&h_{01}&h_{02}&h_{03}\\[2pt]
/// h_{10}&h_{11}&h_{12}&h_{13}\\[2pt]
/// h_{20}&h_{21}&h_{22}&h_{23}\\[2pt]
/// h_{30}&h_{31}&h_{32}&h_{33}\end{pmatrix}
/// \begin{pmatrix}x\\y\\z\\1\end{pmatrix}.
/// @f]
///
/// @par Example
/// Use a homogeneous matrix to incorporate a perspective projection into a product of transformations.
/// @snippet{trimleft} examples.cpp projective
///
/// @par Related functions
/// - Create from another transformation with @ref spatia::to_projective "to_projective".
/// - Reverse a mapping between frames of equal dimension with @ref spatia::inverse "inverse".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
template <class From, class To>
class Projective {
    static_assert(dimension_v<From> >= 2 && dimension_v<To> >= 2);

   public:
    /// Number of source coordinates before adding the homogeneous weight.
    static constexpr std::size_t from_dimension = dimension_v<From>;
    /// Number of output coordinates after dividing by the weight.
    static constexpr std::size_t to_dimension = dimension_v<To>;
    /// Input frame.
    using FromSystem = From;
    /// Output frame.
    using ToSystem = To;
    /// Matrix acting on column vectors with a trailing homogeneous weight.
    using HomogeneousMatrix = Matrix<to_dimension + 1, from_dimension + 1>;
    /// Graph edges for points, lines and, between 3D frames, planes.
    using Transformations =
        TransformList<TransformSpec<Point<To>, Point<From>>, TransformSpec<Line<To>, Line<From>>,
                      If<from_dimension == 3 && to_dimension == 3, TransformSpec<Plane<To>, Plane<From>>>>;

    /// Set the main diagonal to one and other entries to zero. This is the identity for equal dimensions.
    constexpr Projective() : matrix_(identity_homography()) {}
    /// Define the mapping by a homogeneous matrix whose last row determines the output weight.
    /// To convert another transformation, use @ref spatia::to_projective "to_projective" instead.
    constexpr explicit Projective(HomogeneousMatrix matrix) : matrix_(matrix) {}

    /// Return the homogeneous matrix for composing this mapping with another projection.
    constexpr const HomogeneousMatrix& to_matrix() const noexcept { return matrix_; }

    /// Find the finite image of a point. The output weight may be positive or negative.
    /// Throws std::domain_error if its magnitude is at most machine epsilon.
    Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const;

    /// Find the directed image of a line. A line through the projection centre has no unique image line.
    /// The orientation runs from the image of the closest point to the source origin toward the image of
    /// the point one unit farther along the line. Both images must be finite and distinct.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Find the image plane with coefficients given by the inverse transpose.
    /// Singular matrices throw std::invalid_argument and
    /// planes at infinity throw std::domain_error.
    /// The first three transformed coefficients set the normal direction. Negating the entire
    /// homography reverses both the normal and offset while preserving the plane as a set.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Reverse a projective mapping between frames of equal dimension.
    /// A singular matrix throws std::invalid_argument.
    Projective<To, From> inverse() const
        requires(from_dimension == to_dimension);

   private:
    static constexpr HomogeneousMatrix identity_homography();

    HomogeneousMatrix matrix_;
};

/// @}

// Implementation ======================================================================================================

template <class From, class To>
constexpr typename Projective<From, To>::HomogeneousMatrix Projective<From, To>::identity_homography() {
    HomogeneousMatrix result;
    for (std::size_t i = 0; i < to_dimension + 1 && i < from_dimension + 1; ++i) {
        result(i, i) = Scalar{1};
    }
    return result;
}

template <class From, class To>
Point<To> Projective<From, To>::operator()(const Point<From>& point, Tag<Point<To>>) const {
    return Point<To>{detail::from_homogeneous(matrix_ * detail::to_homogeneous(point.to_vec()))};
}

template <class From, class To>
Line<To> Projective<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    // Two distinct points determine the image line, because the transform
    // cannot bend it. `line_through` rejects the degenerate case where both
    // points collapse onto one.
    const Point<From> anchor = closest_point_to_origin(line);
    const Point<From> ahead = anchor + dir_of(line) * Scalar{1};
    return line_through((*this)(anchor), (*this)(ahead));
}

template <class From, class To>
Projective<To, From> Projective<From, To>::inverse() const
    requires(from_dimension == to_dimension)
{
    return Projective<To, From>{spatia::inverse(matrix_)};
}

template <class From, class To>
Plane<To> Projective<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    // A plane is a homogeneous covector [n, -offset].
    const auto n = to_vector(plane.normal());
    const auto coefficients = transposed(spatia::inverse(matrix_)) * Vec<4>{n[0], n[1], n[2], -plane.offset()};
    const Vec<3> normal{coefficients[0], coefficients[1], coefficients[2]};
    const Scalar length = norm(normal);
    if (!(length > 0)) {
        throw std::domain_error("Projective transform maps this plane to infinity");
    }
    return {dir_of(Vector<To>{normal}), -coefficients[3] / length};
}

}  // namespace spatia
