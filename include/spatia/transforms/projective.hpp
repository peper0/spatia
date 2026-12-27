#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "spatia/algebra/matrix.hpp"
#include "spatia/algebra/matrix_utils.hpp"
#include "spatia/algebra/validation.hpp"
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
/// - Create from another transformation with @ref spatia::projective "projective".
/// - Read the homogeneous matrix with @ref spatia::to_matrix(const Projective<From, To>&) "to_matrix".
/// - Reverse a mapping between frames of equal dimension with @ref spatia::inverse "inverse" and
///   @ref spatia::bidirectional "bidirectional".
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
    /// To convert another transformation, use @ref spatia::projective "projective" instead.
    /// @throws std::invalid_argument If an entry is non-finite.
    constexpr explicit Projective(HomogeneousMatrix matrix) : matrix_(matrix) { validate(matrix_); }

    /// Find the finite image of a point. The output weight may be positive or negative.
    /// @throws std::invalid_argument If the weight is non-finite or its magnitude is at most machine epsilon.
    Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const;

    /// Find the finite image of a line, oriented along the projected motion in its input direction.
    /// @throws std::invalid_argument If the line maps to infinity or collapses to a point.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Find the image plane with coefficients given by the inverse transpose.
    /// The first three transformed coefficients set the normal direction. Negating the entire
    /// homography reverses both the normal and offset while preserving the plane as a set.
    /// @throws std::invalid_argument If the matrix is singular or the plane maps to infinity.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Reverse a projective mapping between frames of equal dimension.
    /// A singular matrix throws std::invalid_argument.
    Projective<To, From> inverse() const
        requires(from_dimension == to_dimension);

   private:
    static constexpr HomogeneousMatrix identity_homography();

    HomogeneousMatrix matrix_;

    template <class A, class B>
    friend constexpr Matrix<dimension_v<B> + 1, dimension_v<A> + 1> to_matrix(const Projective<A, B>&) noexcept;
};

/// @}

/// @addtogroup transforms
/// @{

/// An invertible projective mapping between frames of equal dimension, available in both directions.
///
/// The reverse mapping uses the inverse homogeneous matrix. Construction throws std::invalid_argument if the
/// matrix is singular up to rounding. The test is independent of the overall scale of the homogeneous matrix.
/// Even an invertible mapping sends the points with zero homogeneous weight to infinity, and mapping
/// such a point throws std::invalid_argument.
///
/// For a projection from 3D to 2D use @ref spatia::BiPerspectiveProjection "BiPerspectiveProjection", whose reverse
/// recovers a direction.
///
/// @par Example
/// @snippet{trimleft} examples.cpp biprojective
///
/// @par Related functions
/// - Create with @ref spatia::projective "projective" followed by
///   @ref spatia::bidirectional "bidirectional".
/// - Read the forward homogeneous matrix with @ref spatia::to_matrix(const BiProjective<A, B>&) "to_matrix".
/// - Swap the frames with @ref spatia::inverse "inverse".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
/// @see @ref spatia::Projective for the forward mapping.
template <class A, class B>
class BiProjective : public Projective<A, B>, public Projective<B, A> {
    static_assert(dimension_v<A> == dimension_v<B>, "Only a mapping between frames of equal dimension is invertible");

   public:
    /// Number of spatial dimensions shared by both frames.
    static constexpr std::size_t dimension = dimension_v<A>;
    /// Input frame of the forward mapping.
    using FromSystem = A;
    /// Output frame of the forward mapping.
    using ToSystem = B;
    /// Matrix acting on column vectors with a trailing homogeneous weight.
    using HomogeneousMatrix = typename Projective<A, B>::HomogeneousMatrix;
    /// Conversion edges available to the transform graph.
    using Transformations = TransformList<TransformSpec<Point<B>, Point<A>>, TransformSpec<Point<A>, Point<B>>,
                                          TransformSpec<Line<B>, Line<A>>, TransformSpec<Line<A>, Line<B>>,
                                          If<dimension == 3, TransformSpec<Plane<B>, Plane<A>>>,
                                          If<dimension == 3, TransformSpec<Plane<A>, Plane<B>>>>;

    /// Map coincident frames with aligned axes in both directions.
    constexpr BiProjective() = default;
    /// Build both mappings from an invertible homogeneous matrix from A to B.
    /// A singular matrix throws std::invalid_argument.
    explicit BiProjective(HomogeneousMatrix matrix) : BiProjective(Projective<A, B>{matrix}) {}
    /// Make the given mapping available in both directions. A singular matrix throws std::invalid_argument.
    BiProjective(Projective<A, B> forward) : Projective<A, B>(forward), Projective<B, A>(forward.inverse()) {}

    using Projective<A, B>::operator();
    using Projective<B, A>::operator();

    /// Exchange the forward and reverse mappings while retaining both directions.
    BiProjective<B, A> inverse() const { return BiProjective<B, A>{static_cast<const Projective<B, A>&>(*this)}; }
};

/// @name Exporting a homogeneous matrix (to_matrix)
/// Return the matrix acting on homogeneous column vectors. Its overall scale has no effect on the mapping.
/// For a BiProjective this is the forward mapping, from A to B.
/// @{
template <class From, class To>
constexpr Matrix<dimension_v<To> + 1, dimension_v<From> + 1> to_matrix(const Projective<From, To>& transform) noexcept;

template <class A, class B>
constexpr Matrix<dimension_v<B> + 1, dimension_v<A> + 1> to_matrix(const BiProjective<A, B>& transform) noexcept;
/// @}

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
    const auto anchor = matrix_ * detail::to_homogeneous(origin_projection_on(line).to_vec());
    const auto direction = matrix_ * detail::to_homogeneous(to_vector(dir_of(line)).to_vec(), Scalar{});
    const Scalar anchor_weight = anchor[to_dimension];
    const Scalar direction_weight = direction[to_dimension];
    // Either image with a nonzero weight gives a point on the output line.
    const auto& finite = std::abs(anchor_weight) >= std::abs(direction_weight) ? anchor : direction;
    const Scalar finite_weight = finite[to_dimension];
    const Scalar weight_scale = std::abs(finite_weight);
    if (!satisfies<invariant::positive>(weight_scale)) {
        throw std::invalid_argument("Projective transform maps this line to infinity");
    }

    // The projected derivative has a positive squared denominator. Scale the
    // weights before taking its numerator to avoid squaring the homography's scale.
    const Scalar anchor_factor = anchor_weight / weight_scale;
    const Scalar direction_factor = direction_weight / weight_scale;
    Vec<to_dimension> point;
    Vec<to_dimension> tangent;
    Scalar tangent_scale{};
    for (std::size_t i = 0; i < to_dimension; ++i) {
        point[i] = finite[i] / finite_weight;
        tangent[i] = anchor_factor * direction[i] - direction_factor * anchor[i];
        tangent_scale = std::max(tangent_scale, std::abs(tangent[i]));
    }
    if (!satisfies<invariant::positive>(tangent_scale)) {
        throw std::invalid_argument("Projective transform collapses this line to a point");
    }
    return line_through(Point<To>{point}, dir_of(Vector<To>{tangent / tangent_scale}));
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
    if (!satisfies<invariant::positive>(length)) {
        throw std::invalid_argument("Projective transform maps this plane to infinity");
    }
    return spatia::plane(dir_of(Vector<To>{normal}), -coefficients[3] / length);
}

template <class From, class To>
constexpr Matrix<dimension_v<To> + 1, dimension_v<From> + 1> to_matrix(const Projective<From, To>& transform) noexcept {
    return transform.matrix_;
}

template <class A, class B>
constexpr Matrix<dimension_v<B> + 1, dimension_v<A> + 1> to_matrix(const BiProjective<A, B>& transform) noexcept {
    return to_matrix(static_cast<const Projective<A, B>&>(transform));
}

}  // namespace spatia
