#pragma once

#include "spatia/algebra/matrix.hpp"
#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"
#include "spatia/transforms/unbound.hpp"

namespace spatia {

/// @addtogroup transforms
/// @{

/// A linear map followed by a translation.
///
/// The matrix @f$A@f$ describes the linear part. The offset @f$t@f$ is expressed in the destination frame.
/// A negative scale reverses the corresponding axis. Directions follow the linear map and are
/// renormalized. Plane normals follow its inverse transpose, preserving the positive half-space.
///
/// In homogeneous coordinates, a point has final component 1. A displacement has final component 0,
/// so the offset affects only points.
///
/// @par 2D
/// The last column is the offset in the destination frame.
/// @f[
/// \begin{pmatrix}x'\\y'\\1\end{pmatrix}=
/// \begin{pmatrix}a_{00}&a_{01}&t_x\\[2pt]
/// a_{10}&a_{11}&t_y\\[2pt]
/// 0&0&1\end{pmatrix}
/// \begin{pmatrix}x\\y\\1\end{pmatrix}.
/// @f]
///
/// @par 3D
/// The same rule applies in three dimensions. The entries @f$a_{ij}@f$ describe the linear map.
/// @f[
/// \begin{pmatrix}x'\\y'\\z'\\1\end{pmatrix}=
/// \begin{pmatrix}a_{00}&a_{01}&a_{02}&t_x\\[2pt]
/// a_{10}&a_{11}&a_{12}&t_y\\[2pt]
/// a_{20}&a_{21}&a_{22}&t_z\\[2pt]
/// 0&0&0&1\end{pmatrix}
/// \begin{pmatrix}x\\y\\z\\1\end{pmatrix}.
/// @f]
///
/// @par Example
/// @snippet{trimleft} examples.cpp affine
///
/// @par Related functions
/// - Create from an origin and a matrix or from another transformation with @ref spatia::affine "affine".
/// - Create from a factor for each axis with @ref spatia::axis_scaling "axis_scaling".
/// - Convert with @ref spatia::projective "projective".
/// - Narrow to a special case with @ref spatia::as_similarity "as_similarity", @ref spatia::as_rigid "as_rigid",
///   @ref spatia::as_rotation "as_rotation" and @ref spatia::as_translation "as_translation".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::bidirectional "bidirectional".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
template <class From, class To>
class Affine {
    static_assert(dimension_v<From> == dimension_v<To>);
    static_assert(dimension_v<From> == 2 || dimension_v<From> == 3);

   public:
    /// Number of spatial dimensions shared by both frames.
    static constexpr std::size_t dimension = dimension_v<From>;
    /// Input frame of the forward mapping.
    using FromSystem = From;
    /// Output frame of the forward mapping.
    using ToSystem = To;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Point<To>, Point<From>>, TransformSpec<Vector<To>, Vector<From>>,
                      TransformSpec<Dir<To>, Dir<From>>, TransformSpec<Line<To>, Line<From>>,
                      If<dimension == 3, TransformSpec<Plane<To>, Plane<From>>>>;

    /// Use the identity linear map and zero offset.
    constexpr Affine() : linear_(identity_matrix<dimension>()) {}

    /// Return the linear part, excluding the offset.
    constexpr const Matrix<dimension, dimension>& linear() const noexcept { return linear_; }
    /// Return the offset added after the linear map.
    constexpr const Vector<To>& translation() const noexcept { return translation_; }

    /// Find the position of a source point in the destination frame.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return Point<To>{linear_ * point.to_vec()} + translation_;
    }
    /// Express the displacement in the destination frame, independent of the offset.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{linear_ * vector.to_vec()};
    }
    /// Find the unit direction of the transformed ray. Throws std::invalid_argument if the matrix collapses it to zero.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return dir_of((*this)(to_vector(direction)));
    }
    /// Find the image of the directed line. A line collapsed to a point throws std::invalid_argument.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Map the plane and preserve its positive side. A singular linear part throws std::invalid_argument.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Undo the translation and linear map. A singular linear part throws std::invalid_argument.
    Affine<To, From> inverse() const;

   private:
    template <class, class>
    friend class Affine;

    template <class A, class B>
    friend constexpr Affine<A, B> affine(const Point<B>&, const Matrix<dimension_v<A>, dimension_v<A>>&);

    constexpr Affine(const Matrix<dimension, dimension>& linear, const Vector<To>& translation)
        : linear_(linear), translation_(translation) {
        validate(linear_);
        validate(translation_.to_vec());
    }

    Matrix<dimension, dimension> linear_;
    Vector<To> translation_;
};

/// Place the source origin in the destination frame and map displacements from it by the linear matrix.
/// The columns are the images of the source unit vectors.
/// @throws std::invalid_argument If a coefficient or an origin coordinate is non-finite.
/// @snippet{trimleft} examples.cpp affine
template <class From, class To>
constexpr Affine<From, To> affine(const Point<To>& origin_of_from_in_to,
                                  const Matrix<dimension_v<From>, dimension_v<From>>& linear);

/// @name Scaling each axis separately (axis_scaling)
/// Scale each axis by its own factor about the shared origin.
///
/// A negative factor reverses its axis. A zero factor flattens it, and the map then has no inverse. Such a map still
/// transforms points and displacements. It throws std::invalid_argument for a plane, for its inverse and
/// for a direction or a line that collapses.
///
/// Use @ref spatia::scaling "scaling" for equal factors. It preserves angles and stays a
/// @ref spatia::Similarity "Similarity" when composed with a rotation.
/// @throws std::invalid_argument If a factor is non-finite.
/// @snippet{trimleft} examples.cpp axis_scaling
/// @{
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
constexpr Affine<From, To> axis_scaling(Scalar x, Scalar y);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
constexpr Affine<From, To> axis_scaling(Scalar x, Scalar y, Scalar z);
/// @}

/// @name Scaling each axis between unnamed frames (axis_scaling)
/// Leave out both frames to build one step of a longer chain. The arguments have the same meaning.
/// @see @ref spatia::Unbound "Unbound"
/// @{
constexpr Affine<Unbound<2>, Unbound<2>> axis_scaling(Scalar x, Scalar y);

constexpr Affine<Unbound<3>, Unbound<3>> axis_scaling(Scalar x, Scalar y, Scalar z);
/// @}

/// @}

/// @addtogroup transforms
/// @{

/// An invertible affine mapping between two frames, available in both directions.
///
/// Let @f$a_{ij}@f$ be the entries of the forward linear map and @f$b_{ij}@f$ those of its inverse.
/// The reverse offset is @f$u=-A^{-1}t@f$.
///
/// @par 2D
/// @f[
/// H_{A\to B}=\begin{pmatrix}a_{00}&a_{01}&t_x\\[2pt]
/// a_{10}&a_{11}&t_y\\[2pt]
/// 0&0&1\end{pmatrix},\qquad
/// H_{B\to A}=\begin{pmatrix}b_{00}&b_{01}&u_x\\[2pt]
/// b_{10}&b_{11}&u_y\\[2pt]
/// 0&0&1\end{pmatrix}.
/// @f]
///
/// @par 3D
/// @f[
/// H_{A\to B}=\begin{pmatrix}a_{00}&a_{01}&a_{02}&t_x\\[2pt]
/// a_{10}&a_{11}&a_{12}&t_y\\[2pt]
/// a_{20}&a_{21}&a_{22}&t_z\\[2pt]
/// 0&0&0&1\end{pmatrix},\qquad
/// H_{B\to A}=\begin{pmatrix}b_{00}&b_{01}&b_{02}&u_x\\[2pt]
/// b_{10}&b_{11}&b_{12}&u_y\\[2pt]
/// b_{20}&b_{21}&b_{22}&u_z\\[2pt]
/// 0&0&0&1\end{pmatrix}.
/// @f]
///
/// @par Related functions
/// - Create with @ref spatia::bidirectional "bidirectional".
/// - Swap the frames with @ref spatia::inverse "inverse".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
/// @see @ref spatia::Affine for the forward mapping.
template <class A, class B>
class BiAffine : public Affine<A, B>, public Affine<B, A> {
   public:
    /// Number of spatial dimensions shared by both frames.
    static constexpr std::size_t dimension = dimension_v<A>;
    /// Input frame of the forward mapping.
    using FromSystem = A;
    /// Output frame of the forward mapping.
    using ToSystem = B;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Point<B>, Point<A>>, TransformSpec<Point<A>, Point<B>>,
                      TransformSpec<Vector<B>, Vector<A>>, TransformSpec<Vector<A>, Vector<B>>,
                      TransformSpec<Dir<B>, Dir<A>>, TransformSpec<Dir<A>, Dir<B>>, TransformSpec<Line<B>, Line<A>>,
                      TransformSpec<Line<A>, Line<B>>, If<dimension == 3, TransformSpec<Plane<B>, Plane<A>>>,
                      If<dimension == 3, TransformSpec<Plane<A>, Plane<B>>>>;

    /// Map coincident frames with aligned axes in both directions.
    BiAffine() : BiAffine(Affine<A, B>{}) {}
    /// Make the given mapping available in both directions.
    BiAffine(Affine<A, B> forward) : Affine<A, B>(forward), Affine<B, A>(forward.inverse()) {}

    using Affine<A, B>::operator();
    using Affine<B, A>::operator();
    using Affine<A, B>::linear;
    using Affine<A, B>::translation;

    /// Exchange the forward and reverse mappings while retaining both directions.
    BiAffine<B, A> inverse() const { return BiAffine<B, A>{static_cast<const Affine<B, A>&>(*this)}; }
};

/// @}

// Implementation ======================================================================================================

template <class From, class To>
constexpr Affine<From, To> affine(const Point<To>& origin_of_from_in_to,
                                  const Matrix<dimension_v<From>, dimension_v<From>>& linear) {
    return Affine<From, To>(linear, origin_of_from_in_to - Point<To>{});
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
constexpr Affine<From, To> axis_scaling(Scalar x, Scalar y) {
    return affine<From>(Point<To>{}, Matrix<2, 2>{x, 0, 0, y});
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
constexpr Affine<From, To> axis_scaling(Scalar x, Scalar y, Scalar z) {
    return affine<From>(Point<To>{}, Matrix<3, 3>{x, 0, 0, 0, y, 0, 0, 0, z});
}

constexpr Affine<Unbound<2>, Unbound<2>> axis_scaling(Scalar x, Scalar y) {
    return axis_scaling<Unbound<2>, Unbound<2>>(x, y);
}

constexpr Affine<Unbound<3>, Unbound<3>> axis_scaling(Scalar x, Scalar y, Scalar z) {
    return axis_scaling<Unbound<3>, Unbound<3>>(x, y, z);
}

template <class From, class To>
Line<To> Affine<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(origin_projection_on(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Affine<To, From> Affine<From, To>::inverse() const {
    const auto inverse_linear = spatia::inverse(linear_);
    return Affine<To, From>(inverse_linear, Vector<From>{inverse_linear * (-translation_).to_vec()});
}

template <class From, class To>
Plane<To> Affine<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    // Normals transform by the inverse transpose, including under shear.
    const auto normal = transposed(spatia::inverse(linear_)) * to_vector(plane.normal()).to_vec();
    return plane_through((*this)(origin_projection_on(plane)), dir_of(Vector<To>{normal}));
}

}  // namespace spatia
