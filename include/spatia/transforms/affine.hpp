#pragma once

#include "spatia/algebra/matrix.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"

namespace spatia {

/// General linear map plus translation, mapping objects from `From` into `To`
/// in that direction only. Use `inverse()` for the opposite direction, or
/// `BiAffine` when a single object has to serve both directions.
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
    /// Apply the linear matrix first, then add a displacement expressed in the destination frame.
    constexpr Affine(Matrix<dimension, dimension> linear, Vector<To> translation)
        : linear_(linear), translation_(translation) {}

    /// Borrow the linear part, excluding the offset.
    constexpr const Matrix<dimension, dimension>& linear() const noexcept { return linear_; }
    /// Borrow the offset added after the linear map.
    constexpr const Vector<To>& translation() const noexcept { return translation_; }

    /// Apply the matrix and then add the translation.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return Point<To>{linear_ * point.to_vec()} + translation_;
    }
    /// Apply only the linear part to the displacement.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{linear_ * vector.to_vec()};
    }
    /// Normalize the mapped direction. Throws std::invalid_argument if the matrix collapses it to zero.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return Dir<To>::from_vector((*this)(to_vector(direction)));
    }
    /// Map an anchor and the direction. A line collapsed to a point throws std::invalid_argument.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Map the normal by the inverse transpose. A singular linear part throws std::invalid_argument.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Undo the translation and linear map. A singular linear part throws std::invalid_argument.
    Affine<To, From> inverse() const;

   private:
    Matrix<dimension, dimension> linear_;
    Vector<To> translation_;
};

/// Affine transform usable in both directions: it is an
/// `Affine<A, B>` and an `Affine<B, A>` at the same time, so
/// the transform graph can traverse it either way. Construction inverts the
/// linear part eagerly, so it requires an invertible transform.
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
    /// Build both mappings from an invertible linear matrix and the offset in B.
    BiAffine(Matrix<dimension, dimension> linear, Vector<B> translation)
        : BiAffine(Affine<A, B>{linear, translation}) {}
    /// Store the forward mapping and compute its inverse.
    BiAffine(Affine<A, B> forward) : Affine<A, B>(forward), Affine<B, A>(forward.inverse()) {}

    using Affine<A, B>::operator();
    using Affine<B, A>::operator();
    using Affine<A, B>::linear;
    using Affine<A, B>::translation;

    /// Exchange the forward and reverse mappings while retaining both directions.
    BiAffine<B, A> inverse() const { return BiAffine<B, A>{static_cast<const Affine<B, A>&>(*this)}; }
};

// Implementation ======================================================================================================

template <class From, class To>
Line<To> Affine<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(closest_point_to_origin(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Affine<To, From> Affine<From, To>::inverse() const {
    const auto inverse_linear = spatia::inverse(linear_);
    return {inverse_linear, Vector<From>{inverse_linear * (-translation_).to_vec()}};
}

template <class From, class To>
Plane<To> Affine<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    // Normals transform by the inverse transpose, including under shear.
    const auto normal = transposed(spatia::inverse(linear_)) * to_vector(plane.normal()).to_vec();
    return plane_through((*this)(closest_point_to_origin(plane)), Dir<To>::from_vec(normal));
}

}  // namespace spatia
