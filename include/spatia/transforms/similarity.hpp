#pragma once

#include "spatia/algebra/matrix.hpp"
#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/detail/unchecked.hpp"
#include "spatia/transforms/inverse.hpp"
#include "spatia/transforms/scaling.hpp"

namespace spatia {

/// @addtogroup transforms
/// @{

/// A uniform scale and an orthogonal map followed by a translation.
///
/// Use it to convert between maps with different units, orientations and origins. It multiplies every distance by
/// the scale @f$s@f$ and preserves angles.
/// @f[
/// x_{\mathrm{To}}=s\,Q\,x_{\mathrm{From}}+t,\qquad s>0,\quad Q^{\mathsf T}Q=I.
/// @f]
///
/// The orthogonal matrix @f$Q@f$ is a rotation, or a rotation combined with a reflection when the frames have opposite
/// handedness. @ref spatia::Similarity::reverses_orientation "reverses_orientation" tells them apart.
/// The scale must be positive and finite, so a similarity is always invertible.
///
/// @par Example
/// @snippet{trimleft} examples.cpp similarity
///
/// @par Opposite handedness
/// Compose with a @ref spatia::Reflection "Reflection" to connect an image whose Y axis points down with a map whose
/// Y axis points up.
/// @snippet{trimleft} examples.cpp similarity_reversed
///
/// @par Related functions
/// - Create with @ref spatia::make_similarity "make_similarity", @ref spatia::to_similarity "to_similarity" or
///   @ref spatia::as_similarity "as_similarity".
/// - Convert with @ref spatia::to_affine "to_affine" and @ref spatia::to_projective "to_projective".
/// - Narrow to a rigid motion with @ref spatia::as_rigid "as_rigid".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::to_bidirectional "to_bidirectional".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
template <class From, class To>
class Similarity {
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

    /// Use equal units, aligned axes and coincident origins.
    constexpr Similarity() : orthogonal_(identity_matrix<dimension>()) {}
    /// Low-level, prefer @ref spatia::make_similarity "make_similarity" unless you already have an orthogonal matrix.
    ///
    /// Supply the source origin in the destination frame, an orthogonal matrix and a positive scale.
    /// The matrix can include a reflection.
    /// @throws std::invalid_argument If the matrix is not orthogonal, the scale is nonpositive or an input is
    /// non-finite.
    constexpr Similarity(Point<To> origin_of_from_in_to, Matrix<dimension, dimension> orthogonal, Scalar scale)
        : Similarity(detail::Unchecked{}, origin_of_from_in_to,
                     assure<invariant::orthogonal>(orthogonal, "matrix", "Cannot create a Similarity"), scale) {}

    /// Return the image of the source origin.
    constexpr const Point<To>& origin_of_from_in_to() const noexcept { return origin_of_from_in_to_; }
    /// Return the orthogonal matrix applied to directions, without the scale.
    constexpr const Matrix<dimension, dimension>& orthogonal() const noexcept { return orthogonal_; }
    /// Return the length of one source unit in destination units.
    constexpr Scalar scale() const noexcept { return scale_; }
    /// Tell whether the map includes a reflection, so that the frames have opposite handedness.
    constexpr bool reverses_orientation() const { return detail::determinant(orthogonal_) < Scalar{}; }

    /// Transform the position vector and add the mapped source origin.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return origin_of_from_in_to_ + (*this)(point - Point<From>{});
    }
    /// Scale and turn the displacement, independent of the offset.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{orthogonal_ * vector.to_vec() * scale_};
    }
    /// Turn the unit direction, independent of the scale and offset.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return dir_of(Vector<To>{orthogonal_ * to_vector(direction).to_vec()});
    }
    /// Find the image of the directed line.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Map the plane, preserving its positive side.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Undo the translation, orthogonal map and scale.
    /// Throws std::invalid_argument if the reciprocal of the scale overflows.
    constexpr Similarity<To, From> inverse() const;

   private:
    /// @cond
    friend struct detail::Unchecked;
    /// @endcond
    constexpr Similarity(detail::Unchecked, const Point<To>& origin_of_from_in_to,
                         const Constrained<Matrix<dimension, dimension>, invariant::orthogonal>& orthogonal,
                         Scalar scale)
        : origin_of_from_in_to_(origin_of_from_in_to), orthogonal_(orthogonal), scale_(detail::positive_scale(scale)) {
        validate(origin_of_from_in_to_.to_vec());
    }

    Point<To> origin_of_from_in_to_;
    Constrained<Matrix<dimension, dimension>, invariant::orthogonal> orthogonal_;
    detail::ScaleFactor scale_{1};
};

/// @}

/// @addtogroup transforms
/// @{

/// A similarity and its inverse between two coordinate frames.
///
/// The reverse map subtracts the translation before undoing the orthogonal map and the scale.
/// @f[
/// x_B=s\,Q\,x_A+t,\qquad x_A=s^{-1}Q^{\mathsf T}(x_B-t).
/// @f]
///
/// @par Related functions
/// - Create with @ref spatia::make_similarity "make_similarity" followed by
///   @ref spatia::to_bidirectional "to_bidirectional".
/// - Swap the frames with @ref spatia::inverse "inverse".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
/// @see @ref spatia::Similarity for the forward mapping.
template <class A, class B>
class BiSimilarity : public Similarity<A, B>, public Similarity<B, A> {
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

    /// Use equal units, aligned axes and coincident origins.
    constexpr BiSimilarity() = default;
    /// Low-level, prefer @ref spatia::make_similarity "make_similarity" with
    /// @ref spatia::to_bidirectional "to_bidirectional".
    ///
    /// Supply the A origin in B, an orthogonal matrix from A to B and the length of one unit of A in units of B.
    /// @throws std::invalid_argument If the matrix is not orthogonal, the scale is nonpositive or an input is
    /// non-finite.
    constexpr BiSimilarity(Point<B> origin_of_a_in_b, Matrix<dimension, dimension> orthogonal, Scalar scale)
        : BiSimilarity(Similarity<A, B>{origin_of_a_in_b, orthogonal, scale}) {}
    /// Make the given mapping available in both directions.
    constexpr BiSimilarity(Similarity<A, B> forward) : Similarity<A, B>(forward), Similarity<B, A>(forward.inverse()) {}

    using Similarity<A, B>::operator();
    using Similarity<B, A>::operator();
    using Similarity<A, B>::origin_of_from_in_to;
    using Similarity<A, B>::orthogonal;
    using Similarity<A, B>::scale;
    using Similarity<A, B>::reverses_orientation;

    /// Exchange the forward and reverse mappings while retaining both directions.
    constexpr BiSimilarity<B, A> inverse() const {
        return BiSimilarity<B, A>{static_cast<const Similarity<B, A>&>(*this)};
    }
};

/// @}

// Implementation ======================================================================================================

template <class From, class To>
Line<To> Similarity<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(closest_point_to_origin(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Plane<To> Similarity<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    // The inverse transpose of sQ is Q / s, so normals transform like directions.
    return plane_through((*this)(closest_point_to_origin(plane)), (*this)(plane.normal()));
}

template <class From, class To>
constexpr Similarity<To, From> Similarity<From, To>::inverse() const {
    const auto reverse = transposed(orthogonal_);
    const Scalar reverse_scale = Scalar{1} / scale_;
    return detail::Unchecked::construct<Similarity<To, From>>(
        Point<From>{reverse * (-origin_of_from_in_to_.to_vec()) * reverse_scale}, reverse, reverse_scale);
}

}  // namespace spatia
