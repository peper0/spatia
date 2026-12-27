#pragma once

#include "spatia/algebra/matrix.hpp"
#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/detail/unchecked.hpp"
#include "spatia/transforms/inverse.hpp"

namespace spatia {

/// @addtogroup transforms
/// @{

/// A rigid motion consisting of a rotation followed by a translation.
/// The offset runs from the destination origin to the source origin in destination coordinates.
/// A reflection is not a rigid motion. Use @ref spatia::Reflection "Reflection" or
/// @ref spatia::Similarity "Similarity" to change handedness.
///
/// In homogeneous coordinates, a point has final component 1. A displacement has final component 0,
/// so the offset affects only points.
///
/// @par 2D
/// The angle @f$\theta@f$ runs from the destination X axis to the source X axis. Write @f$c=\cos\theta@f$ and
/// @f$s=\sin\theta@f$. The last column is the source origin in the destination frame.
/// @f[
/// \begin{pmatrix}x'\\y'\\1\end{pmatrix}=
/// \begin{pmatrix}c&-s&t_x\\[2pt]
/// s&c&t_y\\[2pt]
/// 0&0&1\end{pmatrix}
/// \begin{pmatrix}x\\y\\1\end{pmatrix}.
/// @f]
///
/// @par 3D
/// The same rule applies in three dimensions. The entries @f$r_{ij}@f$ are those of the
/// @ref spatia::Rotation "rotation matrix".
/// @f[
/// \begin{pmatrix}x'\\y'\\z'\\1\end{pmatrix}=
/// \begin{pmatrix}r_{00}&r_{01}&r_{02}&t_x\\[2pt]
/// r_{10}&r_{11}&r_{12}&t_y\\[2pt]
/// r_{20}&r_{21}&r_{22}&t_z\\[2pt]
/// 0&0&0&1\end{pmatrix}
/// \begin{pmatrix}x\\y\\z\\1\end{pmatrix}.
/// @f]
///
/// @par Example
/// @snippet{trimleft} examples.cpp rigid
///
/// @par Related functions
/// - Create with @ref spatia::make_rigid "make_rigid", @ref spatia::to_rigid "to_rigid" or
///   @ref spatia::as_rigid "as_rigid".
/// - Convert with @ref spatia::to_similarity "to_similarity", @ref spatia::to_affine "to_affine" and
///   @ref spatia::to_projective "to_projective".
/// - Narrow to a pure rotation or translation with @ref spatia::as_rotation "as_rotation" and
///   @ref spatia::as_translation "as_translation".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::to_bidirectional "to_bidirectional".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
template <class From, class To>
class Rigid {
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
                      TransformSpec<Line<To>, Dir<From>>, If<dimension == 3, TransformSpec<Plane<To>, Plane<From>>>>;

    /// Use identity rotation and coincident origins.
    constexpr Rigid() : rotation_(identity_matrix<dimension>()) {}
    /// Low-level, prefer @ref spatia::make_rigid "make_rigid" unless you already have a rotation matrix.
    ///
    /// Supply a proper rotation and the source origin in the destination frame. The matrix must meet the same
    /// requirements as in @ref spatia::Rotation "Rotation".
    /// These functions are usually a better choice.
    /// - @ref spatia::make_rigid "make_rigid" takes the source origin and an angle in 2D, a quaternion or Euler angles.
    /// - @ref spatia::to_rigid "to_rigid" converts a rotation or a translation.
    /// - @ref spatia::as_rigid "as_rigid" converts an affine transform.
    ///
    /// Combine a separate rotation and translation with `|` or `*`.
    /// @throws std::invalid_argument If the matrix is not a proper rotation or a coordinate is non-finite.
    constexpr Rigid(Matrix<dimension, dimension> rotation, Point<To> origin_of_from_in_to)
        : Rigid(detail::Unchecked{},
                assure<invariant::special_orthogonal>(
                    rotation, "matrix", "Cannot create a Rigid (nearest_rotation_matrix fits inexact data)"),
                origin_of_from_in_to) {}

    /// Return the matrix applied to displacements.
    constexpr const Matrix<dimension, dimension>& rotation() const noexcept { return rotation_; }
    /// Return the image of the source origin.
    constexpr const Point<To>& origin_of_from_in_to() const noexcept { return origin_of_from_in_to_; }

    /// Rotate the position vector and add the mapped source origin.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return origin_of_from_in_to_ + (*this)(point - Point<From>{});
    }
    /// Rotate the displacement without translating it.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{rotation_ * vector.to_vec()};
    }
    /// Rotate the unit direction independently of the origin.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return dir_of((*this)(to_vector(direction)));
    }
    /// Express the directed line in the destination frame, preserving its orientation.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Express the plane in the destination frame, preserving its positive side.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Find the sight line through the source origin in the destination frame.
    /// Pass a line tag to request the entire line. Without the tag the result is a direction.
    ///
    /// For a body pose, the forward axis passes through the body origin even when the body is translated.
    /// @snippet{trimleft} examples.cpp sightline
    Line<To> operator()(const Dir<From>& direction, Tag<Line<To>>) const;

    /// Recover the pose of the destination frame in the source frame.
    /// The reverse offset is the negated forward offset expressed in the source frame.
    constexpr Rigid<To, From> inverse() const;

   private:
    /// @cond
    friend struct detail::Unchecked;
    /// @endcond
    constexpr Rigid(detail::Unchecked,
                    const Constrained<Matrix<dimension, dimension>, invariant::special_orthogonal>& rotation,
                    const Point<To>& origin_of_from_in_to)
        : rotation_(rotation), origin_of_from_in_to_(origin_of_from_in_to) {
        validate(origin_of_from_in_to_.to_vec());
    }

    Constrained<Matrix<dimension, dimension>, invariant::special_orthogonal> rotation_;
    Point<To> origin_of_from_in_to_;
};

/// @}

/// @addtogroup transforms
/// @{

/// A rigid motion and its inverse between two coordinate frames.
///
/// The reverse map subtracts the translation before rotating back.
/// Its offset is @f$u=-R^{\mathsf T}t@f$.
///
/// @par 2D
/// Write @f$c=\cos\theta@f$ and @f$s=\sin\theta@f$.
/// @f[
/// H_{A\to B}=\begin{pmatrix}c&-s&t_x\\[2pt]
/// s&c&t_y\\[2pt]
/// 0&0&1\end{pmatrix},\qquad
/// H_{B\to A}=\begin{pmatrix}c&s&u_x\\[2pt]
/// -s&c&u_y\\[2pt]
/// 0&0&1\end{pmatrix}.
/// @f]
///
/// @par 3D
/// @f[
/// H_{A\to B}=\begin{pmatrix}r_{00}&r_{01}&r_{02}&t_x\\[2pt]
/// r_{10}&r_{11}&r_{12}&t_y\\[2pt]
/// r_{20}&r_{21}&r_{22}&t_z\\[2pt]
/// 0&0&0&1\end{pmatrix},\qquad
/// H_{B\to A}=\begin{pmatrix}r_{00}&r_{10}&r_{20}&u_x\\[2pt]
/// r_{01}&r_{11}&r_{21}&u_y\\[2pt]
/// r_{02}&r_{12}&r_{22}&u_z\\[2pt]
/// 0&0&0&1\end{pmatrix}.
/// @f]
///
/// @par Related functions
/// - Create with @ref spatia::make_rigid "make_rigid" followed by
///   @ref spatia::to_bidirectional "to_bidirectional".
/// - Swap the frames with @ref spatia::inverse "inverse".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
/// @see @ref spatia::Rigid for the forward mapping.
template <class A, class B>
class BiRigid : public Rigid<A, B>, public Rigid<B, A> {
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
                      TransformSpec<Line<A>, Line<B>>, TransformSpec<Line<B>, Dir<A>>, TransformSpec<Line<A>, Dir<B>>,
                      If<dimension == 3, TransformSpec<Plane<B>, Plane<A>>>,
                      If<dimension == 3, TransformSpec<Plane<A>, Plane<B>>>>;

    /// Map coincident frames with aligned axes in both directions.
    constexpr BiRigid() : BiRigid(Rigid<A, B>{}) {}
    /// Low-level, prefer @ref spatia::make_rigid "make_rigid" with @ref spatia::to_bidirectional "to_bidirectional".
    ///
    /// Supply a proper rotation from A to B and the A origin in B. The reverse motion follows from them.
    /// @throws std::invalid_argument If the matrix is not a proper rotation or a coordinate is non-finite.
    constexpr BiRigid(Matrix<dimension, dimension> rotation, Point<B> origin_of_a_in_b)
        : BiRigid(Rigid<A, B>{rotation, origin_of_a_in_b}) {}

    /// Make the given mapping available in both directions.
    constexpr BiRigid(Rigid<A, B> forward) : Rigid<A, B>(forward), Rigid<B, A>(forward.inverse()) {}

    using Rigid<A, B>::operator();
    using Rigid<B, A>::operator();
    using Rigid<A, B>::rotation;
    using Rigid<A, B>::origin_of_from_in_to;

    /// Exchange the forward and reverse mappings while retaining both directions.
    constexpr BiRigid<B, A> inverse() const { return BiRigid<B, A>{static_cast<const Rigid<B, A>&>(*this)}; }
};

/// @}

// Implementation ======================================================================================================

template <class From, class To>
Line<To> Rigid<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(closest_point_to_origin(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Line<To> Rigid<From, To>::operator()(const Dir<From>& direction, Tag<Line<To>>) const {
    return line_through(origin_of_from_in_to_, (*this)(direction));
}

template <class From, class To>
constexpr Rigid<To, From> Rigid<From, To>::inverse() const {
    const auto inverse_rotation = transposed(rotation_);
    return detail::Unchecked::construct<Rigid<To, From>>(
        inverse_rotation, Point<From>{inverse_rotation * (-origin_of_from_in_to_.to_vec())});
}

template <class From, class To>
Plane<To> Rigid<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    return plane_through((*this)(closest_point_to_origin(plane)), (*this)(plane.normal()));
}

}  // namespace spatia
