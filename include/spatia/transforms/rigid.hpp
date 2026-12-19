#pragma once

#include "spatia/algebra/matrix.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"
#include "spatia/transforms/rotation.hpp"
#include "spatia/transforms/translation.hpp"

namespace spatia {

/// Rotation followed by translation, mapping objects from `From` into `To` in
/// that direction only. Use `inverse()` for the opposite direction, or
/// `BiRigid` when a single object has to serve both directions.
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
    /// Set the rotation matrix and the position of the source origin in the destination frame.
    constexpr Rigid(Matrix<dimension, dimension> rotation, Point<To> from_origin_in_to)
        : rotation_(rotation), from_origin_in_to_(from_origin_in_to) {}

    /// Translate into the intermediate frame first, then rotate into the destination frame.
    template <class Tmp>
    constexpr Rigid(Rotation<Tmp, To> rotation, Translation<From, Tmp> translation)
        : Rigid(rotation.to_matrix(), rotation(translation(Point<From>{}))) {}

    /// Borrow the matrix applied to displacements.
    constexpr const Matrix<dimension, dimension>& rotation() const noexcept { return rotation_; }
    /// Borrow the image of the source origin.
    constexpr const Point<To>& from_origin_in_to() const noexcept { return from_origin_in_to_; }

    /// Rotate the position vector and add the mapped source origin.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return from_origin_in_to_ + (*this)(point - Point<From>{});
    }
    /// Rotate the displacement without translating it.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{rotation_ * vector.to_vec()};
    }
    /// Rotate the unit direction independently of the origin.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return Dir<To>::from_vector((*this)(to_vector(direction)));
    }
    /// Move a line anchor and rotate the line direction.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Move a plane anchor and rotate its unit normal.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Deliberately without a default tag: a direction already maps to a
    /// `Dir` by default, so turning it into the line through the transformed
    /// origin has to be requested explicitly.
    Line<To> operator()(const Dir<From>& direction, Tag<Line<To>>) const;

    /// Undo the translation followed by the rotation to map back into the source frame.
    constexpr Rigid<To, From> inverse() const;

   private:
    Matrix<dimension, dimension> rotation_;
    Point<To> from_origin_in_to_;
};

/// Rigid transform usable in both directions: it is a `Rigid<A, B>`
/// and a `Rigid<B, A>` at the same time, so the transform graph can
/// traverse it either way.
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
    /// Set the rotation from A to B and the location of the A origin in B, deriving the reverse motion.
    constexpr BiRigid(Matrix<dimension, dimension> rotation, Point<B> a_origin_in_b)
        : BiRigid(Rigid<A, B>{rotation, a_origin_in_b}) {}

    /// Compose translation then rotation and store both directions.
    template <class Tmp>
    constexpr BiRigid(Rotation<Tmp, B> rotation, Translation<A, Tmp> translation)
        : BiRigid(Rigid<A, B>{rotation, translation}) {}

    /// Store the forward mapping and compute its inverse.
    constexpr BiRigid(Rigid<A, B> forward) : Rigid<A, B>(forward), Rigid<B, A>(forward.inverse()) {}

    using Rigid<A, B>::operator();
    using Rigid<B, A>::operator();
    using Rigid<A, B>::rotation;
    using Rigid<A, B>::from_origin_in_to;

    /// Exchange the forward and reverse mappings while retaining both directions.
    constexpr BiRigid<B, A> inverse() const { return BiRigid<B, A>{static_cast<const Rigid<B, A>&>(*this)}; }
};

// Implementation ======================================================================================================

template <class From, class To>
Line<To> Rigid<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(closest_point_to_origin(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Line<To> Rigid<From, To>::operator()(const Dir<From>& direction, Tag<Line<To>>) const {
    return line_through(from_origin_in_to_, (*this)(direction));
}

template <class From, class To>
constexpr Rigid<To, From> Rigid<From, To>::inverse() const {
    const auto inverse_rotation = transposed(rotation_);
    return {inverse_rotation, Point<From>{inverse_rotation * (-from_origin_in_to_.to_vec())}};
}

template <class From, class To>
Plane<To> Rigid<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    return plane_through((*this)(closest_point_to_origin(plane)), (*this)(plane.normal()));
}

}  // namespace spatia
