#pragma once

#include <limits>
#include <stdexcept>

#include "spatia/algebra/matrix.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/transform_access.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"

namespace spatia {

/// @addtogroup transforms
/// @{

/// A mirror image across a line in 2D or a plane in 3D.
///
/// The mirror consists of the points satisfying @f$n\cdot x=d@f$ for the unit normal @f$n@f$ and offset @f$d@f$.
/// It need not pass through the origin. Points on the mirror have the same coordinates in both frames.
/// @f[
/// x'=x-2\,(n\cdot x-d)\,n.
/// @f]
///
/// A reflection preserves distances and reverses handedness. The same formula undoes it, so the inverse has the same
/// mirror and exchanges the frames.
///
/// @par Example
/// @snippet{trimleft} examples.cpp reflection
///
/// @par Related functions
/// - Create with @ref spatia::make_reflection "make_reflection".
/// - Convert with @ref spatia::to_similarity "to_similarity", @ref spatia::to_affine "to_affine" and
///   @ref spatia::to_projective "to_projective".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::to_bidirectional "to_bidirectional".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
template <class From, class To>
class Reflection {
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

    /// Return the unit normal of the mirror.
    constexpr const Dir<To>& normal() const noexcept { return normal_; }
    /// Return the signed distance of the mirror from the origin along the normal.
    constexpr Scalar offset() const noexcept { return offset_; }

    /// Find the mirror image of a point.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return Point<To>{reflected(point.to_vec(), offset_)};
    }
    /// Reverse the component of the displacement along the normal.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{reflected(vector.to_vec(), Scalar{})};
    }
    /// Reverse the component of the direction along the normal.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return dir_of((*this)(to_vector(direction)));
    }
    /// Find the mirror image of the directed line.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Find the mirror image of the plane. Points on its positive side stay on the positive side.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Reflect across the same mirror from the destination frame back to the source frame.
    Reflection<To, From> inverse() const {
        return detail::TransformAccess::make<Reflection<To, From>>(dir_of(Vector<From>{to_vector(normal_).to_vec()}),
                                                                   offset_);
    }

   private:
    friend struct detail::TransformAccess;

    constexpr Reflection(Dir<To> normal, Scalar offset) : normal_(normal), offset_(offset) {}

    constexpr Vec<dimension> reflected(const Vec<dimension>& coordinates, Scalar offset) const {
        const Vec<dimension> normal = to_vector(normal_).to_vec();
        return coordinates - normal * (Scalar{2} * (dot(normal, coordinates) - offset));
    }

    Dir<To> normal_;
    Scalar offset_;
};

/// @name Constructing a reflection (make_reflection)
/// Reflect across a line in 2D or a plane in 3D. Points on the mirror have the same coordinates in both frames.
/// Alternatively supply its unit normal and signed offset along that normal. A non-finite offset throws
/// std::invalid_argument. The destination frame follows from the mirror or its normal.
/// @snippet{trimleft} examples.cpp reflection
/// @{
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To>)
constexpr Reflection<From, To> make_reflection(const Dir<To>& normal, Scalar offset);

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Reflection<From, To> make_reflection(const Line<To>& mirror);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
constexpr Reflection<From, To> make_reflection(const Plane<To>& mirror);
/// @}

/// @}

/// @addtogroup transforms
/// @{

/// A mirror image between two frames, available in both directions.
///
/// Both directions use the same mirror.
///
/// @par Related functions
/// - Create with @ref spatia::make_reflection "make_reflection" followed by
///   @ref spatia::to_bidirectional "to_bidirectional".
/// - Swap the frames with @ref spatia::inverse "inverse".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
/// @see @ref spatia::Reflection for the forward mapping.
template <class A, class B>
class BiReflection : public Reflection<A, B>, public Reflection<B, A> {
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

    using Reflection<A, B>::operator();
    using Reflection<B, A>::operator();
    using Reflection<A, B>::normal;
    using Reflection<A, B>::offset;

    /// Exchange the forward and reverse mappings while retaining both directions.
    BiReflection<B, A> inverse() const {
        return detail::TransformAccess::make<BiReflection<B, A>>(static_cast<const Reflection<B, A>&>(*this));
    }

   private:
    friend struct detail::TransformAccess;

    BiReflection(Reflection<A, B> forward) : Reflection<A, B>(forward), Reflection<B, A>(forward.inverse()) {}
};

/// @}

// Implementation ======================================================================================================

template <class From, class To>
Line<To> Reflection<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(closest_point_to_origin(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Plane<To> Reflection<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    return plane_through((*this)(closest_point_to_origin(plane)), (*this)(plane.normal()));
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To>)
constexpr Reflection<From, To> make_reflection(const Dir<To>& normal, Scalar offset) {
    if (!(offset >= std::numeric_limits<Scalar>::lowest() && offset <= std::numeric_limits<Scalar>::max())) {
        throw std::invalid_argument("A reflection requires a finite offset");
    }
    return detail::TransformAccess::make<Reflection<From, To>>(normal, offset);
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Reflection<From, To> make_reflection(const Line<To>& mirror) {
    const Vector<To> along = to_vector(dir_of(mirror));
    const Dir<To> normal = dir_of(Vector<To>{-along.dy(), along.dx()});
    return make_reflection<From>(normal, dot(closest_point_to_origin(mirror) - Point<To>{}, to_vector(normal)));
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
constexpr Reflection<From, To> make_reflection(const Plane<To>& mirror) {
    return make_reflection<From>(mirror.normal(), mirror.offset());
}

}  // namespace spatia
