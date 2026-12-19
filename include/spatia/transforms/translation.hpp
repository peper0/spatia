#pragma once

#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"

namespace spatia {

/// Pure translation mapping objects from `From` into `To`, in that direction
/// only. Use `inverse()` for the opposite direction, or
/// `BiTranslation` when a single object has to serve both directions.
template <class From, class To>
class Translation {
    static_assert(dimension_v<From> == dimension_v<To>);

   public:
    /// Input frame of the forward mapping.
    using FromSystem = From;
    /// Output frame of the forward mapping.
    using ToSystem = To;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Point<To>, Point<From>>, TransformSpec<Vector<To>, Vector<From>>,
                      TransformSpec<Dir<To>, Dir<From>>, TransformSpec<Line<To>, Line<From>>,
                      If<dimension_v<From> == 3, TransformSpec<Plane<To>, Plane<From>>>>;

    /// Use a zero offset between aligned frames.
    constexpr Translation() = default;
    /// Set the offset from the destination origin to the source origin in destination coordinates.
    constexpr explicit Translation(Vector<To> translation) : translation_(translation) {}
    /// The origin of `From` expressed in `To`: maps `Point<From>{}` to `from_origin_in_to`.
    constexpr explicit Translation(Point<To> from_origin_in_to) : Translation(from_origin_in_to - Point<To>{}) {}

    /// Borrow the offset added to point coordinates.
    constexpr const Vector<To>& translation() const noexcept { return translation_; }

    /// Add the offset and express the point in the destination frame.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return Point<To>{point.to_vec()} + translation_;
    }
    /// Keep the displacement components unchanged between aligned frames.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{vector.to_vec()};
    }
    /// Preserve orientation in the destination frame.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return Dir<To>::from_vec(to_vector(direction).to_vec());
    }
    /// Translate an anchor of the line and preserve its direction.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Shift the plane along with the origin, preserving the normal.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Map back by subtracting the offset.
    constexpr Translation<To, From> inverse() const {
        return Translation<To, From>{Vector<From>{-translation_.to_vec()}};
    }

   private:
    Vector<To> translation_;
};

/// Translation usable in both directions: it is a
/// `Translation<A, B>` and a `Translation<B, A>` at the same
/// time, so the transform graph can traverse it either way.
template <class A, class B>
class BiTranslation : public Translation<A, B>, public Translation<B, A> {
   public:
    /// Input frame of the forward mapping.
    using FromSystem = A;
    /// Output frame of the forward mapping.
    using ToSystem = B;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Point<B>, Point<A>>, TransformSpec<Point<A>, Point<B>>,
                      TransformSpec<Vector<B>, Vector<A>>, TransformSpec<Vector<A>, Vector<B>>,
                      TransformSpec<Dir<B>, Dir<A>>, TransformSpec<Dir<A>, Dir<B>>, TransformSpec<Line<B>, Line<A>>,
                      TransformSpec<Line<A>, Line<B>>, If<dimension_v<A> == 3, TransformSpec<Plane<B>, Plane<A>>>,
                      If<dimension_v<A> == 3, TransformSpec<Plane<A>, Plane<B>>>>;

    /// Map coincident frames with aligned axes in both directions.
    constexpr BiTranslation() : BiTranslation(Translation<A, B>{}) {}
    /// Use the supplied offset from A to B and its negative for the return path.
    constexpr explicit BiTranslation(Vector<B> translation) : BiTranslation(Translation<A, B>{translation}) {}
    /// The origin of `A` expressed in `B`.
    constexpr explicit BiTranslation(Point<B> a_origin_in_b) : BiTranslation(Translation<A, B>{a_origin_in_b}) {}
    /// Store the forward mapping and compute its inverse.
    constexpr BiTranslation(Translation<A, B> forward)
        : Translation<A, B>(forward), Translation<B, A>(forward.inverse()) {}

    using Translation<A, B>::operator();
    using Translation<B, A>::operator();
    using Translation<A, B>::translation;

    /// Exchange the forward and reverse mappings while retaining both directions.
    constexpr BiTranslation<B, A> inverse() const {
        return BiTranslation<B, A>{static_cast<const Translation<B, A>&>(*this)};
    }
};

// Implementation ======================================================================================================

template <class From, class To>
Line<To> Translation<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(closest_point_to_origin(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Plane<To> Translation<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    return plane_through((*this)(closest_point_to_origin(plane)), (*this)(plane.normal()));
}

}  // namespace spatia
