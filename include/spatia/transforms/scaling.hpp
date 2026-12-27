#pragma once

#include "spatia/algebra/invariants.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"
#include "spatia/transforms/unbound.hpp"

namespace spatia {

namespace detail {

inline constexpr auto scale_properties = invariant::finite | invariant::positive;
using ScaleFactor = Constrained<Scalar, scale_properties>;

constexpr ScaleFactor positive_scale(Scalar factor) { return assure<scale_properties>(factor, "scale factor"); }

}  // namespace detail

/// @addtogroup transforms
/// @{

/// A uniform change of units between frames that share an origin and axes.
///
/// The factor @f$s@f$ is the length of one source unit measured in destination units. It multiplies points,
/// displacements and plane offsets. Directions and plane normals keep their components.
/// @f[
/// x_{\mathrm{To}}=s\,x_{\mathrm{From}},\qquad s>0.
/// @f]
///
/// The factor must be positive and finite, so a scaling is always invertible. A negative uniform factor would
/// also introduce a half turn in 2D or reverse handedness in 3D.
/// Use @ref spatia::axis_scaling "axis_scaling" for a different, zero or negative factor along each axis and
/// @ref spatia::Reflection "Reflection" for a mirror image.
///
/// @par Example
/// @snippet{trimleft} examples.cpp scaling
///
/// @par Scaling about another point
/// Shift that point to the origin, scale and shift back. The result is a @ref spatia::Similarity "Similarity".
/// @snippet{trimleft} examples.cpp scaling_about_point
///
/// @par Related functions
/// - Create with @ref spatia::scaling "scaling".
/// - Convert with @ref spatia::similarity "similarity", @ref spatia::affine "affine" and
///   @ref spatia::projective "projective".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::bidirectional "bidirectional".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
template <class From, class To>
class Scaling {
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

    /// Use equal units in both frames.
    constexpr Scaling() = default;

    /// Return the length of one source unit in destination units.
    constexpr Scalar factor() const noexcept { return factor_; }

    /// Express the position in destination units.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return Point<To>{point.to_vec() * factor_};
    }
    /// Express the displacement in destination units.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{vector.to_vec() * factor_};
    }
    /// Keep the components of the direction.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return dir_of(Vector<To>{to_vector(direction).to_vec()});
    }
    /// Scale the distance of the line from the origin, preserving its orientation.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Scale the offset of the plane, preserving its normal.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Convert back with the reciprocal factor. Throws std::invalid_argument if the reciprocal overflows.
    constexpr Scaling<To, From> inverse() const { return Scaling<To, From>{Scalar{1} / factor_}; }

   private:
    template <class, class>
    friend class Scaling;

    template <class A, class B>
    friend constexpr Scaling<A, B> scaling(Scalar);

    constexpr explicit Scaling(Scalar factor) : factor_(detail::positive_scale(factor)) {}

    detail::ScaleFactor factor_{1};
};

/// Scale all axes by the length of one source unit in destination units. The frames share their origin.
/// @throws std::invalid_argument If the factor is not positive and finite.
/// @snippet{trimleft} examples.cpp scaling
template <class From, class To>
constexpr Scaling<From, To> scaling(Scalar factor);

/// Scale between unnamed frames, as one step of a longer chain. Offsets added by earlier steps are scaled too.
/// Name the dimension, as in `scaling<2>(1.5)`.
/// @see @ref spatia::Unbound "Unbound"
template <std::size_t Dimension>
constexpr Scaling<Unbound<Dimension>, Unbound<Dimension>> scaling(Scalar factor);

/// @}

/// @addtogroup transforms
/// @{

/// A uniform change of units between two frames, available in both directions.
///
/// The reverse mapping uses the reciprocal factor.
/// @f[
/// x_B=s\,x_A,\qquad x_A=s^{-1}x_B.
/// @f]
///
/// @par Related functions
/// - Create with @ref spatia::scaling "scaling" followed by @ref spatia::bidirectional "bidirectional".
/// - Swap the frames with @ref spatia::inverse "inverse".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
/// @see @ref spatia::Scaling for the forward mapping.
template <class A, class B>
class BiScaling : public Scaling<A, B>, public Scaling<B, A> {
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

    /// Use equal units in both frames.
    constexpr BiScaling() = default;
    /// Make the given mapping available in both directions.
    constexpr BiScaling(Scaling<A, B> forward) : Scaling<A, B>(forward), Scaling<B, A>(forward.inverse()) {}

    using Scaling<A, B>::operator();
    using Scaling<B, A>::operator();
    using Scaling<A, B>::factor;

    /// Exchange the forward and reverse mappings while retaining both directions.
    constexpr BiScaling<B, A> inverse() const { return BiScaling<B, A>{static_cast<const Scaling<B, A>&>(*this)}; }
};

/// @}

// Implementation ======================================================================================================

template <class From, class To>
constexpr Scaling<From, To> scaling(Scalar factor) {
    return Scaling<From, To>(factor);
}

template <std::size_t Dimension>
constexpr Scaling<Unbound<Dimension>, Unbound<Dimension>> scaling(Scalar factor) {
    return scaling<Unbound<Dimension>, Unbound<Dimension>>(factor);
}

template <class From, class To>
Line<To> Scaling<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(origin_projection_on(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Plane<To> Scaling<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    return spatia::plane((*this)(plane.normal()), plane.offset() * factor_);
}

}  // namespace spatia
