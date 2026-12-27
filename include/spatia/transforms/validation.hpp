#pragma once

#include "spatia/geometry/validation.hpp"
#include "spatia/transforms/affine.hpp"
#include "spatia/transforms/perspective_projection.hpp"
#include "spatia/transforms/projective.hpp"
#include "spatia/transforms/reflection.hpp"
#include "spatia/transforms/rigid.hpp"
#include "spatia/transforms/rotation.hpp"
#include "spatia/transforms/scaling.hpp"
#include "spatia/transforms/similarity.hpp"
#include "spatia/transforms/translation.hpp"

namespace spatia {

/// @addtogroup validation
/// @{

/// Check the displacement.
template <class A, class B>
constexpr bool is_valid(const Translation<A, B>& t) noexcept {
    return is_valid(t.translation());
}

/// A rotation requires an orthogonal matrix with positive determinant.
template <class A, class B>
constexpr bool is_valid(const Rotation<A, B>& t) noexcept {
    return satisfies<invariant::special_orthogonal>(t.to_matrix());
}

/// Check both the source origin and the proper rotation.
template <class A, class B>
constexpr bool is_valid(const Rigid<A, B>& t) noexcept {
    return is_valid(t.origin_of_from_in_to()) && satisfies<invariant::special_orthogonal>(t.rotation());
}

/// A uniform scale must be finite and positive.
template <class A, class B>
constexpr bool is_valid(const Scaling<A, B>& t) noexcept {
    return satisfies<detail::scale_properties>(t.factor());
}

/// Check the unit normal and signed offset.
template <class A, class B>
constexpr bool is_valid(const Reflection<A, B>& t) noexcept {
    return is_valid(t.normal()) && is_valid(t.offset());
}

/// A similarity can reverse handedness. Its scale must still be positive.
template <class A, class B>
constexpr bool is_valid(const Similarity<A, B>& t) noexcept {
    return is_valid(t.origin_of_from_in_to()) && satisfies<invariant::orthogonal>(t.orthogonal()) &&
           satisfies<detail::scale_properties>(t.scale());
}

/// Check the linear part and offset. A one-way affine map can be singular.
template <class A, class B>
constexpr bool is_valid(const Affine<A, B>& t) noexcept {
    return is_valid(t.linear()) && is_valid(t.translation());
}

/// Check the homogeneous coefficients. Individual points can still map to infinity.
template <class A, class B>
constexpr bool is_valid(const Projective<A, B>& t) noexcept {
    return is_valid(t.to_matrix());
}

/// Require finite signed scales different from zero and a finite principal point.
template <class A, class B>
constexpr bool is_valid(const PerspectiveProjection<A, B>& t) noexcept {
    return satisfies<invariant::nonzero>(t.scale_x()) && satisfies<invariant::nonzero>(t.scale_y()) &&
           is_valid(t.center_x()) && is_valid(t.center_y());
}

/// Check the intrinsics used to recover a viewing direction.
template <class A, class B>
constexpr bool is_valid(const PerspectiveUnprojection<A, B>& t) noexcept {
    return satisfies<invariant::nonzero>(t.scale_x()) && satisfies<invariant::nonzero>(t.scale_y()) &&
           is_valid(t.center_x()) && is_valid(t.center_y());
}

/// @name Checking bidirectional maps
/// Validate each stored direction against its own type contract.
/// @{

template <class A, class B>
constexpr bool is_valid(const BiTranslation<A, B>& t) noexcept {
    return is_valid(static_cast<const Translation<A, B>&>(t)) && is_valid(static_cast<const Translation<B, A>&>(t));
}

template <class A, class B>
constexpr bool is_valid(const BiRotation<A, B>& t) noexcept {
    return is_valid(static_cast<const Rotation<A, B>&>(t)) && is_valid(static_cast<const Rotation<B, A>&>(t));
}

template <class A, class B>
constexpr bool is_valid(const BiRigid<A, B>& t) noexcept {
    return is_valid(static_cast<const Rigid<A, B>&>(t)) && is_valid(static_cast<const Rigid<B, A>&>(t));
}

template <class A, class B>
constexpr bool is_valid(const BiScaling<A, B>& t) noexcept {
    return is_valid(static_cast<const Scaling<A, B>&>(t)) && is_valid(static_cast<const Scaling<B, A>&>(t));
}

template <class A, class B>
constexpr bool is_valid(const BiReflection<A, B>& t) noexcept {
    return is_valid(static_cast<const Reflection<A, B>&>(t)) && is_valid(static_cast<const Reflection<B, A>&>(t));
}

template <class A, class B>
constexpr bool is_valid(const BiSimilarity<A, B>& t) noexcept {
    return is_valid(static_cast<const Similarity<A, B>&>(t)) && is_valid(static_cast<const Similarity<B, A>&>(t));
}

template <class A, class B>
constexpr bool is_valid(const BiAffine<A, B>& t) noexcept {
    return is_valid(static_cast<const Affine<A, B>&>(t)) && is_valid(static_cast<const Affine<B, A>&>(t));
}

template <class A, class B>
constexpr bool is_valid(const BiProjective<A, B>& t) noexcept {
    return is_valid(static_cast<const Projective<A, B>&>(t)) && is_valid(static_cast<const Projective<B, A>&>(t));
}

template <class A, class B>
constexpr bool is_valid(const BiPerspectiveProjection<A, B>& t) noexcept {
    return is_valid(static_cast<const PerspectiveProjection<A, B>&>(t)) &&
           is_valid(static_cast<const PerspectiveUnprojection<B, A>&>(t));
}
/// @}
/// @}

}  // namespace spatia
