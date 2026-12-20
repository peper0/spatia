#pragma once

#include <utility>

#include "spatia/transforms/affine.hpp"
#include "spatia/transforms/conversions.hpp"
#include "spatia/transforms/detail/transform_traits.hpp"
#include "spatia/transforms/perspective_projection.hpp"
#include "spatia/transforms/projective.hpp"
#include "spatia/transforms/rigid.hpp"
#include "spatia/transforms/rotation.hpp"
#include "spatia/transforms/transform.hpp"
#include "spatia/transforms/translation.hpp"

namespace spatia {

/// @addtogroup composition
/// @{

namespace detail {

// Select a unique conversion by one endpoint. Multiple matches are ambiguous
// and fail the requires-expression instead of instantiating ComposedPair.
template <class Spec>
struct Endpoints {
    static Spec from(std::type_identity<typename Spec::Src>);
    static Spec to(std::type_identity<typename Spec::Dst>);
};

template <class List>
struct Lookup;

template <class... Specs>
struct Lookup<TransformList<Specs...>> : Endpoints<Specs>... {
    using Endpoints<Specs>::from...;
    using Endpoints<Specs>::to...;
};

template <class First, class Second>
    requires SingleConversionTransform<First>
auto intermediate() -> typename sole_spec_of<First>::Dst;

template <class First, class Second>
    requires(!SingleConversionTransform<First> && SingleConversionTransform<Second>)
auto intermediate() -> typename sole_spec_of<Second>::Src;

template <class First, class Second>
using Middle = std::type_identity<decltype(intermediate<First, Second>())>;

template <class First, class Second>
using FirstEdge = decltype(Lookup<specs_of<First>>::to(Middle<First, Second>{}));

template <class First, class Second>
using SecondEdge = decltype(Lookup<specs_of<Second>>::from(Middle<First, Second>{}));

template <class F, class Spec>
concept CallableEdge = std::is_invocable_r_v<typename Spec::Dst, const F&, const typename Spec::Src&>;

template <class A, class B>
concept Chainable =
    (DeclaredTransform<A> || DeclaredTransform<B>) && (SingleConversionTransform<A> || SingleConversionTransform<B>) &&
    CallableEdge<A, FirstEdge<A, B>> && CallableEdge<B, SecondEdge<A, B>>;

}  // namespace detail

/// A sequence of two conversions linked by a single intermediate type.
template <class First, class Second>
class ComposedPair {
    using FirstSpec = detail::FirstEdge<First, Second>;
    using SecondSpec = detail::SecondEdge<First, Second>;

   public:
    /// Input type accepted by the first conversion.
    using Source = typename FirstSpec::Src;
    /// Result type returned by the second conversion.
    using Destination = typename SecondSpec::Dst;
    /// The single edge spanning both conversions.
    using Transformations = TransformList<TransformSpec<Destination, Source>>;

    /// Compose the two conversions in the order they should run.
    constexpr ComposedPair(First first, Second second) : first_(std::move(first)), second_(std::move(second)) {}

    /// Convert the input to the final destination through the shared intermediate type.
    constexpr Destination operator()(const Source& source, Tag<Destination> = {}) const {
        return second_(first_(source));
    }

   private:
    First first_;
    Second second_;
};

/// @name Transform composition (operator*)
/// For mappings `ab` from A to B and `bc` from B to C, `bc * ab` maps A to C.
/// The right operand acts first, following matrix multiplication order.
/// For a point `x` in A, the composition rule is `(bc * ab)(x) = bc(ab(x))`.
///
/// The operand types determine the result. Two rotations produce a rotation.
/// Combining a rotation with a translation produces a rigid transform.
/// Combining an affine map with any of these produces an affine map.
/// A product involving a projective map or a perspective projection produces a projective map.
/// Bidirectional rotations, translations, rigid transforms and affine maps combine in the same way and retain
/// the reverse mapping.
///
/// For other callables, a unique compatible intermediate type selects a @ref spatia::ComposedPair "ComposedPair".
/// Use `ab | bc` to write the same steps in execution order, or @ref spatia::combine "combine"
/// to keep the intermediate conversions available.
/// @{
template <class Second, class First>
    requires detail::Chainable<std::decay_t<First>, std::decay_t<Second>>
constexpr ComposedPair<std::decay_t<First>, std::decay_t<Second>> operator*(Second&& bc, First&& ab) {
    return ComposedPair<std::decay_t<First>, std::decay_t<Second>>(std::forward<First>(ab), std::forward<Second>(bc));
}

// Rotation
template <class A, class B, class C>
constexpr Rotation<A, C> operator*(const Rotation<B, C>& bc, const Rotation<A, B>& ab);

// Translation
template <class A, class B, class C>
constexpr Translation<A, C> operator*(const Translation<B, C>& bc, const Translation<A, B>& ab);

// Rigid, Rotation, Translation
template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rigid<B, C>& bc, const Rigid<A, B>& ab);

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rigid<B, C>& bc, const Rotation<A, B>& ab);

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rotation<B, C>& bc, const Rigid<A, B>& ab);

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rigid<B, C>& bc, const Translation<A, B>& ab);

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Translation<B, C>& bc, const Rigid<A, B>& ab);

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Translation<B, C>& bc, const Rotation<A, B>& ab);

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rotation<B, C>& bc, const Translation<A, B>& ab);

// Affine
template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Affine<B, C>& bc, const Affine<A, B>& ab);

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Affine<B, C>& bc, const Rigid<A, B>& ab);

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Rigid<B, C>& bc, const Affine<A, B>& ab);

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Affine<B, C>& bc, const Rotation<A, B>& ab);

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Rotation<B, C>& bc, const Affine<A, B>& ab);

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Affine<B, C>& bc, const Translation<A, B>& ab);

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Translation<B, C>& bc, const Affine<A, B>& ab);

// Projective
//
// Projective transforms are the closure of all the kinds above under
// composition, so any product involving one — including a perspective
// projection, which is projective but not affine — lands here.
template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Projective<A, B>& ab);

template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Affine<A, B>& ab);

template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Rigid<A, B>& ab);

template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Rotation<A, B>& ab);

template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Translation<A, B>& ab);

template <class A, class B, class C>
Projective<A, C> operator*(const Affine<B, C>& bc, const Projective<A, B>& ab);

template <class A, class B, class C>
Projective<A, C> operator*(const Rigid<B, C>& bc, const Projective<A, B>& ab);

template <class A, class B, class C>
Projective<A, C> operator*(const Rotation<B, C>& bc, const Projective<A, B>& ab);

template <class A, class B, class C>
Projective<A, C> operator*(const Translation<B, C>& bc, const Projective<A, B>& ab);

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Projective<A, B>& ab);

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Affine<A, B>& ab);

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Rigid<A, B>& ab);

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Rotation<A, B>& ab);

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Translation<A, B>& ab);

// The bidirectional overloads are needed because template argument deduction
// against a base with two `Rotation` specializations is ambiguous.
template <class A, class B, class C>
constexpr BiRotation<A, C> operator*(const BiRotation<B, C>& bc, const BiRotation<A, B>& ab);

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRigid<B, C>& bc, const BiRigid<A, B>& ab);

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRigid<B, C>& bc, const BiRotation<A, B>& ab);

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRotation<B, C>& bc, const BiRigid<A, B>& ab);

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRigid<B, C>& bc, const BiTranslation<A, B>& ab);

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiTranslation<B, C>& bc, const BiRigid<A, B>& ab);

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiTranslation<B, C>& bc, const BiRotation<A, B>& ab);

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRotation<B, C>& bc, const BiTranslation<A, B>& ab);

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiAffine<B, C>& bc, const BiAffine<A, B>& ab);

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiAffine<B, C>& bc, const BiRigid<A, B>& ab);

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiRigid<B, C>& bc, const BiAffine<A, B>& ab);

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiAffine<B, C>& bc, const BiRotation<A, B>& ab);

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiRotation<B, C>& bc, const BiAffine<A, B>& ab);

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiAffine<B, C>& bc, const BiTranslation<A, B>& ab);

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiTranslation<B, C>& bc, const BiAffine<A, B>& ab);

template <class A, class B, class C>
constexpr BiTranslation<A, C> operator*(const BiTranslation<B, C>& bc, const BiTranslation<A, B>& ab);

/// @}

/// @}

// Implementation ======================================================================================================

template <class A, class B, class C>
constexpr Rotation<A, C> operator*(const Rotation<B, C>& bc, const Rotation<A, B>& ab) {
    return Rotation<A, C>{bc.to_matrix() * ab.to_matrix()};
}

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rigid<B, C>& bc, const Rigid<A, B>& ab) {
    return {bc.rotation() * ab.rotation(), bc(ab.origin_of_from_in_to())};
}

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rigid<B, C>& bc, const Rotation<A, B>& ab) {
    return {bc.rotation() * ab.to_matrix(), bc.origin_of_from_in_to()};
}

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rotation<B, C>& bc, const Rigid<A, B>& ab) {
    return {bc.to_matrix() * ab.rotation(), bc(ab.origin_of_from_in_to())};
}

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Affine<B, C>& bc, const Affine<A, B>& ab) {
    return {bc.linear() * ab.linear(), Vector<C>{bc.linear() * ab.translation().to_vec()} + bc.translation()};
}

template <class A, class B, class C>
constexpr Translation<A, C> operator*(const Translation<B, C>& bc, const Translation<A, B>& ab) {
    return Translation<A, C>{Vector<C>{ab.translation().to_vec()} + bc.translation()};
}

// A translation leaves the axes alone, so in the mixed products below the
// rotation matrix carries over unchanged and only the offsets combine.

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rigid<B, C>& bc, const Translation<A, B>& ab) {
    return {bc.rotation(), bc(ab(Point<A>{}))};
}

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Translation<B, C>& bc, const Rigid<A, B>& ab) {
    return {ab.rotation(), bc(ab.origin_of_from_in_to())};
}

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Translation<B, C>& bc, const Rotation<A, B>& ab) {
    return {ab.to_matrix(), bc(Point<B>{})};
}

template <class A, class B, class C>
constexpr Rigid<A, C> operator*(const Rotation<B, C>& bc, const Translation<A, B>& ab) {
    return {bc.to_matrix(), bc(ab(Point<A>{}))};
}

// A product with an affine map widens the other operand to its affine form.

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Affine<B, C>& bc, const Rigid<A, B>& ab) {
    return bc * to_affine(ab);
}

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Rigid<B, C>& bc, const Affine<A, B>& ab) {
    return to_affine(bc) * ab;
}

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Affine<B, C>& bc, const Rotation<A, B>& ab) {
    return bc * to_affine(ab);
}

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Rotation<B, C>& bc, const Affine<A, B>& ab) {
    return to_affine(bc) * ab;
}

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Affine<B, C>& bc, const Translation<A, B>& ab) {
    return bc * to_affine(ab);
}

template <class A, class B, class C>
constexpr Affine<A, C> operator*(const Translation<B, C>& bc, const Affine<A, B>& ab) {
    return to_affine(bc) * ab;
}

// Every product below reduces to multiplying the homogeneous matrices, so the
// operands are first widened into their projective form.

template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Projective<A, B>& ab) {
    return Projective<A, C>{bc.to_matrix() * ab.to_matrix()};
}

template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Affine<A, B>& ab) {
    return bc * to_projective(ab);
}

template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Rigid<A, B>& ab) {
    return bc * to_projective(ab);
}

template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Rotation<A, B>& ab) {
    return bc * to_projective(ab);
}

template <class A, class B, class C>
Projective<A, C> operator*(const Projective<B, C>& bc, const Translation<A, B>& ab) {
    return bc * to_projective(ab);
}

template <class A, class B, class C>
Projective<A, C> operator*(const Affine<B, C>& bc, const Projective<A, B>& ab) {
    return to_projective(bc) * ab;
}

template <class A, class B, class C>
Projective<A, C> operator*(const Rigid<B, C>& bc, const Projective<A, B>& ab) {
    return to_projective(bc) * ab;
}

template <class A, class B, class C>
Projective<A, C> operator*(const Rotation<B, C>& bc, const Projective<A, B>& ab) {
    return to_projective(bc) * ab;
}

template <class A, class B, class C>
Projective<A, C> operator*(const Translation<B, C>& bc, const Projective<A, B>& ab) {
    return to_projective(bc) * ab;
}

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Projective<A, B>& ab) {
    return to_projective(bc) * ab;
}

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Affine<A, B>& ab) {
    return to_projective(bc) * to_projective(ab);
}

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Rigid<A, B>& ab) {
    return to_projective(bc) * to_projective(ab);
}

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Rotation<A, B>& ab) {
    return to_projective(bc) * to_projective(ab);
}

template <class A, class B, class Plane>
Projective<A, Plane> operator*(const PerspectiveProjection<B, Plane>& bc, const Translation<A, B>& ab) {
    return to_projective(bc) * to_projective(ab);
}

template <class A, class B, class C>
constexpr BiRotation<A, C> operator*(const BiRotation<B, C>& bc, const BiRotation<A, B>& ab) {
    return static_cast<const Rotation<B, C>&>(bc) * static_cast<const Rotation<A, B>&>(ab);
}

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRigid<B, C>& bc, const BiRigid<A, B>& ab) {
    return static_cast<const Rigid<B, C>&>(bc) * static_cast<const Rigid<A, B>&>(ab);
}

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRigid<B, C>& bc, const BiRotation<A, B>& ab) {
    return static_cast<const Rigid<B, C>&>(bc) * static_cast<const Rotation<A, B>&>(ab);
}

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRotation<B, C>& bc, const BiRigid<A, B>& ab) {
    return static_cast<const Rotation<B, C>&>(bc) * static_cast<const Rigid<A, B>&>(ab);
}

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRigid<B, C>& bc, const BiTranslation<A, B>& ab) {
    return static_cast<const Rigid<B, C>&>(bc) * static_cast<const Translation<A, B>&>(ab);
}

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiTranslation<B, C>& bc, const BiRigid<A, B>& ab) {
    return static_cast<const Translation<B, C>&>(bc) * static_cast<const Rigid<A, B>&>(ab);
}

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiTranslation<B, C>& bc, const BiRotation<A, B>& ab) {
    return static_cast<const Translation<B, C>&>(bc) * static_cast<const Rotation<A, B>&>(ab);
}

template <class A, class B, class C>
constexpr BiRigid<A, C> operator*(const BiRotation<B, C>& bc, const BiTranslation<A, B>& ab) {
    return static_cast<const Rotation<B, C>&>(bc) * static_cast<const Translation<A, B>&>(ab);
}

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiAffine<B, C>& bc, const BiAffine<A, B>& ab) {
    return static_cast<const Affine<B, C>&>(bc) * static_cast<const Affine<A, B>&>(ab);
}

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiAffine<B, C>& bc, const BiRigid<A, B>& ab) {
    return static_cast<const Affine<B, C>&>(bc) * static_cast<const Rigid<A, B>&>(ab);
}

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiRigid<B, C>& bc, const BiAffine<A, B>& ab) {
    return static_cast<const Rigid<B, C>&>(bc) * static_cast<const Affine<A, B>&>(ab);
}

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiAffine<B, C>& bc, const BiRotation<A, B>& ab) {
    return static_cast<const Affine<B, C>&>(bc) * static_cast<const Rotation<A, B>&>(ab);
}

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiRotation<B, C>& bc, const BiAffine<A, B>& ab) {
    return static_cast<const Rotation<B, C>&>(bc) * static_cast<const Affine<A, B>&>(ab);
}

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiAffine<B, C>& bc, const BiTranslation<A, B>& ab) {
    return static_cast<const Affine<B, C>&>(bc) * static_cast<const Translation<A, B>&>(ab);
}

template <class A, class B, class C>
BiAffine<A, C> operator*(const BiTranslation<B, C>& bc, const BiAffine<A, B>& ab) {
    return static_cast<const Translation<B, C>&>(bc) * static_cast<const Affine<A, B>&>(ab);
}

template <class A, class B, class C>
constexpr BiTranslation<A, C> operator*(const BiTranslation<B, C>& bc, const BiTranslation<A, B>& ab) {
    return static_cast<const Translation<B, C>&>(bc) * static_cast<const Translation<A, B>&>(ab);
}

}  // namespace spatia
