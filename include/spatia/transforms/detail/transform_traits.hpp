#pragma once

#include <type_traits>

#include "spatia/transforms/detail/transform_graph_fwd.hpp"

namespace spatia::detail {

// Extracts a TransformSpec from a call signature: the return type is the
// destination, the first parameter is the source. Extra parameters (Tag) are
// ignored.
template <class F>
struct FnTraits {};

template <class R, class Arg, class... Rest>
struct FnTraits<R(Arg, Rest...)> {
    using Spec = TransformSpec<R, std::remove_cvref_t<Arg>>;
};

template <class R, class Arg, class... Rest>
struct FnTraits<R(Arg, Rest...) const> : FnTraits<R(Arg, Rest...)> {};

template <class R, class Arg, class... Rest>
struct FnTraits<R(Arg, Rest...) noexcept> : FnTraits<R(Arg, Rest...)> {};

template <class R, class Arg, class... Rest>
struct FnTraits<R(Arg, Rest...) const noexcept> : FnTraits<R(Arg, Rest...)> {};

template <class F>
struct FnTraits<F*> : FnTraits<F> {};

template <class C, class F>
struct FnTraits<F C::*> : FnTraits<F> {};

// Signature inference: function pointers directly, classes through their sole
// non-template operator().
template <class T, class = void>
struct InferredSpecs {
    using Type = TransformList<>;
};

template <class T>
struct InferredSpecs<T, std::void_t<typename FnTraits<decltype(&T::operator())>::Spec>> {
    using Type = TransformList<typename FnTraits<decltype(&T::operator())>::Spec>;
};

template <class T>
struct InferredSpecs<T*, std::void_t<typename FnTraits<T>::Spec>> {
    using Type = TransformList<typename FnTraits<T>::Spec>;
};

// Normalize declared lists once, before deduction, composition or graph construction.
// Lists without conditional omissions take the non-recursive path.
template <class List, class... Remaining>
struct ActiveSpecs {
    using Type = List;
};

template <class... Kept, class First, class... Rest>
struct ActiveSpecs<TransformList<Kept...>, First, Rest...>
    : ActiveSpecs<
          std::conditional_t<std::is_same_v<First, Omitted>, TransformList<Kept...>, TransformList<Kept..., First>>,
          Rest...> {};

template <class... Specs>
    requires(std::is_same_v<Specs, Omitted> || ...)
struct ActiveSpecs<TransformList<Specs...>> : ActiveSpecs<TransformList<>, Specs...> {};

// An explicit `Transformations` typedef takes precedence over inference.
template <class T, class = void>
struct SpecsOf : InferredSpecs<T> {};

template <class T>
struct SpecsOf<T, std::void_t<typename T::Transformations>> : ActiveSpecs<typename T::Transformations> {};

// The single spec of a transform with exactly one conversion edge.
template <class T>
struct SoleSpec {};  // No Type for empty or ambiguous lists during overload resolution.

template <class Spec>
struct SoleSpec<TransformList<Spec>> {
    using Type = Spec;
};

template <class T>
using sole_spec_of = typename SoleSpec<typename SpecsOf<T>::Type>::Type;

template <class List>
struct SpecCount : std::integral_constant<std::size_t, 0> {};

template <class... Specs>
struct SpecCount<TransformList<Specs...>> : std::integral_constant<std::size_t, sizeof...(Specs)> {};

template <class T>
using specs_of = typename SpecsOf<std::decay_t<T>>::Type;

template <class T>
concept DeclaredTransform =
    requires { typename std::decay_t<T>::Transformations; } && (SpecCount<specs_of<T>>::value > 0);

}  // namespace spatia::detail

namespace spatia {

/// @addtogroup composition
/// @{

/// A transform that provides exactly one source and destination type pair.
///
/// Plain unary functions and non-generic unary lambdas qualify. A Rotation supports several pairs.
template <class T>
concept SingleConversionTransform = detail::SpecCount<detail::specs_of<T>>::value == 1;

/// @}

}  // namespace spatia
