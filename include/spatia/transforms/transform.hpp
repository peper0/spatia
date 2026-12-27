#pragma once

#include <type_traits>
#include <utility>

#include "spatia/transforms/detail/transform_traits.hpp"

namespace spatia {

namespace detail {

template <class F>
concept UnaryTransform =
    SingleConversionTransform<F> &&
    std::is_invocable_r_v<typename sole_spec_of<F>::Dst, const F&, const typename sole_spec_of<F>::Src&>;

template <class F, class B>
concept ReversePair = UnaryTransform<F> && UnaryTransform<B> &&
                      std::is_same_v<typename sole_spec_of<F>::Src, typename sole_spec_of<B>::Dst> &&
                      std::is_same_v<typename sole_spec_of<F>::Dst, typename sole_spec_of<B>::Src>;

// The input type can select the direction only when the two endpoints differ.
template <class F, class B>
concept DistinctReversePair =
    ReversePair<F, B> && (!std::is_same_v<typename sole_spec_of<F>::Src, typename sole_spec_of<B>::Src>);

struct NoReverse {};

}  // namespace detail

/// @addtogroup composition
/// @{

/// A callable with explicitly specified source and destination types.
///
/// Supply the endpoints explicitly for a generic lambda.
template <class Destination, class Source, class F>
class TransformAdapter {
   public:
    /// Single conversion edge with explicit endpoint types.
    using Transformations = TransformList<TransformSpec<Destination, Source>>;

    /// Define the conversion from Source to Destination.
    constexpr explicit TransformAdapter(F f) : f_(std::move(f)) {}

    /// Convert the input to Destination.
    constexpr Destination operator()(const Source& p, Tag<Destination> = {}) const { return f_(p); }

   private:
    [[no_unique_address]] F f_;
};

/// Wrap a callable as a conversion from Source to Destination, specifying both types explicitly.
/// @snippet{trimleft} examples.cpp composition
template <class Destination, class Source, class F>
TransformAdapter<Destination, Source, std::decay_t<F>> make_transform(F&& f) {
    return TransformAdapter<Destination, Source, std::decay_t<F>>(std::forward<F>(f));
}

/// A transformation whose source and destination types follow from a unary callable’s signature.
///
/// For an overloaded or generic callable use make_transform<Destination, Source>.
///
/// Pass a second callable to supply the reverse conversion. It must map the destination type back to the source type.
/// Only the forward conversion takes part in calls, composition and graphs. Use @ref spatia::inverse "inverse"
/// to swap the two, or @ref spatia::BiTransform "BiTransform" to provide both.
/// The library does not check that the callables undo each other.
/// @snippet{trimleft} examples.cpp reversible
///
/// An adapter with inferred endpoints can be composed with one whose endpoints are specified explicitly.
/// @see @ref spatia::make_transform for an example of composing two callables.
template <detail::UnaryTransform F, class B = void>
    requires(std::is_void_v<B> || detail::ReversePair<F, B>)
class Transform {
    using Spec = detail::sole_spec_of<F>;
    using Source = typename Spec::Src;
    using Destination = typename Spec::Dst;
    using Backward = std::conditional_t<std::is_void_v<B>, detail::NoReverse, B>;

   public:
    /// Single conversion edge, in the forward direction.
    using Transformations = TransformList<Spec>;

    /// Use the argument and return types of the callable as the conversion endpoints.
    constexpr explicit Transform(F f)
        requires std::is_void_v<B>
        : forward_(std::move(f)) {}

    /// Use the first callable for the conversion and the second for its inverse.
    constexpr Transform(F forward, Backward backward)
        requires(!std::is_void_v<B>)
        : forward_(std::move(forward)), backward_(std::move(backward)) {}

    /// Apply the forward callable.
    constexpr Destination operator()(const Source& p, Tag<Destination> = {}) const { return forward_(p); }

    /// Swap the forward and reverse callables.
    constexpr auto inverse() const&
        requires(!std::is_void_v<B> && std::is_copy_constructible_v<F> && std::is_copy_constructible_v<B>)
    {
        return Transform<B, F>{backward_, forward_};
    }

    /// Swap the forward and reverse callables, moving them out of this object.
    constexpr auto inverse() &&
        requires(!std::is_void_v<B>)
    {
        return Transform<B, F>{std::move(backward_), std::move(forward_)};
    }

   private:
    template <class Forward, class Reverse>
        requires detail::DistinctReversePair<Forward, Reverse>
    friend constexpr auto to_bidirectional(Transform<Forward, Reverse> transform);

    [[no_unique_address]] F forward_;
    [[no_unique_address]] Backward backward_;
};

/// Infer a transformation without a reverse conversion from a single callable.
template <class F>
Transform(F) -> Transform<F>;

/// Infer a transformation and its reverse from two callables.
template <class F, class B>
Transform(F, B) -> Transform<F, B>;

/// Two opposite callables in one object. The input type selects the direction.
///
/// Both conversions are available to calls and graphs, so the two endpoint types must differ.
/// @snippet{trimleft} examples.cpp custom_both_ways
template <class F, class B>
    requires detail::DistinctReversePair<F, B>
class BiTransform : public Transform<F>, public Transform<B> {
   public:
    /// Conversion edges in both directions.
    using Transformations = TransformList<detail::sole_spec_of<F>, detail::sole_spec_of<B>>;

    /// Combine a callable with the one that reverses it.
    constexpr BiTransform(F forward, B backward)
        : Transform<F>(std::move(forward)), Transform<B>(std::move(backward)) {}

    using Transform<F>::operator();
    using Transform<B>::operator();
};

/// Provide both conversions of a transformation that was given a reverse callable.
template <class Forward, class Backward>
    requires detail::DistinctReversePair<Forward, Backward>
constexpr auto to_bidirectional(Transform<Forward, Backward> transform) {
    return BiTransform{std::move(transform.forward_), std::move(transform.backward_)};
}

/// @}

}  // namespace spatia
