#pragma once

#include <utility>

#include "spatia/transforms/detail/transform_traits.hpp"

namespace spatia {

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
/// An adapter with inferred endpoints can be composed with one whose endpoints are specified explicitly.
/// @see @ref spatia::make_transform for an example of composing two callables.
template <class F>
    requires SingleConversionTransform<F> && std::is_invocable_r_v<typename detail::sole_spec_of<F>::Dst, const F&,
                                                                   const typename detail::sole_spec_of<F>::Src&>
class Transform
    : public TransformAdapter<typename detail::sole_spec_of<F>::Dst, typename detail::sole_spec_of<F>::Src, F> {
    using Spec = detail::sole_spec_of<F>;
    using Base = TransformAdapter<typename Spec::Dst, typename Spec::Src, F>;

   public:
    /// Use the argument and return types of the callable as the conversion endpoints.
    constexpr explicit Transform(F f) : Base(std::move(f)) {}
};

/// @}

}  // namespace spatia
