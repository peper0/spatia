#pragma once

#include <utility>

#include "spatia/transforms/detail/transform_traits.hpp"

namespace spatia {

/// Attaches explicit metadata to a callable whose signature cannot be
/// inferred, e.g. a generic lambda.
template <class Destination, class Source, class F>
class TransformAdapter {
   public:
    using Transformations = TransformList<TransformSpec<Destination, Source>>;

    constexpr explicit TransformAdapter(F f) : f_(std::move(f)) {}

    constexpr Destination operator()(const Source& p, Tag<Destination> = {}) const { return f_(p); }

   private:
    [[no_unique_address]] F f_;
};

template <class Destination, class Source, class F>
TransformAdapter<Destination, Source, std::decay_t<F>> make_transform(F&& f) {
    return TransformAdapter<Destination, Source, std::decay_t<F>>(std::forward<F>(f));
}

/// Opt a unary function or non-generic lambda into transform composition.
/// For an overloaded or generic callable use make_transform<Destination, Source>.
template <class F>
    requires SingleConversionTransform<F> &&
             std::is_invocable_r_v<typename detail::sole_spec_of<F>::Dst, const F&,
                                   const typename detail::sole_spec_of<F>::Src&>
class Transform : public TransformAdapter<typename detail::sole_spec_of<F>::Dst,
                                          typename detail::sole_spec_of<F>::Src, F> {
    using Spec = detail::sole_spec_of<F>;
    using Base = TransformAdapter<typename Spec::Dst, typename Spec::Src, F>;

   public:
    constexpr explicit Transform(F f) : Base(std::move(f)) {}
};

}  // namespace spatia
