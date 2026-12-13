#pragma once

#include <type_traits>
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

namespace detail {
template <class F>
concept UnaryTransform =
    SingleConversionTransform<F> &&
    std::is_invocable_r_v<typename sole_spec_of<F>::Dst, const F&, const typename sole_spec_of<F>::Src&>;

template <class F, class B>
concept ReversePair = UnaryTransform<F> && UnaryTransform<B> &&
                      std::is_same_v<typename sole_spec_of<F>::Src, typename sole_spec_of<B>::Dst> &&
                      std::is_same_v<typename sole_spec_of<F>::Dst, typename sole_spec_of<B>::Src>;
template <class F, class B>
concept DistinctReversePair =
    ReversePair<F, B> && (!std::is_same_v<typename sole_spec_of<F>::Src, typename sole_spec_of<B>::Src>);
}  // namespace detail

/// Wrap a callable and optionally supply its reverse. Only the forward edge
/// participates in composition until the transform is inverted.
template <detail::UnaryTransform F, class B = void>
    requires(std::is_void_v<B> || detail::ReversePair<F, B>)
class Transform {
    using Spec = detail::sole_spec_of<F>;
    using Source = typename Spec::Src;
    using Destination = typename Spec::Dst;

   public:
    using Transformations = TransformList<Spec>;
    constexpr Transform(F forward, B backward) : forward_(std::move(forward)), backward_(std::move(backward)) {}
    constexpr Destination operator()(const Source& p, Tag<Destination> = {}) const { return forward_(p); }
    constexpr Transform<B, F> inverse() const&
        requires(std::is_copy_constructible_v<F> && std::is_copy_constructible_v<B>)
    {
        return {backward_, forward_};
    }
    constexpr Transform<B, F> inverse() && { return {std::move(backward_), std::move(forward_)}; }

   private:
    template <class Forward, class Backward>
        requires detail::DistinctReversePair<Forward, Backward>
    friend constexpr auto to_bidirectional(Transform<Forward, Backward> transform);

    [[no_unique_address]] F forward_;
    [[no_unique_address]] B backward_;
};

/// For overloaded or generic callables use make_transform<Destination, Source>.
template <detail::UnaryTransform F>
class Transform<F, void>
    : public TransformAdapter<typename detail::sole_spec_of<F>::Dst, typename detail::sole_spec_of<F>::Src, F> {
    using Spec = detail::sole_spec_of<F>;
    using Base = TransformAdapter<typename Spec::Dst, typename Spec::Src, F>;

   public:
    constexpr explicit Transform(F f) : Base(std::move(f)) {}
};

template <class F>
Transform(F) -> Transform<F>;

/// Dispatch two opposite conversions by the input type.
template <class F, class B>
    requires detail::DistinctReversePair<F, B>
class BiTransform : public Transform<F>, public Transform<B> {
   public:
    using Transformations = TransformList<detail::sole_spec_of<F>, detail::sole_spec_of<B>>;
    constexpr BiTransform(F forward, B backward)
        : Transform<F>(std::move(forward)), Transform<B>(std::move(backward)) {}
    using Transform<F>::operator();
    using Transform<B>::operator();
};

/// Expose both callables as independent graph edges.
template <class Forward, class Backward>
    requires detail::DistinctReversePair<Forward, Backward>
constexpr auto to_bidirectional(Transform<Forward, Backward> transform) {
    return BiTransform{std::move(transform.forward_), std::move(transform.backward_)};
}

}  // namespace spatia
