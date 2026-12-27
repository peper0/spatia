#pragma once

#include <cstddef>
#include <type_traits>
#include <utility>

#include "spatia/algebra.hpp"
#include "spatia/geometry.hpp"
#include "spatia/transforms/compose.hpp"
#include "spatia/transforms/detail/optional.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/unbound.hpp"

namespace spatia::detail {

// Explicitly opt in library values. A user's type with similar fields or
// arithmetic operators must not acquire a pipe through using namespace spatia.
template <class T>
inline constexpr bool is_value = false;

template <class S>
inline constexpr bool is_value<Point<S>> = true;
template <class S>
inline constexpr bool is_value<Vector<S>> = true;
template <class S>
inline constexpr bool is_value<Dir<S>> = true;
template <class S>
inline constexpr bool is_value<Line<S>> = true;
template <class S>
inline constexpr bool is_value<Plane<S>> = true;
template <>
inline constexpr bool is_value<Angle> = true;
template <>
inline constexpr bool is_value<Quaternion> = true;
template <std::size_t N>
inline constexpr bool is_value<Vec<N>> = true;
template <std::size_t M, std::size_t N>
inline constexpr bool is_value<Matrix<M, N>> = true;

template <class T, class F>
concept Applicable = !DeclaredTransform<T> && (is_value<std::remove_cvref_t<T>> || DeclaredTransform<F>) &&
                     requires(T&& value, F&& f) { std::forward<F>(f)(std::forward<T>(value)); };

// A transform that accepts the optional itself takes precedence over unwrapping.
template <class T, class F>
concept ApplicableToContained = Optional<T> && !Applicable<T, F> && Applicable<contained_t<T>, F> &&
                                !std::is_void_v<decltype(std::declval<F>()(std::declval<contained_t<T>>()))>;

template <class T>
concept Frame = !is_value<T> && requires { dimension_v<T>; };

}  // namespace spatia::detail

namespace spatia {

/// @addtogroup composition
/// @{

/// Apply a transform, or pass a spatia value to an ordinary callable.
template <class T, class F>
    requires detail::Applicable<T, F>
constexpr decltype(auto) operator|(T&& value, F&& f) {
    return std::forward<F>(f)(std::forward<T>(value));
}

/// Apply a transform or callable to the value in a `std::optional`, or skip it when the optional is empty.
///
/// The result is a `std::optional`. A stage that returns `std::optional<U>` gives `std::optional<U>`, without nesting.
/// The contained value must satisfy the same requirements as a value piped directly. A transform that accepts
/// the optional itself receives it unchanged.
/// @snippet{trimleft} examples.cpp optional_pipeline
template <class T, class F>
    requires detail::ApplicableToContained<T, F>
constexpr auto operator|(T&& value, F&& f) {
    return detail::apply_if_present(std::forward<T>(value), std::forward<F>(f));
}

/// Chain two transformations in execution order. The left operand acts first.
template <class First, class Second>
    requires(detail::DeclaredTransform<First> || detail::DeclaredTransform<Second>) &&
            requires(First&& a, Second&& b) { spatia::operator*(std::forward<Second>(b), std::forward<First>(a)); }
constexpr auto operator|(First&& a, Second&& b) {
    return spatia::operator*(std::forward<Second>(b), std::forward<First>(a));
}

/// The type of @ref spatia::from "from".
template <class System>
struct From {};

/// Name the source frame of a transformation.
/// @see @ref spatia::Unbound "Unbound"
template <class System>
inline constexpr From<System> from{};

/// @name Naming the outer frames
/// Replace an unnamed source frame using @ref spatia::from "from", or an unnamed destination frame using
/// @ref spatia::to "to". A frame that already has a name cannot be replaced.
/// @{
template <class System, template <class, class> class Kind, std::size_t Dimension, class To>
    requires(detail::Frame<System> && dimension_v<System> == Dimension)
constexpr Kind<System, To> operator|(From<System>, const Kind<Unbound<Dimension>, To>& transform) {
    return transform * Kind<System, Unbound<Dimension>>{};
}

template <template <class, class> class Kind, class Source, std::size_t Dimension, class System>
    requires(detail::Frame<System> && dimension_v<System> == Dimension)
constexpr Kind<Source, System> operator|(const Kind<Source, Unbound<Dimension>>& transform, Tag<System>) {
    return Kind<Unbound<Dimension>, System>{} * transform;
}
/// @}

/// @}

}  // namespace spatia
