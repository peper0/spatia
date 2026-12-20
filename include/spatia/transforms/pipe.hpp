#pragma once

#include <type_traits>
#include <utility>

#include "spatia/algebra.hpp"
#include "spatia/geometry.hpp"
#include "spatia/transforms/compose.hpp"
#include "spatia/transforms/detail/optional.hpp"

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
template <class S>
inline constexpr bool is_value<EulerZY<S>> = true;
template <class A, class B>
inline constexpr bool is_value<EulerZYX<A, B>> = true;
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

/// @}

}  // namespace spatia
