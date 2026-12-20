#pragma once

#include <utility>

#include "spatia/algebra.hpp"
#include "spatia/geometry.hpp"
#include "spatia/transforms/compose.hpp"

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

}  // namespace spatia::detail

namespace spatia {

/// @addtogroup composition
/// @{

/// Apply a transform, or pass a spatia value to an ordinary callable.
template <class T, class F>
    requires(!detail::DeclaredTransform<T>) &&
            (detail::is_value<std::remove_cvref_t<T>> || detail::DeclaredTransform<F>) &&
            requires(T&& value, F&& f) { std::forward<F>(f)(std::forward<T>(value)); }
constexpr decltype(auto) operator|(T&& value, F&& f) {
    return std::forward<F>(f)(std::forward<T>(value));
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
