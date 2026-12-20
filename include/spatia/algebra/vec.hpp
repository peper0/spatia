#pragma once

#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <utility>

#include "spatia/config.hpp"

namespace spatia {

/// @addtogroup vec
/// @{

/// A fixed-size vector of scalar components with no associated coordinate frame.
///
/// Use a Vec for arithmetic on raw components. Use Vector when the coordinates belong to a frame.
/// @snippet{trimleft} examples.cpp vec
template <std::size_t Dimension>
struct Vec {
    static_assert(Dimension > 0);

    /// Components in index order.
    std::array<Scalar, Dimension> values{};

    /// Construct the zero vector.
    constexpr Vec() = default;

    /// Supply one scalar per component, in order.
    template <class... Values>
        requires(sizeof...(Values) == Dimension && (std::convertible_to<Values, Scalar> && ...))
    constexpr explicit Vec(Values&&... coordinates)
        : values{static_cast<Scalar>(std::forward<Values>(coordinates))...} {}

    /// Write or read a component by zero-based index without bounds checking.
    constexpr Scalar& operator[](std::size_t index) noexcept { return values[index]; }
    /// Read a component by zero-based index without bounds checking.
    constexpr const Scalar& operator[](std::size_t index) const noexcept { return values[index]; }
    /// Compare all components exactly.
    constexpr bool operator==(const Vec&) const = default;
};

/// Add corresponding components.
template <std::size_t Dimension>
constexpr Vec<Dimension> operator+(const Vec<Dimension>& left, const Vec<Dimension>& right);

/// Subtract the right components from the left.
template <std::size_t Dimension>
constexpr Vec<Dimension> operator-(const Vec<Dimension>& left, const Vec<Dimension>& right);

/// Reverse the sign of every component.
template <std::size_t Dimension>
constexpr Vec<Dimension> operator-(const Vec<Dimension>& vector);

/// @name Scaling a Vec (operator* and operator/)
/// Scale every component by the same factor.
/// Multiplication accepts either operand order. Division by a nonzero scalar scales by its reciprocal.
/// @{
template <std::size_t Dimension>
constexpr Vec<Dimension> operator*(const Vec<Dimension>& vector, Scalar scale);

template <std::size_t Dimension>
constexpr Vec<Dimension> operator*(Scalar scale, const Vec<Dimension>& vector);

template <std::size_t Dimension>
constexpr Vec<Dimension> operator/(const Vec<Dimension>& vector, Scalar scale);
/// @}

/// Return the Euclidean inner product.
///
/// @f[
/// a\cdot b=\sum_{i=0}^{n-1}a_i b_i.
/// @f]
/// @see @ref spatia::norm(const Vec<Dimension>&) "norm"
template <std::size_t Dimension>
constexpr Scalar dot(const Vec<Dimension>& left, const Vec<Dimension>& right);

/// Return the Euclidean length.
///
/// @f[
/// \lVert v\rVert_2=\sqrt{v\cdot v}=\sqrt{\sum_{i=0}^{n-1}v_i^2}.
/// @f]
/// @see @ref spatia::dot(const Vec<Dimension>&,const Vec<Dimension>&) "dot"
template <std::size_t Dimension>
Scalar norm(const Vec<Dimension>& vector);

/// @}

// Implementation ======================================================================================================

template <std::size_t Dimension>
constexpr Vec<Dimension> operator+(const Vec<Dimension>& left, const Vec<Dimension>& right) {
    Vec<Dimension> result;
    for (std::size_t i = 0; i < Dimension; ++i) {
        result[i] = left[i] + right[i];
    }
    return result;
}

template <std::size_t Dimension>
constexpr Vec<Dimension> operator-(const Vec<Dimension>& left, const Vec<Dimension>& right) {
    Vec<Dimension> result;
    for (std::size_t i = 0; i < Dimension; ++i) {
        result[i] = left[i] - right[i];
    }
    return result;
}

template <std::size_t Dimension>
constexpr Vec<Dimension> operator-(const Vec<Dimension>& vector) {
    Vec<Dimension> result;
    for (std::size_t i = 0; i < Dimension; ++i) {
        result[i] = -vector[i];
    }
    return result;
}

template <std::size_t Dimension>
constexpr Vec<Dimension> operator*(const Vec<Dimension>& vector, Scalar scale) {
    Vec<Dimension> result;
    for (std::size_t i = 0; i < Dimension; ++i) {
        result[i] = vector[i] * scale;
    }
    return result;
}

template <std::size_t Dimension>
constexpr Vec<Dimension> operator*(Scalar scale, const Vec<Dimension>& vector) {
    return vector * scale;
}

template <std::size_t Dimension>
constexpr Vec<Dimension> operator/(const Vec<Dimension>& vector, Scalar scale) {
    Vec<Dimension> result;
    for (std::size_t i = 0; i < Dimension; ++i) {
        result[i] = vector[i] / scale;
    }
    return result;
}

template <std::size_t Dimension>
constexpr Scalar dot(const Vec<Dimension>& left, const Vec<Dimension>& right) {
    Scalar result{};
    for (std::size_t i = 0; i < Dimension; ++i) {
        result += left[i] * right[i];
    }
    return result;
}

template <std::size_t Dimension>
Scalar norm(const Vec<Dimension>& vector) {
    return std::sqrt(dot(vector, vector));
}

}  // namespace spatia
