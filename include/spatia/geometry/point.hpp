#pragma once

#include <concepts>
#include <cstddef>
#include <utility>

#include "spatia/algebra/vec.hpp"
#include "spatia/config.hpp"
#include "spatia/geometry/vector.hpp"

namespace spatia {

/// @addtogroup point
/// @{

/// A position in a named coordinate frame.
///
/// @par Finding the midpoint
/// Subtract the starting point from the endpoint, then add half the displacement to the starting point.
/// @snippet{trimleft} examples.cpp point_arithmetic
template <class System>
class Point {
    static_assert(dimension_v<System> > 0);

   public:
    /// Number of coordinates in the frame.
    static constexpr std::size_t dimension = dimension_v<System>;

    /// Construct the frame origin.
    constexpr Point() = default;

    /// Supply one coordinate per axis in frame order.
    template <class... Values>
        requires(sizeof...(Values) == dimension_v<System> && (std::convertible_to<Values, Scalar> && ...))
    constexpr explicit Point(Values&&... coordinates) : coordinates_(std::forward<Values>(coordinates)...) {}

    /// Interpret raw coordinates in this frame.
    constexpr explicit Point(const Vec<dimension>& coordinates) : coordinates_(coordinates) {}
    /// Copy the coordinates into an untyped algebraic vector.
    constexpr Vec<dimension> to_vec() const { return coordinates_; }

    /// Write or read a component by zero-based index without bounds checking.
    constexpr Scalar& operator[](std::size_t index) noexcept { return coordinates_[index]; }
    /// Read a component by zero-based index without bounds checking.
    constexpr const Scalar& operator[](std::size_t index) const noexcept { return coordinates_[index]; }
    /// Access the mutable X coordinate.
    constexpr Scalar& x() noexcept
        requires(dimension >= 1)
    {
        return coordinates_[0];
    }

    /// Read the X coordinate.
    constexpr const Scalar& x() const noexcept
        requires(dimension >= 1)
    {
        return coordinates_[0];
    }
    /// Access the mutable Y coordinate.
    constexpr Scalar& y() noexcept
        requires(dimension >= 2)
    {
        return coordinates_[1];
    }
    /// Read the Y coordinate.
    constexpr const Scalar& y() const noexcept
        requires(dimension >= 2)
    {
        return coordinates_[1];
    }
    /// Access the mutable Z coordinate.
    constexpr Scalar& z() noexcept
        requires(dimension >= 3)
    {
        return coordinates_[2];
    }
    /// Read the Z coordinate.
    constexpr const Scalar& z() const noexcept
        requires(dimension >= 3)
    {
        return coordinates_[2];
    }
    /// Compare all components exactly.
    constexpr bool operator==(const Point&) const = default;

   private:
    Vec<dimension> coordinates_{};
};

/// Return the displacement from right to left.
template <class System>
constexpr Vector<System> operator-(const Point<System>& left, const Point<System>& right);

/// @name Translating a point (operator+)
/// Add a displacement to a point in the same frame. Both operand orders yield the translated point.
/// @{
template <class System>
constexpr Point<System> operator+(const Point<System>& point, const Vector<System>& offset);

template <class System>
constexpr Point<System> operator+(const Vector<System>& offset, const Point<System>& point);
/// @}

/// Translate the point by the negative offset.
template <class System>
constexpr Point<System> operator-(const Point<System>& point, const Vector<System>& offset);

/// @}

// Implementation ======================================================================================================

template <class System>
constexpr Vector<System> operator-(const Point<System>& left, const Point<System>& right) {
    return Vector<System>{left.to_vec() - right.to_vec()};
}

template <class System>
constexpr Point<System> operator+(const Point<System>& point, const Vector<System>& offset) {
    return Point<System>{point.to_vec() + offset.to_vec()};
}

template <class System>
constexpr Point<System> operator+(const Vector<System>& offset, const Point<System>& point) {
    return point + offset;
}

template <class System>
constexpr Point<System> operator-(const Point<System>& point, const Vector<System>& offset) {
    return point + (-offset);
}

}  // namespace spatia
