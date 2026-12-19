#pragma once

#include <concepts>
#include <cstddef>
#include <utility>

#include "spatia/algebra/vec.hpp"
#include "spatia/config.hpp"

namespace spatia {

/// Displacement expressed in a concrete coordinate system. A type of difference between two points.
template <class System>
class Vector {
    static_assert(dimension_v<System> > 0);

   public:
    /// Number of coordinates in the frame.
    static constexpr std::size_t dimension = dimension_v<System>;

    /// Construct a zero displacement.
    constexpr Vector() = default;

    /// Supply one coordinate per axis in frame order.
    template <class... Values>
        requires(sizeof...(Values) == dimension_v<System> && (std::convertible_to<Values, Scalar> && ...))
    constexpr explicit Vector(Values&&... coordinates) : coordinates_(std::forward<Values>(coordinates)...) {}

    /// Interpret raw coordinates in this frame.
    constexpr explicit Vector(const Vec<dimension>& coordinates) : coordinates_(coordinates) {}
    /// Copy the coordinates into an untyped algebraic vector.
    constexpr Vec<dimension> to_vec() const { return coordinates_; }

    /// Write or read a component by zero-based index without bounds checking.
    constexpr Scalar& operator[](std::size_t index) noexcept { return coordinates_[index]; }
    /// Read a component by zero-based index without bounds checking.
    constexpr const Scalar& operator[](std::size_t index) const noexcept { return coordinates_[index]; }
    /// Access the mutable X component of the displacement.
    constexpr Scalar& dx() noexcept
        requires(dimension >= 1)
    {
        return coordinates_[0];
    }
    /// Read the X component of the displacement.
    constexpr const Scalar& dx() const noexcept
        requires(dimension >= 1)
    {
        return coordinates_[0];
    }
    /// Access the mutable Y component of the displacement.
    constexpr Scalar& dy() noexcept
        requires(dimension >= 2)
    {
        return coordinates_[1];
    }
    /// Read the Y component of the displacement.
    constexpr const Scalar& dy() const noexcept
        requires(dimension >= 2)
    {
        return coordinates_[1];
    }
    /// Access the mutable Z component of the displacement.
    constexpr Scalar& dz() noexcept
        requires(dimension >= 3)
    {
        return coordinates_[2];
    }
    /// Read the Z component of the displacement.
    constexpr const Scalar& dz() const noexcept
        requires(dimension >= 3)
    {
        return coordinates_[2];
    }
    /// Compare all components exactly.
    constexpr bool operator==(const Vector&) const = default;

   private:
    Vec<dimension> coordinates_{};
};

/// Add corresponding components.
template <class System>
constexpr Vector<System> operator+(const Vector<System>& left, const Vector<System>& right);

/// Subtract the right components from the left.
template <class System>
constexpr Vector<System> operator-(const Vector<System>& left, const Vector<System>& right);

/// Reverse the sign of every component.
template <class System>
constexpr Vector<System> operator-(const Vector<System>& vector);

/// Scale every component by the same factor.
template <class System>
constexpr Vector<System> operator*(const Vector<System>& vector, Scalar scale);

/// Multiply the vector by a scalar on the left.
template <class System>
constexpr Vector<System> operator*(Scalar scale, const Vector<System>& vector);

/// Divide each component by a nonzero scalar.
template <class System>
constexpr Vector<System> operator/(const Vector<System>& vector, Scalar scale);

/// Return the Euclidean inner product.
template <class System>
constexpr Scalar dot(const Vector<System>& left, const Vector<System>& right);

/// Return the Euclidean length.
template <class System>
Scalar norm(const Vector<System>& vector);

// Implementation ======================================================================================================

template <class System>
constexpr Vector<System> operator+(const Vector<System>& left, const Vector<System>& right) {
    return Vector<System>{left.to_vec() + right.to_vec()};
}

template <class System>
constexpr Vector<System> operator-(const Vector<System>& left, const Vector<System>& right) {
    return Vector<System>{left.to_vec() - right.to_vec()};
}

template <class System>
constexpr Vector<System> operator-(const Vector<System>& vector) {
    return Vector<System>{-vector.to_vec()};
}

template <class System>
constexpr Vector<System> operator*(const Vector<System>& vector, Scalar scale) {
    return Vector<System>{vector.to_vec() * scale};
}

template <class System>
constexpr Vector<System> operator*(Scalar scale, const Vector<System>& vector) {
    return vector * scale;
}

template <class System>
constexpr Vector<System> operator/(const Vector<System>& vector, Scalar scale) {
    return Vector<System>{vector.to_vec() / scale};
}

template <class System>
constexpr Scalar dot(const Vector<System>& left, const Vector<System>& right) {
    return dot(left.to_vec(), right.to_vec());
}

template <class System>
Scalar norm(const Vector<System>& vector) {
    return norm(vector.to_vec());
}

}  // namespace spatia
