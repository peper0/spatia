#pragma once

#include <array>
#include <cstddef>

#include "spatia/config.hpp"
#include "spatia/geometry/angle.hpp"

namespace spatia {

/// Two consecutive angles about the Z and Y axes of one system, used as a
/// two-angle parameterization of a direction.
template <class System>
    requires(dimension_v<System> == 3)
class EulerZY {
   public:
    /// Frame in which the direction is expressed.
    using SystemType = System;

    /// Point along positive X with both angles zero.
    constexpr EulerZY() = default;
    /// Set yaw and pitch, in that order.
    constexpr EulerZY(Angle z, Angle y) noexcept : values_{z, y} {}

    /// Access a mutable angle by zero-based index in ZY order.
    constexpr Angle& operator[](std::size_t index) noexcept { return values_[index]; }
    /// Read an angle by zero-based index in ZY order.
    constexpr const Angle& operator[](std::size_t index) const noexcept { return values_[index]; }
    /// Access the mutable yaw about Z.
    constexpr Angle& z() noexcept { return values_[0]; }
    /// Read the yaw about Z.
    constexpr const Angle& z() const noexcept { return values_[0]; }
    /// Access the mutable pitch about the rotated Y axis.
    constexpr Angle& y() noexcept { return values_[1]; }
    /// Read the pitch about the rotated Y axis.
    constexpr const Angle& y() const noexcept { return values_[1]; }
    /// Compare both angles exactly.
    constexpr bool operator==(const EulerZY&) const = default;

   private:
    std::array<Angle, 2> values_{};
};

/// Full rotation between two systems through the intrinsic Z-Y'-X'' sequence
/// of Tait-Bryan angles.
///
/// The dimensions are a constraint rather than a `static_assert`, so that
/// naming `EulerZYX` for a two-dimensional system merely removes an overload
/// from consideration instead of failing the whole translation unit. Overload
/// sets that mix this type with plane rotations depend on that.
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
class EulerZYX {
   public:
    /// Source frame of the rotation.
    using FromSystem = From;
    /// Destination frame of the rotation.
    using ToSystem = To;

    /// Set all three angles to zero for the identity rotation.
    constexpr EulerZYX() = default;
    /// Supply yaw, pitch and roll in intrinsic rotation order.
    constexpr EulerZYX(Angle z, Angle y, Angle x) noexcept : values_{z, y, x} {}

    /// Access a mutable angle by zero-based index in ZYX order.
    constexpr Angle& operator[](std::size_t index) noexcept { return values_[index]; }
    /// Read an angle by zero-based index in ZYX order.
    constexpr const Angle& operator[](std::size_t index) const noexcept { return values_[index]; }
    /// Access the mutable yaw about Z.
    constexpr Angle& z() noexcept { return values_[0]; }
    /// Read the yaw about Z.
    constexpr const Angle& z() const noexcept { return values_[0]; }
    /// Access the mutable pitch about the rotated Y axis.
    constexpr Angle& y() noexcept { return values_[1]; }
    /// Read the pitch about the rotated Y axis.
    constexpr const Angle& y() const noexcept { return values_[1]; }
    /// Access the mutable roll about the twice-rotated X axis.
    constexpr Angle& x() noexcept { return values_[2]; }
    /// Read the roll about the twice-rotated X axis.
    constexpr const Angle& x() const noexcept { return values_[2]; }
    /// Compare all three angles exactly, even when other triples give the same rotation.
    constexpr bool operator==(const EulerZYX&) const = default;

   private:
    std::array<Angle, 3> values_{};
};

}  // namespace spatia
