#pragma once

#include <array>
#include <cstddef>

#include "spatia/config.hpp"
#include "spatia/geometry/angle.hpp"

namespace spatia {

/// @addtogroup euler
/// @{

/// A 3D direction defined by rotations about Z and then the rotated Y axis.
///
/// Start along +X and apply the @ref rotation_signs "right-hand rule" at each step.
/// - `z()` is the angle about Z. A positive angle turns +X toward +Y.
/// - `y()` is the angle about the rotated Y axis. A positive angle turns the new +X toward −Z.
///
/// The final +X axis gives the direction.
///
/// @par Example — sighting a target
/// In a north-east-down frame, azimuth increases from north toward east and elevation increases upward.
/// @snippet{trimleft} examples.cpp direction_zy
template <class System>
    requires(dimension_v<System> == 3)
class EulerZY {
   public:
    /// Frame in which the direction is expressed.
    using SystemType = System;

    /// Point along positive X with both angles zero.
    constexpr EulerZY() = default;
    /// Supply the angles about Z and the rotated Y axis, in that order.
    constexpr EulerZY(Angle z, Angle y) noexcept : values_{z, y} {}

    /// Access a mutable angle by zero-based index in ZY order.
    constexpr Angle& operator[](std::size_t index) noexcept { return values_[index]; }
    /// Read an angle by zero-based index in ZY order.
    constexpr const Angle& operator[](std::size_t index) const noexcept { return values_[index]; }
    /// Access the mutable angle about Z.
    constexpr Angle& z() noexcept { return values_[0]; }
    /// Read the angle about Z.
    constexpr const Angle& z() const noexcept { return values_[0]; }
    /// Access the mutable angle about the rotated Y axis.
    constexpr Angle& y() noexcept { return values_[1]; }
    /// Read the angle about the rotated Y axis.
    constexpr const Angle& y() const noexcept { return values_[1]; }
    /// Compare both angles exactly.
    constexpr bool operator==(const EulerZY&) const = default;

   private:
    std::array<Angle, 2> values_{};
};

/// A 3D rotation between frames defined by intrinsic rotations about Z, Y′ and X″.
///
/// Start with From aligned with To. Rotate the axes of From using the @ref rotation_signs "right-hand rule".
/// - `z()` is the angle about Z. A positive angle turns +X toward +Y.
/// - `y()` is the angle about Y′, the Y axis after the first rotation. A positive angle turns +X′ toward −Z.
/// - `x()` is the angle about X″, the X axis after both rotations. A positive angle turns +Y′ toward +Z″.
///
/// @par Example — aircraft attitude
/// In this convention, yaw sets the heading, pitch raises or lowers the nose,
/// and roll banks the aircraft about its forward axis.
/// @snippet{trimleft} examples.cpp attitude_angles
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
    /// Supply the angles about Z, Y′ and X″ in that order.
    constexpr EulerZYX(Angle z, Angle y, Angle x) noexcept : values_{z, y, x} {}

    /// Access a mutable angle by zero-based index in ZYX order.
    constexpr Angle& operator[](std::size_t index) noexcept { return values_[index]; }
    /// Read an angle by zero-based index in ZYX order.
    constexpr const Angle& operator[](std::size_t index) const noexcept { return values_[index]; }
    /// Access the mutable angle about Z.
    constexpr Angle& z() noexcept { return values_[0]; }
    /// Read the angle about Z.
    constexpr const Angle& z() const noexcept { return values_[0]; }
    /// Access the mutable angle about the rotated Y axis.
    constexpr Angle& y() noexcept { return values_[1]; }
    /// Read the angle about the rotated Y axis.
    constexpr const Angle& y() const noexcept { return values_[1]; }
    /// Access the mutable angle about the twice-rotated X axis.
    constexpr Angle& x() noexcept { return values_[2]; }
    /// Read the angle about the twice-rotated X axis.
    constexpr const Angle& x() const noexcept { return values_[2]; }
    /// Compare all three angles exactly, even when other triples give the same rotation.
    constexpr bool operator==(const EulerZYX&) const = default;

   private:
    std::array<Angle, 3> values_{};
};

/// @}

}  // namespace spatia
