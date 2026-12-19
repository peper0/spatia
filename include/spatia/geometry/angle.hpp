#pragma once

#include <cmath>
#include <numbers>

#include "spatia/config.hpp"

namespace spatia {

/// Semantic angle with explicit unit factories.
class Angle {
   public:
    /// Construct a zero angle.
    constexpr Angle() = default;

    /// Store an angle in radians without wrapping.
    static constexpr Angle from_radians(Scalar radians) noexcept { return Angle{radians}; }
    /// Convert degrees to radians without wrapping.
    static constexpr Angle from_degrees(Scalar degrees) noexcept {
        return Angle{degrees * std::numbers::pi_v<Scalar> / Scalar{180}};
    }

    /// Read the stored angle in radians.
    constexpr Scalar to_radians() const noexcept { return radians_; }
    /// Express the full angle in degrees, including complete turns.
    constexpr Scalar to_degrees() const noexcept { return radians_ * Scalar{180} / std::numbers::pi_v<Scalar>; }

    Angle normalized_unsigned() const noexcept;
    Angle normalized_signed() const noexcept;

    /// Add another angle in place without wrapping.
    constexpr Angle& operator+=(Angle other) noexcept {
        radians_ += other.radians_;
        return *this;
    }
    /// Subtract another angle in place without wrapping.
    constexpr Angle& operator-=(Angle other) noexcept {
        radians_ -= other.radians_;
        return *this;
    }
    /// Compare stored radians exactly, including full turns.
    constexpr bool operator==(const Angle&) const = default;

   private:
    explicit constexpr Angle(Scalar radians) noexcept : radians_(radians) {}

    Scalar radians_{};
};

/// Constructs an angle from a value in degrees.
constexpr Angle degrees(Scalar value) noexcept;

/// Sum two angles without wrapping.
constexpr Angle operator+(Angle left, Angle right) noexcept;
/// Return the signed difference without wrapping.
constexpr Angle operator-(Angle left, Angle right) noexcept;
/// Reverse the sense of rotation.
constexpr Angle operator-(Angle angle) noexcept;
/// Multiply the angle by a scalar.
constexpr Angle operator*(Angle angle, Scalar scale) noexcept;
/// Scale the angle by the left operand.
constexpr Angle operator*(Scalar scale, Angle angle) noexcept;
/// Divide the angle by a nonzero scalar.
constexpr Angle operator/(Angle angle, Scalar scale) noexcept;

// Implementation ======================================================================================================

/// Returns the angle normalized to [0, 2*pi).
inline Angle Angle::normalized_unsigned() const noexcept {
    constexpr Scalar full_turn = Scalar{2} * std::numbers::pi_v<Scalar>;
    Scalar result = std::fmod(radians_, full_turn);
    if (result < Scalar{}) {
        result += full_turn;
    }
    return Angle{result};
}

/// Returns the angle normalized to [-pi, pi).
inline Angle Angle::normalized_signed() const noexcept {
    const Scalar shifted = (Angle{radians_ + std::numbers::pi_v<Scalar>}.normalized_unsigned()).to_radians();
    return Angle{shifted - std::numbers::pi_v<Scalar>};
}

constexpr Angle degrees(Scalar value) noexcept { return Angle::from_degrees(value); }

constexpr Angle operator+(Angle left, Angle right) noexcept {
    left += right;
    return left;
}

constexpr Angle operator-(Angle left, Angle right) noexcept {
    left -= right;
    return left;
}

constexpr Angle operator-(Angle angle) noexcept { return Angle::from_radians(-angle.to_radians()); }

constexpr Angle operator*(Angle angle, Scalar scale) noexcept {
    return Angle::from_radians(angle.to_radians() * scale);
}

constexpr Angle operator*(Scalar scale, Angle angle) noexcept { return angle * scale; }

constexpr Angle operator/(Angle angle, Scalar scale) noexcept {
    return Angle::from_radians(angle.to_radians() / scale);
}

}  // namespace spatia
