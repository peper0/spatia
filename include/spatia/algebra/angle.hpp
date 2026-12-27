#pragma once

#include <cmath>
#include <numbers>

#include "spatia/config.hpp"

namespace spatia {

/// @addtogroup angle
/// @{

/// A signed angular measure that can span multiple turns.
///
/// The sign is carried by the value. The operation using it determines the axis.
/// For rotations see the @ref rotation_signs "right-hand rule".
/// Arithmetic preserves complete turns. Normalize only when a wrapped angle is needed.
///
/// @par Creating an angle
/// Use literals for constants and named functions for other values.
/// @snippet{trimleft} examples.cpp angle_literals
///
/// @par Complete turns
/// @snippet{trimleft} examples.cpp angle
///
/// On the unit circle, positive angles run from +X toward +Y.
/// @snippet{trimleft} examples.cpp trigonometry
///
/// @par Related functions
/// - Write a constant with a @ref angle_literals "literal", as in `90_deg` or `0.5_rad`.
/// - Create from a computed value with @ref spatia::from_degrees "from_degrees" or
///   @ref spatia::from_radians "from_radians".
/// - Create from a ratio with @ref spatia::atan2 "atan2" and the other inverse trigonometric functions.
/// - Measure with @ref spatia::angle_between "angle_between".
class Angle {
   public:
    /// Construct a zero angle.
    ///
    /// For any other value use a @ref angle_literals "literal" such as `90_deg`,
    /// @ref spatia::from_degrees "from_degrees" or @ref spatia::from_radians "from_radians", which name the unit.
    constexpr Angle() = default;

    /// Express the full angle in radians, including complete turns.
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
    /// Compare angles exactly, including full turns.
    constexpr bool operator==(const Angle&) const = default;

   private:
    explicit constexpr Angle(Scalar radians) noexcept : radians_(radians) {}

    Scalar radians_{};

    friend constexpr Angle from_radians(Scalar radians) noexcept;
};

/// Construct a signed angle from a value in degrees, preserving complete turns.
/// @see @ref spatia::Angle::to_degrees "Angle::to_degrees" for the reverse conversion.
constexpr Angle from_degrees(Scalar degrees) noexcept;

/// Construct a signed angle from a value in radians, preserving complete turns.
/// @see @ref spatia::Angle::to_radians "Angle::to_radians" for the reverse conversion.
constexpr Angle from_radians(Scalar radians) noexcept;

/// Literals for angles, available through `using namespace spatia` or `using namespace spatia::literals`.
inline namespace literals {

// Without @public, Doxygen 1.9.8 carries the access of the class above into the namespace and hides the literals.

/// Write a constant angle in degrees, such as `22.5_deg`, preserving complete turns.
/// @ingroup angle
/// @public
constexpr Angle operator""_deg(long double degrees) noexcept;
/// Write a constant angle in whole degrees, such as `90_deg`, preserving complete turns.
/// @ingroup angle
/// @public
constexpr Angle operator""_deg(unsigned long long degrees) noexcept;

/// Write a constant angle in radians, such as `0.5_rad`, preserving complete turns.
/// @ingroup angle
/// @public
constexpr Angle operator""_rad(long double radians) noexcept;
/// Write a constant angle in whole radians, such as `2_rad`, preserving complete turns.
/// @ingroup angle
/// @public
constexpr Angle operator""_rad(unsigned long long radians) noexcept;

}  // namespace literals

/// @name Trigonometric functions
/// Angles are measured from +X toward +Y on the unit circle. Avoid poles where the denominator
/// vanishes. Rounding near a pole can produce a very large finite value.
/// @{

/// Return the sine of the angle, the Y coordinate on the unit circle.
/// @see @ref spatia::cos "cos"
inline Scalar sin(Angle angle) noexcept;

/// Return the cosine of the angle, the X coordinate on the unit circle.
/// @see @ref spatia::sin "sin"
inline Scalar cos(Angle angle) noexcept;

/// Return the tangent @f$\sin\theta/\cos\theta@f$ for nonzero cosine.
inline Scalar tan(Angle angle) noexcept;

/// Return the cotangent @f$\cos\theta/\sin\theta@f$ for nonzero sine.
inline Scalar cot(Angle angle) noexcept;

/// Return the secant @f$1/\cos\theta@f$ for nonzero cosine.
inline Scalar sec(Angle angle) noexcept;

/// Return the cosecant @f$1/\sin\theta@f$ for nonzero sine.
inline Scalar csc(Angle angle) noexcept;
/// @}

/// @name Inverse trigonometric functions
/// Each function returns an Angle in its principal range. Qualify these calls with
/// `spatia::` to distinguish them from functions returning scalar radians.
/// @snippet{trimleft} examples.cpp inverse_trigonometry
/// @{

/// Return the angle in [−90°, 90°] with the given sine in [−1, 1].
inline Angle asin(Scalar value) noexcept;

/// Return the angle in [0°, 180°] with the given cosine in [−1, 1].
inline Angle acos(Scalar value) noexcept;

/// Return the angle in (−90°, 90°) with the given tangent.
/// @see @ref spatia::atan2 "atan2" for a direction in any quadrant.
inline Angle atan(Scalar value) noexcept;

/// Return the signed angle from +X toward (x, y) in [−180°, 180°], positive toward +Y.
/// Pass Y first. The origin has no defined direction.
inline Angle atan2(Scalar y, Scalar x) noexcept;

/// Return the angle in (0°, 180°) with the given cotangent.
inline Angle acot(Scalar value) noexcept;

/// Return the angle in [0°, 180°] excluding 90° with the given secant of magnitude at least one.
inline Angle asec(Scalar value) noexcept;

/// Return the angle in [−90°, 90°] excluding zero with the given cosecant of magnitude at least one.
inline Angle acsc(Scalar value) noexcept;
/// @}

/// Sum two angles without wrapping.
constexpr Angle operator+(Angle left, Angle right) noexcept;
/// Return the signed difference without wrapping.
constexpr Angle operator-(Angle left, Angle right) noexcept;
/// Reverse the sense of rotation.
constexpr Angle operator-(Angle angle) noexcept;
/// @name Scaling an angle (operator* and operator/)
/// Scale the angle without wrapping the result. A negative factor reverses the sense of rotation.
/// Multiplication accepts either operand order. Division by a nonzero scalar scales by its reciprocal.
/// @{
constexpr Angle operator*(Angle angle, Scalar scale) noexcept;
constexpr Angle operator*(Scalar scale, Angle angle) noexcept;

constexpr Angle operator/(Angle angle, Scalar scale) noexcept;
/// @}

/// @}

// Implementation ======================================================================================================

/// Returns the angle normalized to [0, 2*pi).
inline Angle Angle::normalized_unsigned() const noexcept {
    constexpr Scalar full_turn = Scalar{2} * std::numbers::pi_v<Scalar>;
    Scalar result = std::fmod(radians_, full_turn);
    if (result < Scalar{}) {
        result += full_turn;
        // A tiny negative angle rounds up to the full turn itself, which is outside the range.
        if (result >= full_turn) {
            result = Scalar{};
        }
    }
    return Angle{result};
}

/// Returns the angle normalized to [-pi, pi).
inline Angle Angle::normalized_signed() const noexcept {
    constexpr Scalar half_turn = std::numbers::pi_v<Scalar>;
    // The remainder is exact and lies in [-pi, pi]. Only the upper end needs moving.
    const Scalar result = std::remainder(radians_, Scalar{2} * half_turn);
    return Angle{result >= half_turn ? -half_turn : result};
}

constexpr Angle from_radians(Scalar radians) noexcept { return Angle{radians}; }

constexpr Angle from_degrees(Scalar degrees) noexcept {
    return from_radians(degrees * std::numbers::pi_v<Scalar> / Scalar{180});
}

inline namespace literals {

constexpr Angle operator""_deg(long double degrees) noexcept { return from_degrees(static_cast<Scalar>(degrees)); }
constexpr Angle operator""_deg(unsigned long long degrees) noexcept {
    return from_degrees(static_cast<Scalar>(degrees));
}

constexpr Angle operator""_rad(long double radians) noexcept { return from_radians(static_cast<Scalar>(radians)); }
constexpr Angle operator""_rad(unsigned long long radians) noexcept {
    return from_radians(static_cast<Scalar>(radians));
}

}  // namespace literals

inline Scalar sin(Angle angle) noexcept { return std::sin(angle.to_radians()); }

inline Scalar cos(Angle angle) noexcept { return std::cos(angle.to_radians()); }

inline Scalar tan(Angle angle) noexcept { return std::tan(angle.to_radians()); }

inline Scalar cot(Angle angle) noexcept { return cos(angle) / sin(angle); }

inline Scalar sec(Angle angle) noexcept { return Scalar{1} / cos(angle); }

inline Scalar csc(Angle angle) noexcept { return Scalar{1} / sin(angle); }

inline Angle asin(Scalar value) noexcept { return from_radians(std::asin(value)); }

inline Angle acos(Scalar value) noexcept { return from_radians(std::acos(value)); }

inline Angle atan(Scalar value) noexcept { return from_radians(std::atan(value)); }

inline Angle atan2(Scalar y, Scalar x) noexcept { return from_radians(std::atan2(y, x)); }

inline Angle acot(Scalar value) noexcept { return spatia::atan2(Scalar{1}, value); }

inline Angle asec(Scalar value) noexcept { return spatia::acos(Scalar{1} / value); }

inline Angle acsc(Scalar value) noexcept { return spatia::asin(Scalar{1} / value); }

constexpr Angle operator+(Angle left, Angle right) noexcept {
    left += right;
    return left;
}

constexpr Angle operator-(Angle left, Angle right) noexcept {
    left -= right;
    return left;
}

constexpr Angle operator-(Angle angle) noexcept { return from_radians(-angle.to_radians()); }

constexpr Angle operator*(Angle angle, Scalar scale) noexcept { return from_radians(angle.to_radians() * scale); }

constexpr Angle operator*(Scalar scale, Angle angle) noexcept { return angle * scale; }

constexpr Angle operator/(Angle angle, Scalar scale) noexcept { return from_radians(angle.to_radians() / scale); }

}  // namespace spatia
