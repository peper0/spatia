#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>

#include "spatia/algebra/angle.hpp"
#include "spatia/algebra/validation.hpp"
#include "spatia/config.hpp"
#include "spatia/geometry/dir.hpp"
#include "spatia/transforms/conversions.hpp"
#include "spatia/transforms/pipe.hpp"

namespace spatia {

/// @addtogroup parameters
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

/// Rotate +X by z about Z, then by y about the rotated Y axis, using the @ref rotation_signs "right-hand rule".
/// @throws std::invalid_argument If an angle is non-finite.
/// @f[
/// d=(\cos z\cos y,\ \sin z\cos y,\ -\sin y).
/// @f]
template <class System>
Dir<System> dir(const EulerZY<System>& angles);

/// Recover the angles about Z and the rotated Y axis using the @ref rotation_signs "right-hand rule".
/// For direction (dx, dy, dz), `z()` is atan2(dy, dx) in [−pi, pi] and
/// `y()` is atan2(−dz, hypot(dx, dy)) in [−pi/2, pi/2].
/// The result has `z() = 0` when the horizontal projection is within machine epsilon of zero.
template <class System>
EulerZY<System> to_euler_zy(const Dir<System>& direction);

/// Construct the rotation described by the intrinsic angles.
/// The matrix is the product of the Z, Y and X rotation matrices, in that order.
/// @throws std::invalid_argument If an angle is non-finite.
/// @snippet{trimleft} examples.cpp attitude_angles
template <class From, class To>
Rotation<From, To> rotation(const EulerZYX<From, To>& angles);

/// Recover the intrinsic angles about Z, Y′ and X″ using the @ref rotation_signs "right-hand rule".
/// With zero-based matrix indices, let @f$h=\sqrt{R_{00}^2+R_{10}^2}@f$.
/// @f[
/// \begin{aligned}
/// z &= \operatorname{atan2}(R_{10},R_{00}),\\[2pt]
/// y &= \operatorname{atan2}(-R_{20},h),\\[2pt]
/// x &= \operatorname{atan2}(R_{21},R_{22}).
/// \end{aligned}
/// @f]
/// The angles `z()` and `x()` lie in [−pi, pi] and `y()` in [−pi/2, pi/2].
/// When h is at most the square root of machine epsilon, `x()` is zero, `y()` is the signed
/// quarter turn indicated by −R(2,0) and `z()` is atan2(−R(0,1), R(1,1)).
template <class From, class To>
EulerZYX<From, To> to_euler_zyx(const Rotation<From, To>& transform);

/// Return the rotation matrix acting on column vectors, the product of the Z, Y and X rotation matrices in that order.
/// @throws std::invalid_argument If an angle is non-finite.
template <class From, class To>
Matrix<3, 3> to_matrix(const EulerZYX<From, To>& angles);

/// @ingroup validation
/// Both direction angles must be finite.
template <class S>
constexpr bool is_valid(const EulerZY<S>& angles) noexcept {
    return is_valid(angles.z()) && is_valid(angles.y());
}

/// @ingroup validation
/// All orientation angles must be finite, including at a singularity.
template <class From, class To>
constexpr bool is_valid(const EulerZYX<From, To>& angles) noexcept {
    return is_valid(angles.z()) && is_valid(angles.y()) && is_valid(angles.x());
}

/// @}

namespace detail {

template <class S>
inline constexpr bool is_value<EulerZY<S>> = true;
template <class A, class B>
inline constexpr bool is_value<EulerZYX<A, B>> = true;

}  // namespace detail

// Implementation ======================================================================================================

template <class System>
Dir<System> dir(const EulerZY<System>& angles) {
    validate(angles);
    const Scalar cos_y = cos(angles.y());
    return dir_of(Vector<System>{cos(angles.z()) * cos_y, sin(angles.z()) * cos_y, -sin(angles.y())});
}

template <class System>
EulerZY<System> to_euler_zy(const Dir<System>& direction) {
    const Vector<System>& unit = to_vector(direction);
    const Scalar horizontal = std::hypot(unit.dx(), unit.dy());
    const Scalar z = horizontal > std::numeric_limits<Scalar>::epsilon() ? std::atan2(unit.dy(), unit.dx()) : Scalar{};
    const Scalar y = std::atan2(-unit.dz(), horizontal);
    return {from_radians(z), from_radians(y)};
}

template <class From, class To>
Rotation<From, To> rotation(const EulerZYX<From, To>& angles) {
    return rotation<From, To>(rotation_z(angles.z()) * rotation_y(angles.y()) * rotation_x(angles.x()));
}

template <class From, class To>
EulerZYX<From, To> to_euler_zyx(const Rotation<From, To>& transform) {
    const auto rotation = to_matrix(transform);
    const Scalar horizontal = std::hypot(rotation(0, 0), rotation(1, 0));
    const Scalar gimbal_lock_threshold = std::sqrt(std::numeric_limits<Scalar>::epsilon());

    if (horizontal > gimbal_lock_threshold) {
        return {from_radians(std::atan2(rotation(1, 0), rotation(0, 0))),
                from_radians(std::atan2(-rotation(2, 0), horizontal)),
                from_radians(std::atan2(rotation(2, 1), rotation(2, 2)))};
    }

    return {from_radians(std::atan2(-rotation(0, 1), rotation(1, 1))),
            from_radians(std::copysign(std::numbers::pi_v<Scalar> / Scalar{2}, -rotation(2, 0))), Angle{}};
}

template <class From, class To>
Matrix<3, 3> to_matrix(const EulerZYX<From, To>& angles) {
    return to_matrix(rotation(angles));
}

}  // namespace spatia
