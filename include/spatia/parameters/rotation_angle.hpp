#pragma once

#include "spatia/algebra/angle.hpp"
#include "spatia/algebra/validation.hpp"
#include "spatia/config.hpp"
#include "spatia/transforms/conversions.hpp"
#include "spatia/transforms/pipe.hpp"
#include "spatia/transforms/rotation.hpp"

namespace spatia {

/// @addtogroup parameters
/// @{

/// A 2D rotation between frames given by a signed angle.
///
/// This is the planar counterpart of @ref spatia::EulerZYX "EulerZYX".
/// @snippet{trimleft} examples.cpp rotation_angle
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
struct RotationAngle {
    /// Source frame of the rotation.
    using FromSystem = From;
    /// Destination frame of the rotation.
    using ToSystem = To;

    /// Angle from +X of To to +X of From, positive toward +Y of To. It can span complete turns.
    Angle angle{};

    /// Compare the angles exactly, so rotations a complete turn apart differ.
    constexpr bool operator==(const RotationAngle&) const = default;
};

/// Construct the rotation described by the parameters.
/// @throws std::invalid_argument If the angle is non-finite.
template <class From, class To>
Rotation<From, To> rotation(const RotationAngle<From, To>& turn);

/// Recover the signed angle in [−pi, pi]. Complete turns are not preserved.
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
RotationAngle<From, To> to_rotation_angle(const Rotation<From, To>& transform);

/// @ingroup validation
/// The angle must be finite.
template <class From, class To>
constexpr bool is_valid(const RotationAngle<From, To>& turn) noexcept {
    return is_valid(turn.angle);
}

/// @}

namespace detail {

template <class A, class B>
inline constexpr bool is_value<RotationAngle<A, B>> = true;

}  // namespace detail

// Implementation ======================================================================================================

template <class From, class To>
Rotation<From, To> rotation(const RotationAngle<From, To>& turn) {
    return rotation<From, To>(turn.angle);
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
RotationAngle<From, To> to_rotation_angle(const Rotation<From, To>& transform) {
    return {to_angle(transform)};
}

}  // namespace spatia
