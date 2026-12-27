#pragma once

#include "spatia/algebra/quaternion.hpp"
#include "spatia/config.hpp"
#include "spatia/transforms/conversions.hpp"
#include "spatia/transforms/pipe.hpp"
#include "spatia/transforms/rotation.hpp"

namespace spatia {

/// @addtogroup parameters
/// @{

/// A 3D rotation between frames given by a quaternion.
///
/// Any nonzero length describes a rotation, because the factories normalize the value.
/// @snippet{trimleft} examples.cpp rotation_quaternion
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
struct RotationQuaternion {
    /// Source frame of the rotation.
    using FromSystem = From;
    /// Destination frame of the rotation.
    using ToSystem = To;

    /// Orientation of the source axes in the destination frame, identity by default.
    /// See @ref spatia::Quaternion "Quaternion" for the scalar-first half-angle formula.
    Quaternion quaternion{1, 0, 0, 0};

    /// Compare all components exactly, although opposite quaternions give the same rotation.
    constexpr bool operator==(const RotationQuaternion&) const = default;
};

/// Construct the rotation described by the parameters.
/// @throws std::invalid_argument If the quaternion cannot be normalized.
template <class From, class To>
Rotation<From, To> rotation(const RotationQuaternion<From, To>& orientation);

/// Recover the unit quaternion whose first nonzero component in (w, x, y, z) is positive.
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
RotationQuaternion<From, To> to_rotation_quaternion(const Rotation<From, To>& transform);

/// @ingroup validation
/// The norm must be finite and greater than machine epsilon.
template <class From, class To>
bool is_valid(const RotationQuaternion<From, To>& orientation) noexcept {
    return detail::is_normalizable(orientation.quaternion);
}

/// @}

namespace detail {

template <class A, class B>
inline constexpr bool is_value<RotationQuaternion<A, B>> = true;

}  // namespace detail

// Implementation ======================================================================================================

template <class From, class To>
Rotation<From, To> rotation(const RotationQuaternion<From, To>& orientation) {
    return rotation<From, To>(orientation.quaternion);
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
RotationQuaternion<From, To> to_rotation_quaternion(const Rotation<From, To>& transform) {
    return {to_quaternion(transform)};
}

}  // namespace spatia
