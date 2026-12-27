#pragma once

#include <concepts>
#include <stdexcept>

#include "spatia/algebra/angle.hpp"
#include "spatia/algebra/invariants.hpp"

namespace spatia {

/// @addtogroup validation
/// @{

/// Basic numerical values are valid when all components are finite.
/// Zero and singularity are allowed. Operations such as normalization can require more.
template <class T>
    requires requires(const T& value) { satisfies<invariant::finite>(value); }
constexpr bool is_valid(const T& value) noexcept {
    return satisfies<invariant::finite>(value);
}

/// Any finite angle is valid, including angles spanning multiple turns.
constexpr bool is_valid(Angle angle) noexcept { return is_valid(angle.to_radians()); }

/// Check the current value.
/// To support a user type, provide a non-throwing bool is_valid(const T&) in its namespace.
/// Lookup includes that namespace through argument-dependent lookup (ADL).
/// @throws std::invalid_argument If is_valid(value) returns false.
template <class T>
    requires requires(const T& value) {
        { is_valid(value) } noexcept -> std::same_as<bool>;
    }
constexpr void validate(const T& value) {
    if (!is_valid(value)) throw std::invalid_argument("Invalid value");
}

/// @}

}  // namespace spatia
