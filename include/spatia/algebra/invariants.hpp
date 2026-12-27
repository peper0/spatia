#pragma once

#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

#include "spatia/algebra/matrix.hpp"
#include "spatia/algebra/quaternion.hpp"
#include "spatia/algebra/vec.hpp"

namespace spatia {

/// @addtogroup algebra
/// @{

/// Properties of unframed numerical values.
namespace invariant {

/// Combine properties with |. Every property requires finite components.
enum Flags : unsigned {
    finite = 1u << 0,                ///< All scalar components are finite.
    positive = 1u << 1,              ///< A scalar strictly greater than zero.
    nonzero = 1u << 2,               ///< A scalar, vector or quaternion with at least one nonzero component.
    unit_length = 1u << 3,           ///< A vector or quaternion with squared norm within 32 machine epsilons of one.
    invertible = 1u << 4,            ///< A 2D or 3D square matrix passing the determinant test used by inverse.
    orthogonal = 1u << 5,            ///< A square matrix with orthonormal rows and columns.
    positive_determinant = 1u << 6,  ///< A 2D or 3D square matrix with a finite positive determinant.
};

/// Describe a single property as the ending of "The value must ...".
constexpr const char* requirement(Flags property) noexcept {
    // No default, so that the compiler reports a property without a description.
    switch (property) {
        case finite:
            return "be finite";
        case positive:
            return "be positive";
        case nonzero:
            return "be nonzero";
        case unit_length:
            return "have unit length";
        case invertible:
            return "be invertible";
        case orthogonal:
            return "be orthogonal";
        case positive_determinant:
            return "have a positive determinant";
    }
    return "satisfy several properties";
}

/// Require both sets of properties.
constexpr Flags operator|(Flags left, Flags right) noexcept {
    return static_cast<Flags>(static_cast<unsigned>(left) | static_cast<unsigned>(right));
}

/// Keep the properties present in both sets.
constexpr Flags operator&(Flags left, Flags right) noexcept {
    return static_cast<Flags>(static_cast<unsigned>(left) & static_cast<unsigned>(right));
}

/// A proper rotation in 2D or 3D.
inline constexpr Flags special_orthogonal = orthogonal | positive_determinant;

/// Maximum absolute entry error in both QᵀQ and QQᵀ relative to the identity.
inline constexpr Scalar orthogonality_tolerance = Scalar{1e-9};

}  // namespace invariant

/// Document the properties expected of an algebraic value without changing its type.
/// The mask is erased. It cannot affect overload resolution, validate construction or prevent mutation.
/// Check the same mask explicitly with satisfies or assure when accepting input.
template <class T, invariant::Flags Properties>
using Constrained = T;  // TODO(#47): evaluate enforcing these properties in a wrapper.

namespace detail {

constexpr bool supported(invariant::Flags requested, invariant::Flags allowed) noexcept {
    return requested != 0 && (requested & ~allowed) == 0;
}

constexpr bool unit_squared_norm(Scalar squared) noexcept {
    constexpr Scalar tolerance = 32 * std::numeric_limits<Scalar>::epsilon();
    return squared >= 1 - tolerance && squared <= 1 + tolerance;
}

// Check one triangle of each Gram matrix. Inversion by transposition swaps the two tests.
template <std::size_t N>
constexpr bool is_orthonormal(const SquareMatrix<N>& m) noexcept {
    constexpr Scalar tolerance = invariant::orthogonality_tolerance;
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = i; j < N; ++j) {
            Scalar rows{}, columns{};
            for (std::size_t k = 0; k < N; ++k) {
                rows += m(i, k) * m(j, k);
                columns += m(k, i) * m(k, j);
            }
            const Scalar target = i == j ? 1 : 0;
            rows -= target;
            columns -= target;
            if (!(-tolerance <= rows && rows <= tolerance && -tolerance <= columns && columns <= tolerance))
                return false;
        }
    }
    return true;
}

}  // namespace detail

/// @name Finding unmet properties (violations)
/// Return those of the requested properties that the value lacks, or an empty mask if it has them all.
/// Every property requires finite components, so a non-finite value yields only `invariant::finite`.
/// Combinations that make no sense for the type fail at compile time.
/// @{

/// Check a scalar. Comparisons with finite bounds work in C++20 constant expressions.
template <invariant::Flags Properties, class T>
    requires(std::is_arithmetic_v<T> &&
             detail::supported(Properties, invariant::finite | invariant::positive | invariant::nonzero))
constexpr invariant::Flags violations(T value) noexcept {
    if (!(value >= std::numeric_limits<T>::lowest() && value <= std::numeric_limits<T>::max())) {
        return invariant::finite;
    }
    invariant::Flags unmet{};
    if (!(value > 0)) unmet = unmet | invariant::positive;
    if (value == 0) unmet = unmet | invariant::nonzero;
    return Properties & unmet;
}

/// Check the components and requested length properties of a vector.
template <invariant::Flags Properties, std::size_t N>
    requires(detail::supported(Properties, invariant::finite | invariant::unit_length | invariant::nonzero))
constexpr invariant::Flags violations(const Vec<N>& value) noexcept {
    bool nonzero = false;
    for (Scalar component : value.values) {
        if (violations<invariant::finite>(component)) return invariant::finite;
        nonzero |= component != 0;
    }
    invariant::Flags unmet{};
    if (!nonzero) unmet = unmet | invariant::nonzero;
    if constexpr ((Properties & invariant::unit_length) != 0) {
        if (!detail::unit_squared_norm(dot(value, value))) unmet = unmet | invariant::unit_length;
    }
    return Properties & unmet;
}

/// Check a quaternion using its four scalar components.
template <invariant::Flags Properties>
    requires(detail::supported(Properties, invariant::finite | invariant::unit_length | invariant::nonzero))
constexpr invariant::Flags violations(const Quaternion& q) noexcept {
    return violations<Properties>(Vec<4>{q.w, q.x, q.y, q.z});
}

/// Check matrix entries and the requested square matrix properties.
template <invariant::Flags Properties, std::size_t R, std::size_t C>
    requires(detail::supported(Properties, invariant::finite) ||
             (R == C && detail::supported(Properties, invariant::finite | invariant::orthogonal)) ||
             (R == C && (R == 2 || R == 3) &&
              detail::supported(Properties, invariant::finite | invariant::orthogonal |
                                                invariant::positive_determinant | invariant::invertible)))
constexpr invariant::Flags violations(const Matrix<R, C>& m) noexcept {
    for (std::size_t i = 0; i < R; ++i)
        for (std::size_t j = 0; j < C; ++j)
            if (violations<invariant::finite>(m(i, j))) return invariant::finite;

    invariant::Flags unmet{};
    if constexpr ((Properties & invariant::orthogonal) != 0) {
        if (!detail::is_orthonormal(m)) unmet = unmet | invariant::orthogonal;
    }
    if constexpr ((Properties & (invariant::invertible | invariant::positive_determinant)) != 0) {
        const Scalar det = detail::determinant(m);
        if (violations<invariant::positive>(det)) unmet = unmet | invariant::positive_determinant;
        if constexpr ((Properties & invariant::invertible) != 0) {
            if (!detail::reliable_determinant(m, det)) unmet = unmet | invariant::invertible;
        }
    }
    return Properties & unmet;
}

/// @}

/// Check all requested properties without modifying the value.
///
/// For example, `satisfies<invariant::special_orthogonal>(m)` rejects reflections.
/// Unsupported combinations fail at compile time.
/// @see @ref spatia::violations "violations" to find out which properties are missing.
template <invariant::Flags Properties, class T>
    requires requires(const T& value) { violations<Properties>(value); }
constexpr bool satisfies(const T& value) noexcept {
    return !violations<Properties>(value);
}

/// Describe unmet properties, as in "attitude must have unit length". Return an empty string if there are none.
///
/// Pass the result of @ref spatia::violations "violations" and a name for the value. Supply a message to put the
/// context in front, as in "Cannot start tracking: attitude must have unit length".
/// @snippet{trimleft} examples.cpp violation message
inline std::string violation_message(invariant::Flags unmet, std::string_view name, std::string_view message = {}) {
    if (!unmet) return {};
    std::string text{message};
    if (!text.empty()) text += ": ";
    text += name;
    const char* separator = " must ";
    for (auto rest = static_cast<unsigned>(unmet); rest != 0; rest &= rest - 1) {
        text += separator;
        text += invariant::requirement(static_cast<invariant::Flags>(rest & -rest));  // The lowest set flag
        separator = " and ";
    }
    return text;
}

/// Check the requested properties and return the value annotated with them.
///
/// The exception carries the text built by @ref spatia::violation_message "violation_message".
/// Combine properties with |. Unsupported combinations fail at compile time.
/// The annotation has no effect on the returned type, see @ref spatia::Constrained "Constrained".
/// @throws std::invalid_argument If the value lacks any of the properties.
/// @snippet{trimleft} examples.cpp assure
template <invariant::Flags Properties, class T>
    requires requires(const T& value) { violations<Properties>(value); }
constexpr Constrained<T, Properties> assure(const T& value, std::string_view name, std::string_view message = {}) {
    if (const auto unmet = violations<Properties>(value)) {
        throw std::invalid_argument(violation_message(unmet, name, message));
    }
    return value;
}

/// @}

}  // namespace spatia
