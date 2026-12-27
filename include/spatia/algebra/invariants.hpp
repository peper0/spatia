#pragma once

#include <limits>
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
    special_orthogonal = orthogonal | positive_determinant  ///< A proper rotation in 2D or 3D.
};

/// Require both sets of properties.
constexpr Flags operator|(Flags left, Flags right) noexcept {
    return static_cast<Flags>(static_cast<unsigned>(left) | static_cast<unsigned>(right));
}

/// Maximum absolute entry error in both QᵀQ and QQᵀ relative to the identity.
inline constexpr Scalar orthogonality_tolerance = Scalar{1e-9};

}  // namespace invariant

/// Document the properties expected of an algebraic value without changing its type.
/// The mask is erased. It cannot affect overload resolution, validate construction or prevent mutation.
/// Check the same mask explicitly with satisfies when accepting input.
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
constexpr bool is_orthonormal(const SquareMatrix<N>& m, Scalar tolerance) noexcept {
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

/// @name Checking algebraic properties (satisfies)
/// Check all requested flags without modifying the value. Unsupported combinations fail at compile time.
/// For example, `satisfies<invariant::special_orthogonal>(m)` rejects reflections.
/// @{

/// Check a scalar. Comparisons with finite bounds work in C++20 constant expressions.
template <invariant::Flags Properties, class T>
    requires(std::is_arithmetic_v<T> &&
             detail::supported(Properties, invariant::finite | invariant::positive | invariant::nonzero))
constexpr bool satisfies(T value) noexcept {
    return value >= std::numeric_limits<T>::lowest() && value <= std::numeric_limits<T>::max() &&
           (!(Properties & invariant::positive) || value > 0) && (!(Properties & invariant::nonzero) || value != 0);
}

/// Check the components and requested length properties of a vector.
template <invariant::Flags Properties, std::size_t N>
    requires(detail::supported(Properties, invariant::finite | invariant::unit_length | invariant::nonzero))
constexpr bool satisfies(const Vec<N>& value) noexcept {
    bool nonzero = false;
    for (Scalar component : value.values) {
        if (!satisfies<invariant::finite>(component)) return false;
        nonzero |= component != 0;
    }
    if constexpr ((Properties & invariant::unit_length) != 0) return detail::unit_squared_norm(dot(value, value));
    return !(Properties & invariant::nonzero) || nonzero;
}

/// Check a quaternion using its four scalar components.
template <invariant::Flags Properties>
    requires(detail::supported(Properties, invariant::finite | invariant::unit_length | invariant::nonzero))
constexpr bool satisfies(const Quaternion& q) noexcept {
    return satisfies<Properties>(Vec<4>{q.w, q.x, q.y, q.z});
}

/// Check matrix entries and the requested square matrix properties.
template <invariant::Flags Properties, std::size_t R, std::size_t C>
    requires(detail::supported(Properties, invariant::finite) ||
             (R == C && detail::supported(Properties, invariant::finite | invariant::orthogonal)) ||
             (R == C && (R == 2 || R == 3) &&
              detail::supported(Properties, invariant::finite | invariant::orthogonal |
                                                invariant::positive_determinant | invariant::invertible)))
constexpr bool satisfies(const Matrix<R, C>& m) noexcept {
    for (std::size_t i = 0; i < R; ++i)
        for (std::size_t j = 0; j < C; ++j)
            if (!satisfies<invariant::finite>(m(i, j))) return false;

    if constexpr ((Properties & invariant::orthogonal) != 0) {
        if (!detail::is_orthonormal(m, invariant::orthogonality_tolerance)) return false;
    }
    if constexpr ((Properties & (invariant::invertible | invariant::positive_determinant)) != 0) {
        const Scalar det = detail::determinant(m);
        if constexpr ((Properties & invariant::positive_determinant) != 0) {
            if (!satisfies<invariant::positive>(det)) return false;
        }
        if constexpr ((Properties & invariant::invertible) != 0) return detail::reliable_determinant(m, det);
    }
    return true;
}

/// @}
/// @}

}  // namespace spatia
