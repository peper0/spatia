#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>

#include "spatia/config.hpp"

namespace spatia {

/// Algebraic quaternion without coordinate-system semantics.
///
/// Component and constructor order is scalar-first `(w, x, y, z)`.
/// Multiplication is the Hamilton product. A unit quaternion represents an
/// active, right-handed rotation of column vectors as `q * (0, v) * conj(q)`.
/// Thus `left * right` applies `right` first. `q` and `-q` encode the same
/// rotation; conversions supplied by spatia choose a canonical sign.
struct Quaternion {
    /// Scalar part.
    Scalar w{};
    /// Coefficient of i.
    Scalar x{};
    /// Coefficient of j.
    Scalar y{};
    /// Coefficient of k.
    Scalar z{};

    /// Initialize all four components to zero.
    constexpr Quaternion() = default;
    /// Store the scalar part followed by the three imaginary components without normalization.
    constexpr Quaternion(Scalar w_value, Scalar x_value, Scalar y_value, Scalar z_value)
        : w(w_value), x(x_value), y(y_value), z(z_value) {}
    /// Compare components exactly. Opposite signs give distinct values even for the same rotation.
    constexpr bool operator==(const Quaternion&) const = default;
};

/// Negate all four components, preserving the represented rotation.
constexpr Quaternion operator-(const Quaternion& quaternion);
/// Hamilton product. For unit quaternions the right rotation acts first.
constexpr Quaternion operator*(const Quaternion& left, const Quaternion& right);
/// Negate the imaginary part. For a unit quaternion this gives the inverse rotation.
constexpr Quaternion conjugated(const Quaternion& quaternion);
/// Sum the squares of all four components.
constexpr Scalar squared_norm(const Quaternion& quaternion);
/// Return the Euclidean length in four dimensions.
Scalar norm(const Quaternion& quaternion);
/// Divide by the norm. Throws std::invalid_argument for a norm at or below machine epsilon.
Quaternion normalized(const Quaternion& quaternion);

// Implementation ======================================================================================================

constexpr Quaternion operator-(const Quaternion& quaternion) {
    return {-quaternion.w, -quaternion.x, -quaternion.y, -quaternion.z};
}

constexpr Quaternion operator*(const Quaternion& left, const Quaternion& right) {
    return {
        left.w * right.w - left.x * right.x - left.y * right.y - left.z * right.z,
        left.w * right.x + left.x * right.w + left.y * right.z - left.z * right.y,
        left.w * right.y - left.x * right.z + left.y * right.w + left.z * right.x,
        left.w * right.z + left.x * right.y - left.y * right.x + left.z * right.w,
    };
}

constexpr Quaternion conjugated(const Quaternion& quaternion) {
    return {quaternion.w, -quaternion.x, -quaternion.y, -quaternion.z};
}

constexpr Scalar squared_norm(const Quaternion& quaternion) {
    return quaternion.w * quaternion.w + quaternion.x * quaternion.x + quaternion.y * quaternion.y +
           quaternion.z * quaternion.z;
}

inline Scalar norm(const Quaternion& quaternion) { return std::sqrt(squared_norm(quaternion)); }

inline Quaternion normalized(const Quaternion& quaternion) {
    const Scalar quaternion_norm = norm(quaternion);
    if (quaternion_norm <= std::numeric_limits<Scalar>::epsilon()) {
        throw std::invalid_argument("Cannot normalize a zero quaternion");
    }
    return {quaternion.w / quaternion_norm, quaternion.x / quaternion_norm, quaternion.y / quaternion_norm,
            quaternion.z / quaternion_norm};
}

}  // namespace spatia
