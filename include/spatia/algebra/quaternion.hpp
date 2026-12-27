#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>

#include "spatia/config.hpp"

namespace spatia {

/// @addtogroup quaternion
/// @{

/// A quaternion with one real component and three imaginary components.
///
/// Supply the scalar first, followed by the coefficients of i, j and k.
/// A rotation by the angle @f$\theta@f$ about the unit axis @f$\mathbf u=(u_x,u_y,u_z)@f$,
/// with the sign given by the @ref rotation_signs "right-hand rule", corresponds to
/// @f[
/// c=\cos(\theta/2),\quad s=\sin(\theta/2),\quad
/// q=(c,\ u_xs,\ u_ys,\ u_zs).
/// @f]
/// A unit quaternion acts on a vector by the @ref hamilton_product "Hamilton product"
/// @f$(0,\mathbf v')=q(0,\mathbf v)\overline q@f$.
/// For +90 degrees about +Z, set @f$h=\sqrt{2}/2@f$. The first product gives
/// @f$(h,0,0,h)(0,1,0,0)=(0,h,h,0)@f$. Multiplying on the right by
/// @f$(h,0,0,-h)@f$ gives @f$(0,0,1,0)@f$, so +X maps to +Y.
/// @snippet{trimleft} examples.cpp quaternion
///
/// For a normalized quaternion (w, x, y, z), the equivalent matrix acting on column vectors is
/// @f[
/// R(q)=\begin{pmatrix}
/// 1-2(y^2+z^2)&2(xy-wz)&2(xz+wy)\\[2pt]
/// 2(xy+wz)&1-2(x^2+z^2)&2(yz-wx)\\[2pt]
/// 2(xz-wy)&2(yz+wx)&1-2(x^2+y^2)
/// \end{pmatrix}.
/// @f]
/// Negating all four components leaves every matrix entry unchanged. Matrix-to-quaternion
/// conversion chooses the sign that makes the first nonzero component in (w, x, y, z) positive.
/// Conjugation negates only the vector part and reverses the rotation.
/// @see @ref spatia::conjugated "conjugated", @ref spatia::normalized "normalized",
/// @ref rotation_representations for a round trip through a quaternion.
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
    /// Construct a quaternion from its scalar and three imaginary components, preserving its magnitude.
    constexpr Quaternion(Scalar w_value, Scalar x_value, Scalar y_value, Scalar z_value)
        : w(w_value), x(x_value), y(y_value), z(z_value) {}
    /// Compare components exactly. Opposite signs give distinct values even for the same rotation.
    constexpr bool operator==(const Quaternion&) const = default;
};

/// Negate all four components, preserving the represented rotation.
constexpr Quaternion operator-(const Quaternion& quaternion);
/// Hamilton product. For unit quaternions the right rotation acts first.
///
/// @anchor hamilton_product
/// For left operand @f$p=(a,b,c,d)@f$ and right operand @f$q=(w,x,y,z)@f$, the scalar-first result is
/// @f[
/// \begin{aligned}
/// (pq)_w &= aw-bx-cy-dz,\\[2pt]
/// (pq)_x &= ax+bw+cz-dy,\\[2pt]
/// (pq)_y &= ay-bz+cw+dx,\\[2pt]
/// (pq)_z &= az+by-cx+dw.
/// \end{aligned}
/// @f]
/// For example, @f$ij=k@f$ while @f$ji=-k@f$. In vector form, the cross product uses the
/// left vector part first, with @f$\mathbf u=(b,c,d)@f$ and @f$\mathbf v=(x,y,z)@f$.
/// @f[
/// (a,\mathbf u)(b,\mathbf v)=(ab-\mathbf u\cdot\mathbf v,\;a\mathbf v+b\mathbf u+\mathbf u\times\mathbf v).
/// @f]
/// @see @ref spatia::conjugated "conjugated", @ref spatia::normalized "normalized"
constexpr Quaternion operator*(const Quaternion& left, const Quaternion& right);
/// Negate the imaginary part. For a unit quaternion this gives the inverse rotation.
///
/// @f[
/// \overline q=(w,-x,-y,-z),\qquad q\overline q=(\lVert q\rVert^2,0,0,0).
/// @f]
/// @see @ref spatia::squared_norm "squared_norm"
constexpr Quaternion conjugated(const Quaternion& quaternion);
/// Return the squared magnitude of the quaternion.
///
/// Use this to compare magnitudes without evaluating a square root.
/// @f[
/// \lVert q\rVert^2=w^2+x^2+y^2+z^2.
/// @f]
/// @see @ref spatia::norm(const Quaternion&) "norm", @ref spatia::normalized "normalized"
constexpr Scalar squared_norm(const Quaternion& quaternion);
/// Return the Euclidean length in four dimensions.
///
/// @f[
/// \lVert q\rVert=\sqrt{w^2+x^2+y^2+z^2}.
/// @f]
/// @see @ref spatia::squared_norm "squared_norm", @ref spatia::normalized "normalized"
Scalar norm(const Quaternion& quaternion);
/// Return a unit quaternion representing the same rotation.
/// @throws std::invalid_argument If the norm is non-finite or at most machine epsilon.
///
/// @f[
/// \hat q=(w/n,x/n,y/n,z/n),\qquad n=\sqrt{w^2+x^2+y^2+z^2}.
/// @f]
/// @see @ref spatia::norm(const Quaternion&) "norm", @ref spatia::squared_norm "squared_norm"
Quaternion normalized(const Quaternion& quaternion);

/// @}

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

namespace detail {

inline bool is_normalizable(const Quaternion& quaternion) noexcept {
    const Scalar length = norm(quaternion);
    return std::isfinite(length) && length > std::numeric_limits<Scalar>::epsilon();
}

}  // namespace detail

inline Quaternion normalized(const Quaternion& quaternion) {
    const Scalar quaternion_norm = norm(quaternion);
    if (!detail::is_normalizable(quaternion)) {
        throw std::invalid_argument("Cannot normalize a quaternion with a near-zero or non-finite norm");
    }
    return {quaternion.w / quaternion_norm, quaternion.x / quaternion_norm, quaternion.y / quaternion_norm,
            quaternion.z / quaternion_norm};
}

}  // namespace spatia
