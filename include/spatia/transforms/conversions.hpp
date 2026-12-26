#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "spatia/algebra/matrix_utils.hpp"
#include "spatia/algebra/quaternion.hpp"
#include "spatia/geometry/euler.hpp"
#include "spatia/transforms/affine.hpp"
#include "spatia/transforms/detail/angle_matrix.hpp"
#include "spatia/transforms/detail/nearest_rotation.hpp"
#include "spatia/transforms/detail/quaternion_matrix.hpp"
#include "spatia/transforms/perspective_projection.hpp"
#include "spatia/transforms/projective.hpp"
#include "spatia/transforms/reflection.hpp"
#include "spatia/transforms/rigid.hpp"
#include "spatia/transforms/rotation.hpp"
#include "spatia/transforms/scaling.hpp"
#include "spatia/transforms/similarity.hpp"
#include "spatia/transforms/translation.hpp"

namespace spatia {

/// @addtogroup transforms
/// @{

/// The default tolerance of the narrowing conversions below, expressed as an
/// absolute error on matrix entries and translation coordinates.
inline constexpr Scalar default_narrowing_tolerance = Scalar{1e-9};

/// Require the input matrix to satisfy the orthogonality test within an absolute tolerance.
struct Checked {
    /// Maximum entrywise error of the Gram matrix relative to the identity.
    Scalar tolerance = default_narrowing_tolerance;
    /// Select a custom tolerance, for example `checked(1e-6)`.
    constexpr Checked operator()(Scalar value) const { return {value}; }
};

/// Select a closest proper rotation in Frobenius norm.
struct Nearest {};

/// Validate the input matrix, using the default or a caller-supplied tolerance.
inline constexpr Checked checked{};
/// Fit a rotation to the input matrix.
inline constexpr Nearest nearest{};

/// @name Constructing a rotation (make_rotation)
/// Build a rotation from the source frame to the destination frame. In 2D a positive angle turns positive X
/// toward positive Y. In 3D supply intrinsic angles about Z, Y′ and X″, or a quaternion.
/// Apply the @ref rotation_signs "right-hand rule" to each moving axis in 3D. In 2D with +X right and
/// +Y down, positive turns appear clockwise. Non-finite angles or quaternion norms throw std::invalid_argument.
/// @see @ref spatia::Quaternion "Quaternion" for the scalar-first half-angle formula.
/// @{
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> make_rotation(const EulerZYX<From, To>& angles_of_from_in_to);

/// Interpret the quaternion as the orientation of the source axes in the destination frame.
///
/// The input is first normalized to a unit quaternion @f$q@f$. A near-zero norm throws std::invalid_argument.
/// The rotation then maps the coordinates of a vector @f$\mathbf v@f$ by the
/// @ref hamilton_product "Hamilton product" with @f$q@f$ and its conjugate @f$\overline q@f$.
/// @f[
/// (0,\mathbf v_{\mathrm{To}})=q\,(0,\mathbf v_{\mathrm{From}})\,\overline q.
/// @f]
/// Both @f$q@f$ and @f$-q@f$ give the same rotation.
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> make_rotation(const Quaternion& orientation_of_from_in_to);

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Rotation<From, To> make_rotation(Angle angle_of_from_in_to);

/// Import a proper rotation matrix with `checked` or `checked(tolerance)`. Each entry of the Gram matrix must
/// differ from identity by at most the tolerance, and the determinant must be positive.
/// Invalid input throws std::invalid_argument. The accepted entries are preserved.
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Rotation<From, To> make_rotation(const SquareMatrix<dimension_v<From>>& matrix, Checked policy);

/// Fit a proper rotation with `nearest`. Minimize the Frobenius distance to the finite input matrix.
/// A tie gives one minimizer. The zero matrix gives identity. Non-finite entries throw std::invalid_argument.
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
Rotation<From, To> make_rotation(const SquareMatrix<dimension_v<From>>& matrix, Nearest);
/// @}

/// Place the source frame by the position of its origin in the destination frame. Both frames have aligned axes.
/// The destination frame follows from the point, so `make_translation<Robot>(Point<World>{8, 6})` is enough.
template <class From, class To>
constexpr Translation<From, To> make_translation(const Point<To>& origin_of_from_in_to);

/// @name Placing a frame (make_rigid)
/// Place the source frame by the position of its origin and the orientation of its axes, both in the destination
/// frame. The source origin always maps to the given point.
///
/// Give the orientation as an angle in 2D, or as a quaternion or intrinsic Euler angles in 3D.
/// They have the same meaning as in @ref spatia::make_rotation "make_rotation".
/// The destination frame follows from the point. Euler angles determine the source frame as well.
/// @snippet{trimleft} examples.cpp rigid
/// @{
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Rigid<From, To> make_rigid(const Point<To>& origin_of_from_in_to, Angle angle_of_from_in_to);

/// Interpret the quaternion as the orientation of the source axes in the destination frame.
///
/// The input is first normalized to a unit quaternion @f$q@f$. A near-zero norm throws std::invalid_argument.
/// A point @f$\mathbf p@f$ is rotated by @f$q@f$ and then shifted by the source origin @f$\mathbf t@f$.
/// @f[
/// (0,\mathbf p_{\mathrm{To}})=q\,(0,\mathbf p_{\mathrm{From}})\,\overline q+(0,\mathbf t).
/// @f]
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rigid<From, To> make_rigid(const Point<To>& origin_of_from_in_to, const Quaternion& orientation_of_from_in_to);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rigid<From, To> make_rigid(const Point<To>& origin_of_from_in_to, const EulerZYX<From, To>& angles_of_from_in_to);

/// Place the source origin and use the orientation of an existing rotation.
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Rigid<From, To> make_rigid(const Point<To>& origin, const Rotation<From, To>& rotation);
/// @}

/// @name Constructing a similarity (make_similarity)
/// Combine the source origin and orientation expressed in the destination frame with a uniform scale. The origin and
/// orientation have the same meaning as in @ref spatia::make_rigid "make_rigid". The scale is the length of one
/// source unit in destination units. A scale that is not positive and finite throws std::invalid_argument.
/// @snippet{trimleft} examples.cpp similarity
/// @{
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Similarity<From, To> make_similarity(const Point<To>& origin_of_from_in_to, Angle angle_of_from_in_to, Scalar scale);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Similarity<From, To> make_similarity(const Point<To>& origin_of_from_in_to, const Quaternion& orientation_of_from_in_to,
                                     Scalar scale);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Similarity<From, To> make_similarity(const Point<To>& origin_of_from_in_to,
                                     const EulerZYX<From, To>& angles_of_from_in_to, Scalar scale);

/// Combine a source origin and a rotation with a uniform scale.
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Similarity<From, To> make_similarity(const Point<To>& origin, const Rotation<From, To>& rotation,
                                               Scalar scale);

/// Import an orthogonal matrix, including a possible reflection, with `checked` or `checked(tolerance)`.
/// The orthogonality test applies before scaling. Invalid input throws std::invalid_argument.
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Similarity<From, To> make_similarity(const Point<To>& origin,
                                               const SquareMatrix<dimension_v<From>>& orthogonal, Scalar scale,
                                               Checked policy);
/// @}

/// Scale about the shared origin. A nonpositive or non-finite factor throws std::invalid_argument.
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Scaling<From, To> make_scaling(Scalar factor);

/// Map the source origin to the given point and displacements by the given linear map.
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Affine<From, To> make_affine(const Point<To>& origin, const SquareMatrix<dimension_v<From>>& linear);

/// Apply a homogeneous matrix whose last row determines the output weight.
template <class From, class To>
    requires(dimension_v<From> >= 2 && dimension_v<To> >= 2)
constexpr Projective<From, To> make_projective(const Matrix<dimension_v<To> + 1, dimension_v<From> + 1>& matrix);

/// Project onto the image using the two focal lengths and image centre. Zero focal lengths throw std::invalid_argument.
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 2)
PerspectiveProjection<From, To> make_perspective_projection(Scalar scale_x, Scalar scale_y, Scalar center_x,
                                                            Scalar center_y);

/// Recover viewing directions using the two focal lengths and image centre. Zero focal lengths throw
/// std::invalid_argument.
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 3)
PerspectiveUnprojection<From, To> make_perspective_unprojection(Scalar scale_x, Scalar scale_y, Scalar center_x,
                                                                Scalar center_y);

/// Scale each axis by its own factor about the shared origin.
///
/// A negative factor reverses its axis. A zero factor flattens it, and the map then has no inverse. Such a map still
/// transforms points and displacements. It throws std::invalid_argument for a plane, for its inverse and
/// for a direction or a line that collapses.
///
/// Use @ref spatia::Scaling "Scaling" for equal factors. It preserves angles and stays a
/// @ref spatia::Similarity "Similarity" when composed with a rotation.
/// @snippet{trimleft} examples.cpp axis_scaling
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To>)
constexpr Affine<From, To> make_axis_scaling(const Vec<dimension_v<From>>& factors);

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

/// Encode the 3D rotation as a unit quaternion. The first nonzero component in (w, x, y, z) is positive.
/// @see @ref spatia::Quaternion "Quaternion" for the axis and half-angle convention.
template <class From, class To>
Quaternion to_quaternion(const Rotation<From, To>& transform);

/// Recover the signed angle from +X of To to +X of From, positive toward +Y of To.
/// With zero-based indices, atan2(R(1,0), R(0,0)) returns a value in [−pi, pi].
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Angle to_angle(const Rotation<From, To>& transform);

/// @name Rotation matrices (to_matrix)
/// Obtain the matrix acting on column vectors. For a Rotation the result is a reference. Euler angles produce the
/// product of the Z, Y and X rotation matrices, in that order. A quaternion is normalized first and a
/// near-zero norm throws std::invalid_argument.
/// @see @ref spatia::Quaternion "Quaternion" for the matrix entries and @ref spatia::EulerZYX for the axis order.
/// @{
template <class From, class To>
constexpr const Matrix<dimension_v<From>, dimension_v<To>>& to_matrix(const Rotation<From, To>& transform);

Matrix<3, 3> to_matrix(const Quaternion& quaternion);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Matrix<3, 3> to_matrix(const EulerZYX<From, To>& angles);
/// @}

// Bidirectional conversions: expose the forward and reverse mappings in one
// object, preserving the transform kind.

/// @name Bidirectional mappings (to_bidirectional)
/// Bundle the forward and reverse mappings for use in a transform graph. An affine transform must have an
/// invertible linear part. A projective transform must have an invertible matrix between frames of equal dimension.
/// Otherwise the function throws std::invalid_argument. For perspective mappings, the reverse path recovers a direction
/// from a pixel and a plane from an image line. It cannot recover depth.
/// @{
template <class From, class To>
constexpr BiRotation<From, To> to_bidirectional(const Rotation<From, To>& transform);

template <class From, class To>
constexpr BiTranslation<From, To> to_bidirectional(const Translation<From, To>& transform);

template <class From, class To>
constexpr BiRigid<From, To> to_bidirectional(const Rigid<From, To>& transform);

template <class From, class To>
BiAffine<From, To> to_bidirectional(const Affine<From, To>& transform);

template <class From, class To>
constexpr BiScaling<From, To> to_bidirectional(const Scaling<From, To>& transform);

template <class From, class To>
BiReflection<From, To> to_bidirectional(const Reflection<From, To>& transform);

template <class From, class To>
constexpr BiSimilarity<From, To> to_bidirectional(const Similarity<From, To>& transform);

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To>)
BiProjective<From, To> to_bidirectional(const Projective<From, To>& transform);

template <class FromSpace, class ToPlane>
BiPerspectiveProjection<FromSpace, ToPlane> to_bidirectional(
    const PerspectiveProjection<FromSpace, ToPlane>& transform);

template <class FromPlane, class ToSpace>
BiPerspectiveProjection<ToSpace, FromPlane> to_bidirectional(
    const PerspectiveUnprojection<FromPlane, ToSpace>& transform);
/// @}

// Widening conversions: every transform kind is a special case of the more
// general ones, so these always succeed.

/// @name Affine representation (to_affine)
/// Express the mapping as a linear part followed by an offset. A pure rotation has zero offset. A pure
/// translation uses the identity matrix. A scaling uses a multiple of it and a reflection uses @f$I-2nn^{\mathsf T}@f$.
/// Rigid motions and similarities supply both parts.
/// @{
template <class From, class To>
constexpr Affine<From, To> to_affine(const Rotation<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> to_affine(const Translation<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> to_affine(const Rigid<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> to_affine(const Scaling<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> to_affine(const Reflection<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> to_affine(const Similarity<From, To>& transform);
/// @}

/// @name Similarity representation (to_similarity)
/// Represent the same mapping as a uniform scale, an orthogonal matrix and an offset. Rotations, translations, rigid
/// motions and reflections have unit scale.
/// @{
template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Rotation<From, To>& transform);

template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Translation<From, To>& transform);

template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Rigid<From, To>& transform);

template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Scaling<From, To>& transform);

template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Reflection<From, To>& transform);
/// @}

/// @name Rigid representation (to_rigid)
/// Represent the same motion as a rotation and a translation. The missing component is the identity rotation
/// or a zero translation.
/// @{
template <class From, class To>
constexpr Rigid<From, To> to_rigid(const Rotation<From, To>& transform);

template <class From, class To>
constexpr Rigid<From, To> to_rigid(const Translation<From, To>& transform);
/// @}

/// @name Homogeneous representation (to_projective)
/// Embed the mapping in a homogeneous matrix. Affine maps and their special cases preserve unit weight. Perspective
/// projection uses the input Z coordinate as the weight in a 3 × 4 matrix.
/// @{
template <class From, class To>
Projective<From, To> to_projective(const Affine<From, To>& transform);

template <class From, class To>
Projective<From, To> to_projective(const Rigid<From, To>& transform);

template <class From, class To>
Projective<From, To> to_projective(const Rotation<From, To>& transform);

template <class From, class To>
Projective<From, To> to_projective(const Translation<From, To>& transform);

template <class From, class To>
Projective<From, To> to_projective(const Scaling<From, To>& transform);

template <class From, class To>
Projective<From, To> to_projective(const Reflection<From, To>& transform);

template <class From, class To>
Projective<From, To> to_projective(const Similarity<From, To>& transform);

template <class FromSpace, class ToPlane>
Projective<FromSpace, ToPlane> to_projective(const PerspectiveProjection<FromSpace, ToPlane>& transform);
/// @}

// Narrowing conversions: the general transform must already satisfy the
// invariant of the narrower kind, up to `tolerance`, otherwise the conversion
// throws `std::invalid_argument`.

/// Recover a similarity from an affine map, retaining its offset.
/// The linear part must be a nonzero multiple of an orthogonal matrix, which may include a reflection. Otherwise the
/// function throws std::invalid_argument. The tolerance applies after dividing the linear part by the scale.
template <class From, class To>
Similarity<From, To> as_similarity(const Affine<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);

/// @name Narrowing to a rigid motion (as_rigid)
/// Recover a rigid motion from a more general map, retaining its offset.
/// A linear part that is not orthonormal within tolerance throws std::invalid_argument.
///
/// A reflection also throws, although it preserves distances. It reverses handedness, so no angle,
/// quaternion or Euler angles can describe it. Keep such a map as a @ref spatia::Similarity "Similarity" or an
/// @ref spatia::Affine "Affine".
/// @{
template <class From, class To>
Rigid<From, To> as_rigid(const Affine<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);

template <class From, class To>
Rigid<From, To> as_rigid(const Similarity<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);
/// @}

/// @name Narrowing to a rotation (as_rotation)
/// Recover a pure rotation about the origin. The offset must vanish within tolerance and an affine
/// map must also have an orthonormal linear part that is not a reflection. A failed check throws
/// std::invalid_argument.
/// @{
template <class From, class To>
Rotation<From, To> as_rotation(const Affine<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);

template <class From, class To>
Rotation<From, To> as_rotation(const Rigid<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);
/// @}

/// @name Narrowing to a translation (as_translation)
/// Recover a pure shift between aligned frames. The linear part must agree with the identity within
/// tolerance. A failed check throws std::invalid_argument.
/// @snippet{trimleft} examples.cpp narrow
/// @{
template <class From, class To>
Translation<From, To> as_translation(const Affine<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);

template <class From, class To>
Translation<From, To> as_translation(const Rigid<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);
/// @}

/// @}

// Implementation ======================================================================================================

namespace detail {

template <std::size_t Dimension>
constexpr void check_orthogonal(const SquareMatrix<Dimension>& matrix, Checked policy) {
    if (!(policy.tolerance >= 0 && policy.tolerance <= std::numeric_limits<Scalar>::max())) {
        throw std::invalid_argument("The tolerance must be nonnegative and finite");
    }
    const auto product = transposed(matrix) * matrix;
    for (std::size_t row = 0; row < Dimension; ++row) {
        for (std::size_t column = row; column < Dimension; ++column) {
            const Scalar error = product(row, column) - (row == column ? Scalar{1} : Scalar{});
            if (!(error >= -policy.tolerance && error <= policy.tolerance)) {
                throw std::invalid_argument("Expected an orthogonal matrix");
            }
        }
    }
}

}  // namespace detail

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Rotation<From, To> make_rotation(const SquareMatrix<dimension_v<From>>& matrix, Checked policy) {
    detail::check_orthogonal(matrix, policy);
    if (!(detail::determinant(matrix) > Scalar{})) {
        throw std::invalid_argument("A rotation must preserve orientation");
    }
    return detail::TransformAccess::make<Rotation<From, To>>(matrix);
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
Rotation<From, To> make_rotation(const SquareMatrix<dimension_v<From>>& matrix, Nearest) {
    return detail::TransformAccess::make<Rotation<From, To>>(detail::nearest_rotation(matrix));
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Rigid<From, To> make_rigid(const Point<To>& origin, const Rotation<From, To>& rotation) {
    return detail::TransformAccess::make<Rigid<From, To>>(rotation.to_matrix(), origin);
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Similarity<From, To> make_similarity(const Point<To>& origin, const Rotation<From, To>& rotation,
                                               Scalar scale) {
    return detail::TransformAccess::make<Similarity<From, To>>(origin, rotation.to_matrix(), scale);
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Similarity<From, To> make_similarity(const Point<To>& origin,
                                               const SquareMatrix<dimension_v<From>>& orthogonal, Scalar scale,
                                               Checked policy) {
    detail::check_orthogonal(orthogonal, policy);
    if (detail::determinant(orthogonal) == Scalar{}) {
        throw std::invalid_argument("An orthogonal map must be invertible");
    }
    return detail::TransformAccess::make<Similarity<From, To>>(origin, orthogonal, scale);
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Scaling<From, To> make_scaling(Scalar factor) {
    return detail::TransformAccess::make<Scaling<From, To>>(factor);
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
constexpr Affine<From, To> make_affine(const Point<To>& origin, const SquareMatrix<dimension_v<From>>& linear) {
    return detail::TransformAccess::make<Affine<From, To>>(linear, origin - Point<To>{});
}

template <class From, class To>
    requires(dimension_v<From> >= 2 && dimension_v<To> >= 2)
constexpr Projective<From, To> make_projective(const Matrix<dimension_v<To> + 1, dimension_v<From> + 1>& matrix) {
    return detail::TransformAccess::make<Projective<From, To>>(matrix);
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 2)
PerspectiveProjection<From, To> make_perspective_projection(Scalar scale_x, Scalar scale_y, Scalar center_x,
                                                            Scalar center_y) {
    return detail::TransformAccess::make<PerspectiveProjection<From, To>>(scale_x, scale_y, center_x, center_y);
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 3)
PerspectiveUnprojection<From, To> make_perspective_unprojection(Scalar scale_x, Scalar scale_y, Scalar center_x,
                                                                Scalar center_y) {
    return detail::TransformAccess::make<PerspectiveUnprojection<From, To>>(scale_x, scale_y, center_x, center_y);
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> make_rotation(const EulerZYX<From, To>& angles_of_from_in_to) {
    if (!std::isfinite(angles_of_from_in_to.z().to_radians()) ||
        !std::isfinite(angles_of_from_in_to.y().to_radians()) ||
        !std::isfinite(angles_of_from_in_to.x().to_radians())) {
        throw std::invalid_argument("Euler angles must be finite");
    }
    return detail::TransformAccess::make<Rotation<From, To>>(rotation_z(angles_of_from_in_to.z()) *
                                                             rotation_y(angles_of_from_in_to.y()) *
                                                             rotation_x(angles_of_from_in_to.x()));
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> make_rotation(const Quaternion& orientation_of_from_in_to) {
    return detail::TransformAccess::make<Rotation<From, To>>(
        detail::quaternion_rotation_matrix(orientation_of_from_in_to));
}

template <class From, class To>
constexpr Translation<From, To> make_translation(const Point<To>& origin_of_from_in_to) {
    return detail::TransformAccess::make<Translation<From, To>>(origin_of_from_in_to - Point<To>{});
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Rigid<From, To> make_rigid(const Point<To>& origin_of_from_in_to, Angle angle_of_from_in_to) {
    return make_rigid(origin_of_from_in_to, make_rotation<From, To>(angle_of_from_in_to));
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rigid<From, To> make_rigid(const Point<To>& origin_of_from_in_to, const Quaternion& orientation_of_from_in_to) {
    return make_rigid(origin_of_from_in_to, make_rotation<From, To>(orientation_of_from_in_to));
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rigid<From, To> make_rigid(const Point<To>& origin_of_from_in_to, const EulerZYX<From, To>& angles_of_from_in_to) {
    return make_rigid(origin_of_from_in_to, make_rotation<From, To>(angles_of_from_in_to));
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Similarity<From, To> make_similarity(const Point<To>& origin_of_from_in_to, Angle angle_of_from_in_to, Scalar scale) {
    return make_similarity(origin_of_from_in_to, make_rotation<From, To>(angle_of_from_in_to), scale);
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Similarity<From, To> make_similarity(const Point<To>& origin_of_from_in_to, const Quaternion& orientation_of_from_in_to,
                                     Scalar scale) {
    return make_similarity(origin_of_from_in_to, make_rotation<From, To>(orientation_of_from_in_to), scale);
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Similarity<From, To> make_similarity(const Point<To>& origin_of_from_in_to,
                                     const EulerZYX<From, To>& angles_of_from_in_to, Scalar scale) {
    return make_similarity(origin_of_from_in_to, make_rotation<From, To>(angles_of_from_in_to), scale);
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To>)
constexpr Affine<From, To> make_axis_scaling(const Vec<dimension_v<From>>& factors) {
    Matrix<dimension_v<From>, dimension_v<From>> linear;
    for (std::size_t i = 0; i < dimension_v<From>; ++i) {
        linear(i, i) = factors[i];
    }
    return make_affine<From>(Point<To>{}, linear);
}

template <class From, class To>
EulerZYX<From, To> to_euler_zyx(const Rotation<From, To>& transform) {
    const auto& rotation = transform.to_matrix();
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
Quaternion to_quaternion(const Rotation<From, To>& transform) {
    return transform.to_quaternion();
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Rotation<From, To> make_rotation(Angle angle_of_from_in_to) {
    if (!std::isfinite(angle_of_from_in_to.to_radians())) {
        throw std::invalid_argument("A rotation angle must be finite");
    }
    const Scalar cosine = cos(angle_of_from_in_to);
    const Scalar sine = sin(angle_of_from_in_to);
    return detail::TransformAccess::make<Rotation<From, To>>(Matrix<2, 2>{cosine, -sine, sine, cosine});
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Angle to_angle(const Rotation<From, To>& transform) {
    const auto& rotation = transform.to_matrix();
    return from_radians(std::atan2(rotation(1, 0), rotation(0, 0)));
}

template <class From, class To>
constexpr const Matrix<dimension_v<From>, dimension_v<To>>& to_matrix(const Rotation<From, To>& transform) {
    return transform.to_matrix();
}

inline Matrix<3, 3> to_matrix(const Quaternion& quaternion) { return detail::quaternion_rotation_matrix(quaternion); }

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Matrix<3, 3> to_matrix(const EulerZYX<From, To>& angles) {
    return make_rotation(angles).to_matrix();
}

template <class From, class To>
constexpr BiRotation<From, To> to_bidirectional(const Rotation<From, To>& transform) {
    return detail::TransformAccess::make<BiRotation<From, To>>(transform);
}

template <class From, class To>
constexpr BiTranslation<From, To> to_bidirectional(const Translation<From, To>& transform) {
    return detail::TransformAccess::make<BiTranslation<From, To>>(transform);
}

template <class From, class To>
constexpr BiRigid<From, To> to_bidirectional(const Rigid<From, To>& transform) {
    return detail::TransformAccess::make<BiRigid<From, To>>(transform);
}

template <class From, class To>
BiAffine<From, To> to_bidirectional(const Affine<From, To>& transform) {
    return detail::TransformAccess::make<BiAffine<From, To>>(transform);
}

template <class From, class To>
constexpr BiScaling<From, To> to_bidirectional(const Scaling<From, To>& transform) {
    return detail::TransformAccess::make<BiScaling<From, To>>(transform);
}

template <class From, class To>
BiReflection<From, To> to_bidirectional(const Reflection<From, To>& transform) {
    return detail::TransformAccess::make<BiReflection<From, To>>(transform);
}

template <class From, class To>
constexpr BiSimilarity<From, To> to_bidirectional(const Similarity<From, To>& transform) {
    return detail::TransformAccess::make<BiSimilarity<From, To>>(transform);
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To>)
BiProjective<From, To> to_bidirectional(const Projective<From, To>& transform) {
    return detail::TransformAccess::make<BiProjective<From, To>>(transform);
}

template <class FromSpace, class ToPlane>
BiPerspectiveProjection<FromSpace, ToPlane> to_bidirectional(
    const PerspectiveProjection<FromSpace, ToPlane>& transform) {
    return detail::TransformAccess::make<BiPerspectiveProjection<FromSpace, ToPlane>>(transform);
}

template <class FromPlane, class ToSpace>
BiPerspectiveProjection<ToSpace, FromPlane> to_bidirectional(
    const PerspectiveUnprojection<FromPlane, ToSpace>& transform) {
    return to_bidirectional(transform.inverse());
}

template <class From, class To>
constexpr Affine<From, To> to_affine(const Rotation<From, To>& transform) {
    return make_affine<From>(Point<To>{}, transform.to_matrix());
}

template <class From, class To>
constexpr Affine<From, To> to_affine(const Translation<From, To>& transform) {
    return detail::TransformAccess::make<Affine<From, To>>(identity_matrix<dimension_v<From>>(),
                                                           transform.translation());
}

template <class From, class To>
constexpr Affine<From, To> to_affine(const Rigid<From, To>& transform) {
    return make_affine<From>(transform.origin_of_from_in_to(), transform.rotation());
}

namespace detail {

template <std::size_t Dimension>
constexpr Matrix<Dimension, Dimension> scaled(Matrix<Dimension, Dimension> matrix, Scalar factor) {
    for (std::size_t row = 0; row < Dimension; ++row) {
        for (std::size_t column = 0; column < Dimension; ++column) {
            matrix(row, column) *= factor;
        }
    }
    return matrix;
}

// The linear part I - 2nn^T of a reflection across a mirror with the given unit normal.
template <std::size_t Dimension>
constexpr Matrix<Dimension, Dimension> reflection_matrix(const Vec<Dimension>& normal) {
    auto result = identity_matrix<Dimension>();
    for (std::size_t row = 0; row < Dimension; ++row) {
        for (std::size_t column = 0; column < Dimension; ++column) {
            result(row, column) -= Scalar{2} * normal[row] * normal[column];
        }
    }
    return result;
}

}  // namespace detail

template <class From, class To>
constexpr Affine<From, To> to_affine(const Scaling<From, To>& transform) {
    return to_affine(to_similarity(transform));
}

template <class From, class To>
constexpr Affine<From, To> to_affine(const Reflection<From, To>& transform) {
    return to_affine(to_similarity(transform));
}

template <class From, class To>
constexpr Affine<From, To> to_affine(const Similarity<From, To>& transform) {
    return detail::TransformAccess::make<Affine<From, To>>(
        detail::scaled<dimension_v<From>>(transform.orthogonal(), transform.scale()),
        transform.origin_of_from_in_to() - Point<To>{});
}

template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Rotation<From, To>& transform) {
    return to_similarity(to_rigid(transform));
}

template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Translation<From, To>& transform) {
    return to_similarity(to_rigid(transform));
}

template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Rigid<From, To>& transform) {
    return detail::TransformAccess::make<Similarity<From, To>>(transform.origin_of_from_in_to(), transform.rotation(),
                                                               Scalar{1});
}

template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Scaling<From, To>& transform) {
    return detail::TransformAccess::make<Similarity<From, To>>(Point<To>{}, identity_matrix<dimension_v<From>>(),
                                                               transform.factor());
}

template <class From, class To>
constexpr Similarity<From, To> to_similarity(const Reflection<From, To>& transform) {
    return detail::TransformAccess::make<Similarity<From, To>>(
        transform(Point<From>{}), detail::reflection_matrix<dimension_v<From>>(to_vector(transform.normal()).to_vec()),
        Scalar{1});
}

template <class From, class To>
constexpr Rigid<From, To> to_rigid(const Rotation<From, To>& transform) {
    return make_rigid(Point<To>{}, transform);
}

template <class From, class To>
constexpr Rigid<From, To> to_rigid(const Translation<From, To>& transform) {
    return make_rigid(transform(Point<From>{}), Rotation<From, To>{});
}

namespace detail {

// Packs a linear part and an offset into a homogeneous matrix.
template <std::size_t Dimension>
Matrix<Dimension + 1, Dimension + 1> homogeneous_matrix(const Matrix<Dimension, Dimension>& linear,
                                                        const Vec<Dimension>& offset) {
    Matrix<Dimension + 1, Dimension + 1> result;
    for (std::size_t row = 0; row < Dimension; ++row) {
        for (std::size_t column = 0; column < Dimension; ++column) {
            result(row, column) = linear(row, column);
        }
        result(row, Dimension) = offset[row];
    }
    result(Dimension, Dimension) = Scalar{1};
    return result;
}

}  // namespace detail

template <class From, class To>
Projective<From, To> to_projective(const Affine<From, To>& transform) {
    return make_projective<From, To>(
        detail::homogeneous_matrix<dimension_v<From>>(transform.linear(), transform.translation().to_vec()));
}

template <class From, class To>
Projective<From, To> to_projective(const Rigid<From, To>& transform) {
    return to_projective(to_affine(transform));
}

template <class From, class To>
Projective<From, To> to_projective(const Rotation<From, To>& transform) {
    return to_projective(to_affine(transform));
}

template <class From, class To>
Projective<From, To> to_projective(const Translation<From, To>& transform) {
    return to_projective(to_affine(transform));
}

template <class From, class To>
Projective<From, To> to_projective(const Scaling<From, To>& transform) {
    return to_projective(to_affine(transform));
}

template <class From, class To>
Projective<From, To> to_projective(const Reflection<From, To>& transform) {
    return to_projective(to_affine(transform));
}

template <class From, class To>
Projective<From, To> to_projective(const Similarity<From, To>& transform) {
    return to_projective(to_affine(transform));
}

template <class FromSpace, class ToPlane>
Projective<FromSpace, ToPlane> to_projective(const PerspectiveProjection<FromSpace, ToPlane>& transform) {
    // Dividing by the third coordinate is exactly what the homogeneous
    // representation does for free, so the projection is linear here: the
    // weight row copies that coordinate.
    return make_projective<FromSpace, ToPlane>(
        Matrix<3, 4>{transform.scale_x(), Scalar{}, transform.center_x(), Scalar{}, Scalar{}, transform.scale_y(),
                     transform.center_y(), Scalar{}, Scalar{}, Scalar{}, Scalar{1}, Scalar{}});
}

namespace detail {

template <std::size_t Dimension>
bool is_near_zero(const Vec<Dimension>& coordinates, Scalar tolerance) {
    for (std::size_t i = 0; i < Dimension; ++i) {
        if (!(std::abs(coordinates[i]) <= tolerance)) {
            return false;
        }
    }
    return true;
}

}  // namespace detail

template <class From, class To>
Similarity<From, To> as_similarity(const Affine<From, To>& transform, Scalar tolerance) {
    constexpr std::size_t dimension = dimension_v<From>;
    // Every column of sQ has length s. The largest one is zero only for a zero matrix.
    Scalar scale{};
    for (std::size_t column = 0; column < dimension; ++column) {
        Vec<dimension> axis{};
        for (std::size_t row = 0; row < dimension; ++row) {
            axis[row] = transform.linear()(row, column);
        }
        scale = std::max(scale, norm(axis));
    }
    if (!(scale > Scalar{})) {
        throw std::invalid_argument("Affine transform is not a similarity: its linear part is zero");
    }
    const auto orthogonal = detail::scaled<dimension>(transform.linear(), Scalar{1} / scale);
    return make_similarity<From>(Point<To>{} + transform.translation(), orthogonal, scale, checked(tolerance));
}

template <class From, class To>
Rigid<From, To> as_rigid(const Similarity<From, To>& transform, Scalar tolerance) {
    return as_rigid(to_affine(transform), tolerance);
}

template <class From, class To>
Rigid<From, To> as_rigid(const Affine<From, To>& transform, Scalar tolerance) {
    return make_rigid(Point<To>{} + transform.translation(),
                      make_rotation<From, To>(transform.linear(), checked(tolerance)));
}

template <class From, class To>
Rotation<From, To> as_rotation(const Affine<From, To>& transform, Scalar tolerance) {
    if (!detail::is_near_zero(transform.translation().to_vec(), tolerance)) {
        throw std::invalid_argument("Affine transform is not a rotation: it translates the origin");
    }
    return as_rotation(as_rigid(transform, tolerance), tolerance);
}

template <class From, class To>
Rotation<From, To> as_rotation(const Rigid<From, To>& transform, Scalar tolerance) {
    if (!detail::is_near_zero(transform.origin_of_from_in_to().to_vec(), tolerance)) {
        throw std::invalid_argument("Rigid transform is not a rotation: it translates the origin");
    }
    return detail::TransformAccess::make<Rotation<From, To>>(transform.rotation());
}

template <class From, class To>
Translation<From, To> as_translation(const Affine<From, To>& transform, Scalar tolerance) {
    return as_translation(as_rigid(transform, tolerance), tolerance);
}

template <class From, class To>
Translation<From, To> as_translation(const Rigid<From, To>& transform, Scalar tolerance) {
    const auto difference = transform.rotation();
    const auto identity = identity_matrix<dimension_v<From>>();
    for (std::size_t row = 0; row < dimension_v<From>; ++row) {
        for (std::size_t column = 0; column < dimension_v<From>; ++column) {
            if (!(std::abs(difference(row, column) - identity(row, column)) <= tolerance)) {
                throw std::invalid_argument("Rigid transform is not a translation: it rotates the axes");
            }
        }
    }
    return make_translation<From>(transform.origin_of_from_in_to());
}

}  // namespace spatia
