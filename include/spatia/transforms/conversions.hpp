#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "spatia/algebra/detail/quaternion_matrix.hpp"
#include "spatia/algebra/matrix_utils.hpp"
#include "spatia/algebra/quaternion.hpp"
#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/euler.hpp"
#include "spatia/transforms/affine.hpp"
#include "spatia/transforms/detail/angle_matrix.hpp"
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

/// @name Constructing a rotation (rotation)
/// Build a rotation from the source frame to the destination frame. In 2D a positive angle turns positive X
/// toward positive Y. In 3D supply intrinsic angles about Z, Y′ and X″, or a quaternion.
/// Apply the @ref rotation_signs "right-hand rule" to each moving axis in 3D. In 2D with +X right and
/// +Y down, positive turns appear clockwise.
/// @throws std::invalid_argument If an angle or the quaternion norm is non-finite.
/// @see @ref spatia::Quaternion "Quaternion" for the scalar-first half-angle formula.
/// @{
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> rotation(const EulerZYX<From, To>& angles_of_from_in_to);

/// Interpret the quaternion as the orientation of the source axes in the destination frame.
///
/// The input is first normalized to a unit quaternion @f$q@f$.
/// The rotation then maps the coordinates of a vector @f$\mathbf v@f$ by the
/// @ref hamilton_product "Hamilton product" with @f$q@f$ and its conjugate @f$\overline q@f$.
/// @f[
/// (0,\mathbf v_{\mathrm{To}})=q\,(0,\mathbf v_{\mathrm{From}})\,\overline q.
/// @f]
/// Both @f$q@f$ and @f$-q@f$ give the same rotation.
/// @throws std::invalid_argument If the quaternion norm is non-finite or at most machine epsilon.
template <class From, class To>
Rotation<From, To> rotation(const Quaternion& orientation_of_from_in_to);

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Rotation<From, To> rotation(Angle angle_of_from_in_to);

/// Take a matrix with orthonormal columns and determinant +1. The columns are the source axes in the destination frame.
/// Use @ref spatia::nearest_rotation_matrix "nearest_rotation_matrix" to fit one to measured or rounded data.
/// @throws std::invalid_argument If the matrix is not a proper rotation.
template <class From, class To>
constexpr Rotation<From, To> rotation(const Matrix<dimension_v<From>, dimension_v<From>>& axes_of_from_in_to);
/// @}

/// Place the source frame by the position of its origin in the destination frame. Both frames have aligned axes.
/// The destination frame follows from the point, so `translation<Robot>(Point<World>{8, 6})` is enough.
/// @throws std::invalid_argument If an origin coordinate is non-finite.
template <class From, class To>
constexpr Translation<From, To> translation(const Point<To>& origin_of_from_in_to);

/// Scale all axes by the length of one source unit in destination units. The frames share their origin.
/// @throws std::invalid_argument If the factor is not positive and finite.
/// @snippet{trimleft} examples.cpp scaling
template <class From, class To>
constexpr Scaling<From, To> scaling(Scalar factor);

/// @name Placing a frame (rigid)
/// Place the source frame by the position of its origin and the orientation of its axes, both in the destination
/// frame. The source origin always maps to the given point.
///
/// Give the orientation as an angle in 2D, as a quaternion or intrinsic Euler angles in 3D, or as a rotation matrix.
/// They have the same meaning as in @ref spatia::rotation "rotation".
/// The destination frame follows from the point. Euler angles determine the source frame as well.
/// @throws std::invalid_argument If an origin coordinate, angle or quaternion norm is non-finite.
/// @snippet{trimleft} examples.cpp rigid
/// @{
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Rigid<From, To> rigid(const Point<To>& origin_of_from_in_to, Angle angle_of_from_in_to);

/// Interpret the quaternion as the orientation of the source axes in the destination frame.
///
/// The input is first normalized to a unit quaternion @f$q@f$.
/// A point @f$\mathbf p@f$ is rotated by @f$q@f$ and then shifted by the source origin @f$\mathbf t@f$.
/// @f[
/// (0,\mathbf p_{\mathrm{To}})=q\,(0,\mathbf p_{\mathrm{From}})\,\overline q+(0,\mathbf t).
/// @f]
/// @throws std::invalid_argument If an origin coordinate or the quaternion norm is non-finite,
/// or the norm is at most machine epsilon.
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rigid<From, To> rigid(const Point<To>& origin_of_from_in_to, const Quaternion& orientation_of_from_in_to);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rigid<From, To> rigid(const Point<To>& origin_of_from_in_to, const EulerZYX<From, To>& angles_of_from_in_to);

/// @throws std::invalid_argument If the matrix is not a proper rotation or an origin coordinate is non-finite.
template <class From, class To>
constexpr Rigid<From, To> rigid(const Point<To>& origin_of_from_in_to,
                                const Matrix<dimension_v<From>, dimension_v<From>>& axes_of_from_in_to);
/// @}

/// @name Constructing a similarity (similarity)
/// Combine the source origin and orientation expressed in the destination frame with a uniform scale. The origin and
/// orientation have the same meaning as in @ref spatia::rigid "rigid". The scale is the length of one
/// source unit in destination units.
/// @throws std::invalid_argument If an input is non-finite, the scale is nonpositive, or the quaternion
/// norm is non-finite or at most machine epsilon.
/// @snippet{trimleft} examples.cpp similarity
/// @{
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Similarity<From, To> similarity(const Point<To>& origin_of_from_in_to, Angle angle_of_from_in_to, Scalar scale);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Similarity<From, To> similarity(const Point<To>& origin_of_from_in_to, const Quaternion& orientation_of_from_in_to,
                                Scalar scale);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Similarity<From, To> similarity(const Point<To>& origin_of_from_in_to, const EulerZYX<From, To>& angles_of_from_in_to,
                                Scalar scale);

/// Take an orthogonal matrix, which can include a reflection.
/// @throws std::invalid_argument If the matrix is not orthogonal, the scale is nonpositive or an input is non-finite.
template <class From, class To>
constexpr Similarity<From, To> similarity(const Point<To>& origin_of_from_in_to,
                                          const Matrix<dimension_v<From>, dimension_v<From>>& orthogonal, Scalar scale);
/// @}

/// Place the source origin in the destination frame and map displacements from it by the linear matrix.
/// The columns are the images of the source unit vectors.
/// @throws std::invalid_argument If a coefficient or an origin coordinate is non-finite.
/// @snippet{trimleft} examples.cpp affine
template <class From, class To>
constexpr Affine<From, To> affine(const Point<To>& origin_of_from_in_to,
                                  const Matrix<dimension_v<From>, dimension_v<From>>& linear);

/// Take a homogeneous matrix acting on column vectors. Its last row determines the output weight.
/// @throws std::invalid_argument If an entry is non-finite.
template <class From, class To>
constexpr Projective<From, To> projective(const Matrix<dimension_v<To> + 1, dimension_v<From> + 1>& homogeneous_matrix);

/// @name Scaling each axis separately (axis_scaling)
/// Scale each axis by its own factor about the shared origin.
///
/// A negative factor reverses its axis. A zero factor flattens it, and the map then has no inverse. Such a map still
/// transforms points and displacements. It throws std::invalid_argument for a plane, for its inverse and
/// for a direction or a line that collapses.
///
/// Use @ref spatia::scaling "scaling" for equal factors. It preserves angles and stays a
/// @ref spatia::Similarity "Similarity" when composed with a rotation.
/// @throws std::invalid_argument If a factor is non-finite.
/// @snippet{trimleft} examples.cpp axis_scaling
/// @{
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
constexpr Affine<From, To> axis_scaling(Scalar x, Scalar y);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
constexpr Affine<From, To> axis_scaling(Scalar x, Scalar y, Scalar z);
/// @}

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

/// Recover the signed angle from +X of To to +X of From, positive toward +Y of To.
/// With zero-based indices, atan2(R(1,0), R(0,0)) returns a value in [−pi, pi].
template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Angle to_angle(const Rotation<From, To>& transform);

/// @name Converting to a rotation matrix (to_matrix)
/// Obtain the rotation matrix acting on column vectors. Euler angles produce the
/// product of the Z, Y and X rotation matrices, in that order. A quaternion is normalized first and a
/// near-zero norm throws std::invalid_argument.
/// @see @ref spatia::Quaternion "Quaternion" for the matrix entries and @ref spatia::EulerZYX for the axis order.
/// @{
Matrix<3, 3> to_matrix(const Quaternion& quaternion);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Matrix<3, 3> to_matrix(const EulerZYX<From, To>& angles);
/// @}

// Bidirectional conversions: expose the forward and reverse mappings in one
// object, preserving the transform kind.

/// @name Bidirectional mappings (bidirectional)
/// Bundle the forward and reverse mappings for use in a transform graph. An affine transform must have an
/// invertible linear part. A projective transform must have an invertible matrix between frames of equal dimension.
/// Otherwise the function throws std::invalid_argument. For perspective mappings, the reverse path recovers a direction
/// from a pixel and a plane from an image line. It cannot recover depth.
/// @{
template <class From, class To>
constexpr BiRotation<From, To> bidirectional(const Rotation<From, To>& transform);

template <class From, class To>
constexpr BiTranslation<From, To> bidirectional(const Translation<From, To>& transform);

template <class From, class To>
constexpr BiRigid<From, To> bidirectional(const Rigid<From, To>& transform);

template <class From, class To>
BiAffine<From, To> bidirectional(const Affine<From, To>& transform);

template <class From, class To>
constexpr BiScaling<From, To> bidirectional(const Scaling<From, To>& transform);

template <class From, class To>
BiReflection<From, To> bidirectional(const Reflection<From, To>& transform);

template <class From, class To>
constexpr BiSimilarity<From, To> bidirectional(const Similarity<From, To>& transform);

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To>)
BiProjective<From, To> bidirectional(const Projective<From, To>& transform);

template <class FromSpace, class ToPlane>
BiPerspectiveProjection<FromSpace, ToPlane> bidirectional(const PerspectiveProjection<FromSpace, ToPlane>& transform);

template <class FromPlane, class ToSpace>
BiPerspectiveProjection<ToSpace, FromPlane> bidirectional(const PerspectiveUnprojection<FromPlane, ToSpace>& transform);
/// @}

/// The default absolute tolerance of the narrowing conversions below.
inline constexpr Scalar default_narrowing_tolerance = invariant::orthogonality_tolerance;

// Widening conversions: every transform kind is a special case of the more
// general ones, so these always succeed.

/// @name Affine representation (affine)
/// Express the mapping as a linear part followed by an offset. A pure rotation has zero offset. A pure
/// translation uses the identity matrix. A scaling uses a multiple of it and a reflection uses @f$I-2nn^{\mathsf T}@f$.
/// Rigid motions and similarities supply both parts.
/// @{
template <class From, class To>
constexpr Affine<From, To> affine(const Rotation<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> affine(const Translation<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> affine(const Rigid<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> affine(const Scaling<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> affine(const Reflection<From, To>& transform);

template <class From, class To>
constexpr Affine<From, To> affine(const Similarity<From, To>& transform);
/// @}

/// @name Similarity representation (similarity)
/// Represent the same mapping as a uniform scale, an orthogonal matrix and an offset. Rotations, translations, rigid
/// motions and reflections have unit scale.
/// @{
template <class From, class To>
constexpr Similarity<From, To> similarity(const Rotation<From, To>& transform);

template <class From, class To>
constexpr Similarity<From, To> similarity(const Translation<From, To>& transform);

template <class From, class To>
constexpr Similarity<From, To> similarity(const Rigid<From, To>& transform);

template <class From, class To>
constexpr Similarity<From, To> similarity(const Scaling<From, To>& transform);

template <class From, class To>
constexpr Similarity<From, To> similarity(const Reflection<From, To>& transform);
/// @}

/// @name Rigid representation (rigid)
/// Represent the same motion as a rotation and a translation. The missing component is the identity rotation
/// or a zero translation.
/// @{
template <class From, class To>
constexpr Rigid<From, To> rigid(const Rotation<From, To>& transform);

template <class From, class To>
constexpr Rigid<From, To> rigid(const Translation<From, To>& transform);
/// @}

namespace detail {

// Leading template parameter of an overload that always deduces its frames. It keeps the overload out of a call such
// as projective<A, B>(matrix), which would otherwise instantiate transforms between frames of unsupported dimensions.
enum class DeduceFrames { only };

}  // namespace detail

/// @name Homogeneous representation (projective)
/// Embed the mapping in a homogeneous matrix. Affine maps and their special cases preserve unit weight. Perspective
/// projection uses the input Z coordinate as the weight in a 3 × 4 matrix.
/// @{
template <detail::DeduceFrames = detail::DeduceFrames::only, class From, class To>
Projective<From, To> projective(const Affine<From, To>& transform);

template <detail::DeduceFrames = detail::DeduceFrames::only, class From, class To>
Projective<From, To> projective(const Rigid<From, To>& transform);

template <detail::DeduceFrames = detail::DeduceFrames::only, class From, class To>
Projective<From, To> projective(const Rotation<From, To>& transform);

template <detail::DeduceFrames = detail::DeduceFrames::only, class From, class To>
Projective<From, To> projective(const Translation<From, To>& transform);

template <detail::DeduceFrames = detail::DeduceFrames::only, class From, class To>
Projective<From, To> projective(const Scaling<From, To>& transform);

template <detail::DeduceFrames = detail::DeduceFrames::only, class From, class To>
Projective<From, To> projective(const Reflection<From, To>& transform);

template <detail::DeduceFrames = detail::DeduceFrames::only, class From, class To>
Projective<From, To> projective(const Similarity<From, To>& transform);

template <detail::DeduceFrames = detail::DeduceFrames::only, class FromSpace, class ToPlane>
Projective<FromSpace, ToPlane> projective(const PerspectiveProjection<FromSpace, ToPlane>& transform);
/// @}

// Narrowing conversions: the general transform must already satisfy the
// invariant of the narrower kind, otherwise the conversion throws
// `std::invalid_argument`. A tolerance covers only the part that the narrower
// kind drops.

/// Recover a similarity from an affine map, retaining its offset.
/// @throws std::invalid_argument If the linear part is not a positive multiple of an orthogonal matrix. The orthogonal
/// matrix can be a reflection.
template <class From, class To>
Similarity<From, To> as_similarity(const Affine<From, To>& transform);

/// @name Narrowing to a rigid motion (as_rigid)
/// Recover a rigid motion from a map that preserves distances and handedness, retaining its offset. The tolerance
/// applies to the scale of a similarity.
/// A reflection reverses handedness, so no angle,
/// quaternion or Euler angles can describe it. Keep such a map as a @ref spatia::Similarity "Similarity" or an
/// @ref spatia::Affine "Affine".
/// @throws std::invalid_argument If the tolerance is negative or non-finite, or the transform fails these checks.
/// @{
template <class From, class To>
Rigid<From, To> as_rigid(const Affine<From, To>& transform);

template <class From, class To>
Rigid<From, To> as_rigid(const Similarity<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);
/// @}

/// @name Narrowing to a rotation (as_rotation)
/// Recover a pure rotation about the origin. The offset must vanish within tolerance and the linear part must be a
/// proper rotation.
/// @throws std::invalid_argument If the tolerance is negative or non-finite, or the transform fails these checks.
/// @{
template <class From, class To>
Rotation<From, To> as_rotation(const Affine<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);

template <class From, class To>
Rotation<From, To> as_rotation(const Rigid<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);
/// @}

/// @name Narrowing to a translation (as_translation)
/// Recover a pure shift between aligned frames. The linear part must agree with the identity within
/// tolerance.
/// @throws std::invalid_argument If the tolerance is negative or non-finite, or the transform fails this check.
/// @snippet{trimleft} examples.cpp narrow
/// @{
template <class From, class To>
Translation<From, To> as_translation(const Affine<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);

template <class From, class To>
Translation<From, To> as_translation(const Rigid<From, To>& transform, Scalar tolerance = default_narrowing_tolerance);
/// @}

/// @}

// Implementation ======================================================================================================

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> rotation(const EulerZYX<From, To>& angles_of_from_in_to) {
    return detail::Unchecked::construct<Rotation<From, To>>(rotation_z(angles_of_from_in_to.z()) *
                                                            rotation_y(angles_of_from_in_to.y()) *
                                                            rotation_x(angles_of_from_in_to.x()));
}

template <class From, class To>
Rotation<From, To> rotation(const Quaternion& orientation_of_from_in_to) {
    return detail::Unchecked::construct<Rotation<From, To>>(
        detail::quaternion_rotation_matrix(orientation_of_from_in_to));
}

template <class From, class To>
constexpr Translation<From, To> translation(const Point<To>& origin_of_from_in_to) {
    return Translation<From, To>(origin_of_from_in_to - Point<To>{});
}

template <class From, class To>
constexpr Scaling<From, To> scaling(Scalar factor) {
    return Scaling<From, To>(factor);
}

template <class From, class To>
constexpr Rotation<From, To> rotation(const Matrix<dimension_v<From>, dimension_v<From>>& axes_of_from_in_to) {
    return detail::Unchecked::construct<Rotation<From, To>>(assure<invariant::special_orthogonal>(
        axes_of_from_in_to, "matrix", "Cannot create a Rotation (nearest_rotation_matrix fits inexact data)"));
}

template <class From, class To>
constexpr Rigid<From, To> rigid(const Point<To>& origin_of_from_in_to,
                                const Matrix<dimension_v<From>, dimension_v<From>>& axes_of_from_in_to) {
    return detail::Unchecked::construct<Rigid<From, To>>(
        assure<invariant::special_orthogonal>(axes_of_from_in_to, "matrix",
                                              "Cannot create a Rigid (nearest_rotation_matrix fits inexact data)"),
        origin_of_from_in_to);
}

template <class From, class To>
constexpr Similarity<From, To> similarity(const Point<To>& origin_of_from_in_to,
                                          const Matrix<dimension_v<From>, dimension_v<From>>& orthogonal,
                                          Scalar scale) {
    return detail::Unchecked::construct<Similarity<From, To>>(
        origin_of_from_in_to, assure<invariant::orthogonal>(orthogonal, "matrix", "Cannot create a Similarity"), scale);
}

template <class From, class To>
constexpr Affine<From, To> affine(const Point<To>& origin_of_from_in_to,
                                  const Matrix<dimension_v<From>, dimension_v<From>>& linear) {
    return Affine<From, To>(linear, origin_of_from_in_to - Point<To>{});
}

template <class From, class To>
constexpr Projective<From, To> projective(
    const Matrix<dimension_v<To> + 1, dimension_v<From> + 1>& homogeneous_matrix) {
    return Projective<From, To>(homogeneous_matrix);
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Rigid<From, To> rigid(const Point<To>& origin_of_from_in_to, Angle angle_of_from_in_to) {
    return detail::Unchecked::construct<Rigid<From, To>>(to_matrix(rotation<From, To>(angle_of_from_in_to)),
                                                         origin_of_from_in_to);
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rigid<From, To> rigid(const Point<To>& origin_of_from_in_to, const Quaternion& orientation_of_from_in_to) {
    return detail::Unchecked::construct<Rigid<From, To>>(to_matrix(orientation_of_from_in_to), origin_of_from_in_to);
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rigid<From, To> rigid(const Point<To>& origin_of_from_in_to, const EulerZYX<From, To>& angles_of_from_in_to) {
    return detail::Unchecked::construct<Rigid<From, To>>(to_matrix(angles_of_from_in_to), origin_of_from_in_to);
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Similarity<From, To> similarity(const Point<To>& origin_of_from_in_to, Angle angle_of_from_in_to, Scalar scale) {
    return detail::Unchecked::construct<Similarity<From, To>>(
        origin_of_from_in_to, to_matrix(rotation<From, To>(angle_of_from_in_to)), scale);
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Similarity<From, To> similarity(const Point<To>& origin_of_from_in_to, const Quaternion& orientation_of_from_in_to,
                                Scalar scale) {
    return detail::Unchecked::construct<Similarity<From, To>>(origin_of_from_in_to,
                                                              to_matrix(orientation_of_from_in_to), scale);
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Similarity<From, To> similarity(const Point<To>& origin_of_from_in_to, const EulerZYX<From, To>& angles_of_from_in_to,
                                Scalar scale) {
    return detail::Unchecked::construct<Similarity<From, To>>(origin_of_from_in_to, to_matrix(angles_of_from_in_to),
                                                              scale);
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
constexpr Affine<From, To> axis_scaling(Scalar x, Scalar y) {
    return affine<From>(Point<To>{}, Matrix<2, 2>{x, 0, 0, y});
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
constexpr Affine<From, To> axis_scaling(Scalar x, Scalar y, Scalar z) {
    return affine<From>(Point<To>{}, Matrix<3, 3>{x, 0, 0, 0, y, 0, 0, 0, z});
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
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Rotation<From, To> rotation(Angle angle_of_from_in_to) {
    validate(angle_of_from_in_to.to_radians());
    const Scalar cosine = cos(angle_of_from_in_to);
    const Scalar sine = sin(angle_of_from_in_to);
    return detail::Unchecked::construct<Rotation<From, To>>(Matrix<2, 2>{cosine, -sine, sine, cosine});
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Angle to_angle(const Rotation<From, To>& transform) {
    const auto rotation = to_matrix(transform);
    return from_radians(std::atan2(rotation(1, 0), rotation(0, 0)));
}

inline Matrix<3, 3> to_matrix(const Quaternion& quaternion) { return detail::quaternion_rotation_matrix(quaternion); }

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Matrix<3, 3> to_matrix(const EulerZYX<From, To>& angles) {
    return to_matrix(rotation(angles));
}

template <class From, class To>
constexpr BiRotation<From, To> bidirectional(const Rotation<From, To>& transform) {
    return {transform};
}

template <class From, class To>
constexpr BiTranslation<From, To> bidirectional(const Translation<From, To>& transform) {
    return {transform};
}

template <class From, class To>
constexpr BiRigid<From, To> bidirectional(const Rigid<From, To>& transform) {
    return {transform};
}

template <class From, class To>
BiAffine<From, To> bidirectional(const Affine<From, To>& transform) {
    return {transform};
}

template <class From, class To>
constexpr BiScaling<From, To> bidirectional(const Scaling<From, To>& transform) {
    return {transform};
}

template <class From, class To>
BiReflection<From, To> bidirectional(const Reflection<From, To>& transform) {
    return {transform};
}

template <class From, class To>
constexpr BiSimilarity<From, To> bidirectional(const Similarity<From, To>& transform) {
    return {transform};
}

template <class From, class To>
    requires(dimension_v<From> == dimension_v<To>)
BiProjective<From, To> bidirectional(const Projective<From, To>& transform) {
    return {transform};
}

template <class FromSpace, class ToPlane>
BiPerspectiveProjection<FromSpace, ToPlane> bidirectional(const PerspectiveProjection<FromSpace, ToPlane>& transform) {
    return {transform.scale_x(), transform.scale_y(), transform.center_x(), transform.center_y()};
}

template <class FromPlane, class ToSpace>
BiPerspectiveProjection<ToSpace, FromPlane> bidirectional(
    const PerspectiveUnprojection<FromPlane, ToSpace>& transform) {
    return {transform.scale_x(), transform.scale_y(), transform.center_x(), transform.center_y()};
}

template <class From, class To>
constexpr Affine<From, To> affine(const Rotation<From, To>& transform) {
    return affine<From>(Point<To>{}, to_matrix(transform));
}

template <class From, class To>
constexpr Affine<From, To> affine(const Translation<From, To>& transform) {
    return affine<From>(transform(Point<From>{}), identity_matrix<dimension_v<From>>());
}

template <class From, class To>
constexpr Affine<From, To> affine(const Rigid<From, To>& transform) {
    return affine<From>(transform.origin_of_from_in_to(), transform.rotation());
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
constexpr Affine<From, To> affine(const Scaling<From, To>& transform) {
    return affine(similarity(transform));
}

template <class From, class To>
constexpr Affine<From, To> affine(const Reflection<From, To>& transform) {
    return affine(similarity(transform));
}

template <class From, class To>
constexpr Affine<From, To> affine(const Similarity<From, To>& transform) {
    return affine<From>(transform.origin_of_from_in_to(),
                        detail::scaled<dimension_v<From>>(transform.orthogonal(), transform.scale()));
}

template <class From, class To>
constexpr Similarity<From, To> similarity(const Rotation<From, To>& transform) {
    return similarity(rigid(transform));
}

template <class From, class To>
constexpr Similarity<From, To> similarity(const Translation<From, To>& transform) {
    return similarity(rigid(transform));
}

template <class From, class To>
constexpr Similarity<From, To> similarity(const Rigid<From, To>& transform) {
    return detail::Unchecked::construct<Similarity<From, To>>(transform.origin_of_from_in_to(), transform.rotation(),
                                                              Scalar{1});
}

template <class From, class To>
constexpr Similarity<From, To> similarity(const Scaling<From, To>& transform) {
    return detail::Unchecked::construct<Similarity<From, To>>(Point<To>{}, identity_matrix<dimension_v<From>>(),
                                                              transform.factor());
}

template <class From, class To>
constexpr Similarity<From, To> similarity(const Reflection<From, To>& transform) {
    return detail::Unchecked::construct<Similarity<From, To>>(
        transform(Point<From>{}), detail::reflection_matrix<dimension_v<From>>(to_vector(transform.normal()).to_vec()),
        Scalar{1});
}

template <class From, class To>
constexpr Rigid<From, To> rigid(const Rotation<From, To>& transform) {
    return detail::Unchecked::construct<Rigid<From, To>>(to_matrix(transform), Point<To>{});
}

template <class From, class To>
constexpr Rigid<From, To> rigid(const Translation<From, To>& transform) {
    return detail::Unchecked::construct<Rigid<From, To>>(identity_matrix<dimension_v<From>>(),
                                                         transform(Point<From>{}));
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

template <detail::DeduceFrames, class From, class To>
Projective<From, To> projective(const Affine<From, To>& transform) {
    return projective<From, To>(
        detail::homogeneous_matrix<dimension_v<From>>(transform.linear(), transform.translation().to_vec()));
}

template <detail::DeduceFrames, class From, class To>
Projective<From, To> projective(const Rigid<From, To>& transform) {
    return projective(affine(transform));
}

template <detail::DeduceFrames, class From, class To>
Projective<From, To> projective(const Rotation<From, To>& transform) {
    return projective(affine(transform));
}

template <detail::DeduceFrames, class From, class To>
Projective<From, To> projective(const Translation<From, To>& transform) {
    return projective(affine(transform));
}

template <detail::DeduceFrames, class From, class To>
Projective<From, To> projective(const Scaling<From, To>& transform) {
    return projective(affine(transform));
}

template <detail::DeduceFrames, class From, class To>
Projective<From, To> projective(const Reflection<From, To>& transform) {
    return projective(affine(transform));
}

template <detail::DeduceFrames, class From, class To>
Projective<From, To> projective(const Similarity<From, To>& transform) {
    return projective(affine(transform));
}

template <detail::DeduceFrames, class FromSpace, class ToPlane>
Projective<FromSpace, ToPlane> projective(const PerspectiveProjection<FromSpace, ToPlane>& transform) {
    // Dividing by the third coordinate is exactly what the homogeneous
    // representation does for free, so the projection is linear here: the
    // weight row copies that coordinate.
    return projective<FromSpace, ToPlane>(Matrix<3, 4>{transform.scale_x(), Scalar{}, transform.center_x(), Scalar{},
                                                       Scalar{}, transform.scale_y(), transform.center_y(), Scalar{},
                                                       Scalar{}, Scalar{}, Scalar{1}, Scalar{}});
}

namespace detail {

inline void check_tolerance(Scalar tolerance) {
    if (!is_valid(tolerance) || tolerance < 0) throw std::invalid_argument("Tolerance must be finite and nonnegative");
}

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
Similarity<From, To> as_similarity(const Affine<From, To>& transform) {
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
    constexpr auto error = "Affine transform is not a similarity";
    assure<detail::scale_properties>(scale, "scale", error);
    const auto orthogonal = assure<invariant::orthogonal>(
        detail::scaled<dimension>(transform.linear(), Scalar{1} / scale), "linear part without the scale", error);
    return detail::Unchecked::construct<Similarity<From, To>>(Point<To>{} + transform.translation(), orthogonal, scale);
}

template <class From, class To>
Rigid<From, To> as_rigid(const Similarity<From, To>& transform, Scalar tolerance) {
    detail::check_tolerance(tolerance);
    if (!(std::abs(transform.scale() - Scalar{1}) <= tolerance)) {
        throw std::invalid_argument("Similarity transform is not rigid: it changes distances");
    }
    if (transform.reverses_orientation()) {
        throw std::invalid_argument("Similarity transform is not rigid: it includes a reflection");
    }
    return detail::Unchecked::construct<Rigid<From, To>>(transform.orthogonal(), transform.origin_of_from_in_to());
}

template <class From, class To>
Rigid<From, To> as_rigid(const Affine<From, To>& transform) {
    // Accepting a reflection would break every later reading of the orientation without an error: the quaternion of
    // diag(1, 1, -1) comes out as the identity, and so does the 2D angle of diag(1, -1).
    return detail::Unchecked::construct<Rigid<From, To>>(
        assure<invariant::special_orthogonal>(transform.linear(), "linear part", "Affine transform is not rigid"),
        Point<To>{} + transform.translation());
}

template <class From, class To>
Rotation<From, To> as_rotation(const Affine<From, To>& transform, Scalar tolerance) {
    return as_rotation(as_rigid(transform), tolerance);
}

template <class From, class To>
Rotation<From, To> as_rotation(const Rigid<From, To>& transform, Scalar tolerance) {
    detail::check_tolerance(tolerance);
    if (!detail::is_near_zero(transform.origin_of_from_in_to().to_vec(), tolerance)) {
        throw std::invalid_argument("Rigid transform is not a rotation: it translates the origin");
    }
    return detail::Unchecked::construct<Rotation<From, To>>(transform.rotation());
}

template <class From, class To>
Translation<From, To> as_translation(const Affine<From, To>& transform, Scalar tolerance) {
    detail::check_tolerance(tolerance);
    for (std::size_t i = 0; i < dimension_v<From>; ++i) {
        Vec<dimension_v<From>> axis{};
        axis[i] = 1;
        if (!detail::is_near_zero(transform.linear() * axis - axis, tolerance)) {
            throw std::invalid_argument("The transform is not a translation: it changes the axes");
        }
    }
    return translation<From>(Point<To>{} + transform.translation());
}

template <class From, class To>
Translation<From, To> as_translation(const Rigid<From, To>& transform, Scalar tolerance) {
    return as_translation(affine(transform), tolerance);
}

}  // namespace spatia
