#pragma once

#include "spatia/algebra/angle.hpp"
#include "spatia/algebra/detail/quaternion_matrix.hpp"
#include "spatia/algebra/matrix.hpp"
#include "spatia/algebra/quaternion.hpp"
#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/coordinate_system.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/angle_matrix.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/detail/unchecked.hpp"
#include "spatia/transforms/inverse.hpp"
#include "spatia/transforms/unbound.hpp"

namespace spatia {

/// @addtogroup transforms
/// @{

/// A change of orientation between frames with a common origin.
///
/// Points and displacements rotate in the same way. The inverse uses the transpose.
///
/// @par 2D
/// For a signed angle @f$\theta@f$,
/// @f[
/// \begin{pmatrix}x'\\y'\end{pmatrix}=
/// \begin{pmatrix}\cos\theta&-\sin\theta\\[2pt]
/// \sin\theta&\cos\theta\end{pmatrix}
/// \begin{pmatrix}x\\y\end{pmatrix}.
/// @f]
///
/// @par 3D
/// For the intrinsic angles @f$z,y,x@f$ of @ref spatia::EulerZYX, write
/// @f$c_i=\cos i@f$ and @f$s_i=\sin i@f$ for each angle.
/// @f[
/// R_z(z)R_y(y)R_x(x)=
/// \begin{pmatrix}c_z c_y&c_z s_y s_x-s_z c_x&c_z s_y c_x+s_z s_x\\[2pt]
/// s_z c_y&s_z s_y s_x+c_z c_x&s_z s_y c_x-c_z s_x\\[2pt]
/// -s_y&c_y s_x&c_y c_x\end{pmatrix}.
/// @f]
/// The columns are the source axes expressed in the destination frame.
///
/// @par Example
/// For planar frames a positive quarter turn maps the positive X axis to the positive Y axis.
/// @snippet{trimleft} examples.cpp rotation
///
/// @par Related functions
/// - Create with @ref spatia::rotation "rotation" or @ref spatia::as_rotation "as_rotation".
/// - Turn about one axis with @ref spatia::rotation_around_x "rotation_around_x",
///   @ref spatia::rotation_around_y "rotation_around_y" or
///   @ref spatia::rotation_around_z "rotation_around_z" (3D).
/// - Describe it with @ref parameters "geometric parameters" using @ref spatia::to_euler_zyx "to_euler_zyx",
///   @ref spatia::to_rotation_quaternion "to_rotation_quaternion",
///   @ref spatia::to_rotation_matrix "to_rotation_matrix" and
///   @ref spatia::to_rotation_angle "to_rotation_angle" (2D).
/// - Export without frames with @ref spatia::to_matrix "to_matrix", @ref spatia::to_quaternion "to_quaternion" and
///   @ref spatia::to_angle "to_angle" (2D).
/// - Convert with @ref spatia::rigid "rigid", @ref spatia::similarity "similarity",
///   @ref spatia::affine "affine" and
///   @ref spatia::projective "projective".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::bidirectional "bidirectional".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
template <class From, class To>
class Rotation {
    static_assert(dimension_v<From> == dimension_v<To>);
    static_assert(dimension_v<From> == 2 || dimension_v<From> == 3);

   public:
    /// Number of spatial dimensions shared by both frames.
    static constexpr std::size_t dimension = dimension_v<From>;
    /// Input frame of the forward mapping.
    using FromSystem = From;
    /// Output frame of the forward mapping.
    using ToSystem = To;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Point<To>, Point<From>>, TransformSpec<Vector<To>, Vector<From>>,
                      TransformSpec<Dir<To>, Dir<From>>, TransformSpec<Line<To>, Line<From>>,
                      If<dimension == 3, TransformSpec<Plane<To>, Plane<From>>>>;

    /// Use the identity rotation.
    constexpr Rotation() : matrix_(identity_matrix<dimension>()) {}

    // The destination tag defaults, so each conversion is a single overload
    // that both plain calls and the transform graph can use.
    /// Rotate the position about the shared origin.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const;
    /// Rotate the displacement without translating it.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{matrix_ * vector.to_vec()};
    }
    /// Rotate the unit direction independently of the origin.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return dir_of((*this)(to_vector(direction)));
    }
    /// Rotate the directed line about the shared origin.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Rotate the plane normal while preserving the signed offset.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Rotate back into the source frame. For one axis this negates the
    /// angle. For a sequence, also reverse the order of the turns.
    constexpr Rotation<To, From> inverse() const {
        return detail::Unchecked::construct<Rotation<To, From>>(transposed(matrix_));
    }

   private:
    /// @cond
    friend struct detail::Unchecked;
    /// @endcond
    constexpr Rotation(detail::Unchecked,
                       const Constrained<Matrix<dimension, dimension>, invariant::special_orthogonal>& matrix)
        : matrix_(matrix) {}

    Constrained<Matrix<dimension, dimension>, invariant::special_orthogonal> matrix_;

    template <class A, class B>
    friend constexpr Matrix<dimension_v<A>, dimension_v<A>> to_matrix(const Rotation<A, B>&) noexcept;
};

/// @name Constructing a rotation (rotation)
/// Build a rotation from the source frame to the destination frame. In 2D a positive angle turns positive X
/// toward positive Y. With +X right and +Y down, positive turns appear clockwise.
/// Name both frames, because an angle, a quaternion and a matrix carry none.
/// @ref parameters "Geometric parameters" such as @ref spatia::EulerZYX "EulerZYX" carry them already.
/// @throws std::invalid_argument If an angle or the quaternion norm is non-finite.
/// @see @ref spatia::Quaternion "Quaternion" for the scalar-first half-angle formula.
/// @{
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

/// @name Rotating about a coordinate axis (rotation_around_x, rotation_around_y, rotation_around_z)
/// Build a 3D rotation about an axis shared by both frames. Use the @ref rotation_signs "right-hand rule" about the
/// positive axis.
/// @throws std::invalid_argument If the angle is non-finite.
/// @snippet{trimleft} examples.cpp rotation_around
/// @{
template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> rotation_around_x(Angle angle_of_from_in_to);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> rotation_around_y(Angle angle_of_from_in_to);

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> rotation_around_z(Angle angle_of_from_in_to);
/// @}

/// @name Rotating between unnamed frames (rotation, rotation_around_x, rotation_around_y, rotation_around_z)
/// Leave out both frames to build one step of a longer chain. The arguments have the same meaning.
/// @see @ref spatia::Unbound "Unbound"
/// @{
Rotation<Unbound<2>, Unbound<2>> rotation(Angle angle);

Rotation<Unbound<3>, Unbound<3>> rotation(const Quaternion& orientation);

template <std::size_t Dimension>
constexpr Rotation<Unbound<Dimension>, Unbound<Dimension>> rotation(const Matrix<Dimension, Dimension>& axes);

Rotation<Unbound<3>, Unbound<3>> rotation_around_x(Angle angle);

Rotation<Unbound<3>, Unbound<3>> rotation_around_y(Angle angle);

Rotation<Unbound<3>, Unbound<3>> rotation_around_z(Angle angle);
/// @}

/// @}

/// @addtogroup transforms
/// @{

/// A rotation and its inverse about the common origin of two frames.
///
/// The reverse matrix exchanges rows and columns.
///
/// @par 2D
/// Write @f$c=\cos\theta@f$ and @f$s=\sin\theta@f$.
/// @f[
/// R_{A\to B}=\begin{pmatrix}c&-s\\[2pt]
/// s&c\end{pmatrix},\qquad
/// R_{B\to A}=\begin{pmatrix}c&s\\[2pt]
/// -s&c\end{pmatrix}.
/// @f]
///
/// @par 3D
/// @f[
/// R_{A\to B}=\begin{pmatrix}r_{00}&r_{01}&r_{02}\\[2pt]
/// r_{10}&r_{11}&r_{12}\\[2pt]
/// r_{20}&r_{21}&r_{22}\end{pmatrix},\qquad
/// R_{B\to A}=\begin{pmatrix}r_{00}&r_{10}&r_{20}\\[2pt]
/// r_{01}&r_{11}&r_{21}\\[2pt]
/// r_{02}&r_{12}&r_{22}\end{pmatrix}.
/// @f]
///
/// @par Related functions
/// - Create with @ref spatia::rotation "rotation" followed by
///   @ref spatia::bidirectional "bidirectional".
/// - Read the forward orientation with @ref spatia::to_matrix(const BiRotation<A, B>&) "to_matrix" and
///   @ref spatia::to_quaternion(const BiRotation<A, B>&) "to_quaternion".
/// - Swap the frames with @ref spatia::inverse "inverse".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
/// @see @ref spatia::Rotation for the forward mapping.
template <class A, class B>
class BiRotation : public Rotation<A, B>, public Rotation<B, A> {
   public:
    /// Number of spatial dimensions shared by both frames.
    static constexpr std::size_t dimension = dimension_v<A>;
    /// Input frame of the forward mapping.
    using FromSystem = A;
    /// Output frame of the forward mapping.
    using ToSystem = B;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Point<B>, Point<A>>, TransformSpec<Point<A>, Point<B>>,
                      TransformSpec<Vector<B>, Vector<A>>, TransformSpec<Vector<A>, Vector<B>>,
                      TransformSpec<Dir<B>, Dir<A>>, TransformSpec<Dir<A>, Dir<B>>, TransformSpec<Line<B>, Line<A>>,
                      TransformSpec<Line<A>, Line<B>>, If<dimension == 3, TransformSpec<Plane<B>, Plane<A>>>,
                      If<dimension == 3, TransformSpec<Plane<A>, Plane<B>>>>;

    /// Map coincident frames with aligned axes in both directions.
    constexpr BiRotation() = default;
    /// Make the given mapping available in both directions.
    constexpr BiRotation(Rotation<A, B> forward) : Rotation<A, B>(forward), Rotation<B, A>(forward.inverse()) {}

    using Rotation<A, B>::operator();
    using Rotation<B, A>::operator();

    /// Exchange the forward and reverse mappings while retaining both directions.
    constexpr BiRotation<B, A> inverse() const { return BiRotation<B, A>{static_cast<const Rotation<B, A>&>(*this)}; }
};

/// @name Exporting a rotation matrix (to_matrix)
/// Return the matrix mapping source coordinates to destination coordinates. Its columns are the source axes in the
/// destination frame. For a BiRotation this is the forward mapping, from A to B.
/// @{
template <class From, class To>
constexpr Matrix<dimension_v<From>, dimension_v<From>> to_matrix(const Rotation<From, To>& rotation) noexcept;

template <class A, class B>
constexpr Matrix<dimension_v<A>, dimension_v<A>> to_matrix(const BiRotation<A, B>& rotation) noexcept;
/// @}

/// @name Exporting a quaternion (to_quaternion)
/// Encode the 3D rotation as a unit quaternion. The first nonzero component in (w, x, y, z) is positive.
/// For a BiRotation this is the forward mapping, from A to B.
/// @see @ref spatia::Quaternion "Quaternion" for the axis and half-angle convention.
/// @{
template <class From, class To>
    requires(dimension_v<From> == 3)
Quaternion to_quaternion(const Rotation<From, To>& rotation);

template <class A, class B>
    requires(dimension_v<A> == 3)
Quaternion to_quaternion(const BiRotation<A, B>& rotation);
/// @}

/// @}

// Implementation ======================================================================================================

template <class From, class To>
Rotation<From, To> rotation(const Quaternion& orientation_of_from_in_to) {
    return detail::Unchecked::construct<Rotation<From, To>>(
        detail::quaternion_rotation_matrix(orientation_of_from_in_to));
}

template <class From, class To>
constexpr Rotation<From, To> rotation(const Matrix<dimension_v<From>, dimension_v<From>>& axes_of_from_in_to) {
    return detail::Unchecked::construct<Rotation<From, To>>(assure<invariant::special_orthogonal>(
        axes_of_from_in_to, "matrix", "Cannot create a Rotation (nearest_rotation_matrix fits inexact data)"));
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> rotation_around_x(Angle angle_of_from_in_to) {
    return rotation<From, To>(rotation_x(angle_of_from_in_to));
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> rotation_around_y(Angle angle_of_from_in_to) {
    return rotation<From, To>(rotation_y(angle_of_from_in_to));
}

template <class From, class To>
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
Rotation<From, To> rotation_around_z(Angle angle_of_from_in_to) {
    return rotation<From, To>(rotation_z(angle_of_from_in_to));
}

template <class From, class To>
    requires(dimension_v<From> == 2 && dimension_v<To> == 2)
Rotation<From, To> rotation(Angle angle_of_from_in_to) {
    validate(angle_of_from_in_to.to_radians());
    const Scalar cosine = cos(angle_of_from_in_to);
    const Scalar sine = sin(angle_of_from_in_to);
    return detail::Unchecked::construct<Rotation<From, To>>(Matrix<2, 2>{cosine, -sine, sine, cosine});
}

inline Rotation<Unbound<2>, Unbound<2>> rotation(Angle angle) { return rotation<Unbound<2>, Unbound<2>>(angle); }

inline Rotation<Unbound<3>, Unbound<3>> rotation(const Quaternion& orientation) {
    return rotation<Unbound<3>, Unbound<3>>(orientation);
}

template <std::size_t Dimension>
constexpr Rotation<Unbound<Dimension>, Unbound<Dimension>> rotation(const Matrix<Dimension, Dimension>& axes) {
    return rotation<Unbound<Dimension>, Unbound<Dimension>>(axes);
}

inline Rotation<Unbound<3>, Unbound<3>> rotation_around_x(Angle angle) {
    return rotation_around_x<Unbound<3>, Unbound<3>>(angle);
}

inline Rotation<Unbound<3>, Unbound<3>> rotation_around_y(Angle angle) {
    return rotation_around_y<Unbound<3>, Unbound<3>>(angle);
}

inline Rotation<Unbound<3>, Unbound<3>> rotation_around_z(Angle angle) {
    return rotation_around_z<Unbound<3>, Unbound<3>>(angle);
}

template <class From, class To>
constexpr Point<To> Rotation<From, To>::operator()(const Point<From>& point, Tag<Point<To>>) const {
    return Point<To>{matrix_ * point.to_vec()};
}

template <class From, class To>
Line<To> Rotation<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(origin_projection_on(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Plane<To> Rotation<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    return spatia::plane((*this)(plane.normal()), plane.offset());
}

template <class From, class To>
constexpr Matrix<dimension_v<From>, dimension_v<From>> to_matrix(const Rotation<From, To>& rotation) noexcept {
    return rotation.matrix_;
}

template <class A, class B>
constexpr Matrix<dimension_v<A>, dimension_v<A>> to_matrix(const BiRotation<A, B>& rotation) noexcept {
    return to_matrix(static_cast<const Rotation<A, B>&>(rotation));
}

template <class From, class To>
    requires(dimension_v<From> == 3)
Quaternion to_quaternion(const Rotation<From, To>& rotation) {
    return detail::rotation_matrix_quaternion(to_matrix(rotation));
}

template <class A, class B>
    requires(dimension_v<A> == 3)
Quaternion to_quaternion(const BiRotation<A, B>& rotation) {
    return to_quaternion(static_cast<const Rotation<A, B>&>(rotation));
}

}  // namespace spatia
