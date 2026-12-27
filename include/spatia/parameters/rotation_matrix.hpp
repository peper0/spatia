#pragma once

#include "spatia/algebra/invariants.hpp"
#include "spatia/algebra/matrix.hpp"
#include "spatia/algebra/matrix_utils.hpp"
#include "spatia/config.hpp"
#include "spatia/transforms/conversions.hpp"
#include "spatia/transforms/pipe.hpp"
#include "spatia/transforms/rotation.hpp"

namespace spatia {

/// @addtogroup parameters
/// @{

/// A rotation between frames given by a matrix acting on column vectors.
///
/// @snippet{trimleft} examples.cpp rotation_matrix
template <class From, class To>
    requires(dimension_v<From> == dimension_v<To> && (dimension_v<From> == 2 || dimension_v<From> == 3))
struct RotationMatrix {
    /// Source frame of the rotation.
    using FromSystem = From;
    /// Destination frame of the rotation.
    using ToSystem = To;

    /// The columns are the source axes expressed in the destination frame, identity by default.
    Matrix<dimension_v<From>, dimension_v<From>> matrix = identity_matrix<dimension_v<From>>();

    /// Compare all entries exactly.
    constexpr bool operator==(const RotationMatrix&) const = default;
};

/// Construct the rotation described by the parameters.
/// Use @ref spatia::nearest_rotation_matrix "nearest_rotation_matrix" first to fit measured or rounded data.
/// @throws std::invalid_argument If the matrix is not a proper rotation.
template <class From, class To>
Rotation<From, To> rotation(const RotationMatrix<From, To>& axes);

/// Return the rotation matrix together with its frames.
template <class From, class To>
RotationMatrix<From, To> to_rotation_matrix(const Rotation<From, To>& transform);

/// @ingroup validation
/// The columns must be orthonormal and the determinant +1, within the same tolerance as in `rotation`.
template <class From, class To>
constexpr bool is_valid(const RotationMatrix<From, To>& axes) noexcept {
    return satisfies<invariant::special_orthogonal>(axes.matrix);
}

/// @}

namespace detail {

template <class A, class B>
inline constexpr bool is_value<RotationMatrix<A, B>> = true;

}  // namespace detail

// Implementation ======================================================================================================

template <class From, class To>
Rotation<From, To> rotation(const RotationMatrix<From, To>& axes) {
    return rotation<From, To>(axes.matrix);
}

template <class From, class To>
RotationMatrix<From, To> to_rotation_matrix(const Rotation<From, To>& transform) {
    return {to_matrix(transform)};
}

}  // namespace spatia
