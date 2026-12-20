#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include "spatia/algebra/matrix.hpp"
#include "spatia/config.hpp"

namespace spatia {

/// @addtogroup matrix
/// @{

/// Return the matrix that undoes a square linear mapping.
///
/// A singular matrix throws std::invalid_argument. A pivot of magnitude at most machine epsilon
/// also counts as singular. The 2 × 2 and 3 × 3 overloads use a test that does not depend on scale.
/// @f[
/// A^{-1}A=AA^{-1}=I_n.
/// @f]
/// @see @ref spatia::identity_matrix "identity_matrix"
template <std::size_t Dimension>
SquareMatrix<Dimension> inverse(const SquareMatrix<Dimension>& matrix);

/// Rotation about the X axis by the given angle in radians.
/// Use the @ref rotation_signs "right-hand rule" about +X. A positive quarter turn maps +Y to +Z.
///
/// @f[
/// R_x(\theta)=\begin{pmatrix}1&0&0\\0&c&-s\\0&s&c\end{pmatrix},\quad c=\cos\theta,\quad s=\sin\theta.
/// @f]
Matrix<3, 3> rotation_x(Scalar angle_of_from_in_to_radians);

/// Rotation about the Y axis by the given angle in radians.
/// Use the @ref rotation_signs "right-hand rule" about +Y. A positive quarter turn maps +Z to +X.
///
/// @f[
/// R_y(\theta)=\begin{pmatrix}c&0&s\\0&1&0\\-s&0&c\end{pmatrix},\quad c=\cos\theta,\quad s=\sin\theta.
/// @f]
Matrix<3, 3> rotation_y(Scalar angle_of_from_in_to_radians);

/// Rotation about the Z axis by the given angle in radians.
/// Use the @ref rotation_signs "right-hand rule" about +Z. A positive quarter turn maps +X to +Y.
///
/// @f[
/// R_z(\theta)=\begin{pmatrix}c&-s&0\\s&c&0\\0&0&1\end{pmatrix},\quad c=\cos\theta,\quad s=\sin\theta.
/// @f]
Matrix<3, 3> rotation_z(Scalar angle_of_from_in_to_radians);

/// @}

// Implementation ======================================================================================================

template <std::size_t Dimension>
SquareMatrix<Dimension> inverse(const SquareMatrix<Dimension>& matrix) {
    SquareMatrix<Dimension> working = matrix;
    SquareMatrix<Dimension> result = identity_matrix<Dimension>();

    for (std::size_t column = 0; column < Dimension; ++column) {
        std::size_t pivot = column;
        for (std::size_t row = column + 1; row < Dimension; ++row) {
            if (std::abs(working(row, column)) > std::abs(working(pivot, column))) {
                pivot = row;
            }
        }
        if (std::abs(working(pivot, column)) <= std::numeric_limits<Scalar>::epsilon()) {
            throw std::invalid_argument("Cannot invert a singular matrix");
        }
        if (pivot != column) {
            for (std::size_t k = 0; k < Dimension; ++k) {
                const Scalar swapped_working = working(column, k);
                working(column, k) = working(pivot, k);
                working(pivot, k) = swapped_working;
                const Scalar swapped_result = result(column, k);
                result(column, k) = result(pivot, k);
                result(pivot, k) = swapped_result;
            }
        }

        const Scalar scale = working(column, column);
        for (std::size_t k = 0; k < Dimension; ++k) {
            working(column, k) /= scale;
            result(column, k) /= scale;
        }

        for (std::size_t row = 0; row < Dimension; ++row) {
            if (row == column) {
                continue;
            }
            const Scalar factor = working(row, column);
            if (factor == Scalar{}) {
                continue;
            }
            for (std::size_t k = 0; k < Dimension; ++k) {
                working(row, k) -= factor * working(column, k);
                result(row, k) -= factor * result(column, k);
            }
        }
    }

    return result;
}

inline Matrix<3, 3> rotation_x(Scalar angle_of_from_in_to_radians) {
    const Scalar cosine = std::cos(angle_of_from_in_to_radians);
    const Scalar sine = std::sin(angle_of_from_in_to_radians);
    return Matrix<3, 3>{Scalar{1}, Scalar{0}, Scalar{0}, Scalar{0}, cosine, -sine, Scalar{0}, sine, cosine};
}

inline Matrix<3, 3> rotation_y(Scalar angle_of_from_in_to_radians) {
    const Scalar cosine = std::cos(angle_of_from_in_to_radians);
    const Scalar sine = std::sin(angle_of_from_in_to_radians);
    return Matrix<3, 3>{cosine, Scalar{0}, sine, Scalar{0}, Scalar{1}, Scalar{0}, -sine, Scalar{0}, cosine};
}

inline Matrix<3, 3> rotation_z(Scalar angle_of_from_in_to_radians) {
    const Scalar cosine = std::cos(angle_of_from_in_to_radians);
    const Scalar sine = std::sin(angle_of_from_in_to_radians);
    return Matrix<3, 3>{cosine, -sine, Scalar{0}, sine, cosine, Scalar{0}, Scalar{0}, Scalar{0}, Scalar{1}};
}

}  // namespace spatia
