#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include "spatia/algebra/detail/quaternion_matrix.hpp"
#include "spatia/algebra/matrix.hpp"
#include "spatia/algebra/quaternion.hpp"
#include "spatia/algebra/validation.hpp"

namespace spatia {

/// @addtogroup matrix
/// @{

/// @name Fitting a rotation (nearest_rotation_matrix)
/// Replace a measured or rounded matrix with the closest proper rotation.
///
/// The result minimizes the Frobenius distance
/// @f[
/// \lVert R-M\rVert_F=\Bigl(\sum_{i,j}(R_{ij}-M_{ij})^2\Bigr)^{1/2},\qquad R^{\mathsf T}R=I,\quad\det R=1.
/// @f]
/// Multiplying the input by a positive factor does not change the result.
///
/// The closest rotation can still be far away. A reflection, for example, often means that the axes follow a different
/// convention. Compare the result with the input before accepting unfamiliar data.
/// @throws std::invalid_argument If an entry is non-finite or several rotations are equally close, as for a zero
/// matrix, a matrix of rank one or a mirror with equal scale on all axes.
/// @snippet{trimleft} examples.cpp nearest_rotation
/// @{
SquareMatrix<2> nearest_rotation_matrix(const SquareMatrix<2>& matrix);
SquareMatrix<3> nearest_rotation_matrix(const SquareMatrix<3>& matrix);
/// @}

/// @}

// Implementation ======================================================================================================

namespace detail {

// Below this gap, relative to the largest entry, rounding decides which rotation is the closest.
inline constexpr Scalar rotation_fit_gap = Scalar{1e-9};

inline void require_unique_rotation(Scalar gap) {
    if (!(gap > rotation_fit_gap)) {
        throw std::invalid_argument("Cannot fit a rotation: several rotations are equally close to the matrix");
    }
}

// A positive factor preserves the closest rotation. Dividing by the largest entry bounds the sums that follow.
template <std::size_t Dimension>
SquareMatrix<Dimension> scaled_for_rotation_fit(SquareMatrix<Dimension> matrix) {
    Scalar largest{};
    for (std::size_t i = 0; i < Dimension; ++i) {
        for (std::size_t j = 0; j < Dimension; ++j) {
            if (!is_valid(matrix(i, j))) throw std::invalid_argument("Cannot fit a rotation to a non-finite matrix");
            largest = std::max(largest, std::abs(matrix(i, j)));
        }
    }
    if (largest > 0) {
        for (std::size_t i = 0; i < Dimension; ++i) {
            for (std::size_t j = 0; j < Dimension; ++j) matrix(i, j) /= largest;
        }
    }
    return matrix;
}

// Diagonalize a symmetric matrix by cyclic Jacobi rotations, accumulating them in the columns of `vectors`.
// Return the unit eigenvector of the largest eigenvalue, which must be separated from the others.
inline Quaternion dominant_eigenvector(SquareMatrix<4> matrix) {
    auto vectors = identity_matrix<4>();
    constexpr Scalar threshold = 4 * std::numeric_limits<Scalar>::epsilon();
    bool diagonal = false;
    for (int sweep = 0; sweep < 16 && !diagonal; ++sweep) {
        diagonal = true;
        for (std::size_t p = 0; p < 4; ++p) {
            for (std::size_t q = p + 1; q < 4; ++q) {
                const Scalar off = matrix(p, q);
                if (std::abs(off) <= threshold) continue;
                diagonal = false;
                const Scalar delta = (matrix(q, q) - matrix(p, p)) / 2;
                const Scalar tangent = off / (delta + std::copysign(std::hypot(delta, off), delta));
                const Scalar cosine = 1 / std::sqrt(1 + tangent * tangent);
                const Scalar sine = tangent * cosine;
                matrix(p, p) -= tangent * off;
                matrix(q, q) += tangent * off;
                matrix(p, q) = matrix(q, p) = 0;
                for (std::size_t i = 0; i < 4; ++i) {
                    if (i != p && i != q) {
                        const Scalar a = matrix(i, p);
                        const Scalar b = matrix(i, q);
                        matrix(p, i) = matrix(i, p) = cosine * a - sine * b;
                        matrix(q, i) = matrix(i, q) = sine * a + cosine * b;
                    }
                    const Scalar a = vectors(i, p);
                    const Scalar b = vectors(i, q);
                    vectors(i, p) = cosine * a - sine * b;
                    vectors(i, q) = sine * a + cosine * b;
                }
            }
        }
    }

    std::size_t best = 0;
    for (std::size_t i = 1; i < 4; ++i) {
        if (matrix(i, i) > matrix(best, best)) best = i;
    }
    for (std::size_t i = 0; i < 4; ++i) {
        if (i != best) require_unique_rotation(matrix(best, best) - matrix(i, i));
    }
    return {vectors(0, best), vectors(1, best), vectors(2, best), vectors(3, best)};
}

}  // namespace detail

inline SquareMatrix<2> nearest_rotation_matrix(const SquareMatrix<2>& matrix) {
    const auto m = detail::scaled_for_rotation_fit(matrix);
    const Scalar x = m(0, 0) + m(1, 1);
    const Scalar y = m(1, 0) - m(0, 1);
    const Scalar length = std::hypot(x, y);
    detail::require_unique_rotation(length);
    return SquareMatrix<2>{x / length, -y / length, y / length, x / length};
}

inline SquareMatrix<3> nearest_rotation_matrix(const SquareMatrix<3>& matrix) {
    const auto m = detail::scaled_for_rotation_fit(matrix);
    // Minimizing the distance maximizes trace(RᵀM). For a unit quaternion q = (w, x, y, z) that trace equals qᵀKq,
    // so the dominant eigenvector of K gives the rotation.
    const Scalar trace = m(0, 0) + m(1, 1) + m(2, 2);
    SquareMatrix<4> k;
    k(0, 0) = trace;
    k(0, 1) = k(1, 0) = m(2, 1) - m(1, 2);
    k(0, 2) = k(2, 0) = m(0, 2) - m(2, 0);
    k(0, 3) = k(3, 0) = m(1, 0) - m(0, 1);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            k(i + 1, j + 1) = m(i, j) + m(j, i) - (i == j ? trace : 0);
        }
    }
    return detail::quaternion_rotation_matrix(detail::dominant_eigenvector(k));
}

}  // namespace spatia
