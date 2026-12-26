#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "spatia/transforms/detail/quaternion_matrix.hpp"

namespace spatia::detail {

// Maximizing trace(R^T M) minimizes the squared Frobenius distance to M.
// A positive rescaling preserves that maximizer and bounds the sums below.
template <std::size_t Dimension>
SquareMatrix<Dimension> scaled_for_rotation_fit(SquareMatrix<Dimension> matrix) {
    Scalar largest{};
    for (std::size_t i = 0; i < Dimension; ++i) {
        for (std::size_t j = 0; j < Dimension; ++j) {
            if (!std::isfinite(matrix(i, j))) {
                throw std::invalid_argument("Cannot fit a rotation to a non-finite matrix");
            }
            largest = std::max(largest, std::abs(matrix(i, j)));
        }
    }
    if (largest > 0) {
        for (std::size_t i = 0; i < Dimension; ++i) {
            for (std::size_t j = 0; j < Dimension; ++j) {
                matrix(i, j) /= largest;
            }
        }
    }
    return matrix;
}

inline SquareMatrix<2> nearest_rotation(const SquareMatrix<2>& matrix) {
    const auto m = scaled_for_rotation_fit(matrix);
    const Scalar x = m(0, 0) + m(1, 1);
    const Scalar y = m(1, 0) - m(0, 1);
    const Scalar length = std::hypot(x, y);
    if (length == 0) {
        return identity_matrix<2>();  // Every angle gives the same distance.
    }
    return SquareMatrix<2>{x / length, -y / length, y / length, x / length};
}

// A cyclic Jacobi sweep diagonalizes a symmetric 4x4 matrix by plane rotations.
// Accumulate the same rotations in the columns of the eigenvector matrix.
inline Quaternion largest_eigenvector(SquareMatrix<4> matrix) {
    auto vectors = identity_matrix<4>();
    constexpr Scalar threshold = 4 * std::numeric_limits<Scalar>::epsilon();
    for (int sweep = 0; sweep < 16; ++sweep) {
        bool diagonal = true;
        for (std::size_t p = 0; p < 4; ++p) {
            for (std::size_t q = p + 1; q < 4; ++q) {
                const Scalar off = matrix(p, q);
                if (std::abs(off) <= threshold) {
                    continue;
                }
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
        if (diagonal) {
            break;
        }
    }
    std::size_t best = 0;
    for (std::size_t i = 1; i < 4; ++i) {
        if (matrix(i, i) > matrix(best, best)) {
            best = i;
        }
    }
    return {vectors(0, best), vectors(1, best), vectors(2, best), vectors(3, best)};
}

inline SquareMatrix<3> nearest_rotation(const SquareMatrix<3>& matrix) {
    const auto m = scaled_for_rotation_fit(matrix);
    // For a unit quaternion q = (w,x,y,z), trace(R(q)^T M) = q^T K q.
    // The largest eigenvalue selects a proper rotation even for reflected inputs.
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
    return quaternion_rotation_matrix(largest_eigenvector(k));
}

}  // namespace spatia::detail
