#pragma once

#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>

#include "spatia/algebra/vec.hpp"
#include "spatia/config.hpp"

namespace spatia {

/// @addtogroup matrix
/// @{

/// A fixed-size matrix representing a linear map on column vectors.
///
/// @tparam Rows Number of output components.
/// @tparam Columns Number of input components.
///
/// Supply the entries row by row. Access them with zero-based row and column indices.
/// @snippet{trimleft} examples.cpp matrix
template <std::size_t Rows, std::size_t Columns>
class Matrix {
    static_assert(Rows > 0 && Columns > 0);

   public:
    /// Number of output components in a matrix-vector product.
    static constexpr std::size_t row_count = Rows;
    /// Number of input components in a matrix-vector product.
    static constexpr std::size_t column_count = Columns;

    /// Initialize every entry to zero.
    constexpr Matrix() = default;

    /// Supply exactly Rows times Columns entries in row-major order.
    template <class... Values>
        requires(sizeof...(Values) == Rows * Columns && (std::convertible_to<Values, Scalar> && ...))
    constexpr explicit Matrix(Values&&... entries);

    /// Access a mutable entry by zero-based row and column, without bounds checking.
    constexpr Scalar& operator()(std::size_t row, std::size_t column) noexcept { return values_[row][column]; }
    /// Read an entry by zero-based row and column, without bounds checking.
    constexpr const Scalar& operator()(std::size_t row, std::size_t column) const noexcept {
        return values_[row][column];
    }
    /// Compare every entry exactly.
    constexpr bool operator==(const Matrix&) const = default;

   private:
    std::array<std::array<Scalar, Columns>, Rows> values_{};
};

/// A matrix with the same number of rows and columns.
template <std::size_t Dimension>
using SquareMatrix = Matrix<Dimension, Dimension>;

/// Return the square matrix with ones on the diagonal and zeros elsewhere.
///
/// @f[
/// I_3 = \begin{pmatrix}1&0&0\\0&1&0\\0&0&1\end{pmatrix},\qquad I_n x=x.
/// @f]
/// @see @ref spatia::SquareMatrix "SquareMatrix"
template <std::size_t Dimension>
constexpr SquareMatrix<Dimension> identity_matrix();

/// Exchange rows and columns without changing the original matrix.
///
/// @f[
/// (A^{\mathsf T})_{ij}=A_{ji}.
/// @f]
template <std::size_t Rows, std::size_t Columns>
constexpr Matrix<Columns, Rows> transposed(const Matrix<Rows, Columns>& matrix);

/// @name Matrix multiplication (operator*)
/// Multiply the left matrix by a compatible matrix or column vector. Each output entry is the dot
/// product of a row of the left operand with a column of the right operand. In a product of mappings,
/// the right operand acts first.
/// @{
/// Matrix product.
///
/// For an @f$m \times p@f$ matrix A and a @f$p \times n@f$ matrix B, the product has shape @f$m \times n@f$.
/// @f[
/// (AB)_{ij}=\sum_{k=0}^{p-1} A_{ik}B_{kj}.
/// @f]
template <std::size_t Rows, std::size_t Inner, std::size_t Columns>
constexpr Matrix<Rows, Columns> operator*(const Matrix<Rows, Inner>& left, const Matrix<Inner, Columns>& right);

/// Matrix-vector product.
///
/// Here @f$n@f$ is the number of columns.
/// @f[
/// (Ax)_i=\sum_{j=0}^{n-1}A_{ij}x_j.
/// @f]
template <std::size_t Rows, std::size_t Columns>
constexpr Vec<Rows> operator*(const Matrix<Rows, Columns>& matrix, const Vec<Columns>& vector);

/// @}

/// @name Inverting a 2 × 2 or 3 × 3 matrix (inverse)
/// Return the matrix that recovers the original coordinates from the transformed ones.
/// A matrix counts as singular when its determinant cannot be told apart from rounding error.
/// Scaling rows or columns does not affect the decision,
/// so a conversion to much larger units remains invertible.
/// @throws std::invalid_argument If the matrix is non-finite or singular up to rounding.
/// @snippet{trimleft} examples.cpp solve
/// @{
SquareMatrix<2> inverse(const SquareMatrix<2>& matrix);
SquareMatrix<3> inverse(const SquareMatrix<3>& matrix);
/// @}

/// @}

// Implementation ======================================================================================================

template <std::size_t Rows, std::size_t Columns>
template <class... Values>
    requires(sizeof...(Values) == Rows * Columns && (std::convertible_to<Values, Scalar> && ...))
constexpr Matrix<Rows, Columns>::Matrix(Values&&... entries) {
    const std::array<Scalar, Rows * Columns> flat{static_cast<Scalar>(std::forward<Values>(entries))...};
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            values_[row][column] = flat[row * Columns + column];
        }
    }
}

template <std::size_t Dimension>
constexpr SquareMatrix<Dimension> identity_matrix() {
    SquareMatrix<Dimension> result;
    for (std::size_t i = 0; i < Dimension; ++i) {
        result(i, i) = Scalar{1};
    }
    return result;
}

template <std::size_t Rows, std::size_t Columns>
constexpr Matrix<Columns, Rows> transposed(const Matrix<Rows, Columns>& matrix) {
    Matrix<Columns, Rows> result;
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            result(column, row) = matrix(row, column);
        }
    }
    return result;
}

template <std::size_t Rows, std::size_t Inner, std::size_t Columns>
constexpr Matrix<Rows, Columns> operator*(const Matrix<Rows, Inner>& left, const Matrix<Inner, Columns>& right) {
    Matrix<Rows, Columns> result;
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            for (std::size_t inner = 0; inner < Inner; ++inner) {
                result(row, column) += left(row, inner) * right(inner, column);
            }
        }
    }
    return result;
}

template <std::size_t Rows, std::size_t Columns>
constexpr Vec<Rows> operator*(const Matrix<Rows, Columns>& matrix, const Vec<Columns>& vector) {
    Vec<Rows> result{};
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            result[row] += matrix(row, column) * vector[column];
        }
    }
    return result;
}

namespace detail {

constexpr Scalar determinant(const SquareMatrix<2>& matrix) {
    return matrix(0, 0) * matrix(1, 1) - matrix(0, 1) * matrix(1, 0);
}

constexpr Scalar determinant(const SquareMatrix<3>& matrix) {
    return matrix(0, 0) * (matrix(1, 1) * matrix(2, 2) - matrix(1, 2) * matrix(2, 1)) -
           matrix(0, 1) * (matrix(1, 0) * matrix(2, 2) - matrix(1, 2) * matrix(2, 0)) +
           matrix(0, 2) * (matrix(1, 0) * matrix(2, 1) - matrix(1, 1) * matrix(2, 0));
}

// The determinant expansion with every term taken as positive. It scales with the rows and columns exactly
// like the determinant, so it measures how much the terms could have cancelled out.
inline Scalar determinant_magnitude(const SquareMatrix<2>& matrix) {
    return std::abs(matrix(0, 0) * matrix(1, 1)) + std::abs(matrix(0, 1) * matrix(1, 0));
}

inline Scalar determinant_magnitude(const SquareMatrix<3>& matrix) {
    return std::abs(matrix(0, 0)) * (std::abs(matrix(1, 1) * matrix(2, 2)) + std::abs(matrix(1, 2) * matrix(2, 1))) +
           std::abs(matrix(0, 1)) * (std::abs(matrix(1, 0) * matrix(2, 2)) + std::abs(matrix(1, 2) * matrix(2, 0))) +
           std::abs(matrix(0, 2)) * (std::abs(matrix(1, 0) * matrix(2, 1)) + std::abs(matrix(1, 1) * matrix(2, 0)));
}

// Use the same relative cancellation test in inverse and the non-throwing property check.
template <std::size_t Dimension>
bool reliable_determinant(const SquareMatrix<Dimension>& matrix, Scalar det) noexcept {
    constexpr Scalar relative_error = Scalar{4} * std::numeric_limits<Scalar>::epsilon();
    return std::isfinite(det) && std::abs(det) > relative_error * determinant_magnitude(matrix);
}

// Returns the determinant or throws if the matrix is singular. A fixed threshold would depend on the units:
// a 3D scale of 1e-6 has determinant 1e-18 and is still perfectly invertible.
template <std::size_t Dimension>
Scalar nonzero_determinant(const SquareMatrix<Dimension>& matrix) {
    const Scalar result = determinant(matrix);
    if (!reliable_determinant(matrix, result)) {
        throw std::invalid_argument("Cannot invert a singular matrix");
    }
    return result;
}

}  // namespace detail

inline SquareMatrix<2> inverse(const SquareMatrix<2>& matrix) {
    const Scalar determinant = detail::nonzero_determinant(matrix);
    return SquareMatrix<2>{matrix(1, 1) / determinant, -matrix(0, 1) / determinant, -matrix(1, 0) / determinant,
                           matrix(0, 0) / determinant};
}

inline SquareMatrix<3> inverse(const SquareMatrix<3>& matrix) {
    const Scalar determinant = detail::nonzero_determinant(matrix);
    return SquareMatrix<3>{(matrix(1, 1) * matrix(2, 2) - matrix(1, 2) * matrix(2, 1)) / determinant,
                           (matrix(0, 2) * matrix(2, 1) - matrix(0, 1) * matrix(2, 2)) / determinant,
                           (matrix(0, 1) * matrix(1, 2) - matrix(0, 2) * matrix(1, 1)) / determinant,
                           (matrix(1, 2) * matrix(2, 0) - matrix(1, 0) * matrix(2, 2)) / determinant,
                           (matrix(0, 0) * matrix(2, 2) - matrix(0, 2) * matrix(2, 0)) / determinant,
                           (matrix(0, 2) * matrix(1, 0) - matrix(0, 0) * matrix(1, 2)) / determinant,
                           (matrix(1, 0) * matrix(2, 1) - matrix(1, 1) * matrix(2, 0)) / determinant,
                           (matrix(0, 1) * matrix(2, 0) - matrix(0, 0) * matrix(2, 1)) / determinant,
                           (matrix(0, 0) * matrix(1, 1) - matrix(0, 1) * matrix(1, 0)) / determinant};
}

}  // namespace spatia
