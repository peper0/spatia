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

/// Algebraic matrix without coordinate-system semantics.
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
template <std::size_t Dimension>
constexpr SquareMatrix<Dimension> identity_matrix();

/// Exchange rows and columns without changing the original matrix.
template <std::size_t Rows, std::size_t Columns>
constexpr Matrix<Columns, Rows> transposed(const Matrix<Rows, Columns>& matrix);

/// Multiply matrices, applying the right operand first to column vectors.
template <std::size_t Rows, std::size_t Inner, std::size_t Columns>
constexpr Matrix<Rows, Columns> operator*(const Matrix<Rows, Inner>& left, const Matrix<Inner, Columns>& right);

/// Multiply by a column vector, taking one dot product per row.
template <std::size_t Rows, std::size_t Columns>
constexpr Vec<Rows> operator*(const Matrix<Rows, Columns>& matrix, const Vec<Columns>& vector);

/// Invert a 2 by 2 matrix. Throws std::invalid_argument if the determinant magnitude is at most machine
/// epsilon.
SquareMatrix<2> inverse(const SquareMatrix<2>& matrix);
/// Invert a 3 by 3 matrix. Throws std::invalid_argument if the determinant magnitude is at most machine
/// epsilon.
SquareMatrix<3> inverse(const SquareMatrix<3>& matrix);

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

inline SquareMatrix<2> inverse(const SquareMatrix<2>& matrix) {
    const Scalar determinant = matrix(0, 0) * matrix(1, 1) - matrix(0, 1) * matrix(1, 0);
    if (std::abs(determinant) <= std::numeric_limits<Scalar>::epsilon()) {
        throw std::invalid_argument("Cannot invert a singular matrix");
    }
    return SquareMatrix<2>{matrix(1, 1) / determinant, -matrix(0, 1) / determinant, -matrix(1, 0) / determinant,
                           matrix(0, 0) / determinant};
}

inline SquareMatrix<3> inverse(const SquareMatrix<3>& matrix) {
    const Scalar determinant = matrix(0, 0) * (matrix(1, 1) * matrix(2, 2) - matrix(1, 2) * matrix(2, 1)) -
                               matrix(0, 1) * (matrix(1, 0) * matrix(2, 2) - matrix(1, 2) * matrix(2, 0)) +
                               matrix(0, 2) * (matrix(1, 0) * matrix(2, 1) - matrix(1, 1) * matrix(2, 0));
    if (std::abs(determinant) <= std::numeric_limits<Scalar>::epsilon()) {
        throw std::invalid_argument("Cannot invert a singular matrix");
    }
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
