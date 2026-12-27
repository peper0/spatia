#include <gtest/gtest.h>

#include <limits>
#include <type_traits>

#include "spatia/algebra.hpp"

namespace {
using namespace spatia;

template <class T, invariant::Flags Properties>
concept Checkable = requires(const T& value) {
    { satisfies<Properties>(value) } noexcept -> std::same_as<bool>;
};

using Proper = Constrained<Matrix<3, 3>, invariant::special_orthogonal>;
using Unit = Constrained<Quaternion, invariant::unit_length>;
static_assert(std::same_as<Proper, Matrix<3, 3>> && sizeof(Proper) == sizeof(Matrix<3, 3>));
static_assert(std::same_as<Unit, Quaternion>);
static_assert(Checkable<Matrix<2, 3>, invariant::finite>);
static_assert(!Checkable<Matrix<2, 3>, invariant::orthogonal>);
static_assert(!Checkable<Quaternion, invariant::unit_length | invariant::positive>);
static_assert(!Checkable<Vec<2>, invariant::invertible>);
static_assert(!Checkable<Scalar, invariant::unit_length>);
static_assert(satisfies<invariant::positive | invariant::finite>(1.0));
static_assert(satisfies<invariant::special_orthogonal>(identity_matrix<3>()));
static_assert(!satisfies<invariant::nonzero>(-0.0));

constexpr auto nan_value = std::numeric_limits<Scalar>::quiet_NaN();
constexpr auto infinity = std::numeric_limits<Scalar>::infinity();

TEST(Invariants, PropertiesRequireFiniteComponents) {
    for (Scalar bad : {nan_value, infinity, -infinity}) {
        EXPECT_FALSE(satisfies<invariant::positive>(bad));
        EXPECT_FALSE(satisfies<invariant::nonzero>(Vec<2>{1, bad}));
        EXPECT_FALSE(satisfies<invariant::unit_length>(Quaternion{0, 1, 0, bad}));
        EXPECT_FALSE(satisfies<invariant::finite>(Matrix<2, 3>{1, 0, 0, 0, 1, bad}));
        EXPECT_FALSE(satisfies<invariant::orthogonal>(Matrix<2, 2>{1, 0, bad, 1}));
    }
}

TEST(Invariants, LengthAndNonzeroDoNotRequireNormalization) {
    EXPECT_TRUE(satisfies<invariant::nonzero>(Vec<2>{1e-250, 0}));
    EXPECT_TRUE(satisfies<invariant::unit_length>(Vec<2>{0.6, 0.8}));
    EXPECT_FALSE(satisfies<invariant::unit_length>(Vec<2>{0.6, 0.81}));
    Unit q{2, 0, 0, 0};
    EXPECT_TRUE(satisfies<invariant::nonzero>(q));
    EXPECT_FALSE(satisfies<invariant::unit_length>(q));
    q = normalized(q);
    EXPECT_TRUE(satisfies<invariant::unit_length | invariant::nonzero>(q));
}

TEST(Invariants, OrthogonalityAndHandednessAreIndependent) {
    const Matrix<2, 2> mirror{0, 1, 1, 0};
    EXPECT_TRUE(satisfies<invariant::orthogonal | invariant::invertible>(mirror));
    EXPECT_FALSE(satisfies<invariant::special_orthogonal>(mirror));
    const Matrix<3, 3> scaled{1e-6, 0, 0, 0, 1e-6, 0, 0, 0, 1e-6};
    EXPECT_TRUE(satisfies<invariant::positive_determinant | invariant::invertible>(scaled));
    EXPECT_FALSE(satisfies<invariant::orthogonal>(scaled));
    EXPECT_FALSE(satisfies<invariant::invertible>(Matrix<2, 2>{1, 2, 2, 4}));
    EXPECT_TRUE(satisfies<invariant::special_orthogonal>(rotation_x(0.3) * rotation_z(0.2)));
}

TEST(Invariants, TransposePreservesTheOrthogonalityDecision) {
    for (Scalar error : {0.5, 2.0}) {
        Matrix<2, 2> m{1, error * invariant::orthogonality_tolerance, 0, 1};
        EXPECT_EQ(satisfies<invariant::special_orthogonal>(m), error < 1);
        EXPECT_EQ(satisfies<invariant::special_orthogonal>(transposed(m)), error < 1);
    }
}
}  // namespace
