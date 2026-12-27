#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <type_traits>

#include "spatia/spatia.hpp"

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
    // Stretch one column of a 45-degree rotation. Only the column test sees the full error.
    const Scalar a = std::sqrt(0.5);
    const Scalar b = a * (1 + 0.6 * invariant::orthogonality_tolerance);
    const Matrix<2, 2> stretched{b, -a, b, a};
    EXPECT_FALSE(satisfies<invariant::orthogonal>(stretched));
    EXPECT_FALSE(satisfies<invariant::orthogonal>(transposed(stretched)));

    for (Scalar error : {0.5, 2.0}) {
        Matrix<2, 2> m{1, error * invariant::orthogonality_tolerance, 0, 1};
        EXPECT_EQ(satisfies<invariant::special_orthogonal>(m), error < 1);
        EXPECT_EQ(satisfies<invariant::special_orthogonal>(transposed(m)), error < 1);
    }
}
}  // namespace

namespace sensor {
struct Reading {
    double value;
};
bool is_valid(const Reading& r) noexcept { return std::isfinite(r.value) && r.value >= 0; }
struct NoCheck {};
struct MayThrow {};
bool is_valid(const MayThrow&);
struct WrongResult {};
int is_valid(const WrongResult&) noexcept;
}  // namespace sensor

namespace {
template <class T>
concept CanValidate = requires(const T& t) { spatia::validate(t); };
static_assert(CanValidate<sensor::Reading>);
static_assert(!CanValidate<sensor::NoCheck> && !CanValidate<sensor::MayThrow> && !CanValidate<sensor::WrongResult>);
static_assert(noexcept(is_valid(Quaternion{})));
static_assert(is_valid(Quaternion{}) && is_valid(Matrix<2, 2>{}) && is_valid(Vec<3>{}));
static_assert(is_valid(Angle{}));

struct A : CoordinateSystem<A, 3> {};
struct B : CoordinateSystem<B, 3> {};
struct Image : CoordinateSystem<Image, 2> {};

template <class T>
void check(const T& value, bool expected = true) {
    static_assert(noexcept(is_valid(value)));
    EXPECT_EQ(is_valid(value), expected);
    if (expected) {
        EXPECT_NO_THROW(validate(value));
    } else {
        EXPECT_THROW(validate(value), std::invalid_argument);
    }
}

TEST(Validation, FindsExternalPredicateAndRechecksEdits) {
    sensor::Reading reading{42};
    check(reading);
    reading.value = -1;
    check(reading, false);
    EXPECT_EQ(reading.value, -1);
    EulerZYX<A, B> angles{};
    check(angles);
    angles.y() = from_radians(nan_value);
    check(angles, false);
    check(EulerZY<A>{from_radians(infinity), Angle{}}, false);
}

TEST(Validation, AlgebraIsEditableAndPropertiesAreExplicit) {
    Unit q{};
    check(q);
    EXPECT_FALSE(satisfies<invariant::unit_length>(q));
    q.x = nan_value;
    check(q, false);
    check(from_radians(-infinity), false);
    check(A::Vector{0, infinity, 0}, false);
    check(A::Point{nan_value, 0, 1}, false);
    check(A::Vector{});
    check(line_through(A::Point{1, 2, 3}, A::Point{4, 5, 6}));
    check(xy_plane<A>(3));
    check(dir_of(A::Vector{1, 2, 3}));
}

TEST(Validation, ProperRotationAndSimilarityHaveDifferentContracts) {
    auto mirror = identity_matrix<3>();
    mirror(2, 2) = -1;
    check(mirror);
    check(Rotation<A, B>{mirror}, false);
    check(Rigid<A, B>{mirror, B::Point{}}, false);
    check(Similarity<A, B>{B::Point{}, mirror, 2});
    check(Affine<A, B>{Matrix<3, 3>{}, B::Vector{}});
    for (Scalar error : {0.5, 2.0}) {
        auto m = identity_matrix<3>();
        m(0, 1) = error * invariant::orthogonality_tolerance;
        check(Rotation<A, B>{m}, error < 1);
        check(Rigid<A, B>{m, B::Point{}}, error < 1);
        check(Similarity<A, B>{B::Point{}, m, 1}, error < 1);
    }
}

TEST(Validation, ChecksBothDirectionsOfBuiltInMaps) {
    check(BiRotation<A, B>{});
    check(BiTranslation<A, B>{});
    check(BiRigid<A, B>{});
    check(BiScaling<A, B>{2});
    check(BiReflection<A, B>{dir_of(B::Vector{1, 0, 0}), 1});
    check(BiSimilarity<A, B>{});
    check(BiAffine<A, B>{});
    check(BiProjective<A, B>{});
    check(BiPerspectiveProjection<A, Image>{100, -120, 10, 20});
    auto map = BiRotation<A, B>{};
    static_cast<Rotation<B, A>&>(map) = Rotation<B, A>{Matrix<3, 3>{}};
    check(map, false);
}

struct Picture : CoordinateSystem<Picture, 2> {};

TEST(FiniteInput, RejectsInvalidCoefficientsAndOffsetsAtConstruction) {
    for (Scalar bad : {nan_value, infinity, -infinity}) {
        auto m = identity_matrix<3>();
        validate(m);
        m(0, 0) = bad;
        EXPECT_THROW((as_rigid(Affine<A, B>{m, B::Vector{}})), std::invalid_argument);
        EXPECT_THROW((as_similarity(Affine<A, B>{m, B::Vector{}})), std::invalid_argument);
        EXPECT_THROW((as_rotation(Affine<A, B>{identity_matrix<3>(), B::Vector{bad, 0, 0}})), std::invalid_argument);
        EXPECT_THROW((BiAffine<A, B>{m, B::Vector{}}), std::invalid_argument);
        EXPECT_THROW((BiRotation<A, B>{m}), std::invalid_argument);
        EXPECT_THROW((BiRigid<A, B>{m, B::Point{}}), std::invalid_argument);
        EXPECT_THROW((BiSimilarity<A, B>{B::Point{}, m, 1}), std::invalid_argument);
        EXPECT_THROW((BiTranslation<A, B>{B::Vector{0, bad, 0}}), std::invalid_argument);
        EXPECT_THROW((make_axis_scaling<A, B>(Vec<3>{1, 1, bad})), std::invalid_argument);
        const B::Point origin{0, 0, bad};
        EXPECT_THROW(make_translation<A>(origin), std::invalid_argument);
        EXPECT_THROW(make_rigid<A>(origin, Quaternion{1, 0, 0, 0}), std::invalid_argument);
        EXPECT_THROW(make_similarity<A>(origin, Quaternion{1, 0, 0, 0}, 2), std::invalid_argument);
        EXPECT_THROW((Reflection<Image, Picture>{dir_of(Picture::Vector{1, 0}), bad}), std::invalid_argument);
        EXPECT_THROW((BiReflection<A, B>{dir_of(B::Vector{1, 0, 0}), bad}), std::invalid_argument);
        EXPECT_THROW((BiScaling<A, B>{bad}), std::invalid_argument);
        auto h = identity_matrix<4>();
        h(3, 1) = bad;
        EXPECT_THROW((Projective<A, B>{h}), std::invalid_argument);
        EXPECT_THROW((BiProjective<A, B>{h}), std::invalid_argument);
        EXPECT_THROW(inverse(m), std::invalid_argument);
        EXPECT_THROW(inverse(h), std::invalid_argument);
    }
}

TEST(FiniteInput, RejectsInvalidDirectionsAnglesAndNorms) {
    for (Scalar bad : {nan_value, infinity, -infinity}) {
        const Angle angle = from_radians(bad);
        EXPECT_THROW((make_rotation<Image, Picture>(angle)), std::invalid_argument);
        EXPECT_THROW(rotation_y(angle), std::invalid_argument);
        EXPECT_THROW(to_dir<Image>(angle), std::invalid_argument);
        EXPECT_THROW(to_dir(EulerZY<A>{Angle{}, angle}), std::invalid_argument);
        EulerZYX<A, B> angles{};
        validate(angles);
        angles.z() = angle;
        EXPECT_THROW(make_rotation(angles), std::invalid_argument);
        EXPECT_THROW((make_rotation<A, B>(Quaternion{bad, 0, 0, 1})), std::invalid_argument);
        EXPECT_THROW(dir_of(A::Vector{bad, 0, 0}), std::invalid_argument);
        EXPECT_THROW(line_through(A::Point{1, 2, bad}, dir_of(A::Vector{1, 0, 0})), std::invalid_argument);
        EXPECT_THROW(xy_plane<A>(bad), std::invalid_argument);
    }
    const auto largest = std::numeric_limits<Scalar>::max();
    EXPECT_THROW(normalized(Quaternion{largest, largest, 0, 0}), std::invalid_argument);
    EXPECT_THROW(dir_of(A::Vector{largest, largest, 0}), std::invalid_argument);
    check(dir_of(A::Vector{1e-160, 1e-160, 0}));
}

TEST(FiniteInput, ChecksAllCameraParametersBeforeTakingReciprocals) {
    for (Scalar bad : {nan_value, infinity, -infinity}) {
        for (int i = 0; i < 4; ++i) {
            Scalar k[]{120, -100, 20, 30};
            k[i] = bad;
            EXPECT_THROW((PerspectiveProjection<A, Image>{k[0], k[1], k[2], k[3]}), std::invalid_argument);
            EXPECT_THROW((PerspectiveUnprojection<Image, A>{k[0], k[1], k[2], k[3]}), std::invalid_argument);
            EXPECT_THROW((BiPerspectiveProjection<A, Image>{k[0], k[1], k[2], k[3]}), std::invalid_argument);
        }
    }
    for (Scalar bad : {0.0, -0.0, std::numeric_limits<Scalar>::denorm_min()}) {
        EXPECT_THROW((PerspectiveUnprojection<Image, A>{1, bad, 0, 0}), std::invalid_argument);
    }
    check(PerspectiveProjection<A, Image>{-12, 13, 0, 0});
}

TEST(FiniteInput, NarrowingRequiresFiniteNonnegativeTolerance) {
    const Affine<A, B> affine{};
    const Rigid<A, B> rigid{};
    for (Scalar bad : {nan_value, infinity, -infinity, -1.0}) {
        EXPECT_THROW(as_rigid(affine, bad), std::invalid_argument);
        EXPECT_THROW(as_similarity(affine, bad), std::invalid_argument);
        EXPECT_THROW(as_rigid(Similarity<A, B>{}, bad), std::invalid_argument);
        EXPECT_THROW(as_rotation(affine, bad), std::invalid_argument);
        EXPECT_THROW(as_rotation(rigid, bad), std::invalid_argument);
        EXPECT_THROW(as_translation(affine, bad), std::invalid_argument);
        EXPECT_THROW(as_translation(rigid, bad), std::invalid_argument);
    }
    check(as_similarity(affine, 0));
    check(as_rigid(affine, 0));
    check(as_rotation(rigid, 0));
    check(as_translation(rigid, 0));
}
}  // namespace
