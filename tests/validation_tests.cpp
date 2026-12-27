#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <type_traits>

#include "spatia/spatia.hpp"

namespace {
using namespace spatia;

template <class T, invariant::Flags Properties>
concept Checkable = requires(const T& value) {
    { satisfies<Properties>(value) } noexcept -> std::same_as<bool>;
};

template <class T, invariant::Flags Properties>
concept Assurable = requires(const T& value) { assure<Properties>(value, "value"); };

static_assert(Assurable<Matrix<3, 3>, invariant::special_orthogonal>);
static_assert(Assurable<Quaternion, invariant::unit_length>);
static_assert(!Assurable<Matrix<2, 3>, invariant::orthogonal>);
static_assert(!Assurable<Scalar, invariant::unit_length>);
static_assert(assure<invariant::positive | invariant::finite>(2.0, "value") == 2.0);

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
static_assert(violations<invariant::special_orthogonal>(Matrix<2, 2>{1, 0, 0, -1}) == invariant::positive_determinant);
static_assert(!violations<invariant::special_orthogonal>(identity_matrix<3>()));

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

TEST(Invariants, ViolationsListOnlyRequestedProperties) {
    const Matrix<2, 2> zero{};
    EXPECT_EQ(violations<invariant::orthogonal>(zero), invariant::orthogonal);
    EXPECT_EQ(violations<invariant::special_orthogonal | invariant::invertible>(zero),
              invariant::special_orthogonal | invariant::invertible);
    EXPECT_EQ(violations<invariant::positive>(0.0), invariant::positive);
    EXPECT_EQ(violations<invariant::nonzero>(-1.0), invariant::Flags{});
    EXPECT_EQ(violations<invariant::unit_length | invariant::nonzero>(Vec<2>{2, 0}), invariant::unit_length);
    EXPECT_EQ(violations<invariant::unit_length>(Quaternion{nan_value, 0, 0, 0}), invariant::finite);
}

template <class F>
std::string error_of(F&& operation) {
    try {
        operation();
    } catch (const std::invalid_argument& error) {
        return error.what();
    }
    return "no error";
}

TEST(Invariants, AssureReturnsTheValueOrNamesWhatItLacks) {
    const auto turn = rotation_x(0.3);
    const Proper proper = assure<invariant::special_orthogonal>(turn, "turn");
    EXPECT_EQ(proper, turn);

    EXPECT_EQ(error_of([] { assure<invariant::unit_length>(Quaternion{2, 0, 0, 0}, "attitude"); }),
              "attitude must have unit length");
    EXPECT_EQ(error_of([] { assure<invariant::special_orthogonal>(Matrix<2, 2>{}, "axes"); }),
              "axes must be orthogonal and have a positive determinant");
    EXPECT_EQ(error_of([] { assure<invariant::positive>(nan_value, "step", "Cannot start tracking"); }),
              "Cannot start tracking: step must be finite");
}

TEST(Invariants, ViolationMessageDoesNotRequireAnException) {
    EXPECT_EQ(violation_message(violations<invariant::positive>(1.0), "step", "Cannot start tracking"), "");
    EXPECT_EQ(violation_message(invariant::special_orthogonal, "axes", "Bad input"),
              "Bad input: axes must be orthogonal and have a positive determinant");
}

TEST(Invariants, ConstructorsExplainWhyTheyRejectAMatrix) {
    struct From : CoordinateSystem<From, 2> {};
    struct To : CoordinateSystem<To, 2> {};
    EXPECT_EQ(error_of([] { rotation<From, To>(Matrix<2, 2>{1, 0, 0, -1}); }),
              "Cannot create a Rotation (nearest_rotation_matrix fits inexact data): "
              "matrix must have a positive determinant");
    EXPECT_EQ(error_of([] { scaling<From, To>(-1); }), "scale factor must be positive");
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
struct Picture : CoordinateSystem<Picture, 2> {};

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
    angles.angle_y = from_radians(nan_value);
    check(angles, false);
    check(EulerZY<A>{from_radians(infinity), Angle{}}, false);
}

static_assert(std::is_aggregate_v<EulerZY<A>> && std::is_aggregate_v<EulerZYX<A, B>>);
static_assert(std::is_aggregate_v<RotationAngle<Image, Picture>> && std::is_aggregate_v<RotationQuaternion<A, B>> &&
              std::is_aggregate_v<RotationMatrix<A, B>>);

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

TEST(MatrixInvariant, FactoriesRequireAProperRotationOrAnOrthogonalMatrix) {
    auto mirror = identity_matrix<3>();
    mirror(2, 2) = -1;
    check(mirror);
    EXPECT_THROW((rotation<A, B>(mirror)), std::invalid_argument);
    EXPECT_THROW((rigid<A>(B::Point{}, mirror)), std::invalid_argument);
    check(bidirectional(similarity<A>(B::Point{}, mirror, 2)));
    check(similarity<A>(B::Point{}, mirror, 2));
    check(affine<A>(B::Point{}, Matrix<3, 3>{}));
    for (Scalar error : {0.5, 2.0}) {
        auto m = identity_matrix<3>();
        m(0, 1) = error * invariant::orthogonality_tolerance;
        // The reverse mapping stores the transpose, so both orientations need the same decision.
        for (const auto& matrix : {m, transposed(m)}) {
            if (error < 1) {
                check(bidirectional(rotation<A, B>(matrix)));
                check(bidirectional(rigid<A>(B::Point{}, matrix)));
                check(bidirectional(similarity<A>(B::Point{}, matrix, 1)));
            } else {
                EXPECT_THROW((rotation<A, B>(matrix)), std::invalid_argument);
                EXPECT_THROW((rigid<A>(B::Point{}, matrix)), std::invalid_argument);
                EXPECT_THROW((similarity<A>(B::Point{}, matrix, 1)), std::invalid_argument);
            }
        }
    }
    for (const auto& matrix : {Matrix<2, 2>{2, 0, 0, 2}, Matrix<2, 2>{1, 1, 0, 1}, Matrix<2, 2>{}}) {
        EXPECT_THROW((rotation<Image, Picture>(matrix)), std::invalid_argument);
        EXPECT_THROW((rigid<Image>(Picture::Point{}, matrix)), std::invalid_argument);
        EXPECT_THROW((similarity<Image>(Picture::Point{}, matrix, 1)), std::invalid_argument);
    }
    static_assert(to_matrix(rotation<Image, Picture>(Matrix<2, 2>{0, -1, 1, 0}))(1, 0) == 1);
}

TEST(MatrixInvariant, CompositionAcceptsProductsBeyondTheImportTolerance) {
    // Each factor passes the import check. Their product accumulates a larger error than a new import may have.
    auto stretched = identity_matrix<3>();
    stretched(0, 0) = 1 + 0.4 * invariant::orthogonality_tolerance;
    const auto ab = rotation<A, B>(stretched);
    const auto ba = rotation<B, A>(stretched);
    const auto product = ab * ba * ab;
    EXPECT_FALSE(is_valid(product));
    EXPECT_THROW((rotation<A, B>(to_matrix(product))), std::invalid_argument);
    EXPECT_NO_THROW(static_cast<void>(bidirectional(inverse(product))));
    EXPECT_NO_THROW(static_cast<void>(inverse(rigid(product) * rigid(ba))));
    EXPECT_NO_THROW(static_cast<void>(inverse(similarity(product) * scaling<B, A>(2))));
}

TEST(MatrixInvariant, NarrowingASimilarityComparesTheScaleOnly) {
    const auto matrix = rotation_z(0.7);
    const auto nearly_unit = similarity<A>(B::Point{1, 2, 3}, matrix, 1 + 1e-7);
    EXPECT_THROW(as_rigid(nearly_unit), std::invalid_argument);
    const auto rigid = as_rigid(nearly_unit, 1e-6);
    check(rigid);
    EXPECT_EQ(rigid.rotation(), matrix);
}

template <std::size_t N>
void expect_near(const SquareMatrix<N>& actual, const SquareMatrix<N>& expected, Scalar tolerance = 1e-14) {
    for (std::size_t i = 0; i < N; ++i)
        for (std::size_t j = 0; j < N; ++j) EXPECT_NEAR(actual(i, j), expected(i, j), tolerance);
}

TEST(NearestRotation, RemovesASymmetricStretchAtAnyScale) {
    const auto expected = rotation_z(0.6) * rotation_y(-1.0) * rotation_x(2.1);
    // For a positive definite stretch S the unique closest rotation to R*S is R.
    for (Scalar scale : {1e-200, 1.0, 1e200}) {
        const Matrix<3, 3> stretch{3 * scale, scale, 0, scale, 2 * scale, 0, 0, 0, scale};
        expect_near(nearest_rotation_matrix(expected * stretch), expected);
    }
    // The shear {1, 2, 0, 1} has the closest rotation of -45 degrees.
    const Scalar s = std::sqrt(0.5);
    expect_near(nearest_rotation_matrix(Matrix<2, 2>{1, 2, 0, 1}), Matrix<2, 2>{s, s, -s, s});
}

TEST(NearestRotation, ImportsAMatrixRoundedToFourDecimals) {
    const auto exact = rotation_z(0.6) * rotation_y(-1.0) * rotation_x(2.1);
    auto rounded = exact;
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j) rounded(i, j) = std::round(exact(i, j) * 1e4) / 1e4;
    EXPECT_THROW((rotation<A, B>(rounded)), std::invalid_argument);
    const auto fitted = nearest_rotation_matrix(rounded);
    check(rotation<A, B>(fitted));
    expect_near(fitted, exact, 1e-4);
    expect_near(nearest_rotation_matrix(fitted), fitted);
}

TEST(NearestRotation, NoSampledRotationIsCloser) {
    const auto distance = [](const Matrix<3, 3>& a, const Matrix<3, 3>& b) {
        Scalar sum{};
        for (std::size_t i = 0; i < 3; ++i)
            for (std::size_t j = 0; j < 3; ++j) sum += (a(i, j) - b(i, j)) * (a(i, j) - b(i, j));
        return sum;
    };
    for (const auto& m : {Matrix<3, 3>{1, 2, 0, -1, 0.5, 3, 0.2, 0, 1}, Matrix<3, 3>{3, 0, 0, 0, 2, 0, 0, 0, -0.5},
                          Matrix<3, 3>{1, 2, 3, 4, 5, 6, 7, 8, 9}}) {
        const auto best = distance(nearest_rotation_matrix(m), m);
        for (int x = 0; x < 24; ++x)
            for (int y = 0; y < 24; ++y)
                for (int z = 0; z < 24; ++z) {
                    const auto r = rotation_z(z * 0.2618) * rotation_y(y * 0.2618) * rotation_x(x * 0.2618);
                    ASSERT_GE(distance(r, m), best - 1e-12);
                }
    }
}

TEST(NearestRotation, RejectsAmbiguousAndNonFiniteInput) {
    const Matrix<3, 3> rank_one{1, 0, 0, 0, 0, 0, 0, 0, 0};
    const Matrix<3, 3> mirror{1, 0, 0, 0, 1, 0, 0, 0, -1};
    for (const auto& m : {Matrix<3, 3>{}, rank_one, mirror, rotation_y(0.4) * mirror}) {
        EXPECT_THROW(nearest_rotation_matrix(m), std::invalid_argument);
    }
    EXPECT_THROW(nearest_rotation_matrix(Matrix<2, 2>{}), std::invalid_argument);
    EXPECT_THROW(nearest_rotation_matrix(Matrix<2, 2>{1, 0, 0, -1}), std::invalid_argument);
    // Two independent axes determine the third.
    expect_near(nearest_rotation_matrix(Matrix<3, 3>{2, 0, 0, 0, 1, 0, 0, 0, 0}), identity_matrix<3>());
    for (Scalar bad : {nan_value, infinity, -infinity}) {
        auto m = identity_matrix<3>();
        m(1, 2) = bad;
        EXPECT_THROW(nearest_rotation_matrix(m), std::invalid_argument);
        EXPECT_THROW(nearest_rotation_matrix(Matrix<2, 2>{1, 0, bad, 1}), std::invalid_argument);
    }
}

TEST(Validation, ChecksBothDirectionsOfBuiltInMaps) {
    check(BiRotation<A, B>{});
    check(BiTranslation<A, B>{});
    check(BiRigid<A, B>{});
    check(bidirectional(scaling<A, B>(2)));
    check(bidirectional(reflection_across<A>(plane(dir_of(B::Vector{1, 0, 0}), 1))));
    check(BiSimilarity<A, B>{});
    check(BiAffine<A, B>{});
    check(BiProjective<A, B>{});
    check(bidirectional(perspective_projection<A>(PerspectiveIntrinsics<Image>{
        .focal_length_x = 100, .focal_length_y = -120, .principal_point = Point<Image>{10, 20}})));
    auto map = BiRotation<A, B>{};
    static_cast<Rotation<B, A>&>(map) = detail::Unchecked::construct<Rotation<B, A>>(Matrix<3, 3>{});
    check(map, false);
}

// Factories are the only way to turn data into geometry or a transform.
static_assert(!std::constructible_from<Dir<A>, A::Vector>);
static_assert(!std::constructible_from<Line<A>, A::Point, Dir<A>>);
static_assert(!std::constructible_from<Plane<A>, Dir<A>, Scalar>);
static_assert(!std::constructible_from<Rotation<A, B>, Matrix<3, 3>>);
static_assert(!std::constructible_from<Translation<A, B>, B::Vector>);
static_assert(!std::constructible_from<Scaling<A, B>, Scalar>);
static_assert(!std::constructible_from<Reflection<A, B>, Dir<B>, Scalar>);
static_assert(!std::constructible_from<Rigid<A, B>, Matrix<3, 3>, B::Point>);
static_assert(!std::constructible_from<Similarity<A, B>, B::Point, Matrix<3, 3>, Scalar>);
static_assert(!std::constructible_from<Affine<A, B>, Matrix<3, 3>, B::Vector>);
static_assert(!std::constructible_from<Projective<A, B>, Matrix<4, 4>>);
static_assert(!std::constructible_from<BiRotation<A, B>, Matrix<3, 3>>);
static_assert(!std::constructible_from<BiScaling<A, B>, Scalar>);
static_assert(!std::constructible_from<PerspectiveProjection<A, Image>, PerspectiveIntrinsics<Image>>);
static_assert(!std::constructible_from<PerspectiveUnprojection<Image, A>, PerspectiveIntrinsics<Image>>);
static_assert(!std::constructible_from<PerspectiveProjection<A, Image>, Scalar, Scalar, Point<Image>>);
static_assert(!std::constructible_from<PerspectiveUnprojection<Image, A>, Scalar, Scalar, Point<Image>>);

TEST(Factories, PlaceTheOriginBeforeApplyingTheMatrix) {
    const B::Point origin{10, 20, 30};
    const auto quarter_turn = rotation_z(from_degrees(90));
    const A::Point x{1, 0, 0};
    EXPECT_NEAR(norm(rotation<A, B>(quarter_turn)(x) - B::Point{0, 1, 0}), 0, 1e-12);
    EXPECT_NEAR(norm(rigid<A>(origin, quarter_turn)(x) - B::Point{10, 21, 30}), 0, 1e-12);
    EXPECT_NEAR(norm(similarity<A>(origin, quarter_turn, 2)(x) - B::Point{10, 22, 30}), 0, 1e-12);
    EXPECT_NEAR(norm(affine<A>(origin, Matrix<3, 3>{2, 0, 0, 5, 1, 0, 0, 0, 1})(x) - B::Point{12, 25, 30}), 0, 1e-12);
}

TEST(FiniteInput, RejectsInvalidCoefficientsAndOffsetsAtConstruction) {
    for (Scalar bad : {nan_value, infinity, -infinity}) {
        auto m = identity_matrix<3>();
        validate(m);
        m(0, 0) = bad;
        EXPECT_THROW(affine<A>(B::Point{}, m), std::invalid_argument);
        EXPECT_THROW(affine<A>(B::Point{bad, 0, 0}, identity_matrix<3>()), std::invalid_argument);
        EXPECT_THROW((rotation<A, B>(m)), std::invalid_argument);
        EXPECT_THROW(rigid<A>(B::Point{}, m), std::invalid_argument);
        EXPECT_THROW(similarity<A>(B::Point{}, m, 1), std::invalid_argument);
        EXPECT_THROW((axis_scaling<A, B>(1, 1, bad)), std::invalid_argument);
        const B::Point origin{0, 0, bad};
        EXPECT_THROW(translation<A>(origin), std::invalid_argument);
        EXPECT_THROW(rigid<A>(origin, Quaternion{1, 0, 0, 0}), std::invalid_argument);
        EXPECT_THROW(similarity<A>(origin, Quaternion{1, 0, 0, 0}, 2), std::invalid_argument);
        EXPECT_THROW(plane(dir_of(B::Vector{1, 0, 0}), bad), std::invalid_argument);
        EXPECT_THROW((scaling<A, B>(bad)), std::invalid_argument);
        auto h = identity_matrix<4>();
        h(3, 1) = bad;
        EXPECT_THROW((projective<A, B>(h)), std::invalid_argument);
        EXPECT_THROW(inverse(m), std::invalid_argument);
        EXPECT_THROW(inverse(h), std::invalid_argument);
    }
}

TEST(FiniteInput, RejectsInvalidDirectionsAnglesAndNorms) {
    for (Scalar bad : {nan_value, infinity, -infinity}) {
        const Angle angle = from_radians(bad);
        EXPECT_THROW((rotation<Image, Picture>(angle)), std::invalid_argument);
        EXPECT_THROW(rotation_y(angle), std::invalid_argument);
        EXPECT_THROW(dir<Image>(angle), std::invalid_argument);
        EXPECT_THROW(dir(EulerZY<A>{Angle{}, angle}), std::invalid_argument);
        EulerZYX<A, B> angles{};
        validate(angles);
        angles.angle_z = angle;
        EXPECT_THROW(rotation(angles), std::invalid_argument);
        EXPECT_THROW((rotation<A, B>(Quaternion{bad, 0, 0, 1})), std::invalid_argument);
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
    const auto expect_rejected = [](const PerspectiveIntrinsics<Image>& intrinsics) {
        check(intrinsics, false);
        EXPECT_THROW(perspective_projection<A>(intrinsics), std::invalid_argument);
        EXPECT_THROW(perspective_unprojection<A>(intrinsics), std::invalid_argument);
        EXPECT_THROW(
            perspective_projection<A>(intrinsics.focal_length_x, intrinsics.focal_length_y, intrinsics.principal_point),
            std::invalid_argument);
    };
    const PerspectiveIntrinsics<Image> valid{
        .focal_length_x = 120, .focal_length_y = -100, .principal_point = Image::Point{20, 30}};
    check(valid);
    check(perspective_projection<A>(valid));
    check(perspective_unprojection<A>(valid));
    for (Scalar bad : {nan_value, infinity, -infinity}) {
        auto edited = valid;
        edited.principal_point = Image::Point{bad, 30};
        expect_rejected(edited);
        edited.principal_point = Image::Point{20, bad};
        expect_rejected(edited);
    }
    for (Scalar bad : {nan_value, infinity, -infinity, 0.0, -0.0, std::numeric_limits<Scalar>::denorm_min()}) {
        auto edited = valid;
        edited.focal_length_x = bad;
        expect_rejected(edited);
        edited = valid;
        edited.focal_length_y = bad;
        expect_rejected(edited);
    }
    expect_rejected({});
}

TEST(FiniteInput, NarrowingRequiresFiniteNonnegativeTolerance) {
    const Affine<A, B> affine{};
    const Rigid<A, B> rigid{};
    for (Scalar bad : {nan_value, infinity, -infinity, -1.0}) {
        EXPECT_THROW(as_rigid(Similarity<A, B>{}, bad), std::invalid_argument);
        EXPECT_THROW(as_rotation(affine, bad), std::invalid_argument);
        EXPECT_THROW(as_rotation(rigid, bad), std::invalid_argument);
        EXPECT_THROW(as_translation(affine, bad), std::invalid_argument);
        EXPECT_THROW(as_translation(rigid, bad), std::invalid_argument);
    }
    check(as_similarity(affine));
    check(as_rigid(affine));
    check(as_rotation(rigid, 0));
    check(as_translation(rigid, 0));
}
}  // namespace
