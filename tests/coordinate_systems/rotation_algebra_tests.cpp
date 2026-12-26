#include <gtest/gtest.h>

#include <cmath>
#include <concepts>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <type_traits>

#include "spatia/geometry/coordinate_system.hpp"
#include "spatia/spatia.hpp"
#include "spatia/transforms.hpp"

namespace {

using namespace spatia;

constexpr double tolerance = 1e-9;

template <std::size_t Rows, std::size_t Columns>
void expect_matrix_near(const Matrix<Rows, Columns>& actual, const Matrix<Rows, Columns>& expected) {
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            EXPECT_NEAR(actual(row, column), expected(row, column), tolerance);
        }
    }
}

template <class Value, class... Expected>
void expect_coordinates_near(const Value& actual, Expected... expected_values) {
    const double expected[]{static_cast<double>(expected_values)...};
    for (std::size_t index = 0; index < sizeof...(Expected); ++index) {
        EXPECT_NEAR(actual[index], expected[index], tolerance);
    }
}

struct FrameA : CoordinateSystem<FrameA, 3> {};
struct FrameB : CoordinateSystem<FrameB, 3> {};
struct FrameC : CoordinateSystem<FrameC, 3> {};

struct PlaneA : CoordinateSystem<PlaneA, 2> {};
struct PlaneB : CoordinateSystem<PlaneB, 2> {};
struct PlaneC : CoordinateSystem<PlaneC, 2> {};

TEST(MatrixImportTest, ChecksOrthogonalityAndPreservesHandedness) {
    constexpr PlaneB::Point origin{4, 5};
    constexpr SquareMatrix<2> mirror{-1, 0, 0, 1};
    constexpr auto reflected = make_similarity<PlaneA>(origin, mirror, 2, checked);
    static_assert(reflected.reverses_orientation());
    constexpr auto both = to_bidirectional(reflected);
    static_assert(both(both(PlaneA::Point{1, 2})) == PlaneA::Point{1, 2});
    EXPECT_THROW((make_rotation<PlaneA, PlaneB>(mirror, checked)), std::invalid_argument);

    for (const auto& matrix : {SquareMatrix<2>{2, 0, 0, 2}, SquareMatrix<2>{1, 1, 0, 1}, SquareMatrix<2>{}}) {
        EXPECT_THROW((make_rotation<PlaneA, PlaneB>(matrix, checked)), std::invalid_argument);
        EXPECT_THROW(make_similarity<PlaneA>(origin, matrix, 1, checked), std::invalid_argument);
    }
}

TEST(MatrixImportTest, AppliesTheRequestedToleranceOnce) {
    const SquareMatrix<2> almost{1, 1e-7, 0, 1};
    EXPECT_THROW((make_rotation<PlaneA, PlaneB>(almost, checked)), std::invalid_argument);
    const auto rotation = make_rotation<PlaneA, PlaneB>(almost, checked(1e-7));
    EXPECT_EQ(rotation.to_matrix(), almost);
    const auto origin = PlaneB::Point{4, 5};
    EXPECT_EQ(make_rigid(origin, rotation).rotation(), almost);
    EXPECT_EQ(make_similarity(origin, rotation, 2).orthogonal(), almost);
    EXPECT_EQ(as_rigid(make_affine<PlaneA>(origin, almost), 1e-7).rotation(), almost);
}

TEST(MatrixImportTest, RejectsInvalidTolerancesAndNonFiniteMatrices) {
    using Limits = std::numeric_limits<Scalar>;
    for (Scalar value : {Limits::quiet_NaN(), Limits::infinity(), -Limits::infinity()}) {
        auto matrix = identity_matrix<3>();
        matrix(1, 2) = value;
        EXPECT_THROW((make_rotation<FrameA, FrameB>(matrix, checked)), std::invalid_argument);
        EXPECT_THROW((make_rotation<FrameA, FrameB>(matrix, nearest)), std::invalid_argument);
        const auto affine = make_affine<FrameA>(FrameB::Point{}, matrix);
        EXPECT_THROW(as_rigid(affine), std::invalid_argument);
        EXPECT_THROW(as_similarity(affine), std::invalid_argument);
    }
    for (Scalar value : {Limits::quiet_NaN(), Limits::infinity(), -1.0}) {
        EXPECT_THROW((make_rotation<PlaneA, PlaneB>(identity_matrix<2>(), checked(value))), std::invalid_argument);
    }
}

TEST(TransformFactoryTest, RejectsNonFiniteOrientationInputsAndOffsets) {
    using Limits = std::numeric_limits<Scalar>;
    const auto normal = dir_of(FrameB::Vector{1, 0, 0});
    for (Scalar value : {Limits::quiet_NaN(), Limits::infinity(), -Limits::infinity()}) {
        EXPECT_THROW((make_rotation<PlaneA, PlaneB>(from_radians(value))), std::invalid_argument);
        EXPECT_THROW((make_rotation<FrameA, FrameB>(Quaternion{value, 0, 0, 1})), std::invalid_argument);
        EXPECT_THROW(make_rotation(EulerZYX<FrameA, FrameB>{Angle{}, from_radians(value), Angle{}}),
                     std::invalid_argument);
        EXPECT_THROW(dir_of(FrameB::Vector{value, 0, 0}), std::invalid_argument);
        EXPECT_THROW(make_reflection<FrameA>(normal, value), std::invalid_argument);
        const auto affine = make_affine<FrameA>(FrameB::Point{value, 0, 0}, identity_matrix<3>());
        EXPECT_THROW(as_rotation(affine), std::invalid_argument);
    }
}

TEST(MatrixImportTest, FitsPlanarShearAndHandlesTies) {
    const auto fitted = make_rotation<PlaneA, PlaneB>(SquareMatrix<2>{1, 2, 0, 1}, nearest);
    expect_matrix_near(fitted.to_matrix(), make_rotation<PlaneA, PlaneB>(-45_deg).to_matrix());
    const auto zero = make_rotation<PlaneA, PlaneB>(SquareMatrix<2>{}, nearest);
    EXPECT_EQ(zero.to_matrix(), identity_matrix<2>());
}

TEST(MatrixImportTest, FitsAnObliqueRotationWithSymmetricStretchAtAnyScale) {
    const auto expected = rotation_z(32_deg) * rotation_y(-58_deg) * rotation_x(120_deg);
    // For a positive definite stretch S the unique closest rotation to R*S is R.
    for (const Scalar scale : {1e-200, 1.0, 1e200}) {
        const SquareMatrix<3> stretch{3 * scale, scale, 0, scale, 2 * scale, 0, 0, 0, scale};
        const auto fitted = make_rotation<FrameA, FrameB>(expected * stretch, nearest);
        expect_matrix_near(fitted.to_matrix(), expected);
        const auto pose = to_bidirectional(make_rigid(FrameB::Point{4, 1, -3}, fitted));
        expect_coordinates_near(pose(pose(FrameA::Point{1, 2, 3})), 1, 2, 3);
    }
}

TEST(MatrixImportTest, FitsProperRotationsToReflectionsAndSingularMatrices) {
    const auto turn = rotation_x(180_deg);
    for (const Scalar z : {-0.5, 0.0}) {
        const auto matrix = turn * SquareMatrix<3>{3, 0, 0, 0, 2, 0, 0, 0, z};
        const auto fitted = make_rotation<FrameA, FrameB>(matrix, nearest);
        expect_matrix_near(fitted.to_matrix(), turn);
    }
    const auto zero = make_rotation<FrameA, FrameB>(SquareMatrix<3>{}, nearest);
    EXPECT_EQ(zero.to_matrix(), identity_matrix<3>());
}

TEST(QuaternionTest, UsesScalarFirstHamiltonActiveRotationConvention) {
    const double half_sqrt_two = std::sqrt(0.5);
    const Quaternion quarter_turn_z{half_sqrt_two, 0.0, 0.0, half_sqrt_two};
    const Quaternion quarter_turn_x{half_sqrt_two, half_sqrt_two, 0.0, 0.0};

    const auto z_rotation = make_rotation<FrameB, FrameC>(quarter_turn_z);
    const auto x_rotation = make_rotation<FrameA, FrameB>(quarter_turn_x);
    const auto quaternion_composition = make_rotation<FrameA, FrameC>(quarter_turn_z * quarter_turn_x);

    expect_matrix_near(quaternion_composition.to_matrix(), (z_rotation * x_rotation).to_matrix());
    expect_coordinates_near(make_rotation<FrameA, FrameB>(quarter_turn_z)(Vector<FrameA>{1.0, 0.0, 0.0}), 0.0, 1.0,
                            0.0);

    EXPECT_THROW(static_cast<void>(make_rotation<FrameA, FrameB>(Quaternion{})), std::invalid_argument);
}

TEST(EulerTest, RoundTripsZyxAndCanonicalizesGimbalLock) {
    const EulerZYX<FrameA, FrameB> angles{from_radians(0.7), from_radians(-0.4), from_radians(0.3)};
    const auto rotation = make_rotation(angles);
    const auto recovered = to_euler_zyx(rotation);

    EXPECT_NEAR(recovered.x().to_radians(), angles.x().to_radians(), tolerance);
    EXPECT_NEAR(recovered.y().to_radians(), angles.y().to_radians(), tolerance);
    EXPECT_NEAR(recovered.z().to_radians(), angles.z().to_radians(), tolerance);

    const auto from_quaternion = make_rotation<FrameA, FrameB>(to_quaternion(rotation));
    expect_matrix_near(from_quaternion.to_matrix(), rotation.to_matrix());

    const auto locked = make_rotation(
        EulerZYX<FrameA, FrameB>{from_radians(-0.3), from_radians(std::numbers::pi / 2.0), from_radians(0.4)});
    const auto canonical = to_euler_zyx(locked);
    EXPECT_NEAR(canonical.x().to_radians(), 0.0, tolerance);
    EXPECT_NEAR(canonical.y().to_radians(), std::numbers::pi / 2.0, tolerance);
    expect_matrix_near(make_rotation(canonical).to_matrix(), locked.to_matrix());
}

TEST(MatrixTest, InvertsThreeByThreeMatricesAndRejectsSingularOnes) {
    const SquareMatrix<3> matrix{1.0, 2.0, 3.0, 0.0, 1.0, 4.0, 5.0, 6.0, 0.0};
    const SquareMatrix<3> expected_inverse{-24.0, 18.0, 5.0, 20.0, -15.0, -4.0, -5.0, 4.0, 1.0};

    expect_matrix_near(inverse(matrix), expected_inverse);
    expect_matrix_near(matrix * inverse(matrix), identity_matrix<3>());

    EXPECT_THROW(static_cast<void>(inverse(SquareMatrix<3>{1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 3.0, 6.0, 9.0})),
                 std::invalid_argument);
}

TEST(TransformCompositionTest, RotationFollowedByRotationStaysRotation) {
    const Rotation<FrameA, FrameB> first = make_rotation(EulerZYX<FrameA, FrameB>{from_radians(0.3), Angle{}, Angle{}});
    const Rotation<FrameB, FrameC> second =
        make_rotation(EulerZYX<FrameB, FrameC>{Angle{}, from_radians(-0.4), Angle{}});
    const auto combined = second * first;

    static_assert(std::same_as<std::remove_cvref_t<decltype(combined)>, Rotation<FrameA, FrameC>>);

    const FrameA::Vector input{1.0, 2.0, 3.0};
    const auto sequential = second(first(input));
    expect_coordinates_near(combined(input), sequential[0], sequential[1], sequential[2]);
}

TEST(TransformCompositionTest, SelectedRigidCombinationsStayRigid) {
    const auto rotation_ab = make_rotation(EulerZYX<FrameA, FrameB>{from_radians(0.3), Angle{}, Angle{}});
    const auto rotation_bc = make_rotation(EulerZYX<FrameB, FrameC>{Angle{}, from_radians(-0.4), Angle{}});
    const auto rigid_ab = make_rigid(Point<FrameB>{1.0, 2.0, 3.0}, rotation_ab);
    const auto rigid_bc = make_rigid(Point<FrameC>{4.0, 5.0, 6.0}, rotation_bc);
    const FrameA::Point input{2.0, -1.0, 0.5};

    const auto rotation_then_rigid = rigid_bc * rotation_ab;
    const auto rigid_then_rotation = rotation_bc * rigid_ab;
    const auto rigid_then_rigid = rigid_bc * rigid_ab;

    static_assert(std::same_as<std::remove_cvref_t<decltype(rotation_then_rigid)>, Rigid<FrameA, FrameC>>);
    static_assert(std::same_as<std::remove_cvref_t<decltype(rigid_then_rotation)>, Rigid<FrameA, FrameC>>);
    static_assert(std::same_as<std::remove_cvref_t<decltype(rigid_then_rigid)>, Rigid<FrameA, FrameC>>);

    const auto expected_rotation_then_rigid = rigid_bc(rotation_ab(input, Tag<FrameB::Point>{}));
    const auto expected_rigid_then_rotation = rotation_bc(rigid_ab(input));
    const auto expected_rigid_then_rigid = rigid_bc(rigid_ab(input));

    expect_coordinates_near(rotation_then_rigid(input), expected_rotation_then_rigid[0],
                            expected_rotation_then_rigid[1], expected_rotation_then_rigid[2]);
    expect_coordinates_near(rigid_then_rotation(input), expected_rigid_then_rotation[0],
                            expected_rigid_then_rotation[1], expected_rigid_then_rotation[2]);
    expect_coordinates_near(rigid_then_rigid(input), expected_rigid_then_rigid[0], expected_rigid_then_rigid[1],
                            expected_rigid_then_rigid[2]);
}

TEST(TransformCompositionTest, AffineFollowedByAffineStaysAffine) {
    const auto first = make_affine<PlaneA>(PlaneB::Point{1.0, 2.0}, SquareMatrix<2>{2.0, 0.0, 0.0, 3.0});
    const auto second = make_affine<PlaneB>(PlaneC::Point{-3.0, 4.0}, SquareMatrix<2>{1.0, 0.5, -0.25, 1.0});
    const auto combined = second * first;
    const PlaneA::Point input{2.0, -1.0};

    static_assert(std::same_as<std::remove_cvref_t<decltype(combined)>, Affine<PlaneA, PlaneC>>);
    const auto sequential = second(first(input));
    expect_coordinates_near(combined(input), sequential[0], sequential[1]);
}

template <class Second, class First>
void expect_affine_product(const Second& second, const First& first) {
    const auto product = second * first;
    const auto piped = first | second;
    static_assert(std::same_as<decltype(product), const Affine<PlaneA, PlaneC>>);
    static_assert(std::same_as<decltype(piped), const Affine<PlaneA, PlaneC>>);

    const PlaneA::Point point{2.0, -1.0};
    const auto expected_point = second(first(point));
    expect_coordinates_near(product(point), expected_point[0], expected_point[1]);
    expect_coordinates_near(piped(point), expected_point[0], expected_point[1]);

    const PlaneA::Vector vector{0.5, 3.0};
    const auto expected_vector = second(first(vector));
    expect_coordinates_near(product(vector), expected_vector[0], expected_vector[1]);
}

TEST(TransformCompositionTest, AffineCombinesWithEveryNarrowerKind) {
    const auto affine_ab = make_affine<PlaneA>(PlaneB::Point{1.0, 2.0}, SquareMatrix<2>{2.0, 1.0, 0.0, 3.0});
    const auto affine_bc = make_affine<PlaneB>(PlaneC::Point{-3.0, 4.0}, SquareMatrix<2>{1.0, 0.5, -0.25, 1.0});
    const auto rotation_ab = make_rotation<PlaneA, PlaneB>(from_radians(0.3));
    const auto rotation_bc = make_rotation<PlaneB, PlaneC>(from_radians(-0.7));
    const auto translation_ab = make_translation<PlaneA>(PlaneB::Point{5.0, -6.0});
    const auto translation_bc = make_translation<PlaneB>(PlaneC::Point{7.0, 8.0});
    const auto rigid_ab = make_rigid<PlaneA>(PlaneB::Point{1.5, 2.5}, from_radians(1.1));
    const auto rigid_bc = make_rigid<PlaneB>(PlaneC::Point{-2.0, 0.5}, from_radians(0.9));

    expect_affine_product(affine_bc, rotation_ab);
    expect_affine_product(affine_bc, translation_ab);
    expect_affine_product(affine_bc, rigid_ab);
    expect_affine_product(rotation_bc, affine_ab);
    expect_affine_product(translation_bc, affine_ab);
    expect_affine_product(rigid_bc, affine_ab);
}

// The generic composition operator must not swallow ordinary multiplication,
// so only single-conversion transforms may satisfy its constraint.
static_assert(!SingleConversionTransform<Matrix<3, 3>>);
static_assert(!SingleConversionTransform<Vec<3>>);
static_assert(!SingleConversionTransform<Quaternion>);
static_assert(!SingleConversionTransform<Vector<FrameA>>);
static_assert(!SingleConversionTransform<Angle>);
static_assert(!SingleConversionTransform<Rotation<FrameA, FrameB>>);
static_assert(SingleConversionTransform<decltype([](const Point<FrameA>& p) { return Point<FrameB>{p.to_vec()}; })>);

// Each conversion is one overload with a defaulted destination tag. Where a
// source type has more than one possible destination, the extra ones keep
// requiring the tag, so the plain call stays unambiguous and the deliberate
// restrictions survive.
static_assert(std::is_invocable_v<Rotation<FrameA, FrameB>, Vector<FrameA>>);
static_assert(std::is_invocable_v<Rotation<FrameA, FrameB>, Dir<FrameA>>);
static_assert(std::is_invocable_v<Rotation<FrameA, FrameB>, Line<FrameA>>);
static_assert(std::is_invocable_v<Rotation<FrameA, FrameB>, Point<FrameA>>);
static_assert(std::is_invocable_v<Rotation<FrameA, FrameB>, Point<FrameA>, Tag<Point<FrameB>>>);
static_assert(std::same_as<std::invoke_result_t<Rigid<FrameA, FrameB>, Dir<FrameA>>, Dir<FrameB>>);
static_assert(std::same_as<std::invoke_result_t<Rigid<FrameA, FrameB>, Dir<FrameA>, Tag<Line<FrameB>>>, Line<FrameB>>);

static_assert(!std::is_invocable_v<Rotation<FrameA, FrameB>, Vector<FrameB>>);
static_assert(std::is_invocable_v<BiRotation<FrameA, FrameB>, Vector<FrameB>>);
static_assert(!std::is_invocable_v<Rigid<FrameA, FrameB>, Point<FrameB>>);
static_assert(std::is_invocable_v<BiRigid<FrameA, FrameB>, Point<FrameB>>);
static_assert(!std::constructible_from<Rigid<FrameA, FrameB>, Rotation<FrameA, FrameB>, Translation<FrameA, FrameB>>);
static_assert(!std::constructible_from<BiRigid<FrameA, FrameB>, Rotation<FrameA, FrameB>, Translation<FrameA, FrameB>>);
static_assert(!std::constructible_from<Rigid<FrameA, FrameB>, Matrix<3, 3>, Point<FrameA>>);
static_assert(!std::constructible_from<BiRigid<FrameA, FrameB>, Matrix<3, 3>, Point<FrameA>>);
static_assert(!std::constructible_from<Rigid<FrameA, FrameB>, Matrix<3, 3>, Vec<3>>);
static_assert(!std::constructible_from<BiRigid<FrameA, FrameB>, Matrix<3, 3>, Vec<3>>);
static_assert(std::same_as<decltype(std::declval<const Rigid<FrameA, FrameB>&>().rotation()), const Matrix<3, 3>&>);

TEST(BiTransformTest, RotationExposesBothDirectionsFromOneObject) {
    const auto forward = make_rotation(EulerZYX<FrameA, FrameB>{from_radians(0.3), from_radians(-0.2), Angle{}});
    const auto both = to_bidirectional(forward);

    const Vector<FrameA> input{1.0, 2.0, 3.0};
    const Vector<FrameB> rotated = both(input);
    expect_coordinates_near(rotated, forward(input)[0], forward(input)[1], forward(input)[2]);
    expect_coordinates_near(both(rotated), input[0], input[1], input[2]);

    expect_matrix_near(both.inverse().to_matrix(), forward.inverse().to_matrix());
    expect_matrix_near(make_rotation<FrameA, FrameB>(forward.to_quaternion()).to_matrix(), forward.to_matrix());
}

TEST(BiTransformTest, RigidRoundTripsPoints) {
    const Point<FrameB> origin_of_a_in_b{1.0, 2.0, 3.0};
    const auto both = to_bidirectional(
        make_rigid(origin_of_a_in_b, make_rotation<FrameA, FrameB>(rotation_z(from_radians(0.4)), checked)));

    EXPECT_EQ(both.origin_of_from_in_to(), origin_of_a_in_b);
    EXPECT_EQ(both(Point<FrameA>{}), origin_of_a_in_b);
    expect_coordinates_near(both(origin_of_a_in_b), 0.0, 0.0, 0.0);

    const Point<FrameA> input{2.0, -1.0, 0.5};
    const Point<FrameB> moved = both(input);
    expect_coordinates_near(both(moved), input[0], input[1], input[2]);
}

TEST(RigidTest, ComposesTranslationThenRotation) {
    constexpr auto rotation = make_rotation<PlaneB, PlaneC>(Matrix<2, 2>{0.0, -1.0, 1.0, 0.0}, checked);
    constexpr auto translation = make_translation<PlaneA>(Point<PlaneB>{1.0, 2.0});
    constexpr auto rigid = translation | rotation;

    static_assert(std::same_as<std::remove_cvref_t<decltype(rigid)>, Rigid<PlaneA, PlaneC>>);
    static_assert(rigid.origin_of_from_in_to() == Point<PlaneC>{-2.0, 1.0});
    static_assert(rigid.inverse()(Point<PlaneC>{-2.0, 1.0}) == Point<PlaneA>{});

    const Point<PlaneA> input{3.0, 4.0};
    EXPECT_EQ(rigid(input), (Point<PlaneC>{-6.0, 4.0}));
    EXPECT_EQ(rigid(input), rotation(translation(input)));
    EXPECT_EQ(rigid(Vector<PlaneA>{3.0, 4.0}), (Vector<PlaneC>{-4.0, 3.0}));
}

TEST(BiTransformTest, MakesComposedRigidBidirectional) {
    const auto rotation = make_rotation<FrameB, FrameC>(rotation_z(from_degrees(90.0)), checked);
    const auto translation = make_translation<FrameA>(Point<FrameB>{1.0, 2.0, 3.0});
    const auto both = to_bidirectional(translation | rotation);

    static_assert(std::same_as<std::remove_cvref_t<decltype(both)>, BiRigid<FrameA, FrameC>>);
    expect_coordinates_near(both.origin_of_from_in_to(), -2.0, 1.0, 3.0);

    const Point<FrameA> input{4.0, -1.0, 0.5};
    const Point<FrameC> expected{-1.0, 5.0, 3.5};
    expect_coordinates_near(both(input), expected[0], expected[1], expected[2]);
    expect_coordinates_near(both(expected), input[0], input[1], input[2]);
    expect_coordinates_near(both.inverse()(expected), input[0], input[1], input[2]);
}

TEST(Rotation2DTest, RotatesInThePlaneAndRoundTripsAngle) {
    const auto rotation = make_rotation<PlaneA, PlaneB>(from_degrees(90.0));
    const auto rotated = rotation(Vector<PlaneA>{1.0, 0.0});
    expect_coordinates_near(rotated, 0.0, 1.0);
    EXPECT_NEAR(to_angle(rotation).to_degrees(), 90.0, tolerance);

    const auto both = to_bidirectional(rotation);
    expect_coordinates_near(both(rotated), 1.0, 0.0);

    const auto rigid = make_rigid(Point<PlaneB>{10.0, 20.0}, rotation);
    EXPECT_EQ(rigid(Point<PlaneA>{}), rigid.origin_of_from_in_to());
    expect_coordinates_near(rigid(Point<PlaneA>{1.0, 0.0}), 10.0, 21.0);
    expect_coordinates_near(rigid.inverse()(Point<PlaneB>{10.0, 21.0}), 1.0, 0.0);
}

TEST(TranslationTest, RetagsVectorsAndMovesOnlyPoints) {
    const auto first = make_translation<PlaneA>(Point<PlaneB>{10.0, 20.0});
    const auto second = make_translation<PlaneB>(Point<PlaneC>{-2.0, 3.0});
    const auto combined = second * first;

    expect_coordinates_near(combined(Point<PlaneA>{1.0, 2.0}), 9.0, 25.0);
    expect_coordinates_near(combined(Vector<PlaneA>{1.0, 2.0}), 1.0, 2.0);
    expect_coordinates_near(combined.inverse()(Point<PlaneC>{9.0, 25.0}), 1.0, 2.0);
}

TEST(TranslationTest, MixesWithRotationsAndRigidTransformsIntoRigid) {
    const auto quarter_turn_ab = make_rotation<PlaneA, PlaneB>(from_degrees(90.0));
    const auto quarter_turn_bc = make_rotation<PlaneB, PlaneC>(from_degrees(90.0));
    const auto translation_ab = make_translation<PlaneA>(Point<PlaneB>{1.0, 2.0});
    const auto translation_bc = make_translation<PlaneB>(Point<PlaneC>{10.0, 20.0});
    const auto rigid_ab = make_rigid(translation_ab(Point<PlaneA>{}), quarter_turn_ab);
    const auto rigid_bc = make_rigid(translation_bc(Point<PlaneB>{}), quarter_turn_bc);
    const Point<PlaneA> input{3.0, 4.0};

    const auto rotation_then_translation = translation_bc * quarter_turn_ab;
    const auto translation_then_rotation = quarter_turn_bc * translation_ab;
    const auto translation_then_rigid = rigid_bc * translation_ab;
    const auto rigid_then_translation = translation_bc * rigid_ab;

    static_assert(std::same_as<std::remove_cvref_t<decltype(rotation_then_translation)>, Rigid<PlaneA, PlaneC>>);
    static_assert(std::same_as<std::remove_cvref_t<decltype(translation_then_rotation)>, Rigid<PlaneA, PlaneC>>);
    static_assert(std::same_as<std::remove_cvref_t<decltype(translation_then_rigid)>, Rigid<PlaneA, PlaneC>>);
    static_assert(std::same_as<std::remove_cvref_t<decltype(rigid_then_translation)>, Rigid<PlaneA, PlaneC>>);

    // A quarter turn maps (3, 4) to (-4, 3); adding (10, 20) gives (6, 23).
    expect_coordinates_near(rotation_then_translation(input), 6.0, 23.0);
    // Translating first gives (4, 6), whose quarter turn is (-6, 4).
    expect_coordinates_near(translation_then_rotation(input), -6.0, 4.0);
    // The same rotation plus the rigid offset (10, 20) gives (4, 24).
    expect_coordinates_near(translation_then_rigid(input), 4.0, 24.0);
    expect_coordinates_near(rigid_then_translation(input), 7.0, 25.0);
}

}  // namespace
