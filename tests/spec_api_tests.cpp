#include <gtest/gtest.h>

#include <cmath>
#include <concepts>
#include <numbers>
#include <type_traits>
#include <utility>

#include "spatia/spatia.hpp"

namespace {

using namespace spatia;

struct Ground {
    static constexpr std::size_t dimension = 3;
};

struct Body {
    static constexpr std::size_t dimension = 3;
};

struct Camera {
    static constexpr std::size_t dimension = 3;
};

struct Image {
    static constexpr std::size_t dimension = 2;
};

struct Screen {
    static constexpr std::size_t dimension = 2;
};

template <class T>
concept HasFreeInverse = requires(const T& t) { spatia::inverse(t); };

struct Unrelated {
    int inverse() const;
};

static_assert(!HasFreeInverse<Unrelated>);
static_assert(!HasFreeInverse<Projective<Camera, Image>>);
static_assert(!HasFreeInverse<BiPerspectiveProjection<Camera, Image>>);
static_assert(std::same_as<decltype(inverse(std::declval<PerspectiveProjection<Camera, Image>>())),
                           PerspectiveUnprojection<Image, Camera>>);

TEST(FreeInverseTest, ReversesFramesAndPreservesBidirectionalOverloads) {
    constexpr auto shift = make_translation<Image>(Point<Screen>{200, 100});
    constexpr auto back = inverse(shift);
    static_assert(std::same_as<decltype(back), const Translation<Screen, Image>>);
    constexpr auto local = back(Point<Screen>{250, 130});
    static_assert(local.x() == 50 && local.y() == 30);

    const auto both = inverse(to_bidirectional(shift));
    static_assert(std::same_as<decltype(both), const BiTranslation<Screen, Image>>);
    EXPECT_EQ(both(local).x(), 250);
    EXPECT_EQ(both(Point<Screen>{250, 130}).y(), 30);
}

// The product must have the expected type and match the unidirectional product in both directions.
template <class Expected, class Bc, class Ab>
void expect_bidirectional(const Bc& bc, const Ab& ab) {
    const auto composed = bc * ab;
    static_assert(std::same_as<decltype(composed), const Expected>);
    const auto piped = ab | bc;
    static_assert(std::same_as<decltype(piped), const Expected>);

    const Point<Camera> start{1, 2, 3};
    const Point<Ground> expected = bc(ab(start));
    EXPECT_NEAR(norm(composed(start) - expected), 0, 1e-12);
    EXPECT_NEAR(norm(piped(start) - expected), 0, 1e-12);
    EXPECT_NEAR(norm(composed(expected) - start), 0, 1e-12);

    const Vector<Camera> step{1, -2, 0.5};
    EXPECT_NEAR(norm(composed(step) - bc(ab(step))), 0, 1e-12);
    EXPECT_NEAR(norm(composed(composed(step)) - step), 0, 1e-12);
}

TEST(BidirectionalCompositionTest, CombinesRotationsTranslationsAndRigids) {
    const auto rotate_first = to_bidirectional(make_rotation<Camera, Body>(rotation_x(from_degrees(30)), checked));
    const auto shift_first = to_bidirectional(make_translation<Camera>(Point<Body>{4, -5, 6}));
    const auto move_first = to_bidirectional(
        make_rigid(Point<Body>{1, 0, -2}, make_rotation<Camera, Body>(rotation_y(from_degrees(40)), checked)));
    const auto rotate_second = to_bidirectional(make_rotation<Body, Ground>(rotation_z(from_degrees(70)), checked));
    const auto shift_second = to_bidirectional(make_translation<Body>(Point<Ground>{10, 20, 30}));
    const auto move_second = to_bidirectional(
        make_rigid(Point<Ground>{7, 8, 9}, make_rotation<Body, Ground>(rotation_z(from_degrees(-25)), checked)));

    using Expected = BiRigid<Camera, Ground>;
    expect_bidirectional<Expected>(shift_second, rotate_first);
    expect_bidirectional<Expected>(rotate_second, shift_first);
    expect_bidirectional<Expected>(move_second, rotate_first);
    expect_bidirectional<Expected>(rotate_second, move_first);
    expect_bidirectional<Expected>(move_second, shift_first);
    expect_bidirectional<Expected>(shift_second, move_first);
}

TEST(BidirectionalCompositionTest, CombinesAffinesWithEveryNarrowerKind) {
    const auto rotate_first = to_bidirectional(make_rotation<Camera, Body>(rotation_x(from_degrees(30)), checked));
    const auto shift_first = to_bidirectional(make_translation<Camera>(Point<Body>{4, -5, 6}));
    const auto move_first = to_bidirectional(
        make_rigid(Point<Body>{1, 0, -2}, make_rotation<Camera, Body>(rotation_y(from_degrees(40)), checked)));
    const auto scale_first =
        to_bidirectional(make_affine<Camera>(Point<Body>{3, 2, 1}, Matrix<3, 3>{2, 1, 0, 0, 3, 0, 0, 0, -1}));
    const auto rotate_second = to_bidirectional(make_rotation<Body, Ground>(rotation_z(from_degrees(70)), checked));
    const auto shift_second = to_bidirectional(make_translation<Body>(Point<Ground>{10, 20, 30}));
    const auto move_second = to_bidirectional(
        make_rigid(Point<Ground>{7, 8, 9}, make_rotation<Body, Ground>(rotation_z(from_degrees(-25)), checked)));
    const auto scale_second =
        to_bidirectional(make_affine<Body>(Point<Ground>{-1, 5, 0}, Matrix<3, 3>{1, 0, 2, 0, 4, 0, 0, 0, 2}));

    using Expected = BiAffine<Camera, Ground>;
    expect_bidirectional<Expected>(scale_second, rotate_first);
    expect_bidirectional<Expected>(scale_second, shift_first);
    expect_bidirectional<Expected>(scale_second, move_first);
    expect_bidirectional<Expected>(rotate_second, scale_first);
    expect_bidirectional<Expected>(shift_second, scale_first);
    expect_bidirectional<Expected>(move_second, scale_first);
}

// A matrix enters through an explicit import policy. Bidirectional construction takes the validated forward map.
template <class M>
concept ImplicitRotationImport = requires(M matrix) { make_rotation<Image, Screen>(matrix); };

static_assert(!ImplicitRotationImport<SquareMatrix<2>>);
static_assert(!std::constructible_from<Rotation<Image, Screen>, SquareMatrix<2>>);
static_assert(!std::constructible_from<BiRotation<Image, Screen>, SquareMatrix<2>>);
static_assert(!std::constructible_from<BiRotation<Image, Screen>, Rotation<Image, Screen>>);
static_assert(!std::constructible_from<Rigid<Image, Screen>, SquareMatrix<2>, Point<Screen>>);
static_assert(!std::constructible_from<BiRigid<Image, Screen>, SquareMatrix<2>, Point<Screen>>);
static_assert(!std::constructible_from<Similarity<Image, Screen>, Point<Screen>, SquareMatrix<2>, Scalar>);
static_assert(!std::constructible_from<BiSimilarity<Image, Screen>, Point<Screen>, SquareMatrix<2>, Scalar>);
static_assert(!std::constructible_from<Translation<Image, Screen>, Vector<Screen>>);
static_assert(!std::constructible_from<Affine<Image, Screen>, SquareMatrix<2>, Vector<Screen>>);
static_assert(!std::constructible_from<Scaling<Image, Screen>, Scalar>);
static_assert(!std::constructible_from<Reflection<Image, Screen>, Dir<Screen>, Scalar>);
static_assert(!std::constructible_from<Projective<Image, Screen>, SquareMatrix<3>>);
static_assert(!std::constructible_from<PerspectiveProjection<Camera, Image>, Scalar, Scalar, Scalar, Scalar>);
static_assert(!std::constructible_from<Translation<Image, Screen>, Point<Screen>>);
static_assert(!std::constructible_from<BiTranslation<Image, Screen>, Point<Screen>>);
static_assert(!std::constructible_from<Rigid<Image, Screen>, Point<Screen>, Angle>);

template <class From, class To, class Orientation>
concept MakesRigid = requires(Point<To> origin, Orientation orientation) { make_rigid<From>(origin, orientation); };

static_assert(MakesRigid<Image, Screen, Angle>);
static_assert(MakesRigid<Image, Screen, Rotation<Image, Screen>>);
static_assert(!MakesRigid<Image, Screen, Rotation<Screen, Image>>);
static_assert(!MakesRigid<Image, Screen, SquareMatrix<2>>);
static_assert(!MakesRigid<Camera, Ground, Angle>);
static_assert(!MakesRigid<Image, Screen, Quaternion>);
static_assert(!MakesRigid<Image, Ground, Angle>);

TEST(MakeTranslationTest, MapsSourceOriginToGivenPoint) {
    constexpr auto image_to_screen = make_translation<Image>(Point<Screen>{8, 6});
    static_assert(std::same_as<decltype(image_to_screen), const Translation<Image, Screen>>);
    static_assert(image_to_screen(Point<Image>{}) == Point<Screen>{8, 6});
    static_assert(image_to_screen(Point<Image>{10, 3}) == Point<Screen>{18, 9});
}

TEST(RigidTest, PlacesSourceOriginAndTurnsAxesByPlanarAngle) {
    const Point<Screen> origin{8, 6};
    const auto image_to_screen = make_rigid<Image>(origin, from_degrees(90));
    static_assert(std::same_as<decltype(image_to_screen), const Rigid<Image, Screen>>);
    EXPECT_EQ(image_to_screen(Point<Image>{}), origin);
    EXPECT_NEAR(norm(image_to_screen(Point<Image>{10, 3}) - Point<Screen>{5, 16}), 0, 1e-12);

    const auto image_screen = to_bidirectional(image_to_screen);
    EXPECT_NEAR(norm(image_screen(Point<Image>{10, 3}) - Point<Screen>{5, 16}), 0, 1e-12);
    EXPECT_NEAR(norm(image_screen(Point<Screen>{5, 16}) - Point<Image>{10, 3}), 0, 1e-12);
}

TEST(RigidTest, PlacesSourceFrameByQuaternionOrEulerAngles) {
    const Point<Ground> origin{1, 2, 3};
    const EulerZYX<Body, Ground> angles{from_degrees(20), from_degrees(-30), from_degrees(40)};
    const auto orientation = make_rotation(angles);

    const auto from_euler = make_rigid(origin, angles);
    static_assert(std::same_as<decltype(from_euler), const Rigid<Body, Ground>>);
    // Scaling the quaternion must not matter.
    const Quaternion q = to_quaternion(orientation);
    const auto from_quaternion = make_rigid<Body>(origin, Quaternion{2 * q.w, 2 * q.x, 2 * q.y, 2 * q.z});

    const Point<Body> start{4, -5, 6};
    const Point<Ground> expected = origin + orientation(start - Point<Body>{});
    EXPECT_EQ(from_euler(Point<Body>{}), origin);
    EXPECT_EQ(from_quaternion(Point<Body>{}), origin);
    EXPECT_NEAR(norm(from_euler(start) - expected), 0, 1e-12);
    EXPECT_NEAR(norm(from_quaternion(start) - expected), 0, 1e-12);
}

class AziElev final : public EulerZY<Ground> {
    using Base = EulerZY<Ground>;

   public:
    AziElev(Base value) : Base{std::move(value)} {}

    Angle& azimuth() noexcept { return z(); }
    const Angle& azimuth() const noexcept { return z(); }
    Angle& elevation() noexcept { return y(); }
    const Angle& elevation() const noexcept { return y(); }
};

class YawPitchRoll final : public EulerZYX<Body, Ground> {
    using Base = EulerZYX<Body, Ground>;

   public:
    YawPitchRoll(Base value) : Base{std::move(value)} {}

    Angle& yaw() noexcept { return z(); }
    const Angle& yaw() const noexcept { return z(); }
    Angle& pitch() noexcept { return y(); }
    const Angle& pitch() const noexcept { return y(); }
    Angle& roll() noexcept { return x(); }
    const Angle& roll() const noexcept { return x(); }

    static YawPitchRoll from_transform(const Rotation<Body, Ground>& transform) { return to_euler_zyx(transform); }
};

template <class Left, class Right>
concept Addable = requires(Left left, Right right) { left + right; };

static_assert(std::same_as<Scalar, double>);
static_assert(dimension_v<Ground> == 3);
static_assert(dimension_v<Image> == 2);
static_assert(std::same_as<decltype(Point<Ground>{} - Point<Ground>{}), Vector<Ground>>);
static_assert(std::constructible_from<Vector<Ground>, Vec<3>>);
static_assert(!std::convertible_to<Vec<3>, Vector<Ground>>);
static_assert(!Addable<Vector<Ground>, Vector<Body>>);
static_assert(!std::invocable<Rotation<Body, Ground>, Vector<Camera>>);
static_assert(std::same_as<decltype(std::declval<Rotation<Body, Ground>>() * std::declval<Rotation<Camera, Body>>()),
                           Rotation<Camera, Ground>>);

TEST(SpecAlgebraTest, SeparatesRawCoordinatesFromGeometry) {
    const Vec<3> coordinates{1.0, 2.0, 3.0};
    const Matrix<2, 3> select_xy{1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    const Vec<2> xy = select_xy * coordinates;

    EXPECT_EQ(xy, (Vec<2>{1.0, 2.0}));

    const auto point = Point<Ground>{coordinates};
    const auto vector = Vector<Ground>{coordinates};
    EXPECT_EQ(point.to_vec(), coordinates);
    EXPECT_EQ(vector.to_vec(), coordinates);
}

TEST(SpecAngleTest, UsesExplicitUnitsAndExplicitNormalization) {
    constexpr auto half_turn = from_degrees(180.0);
    EXPECT_NEAR(half_turn.to_radians(), std::numbers::pi, 1e-12);
    EXPECT_NEAR(from_radians(-0.5).to_degrees(), -90.0 / std::numbers::pi, 1e-12);
    EXPECT_NEAR(from_degrees(450.0).normalized_unsigned().to_degrees(), 90.0, 1e-12);
    EXPECT_NEAR(from_degrees(270.0).normalized_signed().to_degrees(), -90.0, 1e-12);
}

TEST(SpecAngleTest, LiteralsMatchTheNamedFunctions) {
    static_assert(90_deg == from_degrees(90.0));
    static_assert(22.5_deg == from_degrees(22.5));
    static_assert(-135_deg == from_degrees(-135.0));
    static_assert(2_rad == from_radians(2.0));
    static_assert(0.5_rad == from_radians(0.5));
    static_assert(noexcept(90_deg) && noexcept(0.5_rad));
}

TEST(SpecAngleTest, NormalizationNeverReturnsTheExcludedEndOfTheRange) {
    constexpr double pi = std::numbers::pi;
    for (const double radians : {-1e-20, -1e-16, -0.0, 2 * pi, -2 * pi, std::nextafter(2 * pi, 0.0)}) {
        const double normalized = from_radians(radians).normalized_unsigned().to_radians();
        EXPECT_GE(normalized, 0.0) << radians;
        EXPECT_LT(normalized, 2 * pi) << radians;
    }
    for (const double radians : {pi, -pi, 3 * pi, std::nextafter(pi, 4.0), std::nextafter(-pi, -4.0)}) {
        const double normalized = from_radians(radians).normalized_signed().to_radians();
        EXPECT_GE(normalized, -pi) << radians;
        EXPECT_LT(normalized, pi) << radians;
    }
    EXPECT_EQ(from_radians(pi).normalized_signed().to_radians(), -pi);
    // An angle already in range keeps its value, however small.
    EXPECT_EQ(from_radians(-1e-20).normalized_signed().to_radians(), -1e-20);
}

TEST(AngleBetweenTest, StaysAccurateNearZeroAndHalfTurn) {
    const auto right = dir_of(Vector<Image>{1, 0});
    for (const double radians : {1e-12, 1e-9, 1e-7, 1e-3, 1.0}) {
        const auto turned = to_dir<Image>(from_radians(radians));
        EXPECT_NEAR(angle_between(right, turned).to_radians() / radians, 1.0, 1e-9) << radians;
        EXPECT_NEAR((std::numbers::pi - angle_between(reversed(right), turned).to_radians()) / radians, 1.0, 1e-3)
            << radians;
    }
    EXPECT_EQ(angle_between(right, right).to_radians(), 0.0);
    EXPECT_EQ(angle_between(right, reversed(right)).to_radians(), std::numbers::pi);
}

TEST(SpecAngleTest, EvaluatesSineAndCosineInEitherUnit) {
    EXPECT_NEAR(sin(from_degrees(-30)), -0.5, 1e-12);
    EXPECT_NEAR(cos(from_degrees(420)), 0.5, 1e-12);
    const auto angle = from_radians(std::numbers::pi / 2);
    EXPECT_NEAR(spatia::sin(angle), 1.0, 1e-12);
    EXPECT_NEAR(spatia::cos(angle), 0.0, 1e-12);
}

TEST(SpecAngleTest, EvaluatesTangentAndReciprocalFunctions) {
    EXPECT_NEAR(tan(from_degrees(-45)), -1, 1e-12);
    EXPECT_NEAR(cot(from_degrees(30)), std::sqrt(3.0), 1e-12);
    EXPECT_NEAR(sec(from_degrees(120)), -2, 1e-12);
    EXPECT_NEAR(csc(from_degrees(-30)), -2, 1e-12);
}

TEST(SpecAngleTest, ReturnsPrincipalAnglesAndPreservesQuadrants) {
    EXPECT_NEAR(spatia::asin(-0.5).to_degrees(), -30, 1e-12);
    EXPECT_NEAR(spatia::acos(-0.5).to_degrees(), 120, 1e-12);
    EXPECT_NEAR(spatia::atan(-1).to_degrees(), -45, 1e-12);
    EXPECT_NEAR(spatia::atan2(1, -1).to_degrees(), 135, 1e-12);
    EXPECT_NEAR(spatia::atan2(-1, -1).to_degrees(), -135, 1e-12);
    EXPECT_NEAR(spatia::acot(-1).to_degrees(), 135, 1e-12);
    EXPECT_NEAR(spatia::acot(0).to_degrees(), 90, 1e-12);
    EXPECT_NEAR(spatia::asec(-2).to_degrees(), 120, 1e-12);
    EXPECT_NEAR(spatia::acsc(-2).to_degrees(), -30, 1e-12);
}

template <class System>
concept HasPlanarDirection = requires(Angle angle) {
    { to_dir<System>(angle) } -> std::same_as<Dir<System>>;
};

static_assert(HasPlanarDirection<Image>);
static_assert(!HasPlanarDirection<Ground>);

TEST(SpecDirectionTest, MeasuresPlanarAnglesFromPositiveXTowardPositiveY) {
    EXPECT_EQ(to_dir<Image>(Angle{}), dir_of(Vector<Image>{1, 0}));
    EXPECT_NEAR(norm(to_vector(to_dir<Image>(from_degrees(90))) - Vector<Image>{0, 1}), 0, 1e-12);
    EXPECT_NEAR(norm(to_vector(to_dir<Image>(from_degrees(-90))) - Vector<Image>{0, -1}), 0, 1e-12);
    const auto heading = to_dir<Image>(from_degrees(30));
    EXPECT_NEAR(to_vector(heading).dx(), std::sqrt(3.0) / 2, 1e-12);
    EXPECT_NEAR(to_vector(heading).dy(), 0.5, 1e-12);
}

TEST(SpecDirectionTest, ConvertsEulerZYAndDirWithDocumentedNedSigns) {
    const AziElev angles = EulerZY<Ground>{from_degrees(30.0), from_degrees(10.0)};
    const Dir<Ground> direction = to_dir(angles);
    const AziElev restored = to_euler_zy(direction);

    EXPECT_NEAR(to_vector(direction).dx(), std::cos(std::numbers::pi / 6.0) * std::cos(std::numbers::pi / 18.0), 1e-12);
    EXPECT_LT(to_vector(direction).dz(), 0.0);
    EXPECT_NEAR(restored.azimuth().to_degrees(), 30.0, 1e-12);
    EXPECT_NEAR(restored.elevation().to_degrees(), 10.0, 1e-12);
}

TEST(SpecRotationTest, ConvertsAppliesInvertsAndComposesRotations) {
    const YawPitchRoll angles = EulerZYX<Body, Ground>{from_degrees(90.0), Angle{}, Angle{}};
    const auto body_to_ground = make_rotation(angles);
    const auto ground_vector = body_to_ground(Vector<Body>{1.0, 0.0, 0.0});

    EXPECT_NEAR(ground_vector.dx(), 0.0, 1e-12);
    EXPECT_NEAR(ground_vector.dy(), 1.0, 1e-12);
    EXPECT_NEAR(ground_vector.dz(), 0.0, 1e-12);

    const auto restored_vector = body_to_ground.inverse()(ground_vector);
    EXPECT_NEAR(restored_vector.dx(), 1.0, 1e-12);
    EXPECT_NEAR(restored_vector.dy(), 0.0, 1e-12);

    const auto camera_to_body = make_rotation(EulerZYX<Camera, Body>{from_degrees(90.0), Angle{}, Angle{}});
    const Rotation<Camera, Ground> camera_to_ground = body_to_ground * camera_to_body;
    const auto composed = body_to_ground * camera_to_body;
    // Composing two rotations collapses into a single Rotation rather than
    // falling back to the generic pair composition.
    static_assert(std::same_as<std::remove_cvref_t<decltype(composed)>, Rotation<Camera, Ground>>);
    const auto camera_x = Vector<Camera>{1.0, 0.0, 0.0};
    EXPECT_NEAR(camera_to_ground(camera_x).dx(), -1.0, 1e-12);
    EXPECT_NEAR(composed(camera_x).dx(), -1.0, 1e-12);

    const Quaternion quaternion = to_quaternion(body_to_ground);
    const auto from_quaternion = make_rotation<Body, Ground>(quaternion);
    EXPECT_NEAR(from_quaternion(Vector<Body>{1.0, 0.0, 0.0}).dy(), 1.0, 1e-12);

    const auto restored_angles = YawPitchRoll::from_transform(body_to_ground);
    EXPECT_NEAR(restored_angles.yaw().to_degrees(), 90.0, 1e-12);
}

TEST(SpecTransformTest, AppliesRigidAndAffinesByGeometryKind) {
    const auto rigid = make_rigid(Point<Ground>{10.0, 20.0, 30.0},
                                  make_rotation<Body, Ground>(rotation_z(from_degrees(90.0)), checked));

    const auto point = rigid(Point<Body>{1.0, 0.0, 0.0});
    const auto vector = rigid(Vector<Body>{1.0, 0.0, 0.0});
    EXPECT_NEAR(point.x(), 10.0, 1e-12);
    EXPECT_NEAR(point.y(), 21.0, 1e-12);
    EXPECT_NEAR(point.z(), 30.0, 1e-12);
    EXPECT_NEAR(vector.dx(), 0.0, 1e-12);
    EXPECT_NEAR(vector.dy(), 1.0, 1e-12);

    const auto original = rigid.inverse()(point);
    EXPECT_NEAR(original.x(), 1.0, 1e-12);
    EXPECT_NEAR(original.y(), 0.0, 1e-12);

    const auto image_to_screen = make_affine<Image>(Point<Screen>{100.0, 200.0}, Matrix<2, 2>{2.0, 0.0, 0.0, 3.0});
    const auto screen_point = image_to_screen(Point<Image>{4.0, 5.0});
    EXPECT_DOUBLE_EQ(screen_point.x(), 108.0);
    EXPECT_DOUBLE_EQ(screen_point.y(), 215.0);
    const auto image_point = image_to_screen.inverse()(screen_point);
    EXPECT_NEAR(image_point.x(), 4.0, 1e-12);
    EXPECT_NEAR(image_point.y(), 5.0, 1e-12);
}

}  // namespace
