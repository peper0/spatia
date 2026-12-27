#include <gtest/gtest.h>

#include <concepts>
#include <limits>
#include <spatia/spatia.hpp>
#include <stdexcept>

namespace {

using namespace spatia;

struct Image : CoordinateSystem<Image, 2> {};
struct Map : CoordinateSystem<Map, 2> {};
struct Body : CoordinateSystem<Body, 3> {};
struct Camera : CoordinateSystem<Camera, 3> {};
struct World : CoordinateSystem<World, 3> {};

static_assert(OrientationParameters<RotationAngle<Image, Map>>);
static_assert(OrientationParameters<EulerZYX<Body, World>>);
static_assert(OrientationParameters<RotationQuaternion<Body, World>>);
static_assert(OrientationParameters<RotationMatrix<Image, Map>>);
static_assert(OrientationParameters<RotationMatrix<Body, World>>);
// A complete rotation already places the origin, and algebraic values name no frames.
static_assert(!OrientationParameters<Rotation<Body, World>>);
static_assert(!OrientationParameters<BiRotation<Body, World>>);
static_assert(!OrientationParameters<Quaternion>);

template <class Origin, class Orientation>
concept Places = requires(const Origin& origin, const Orientation& orientation) {
    rigid(origin, orientation);
    similarity(origin, orientation, 2);
};
static_assert(Places<Point<World>, RotationMatrix<Body, World>>);
static_assert(!Places<Point<Camera>, RotationMatrix<Body, World>>);
static_assert(!Places<Point<World>, Rotation<Body, World>>);

template <class Orientation>
concept ActsOnPoints = requires(const Orientation& orientation, const Point<Body>& point) { orientation(point); };
static_assert(!ActsOnPoints<RotationMatrix<Body, World>> && !detail::DeclaredTransform<RotationMatrix<Body, World>>);

constexpr Scalar tolerance = 1e-12;

template <class From, class To>
void expect_same_axes(const Rotation<From, To>& actual, const Rotation<From, To>& expected) {
    for (std::size_t row = 0; row < dimension_v<To>; ++row) {
        for (std::size_t column = 0; column < dimension_v<From>; ++column) {
            EXPECT_NEAR(to_matrix(actual)(row, column), to_matrix(expected)(row, column), tolerance);
        }
    }
}

TEST(OrientationParametersTest, DefaultToIdentity) {
    expect_same_axes(rotation(RotationAngle<Image, Map>{}), Rotation<Image, Map>{});
    expect_same_axes(rotation(EulerZYX<Body, World>{}), Rotation<Body, World>{});
    expect_same_axes(rotation(RotationQuaternion<Body, World>{}), Rotation<Body, World>{});
    expect_same_axes(rotation(RotationMatrix<Body, World>{}), Rotation<Body, World>{});
}

TEST(OrientationParametersTest, DescribeTheSameRotationIn3D) {
    const auto expected = rotation(EulerZYX<Body, World>{.angle_z = 20_deg, .angle_y = -30_deg, .angle_x = 40_deg});
    expect_same_axes(rotation(to_euler_zyx(expected)), expected);
    expect_same_axes(rotation(to_rotation_matrix(expected)), expected);
    auto quaternion = to_rotation_quaternion(expected);
    expect_same_axes(rotation(quaternion), expected);
    quaternion.quaternion = -quaternion.quaternion;
    expect_same_axes(rotation(quaternion), expected);
}

TEST(OrientationParametersTest, DescribeTheSameRotationIn2D) {
    const auto turn = rotation(RotationAngle<Image, Map>{.angle = 450_deg});
    EXPECT_NEAR(turn(Vector<Image>{1, 0}).dy(), 1, tolerance);
    EXPECT_NEAR(to_rotation_angle(turn).angle.to_degrees(), 90, tolerance);
    expect_same_axes(rotation(to_rotation_matrix(turn)), turn);
}

TEST(OrientationParametersTest, PlaceTheSourceOrigin) {
    const Point<World> origin{10, 20, 30};
    const RotationMatrix<Body, World> axes{.matrix = Matrix<3, 3>{0, -1, 0, 1, 0, 0, 0, 0, 1}};
    EXPECT_EQ(rigid(origin, axes)(Point<Body>{}), origin);
    EXPECT_EQ(rigid(origin, axes)(Point<Body>{1, 0, 0}), (Point<World>{10, 21, 30}));
    EXPECT_EQ(similarity(origin, axes, 2)(Point<Body>{1, 0, 0}), (Point<World>{10, 22, 30}));
}

TEST(OrientationParametersTest, AreCheckedAfterEveryEdit) {
    const auto expect_rejected = [](const auto& orientation) {
        using To = typename std::remove_cvref_t<decltype(orientation)>::ToSystem;
        EXPECT_FALSE(is_valid(orientation));
        EXPECT_THROW(rotation(orientation), std::invalid_argument);
        EXPECT_THROW(rigid(Point<To>{}, orientation), std::invalid_argument);
        EXPECT_THROW(similarity(Point<To>{}, orientation, 2), std::invalid_argument);
    };
    const Scalar nan = std::numeric_limits<Scalar>::quiet_NaN();

    RotationMatrix<Body, World> axes{};
    EXPECT_TRUE(is_valid(axes));
    axes.matrix(0, 0) = -1;  // A reflection
    expect_rejected(axes);
    axes.matrix(0, 0) = nan;
    expect_rejected(axes);

    RotationQuaternion<Body, World> attitude{.quaternion = {2, 0, 0, 0}};
    EXPECT_TRUE(is_valid(attitude));
    attitude.quaternion.w = 0;
    expect_rejected(attitude);
    attitude.quaternion.w = nan;
    expect_rejected(attitude);

    RotationAngle<Image, Map> turn{};
    EXPECT_TRUE(is_valid(turn));
    turn.angle = from_radians(nan);
    expect_rejected(turn);
}

}  // namespace

// An application type needs only its frames and a rotation function in its own namespace.
namespace application {

struct Tilt {
    using FromSystem = Body;
    using ToSystem = World;
    spatia::Angle about_y;
};

spatia::Rotation<Body, World> rotation(const Tilt& tilt) {
    return spatia::rotation(spatia::EulerZYX<Body, World>{.angle_y = tilt.about_y});
}

TEST(OrientationParametersTest, AcceptApplicationTypes) {
    const auto pose = spatia::rigid(spatia::Point<World>{0, 0, 5}, Tilt{spatia::from_degrees(90)});
    EXPECT_NEAR(pose(spatia::Point<Body>{1, 0, 0}).z(), 4, tolerance);
}

}  // namespace application
