#include <gtest/gtest.h>

#include <concepts>
#include <limits>
#include <stdexcept>

#include "spatia/spatia.hpp"

using namespace spatia;

namespace {

struct Body : CoordinateSystem<Body, 3> {};
struct AfterX : CoordinateSystem<AfterX, 3> {};
struct AfterXY : CoordinateSystem<AfterXY, 3> {};
struct Turned : CoordinateSystem<Turned, 3> {};
struct World : CoordinateSystem<World, 3> {};
struct Page : CoordinateSystem<Page, 2> {};
struct Screen : CoordinateSystem<Screen, 2> {};

template <class First, class Second>
concept Pipeable = requires(const First& first, const Second& second) { first | second; };

static_assert(std::same_as<decltype(rotation(1_deg)), Rotation<Unbound<2>, Unbound<2>>>);
static_assert(std::same_as<decltype(rotation(1_deg) | translation(1, 2)), Rigid<Unbound<2>, Unbound<2>>>);
static_assert(std::same_as<decltype(from<Page> | rotation(1_deg)), Rotation<Page, Unbound<2>>>);

TEST(UnboundTest, MatchesTheChainWithNamedIntermediateFrames) {
    const Rigid<Body, World> steps = from<Body> | rotation_around_x(40_deg) | rotation_around_y(30_deg) |
                                     rotation_around_z(35_deg) | translation(10, 20, 30) | to<World>;
    const Rigid<Body, World> named =
        rotation_around_x<Body, AfterX>(40_deg) | rotation_around_y<AfterX, AfterXY>(30_deg) |
        rotation_around_z<AfterXY, Turned>(35_deg) | translation<Turned>(Point<World>{10, 20, 30});
    EXPECT_EQ(steps.rotation(), named.rotation());
    EXPECT_EQ(steps.origin_of_from_in_to(), named.origin_of_from_in_to());

    const auto euler = rotation(EulerZYX<Body, World>{.angle_z = 35_deg, .angle_y = 30_deg, .angle_x = 40_deg});
    const Point<Body> point{1, 2, 3};
    EXPECT_NEAR(norm(steps(point) - (euler(point) + Vector<World>{10, 20, 30})), 0, 1e-12);
}

TEST(UnboundTest, AppliesStepsFromLeftToRight) {
    const auto turn_first = from<Page> | rotation(90_deg) | translation(10, 20) | to<Screen>;
    const auto shift_first = from<Page> | translation(10, 20) | rotation(90_deg) | to<Screen>;
    EXPECT_NEAR(norm(turn_first(Point<Page>{1, 0}) - Point<Screen>{10, 21}), 0, 1e-12);
    EXPECT_NEAR(norm(shift_first(Point<Page>{1, 0}) - Point<Screen>{-20, 11}), 0, 1e-12);
    const auto scale_last = from<Page> | translation(10, 20) | scaling<2>(2) | to<Screen>;
    EXPECT_EQ(scale_last(Point<Page>{1, 0}), (Point<Screen>{22, 40}));
}

TEST(UnboundTest, KeepsAChosenPointFixed) {
    const auto turn = from<Page> | translation(-3, -4) | rotation(90_deg) | translation(3, 4) | to<Screen>;
    const auto zoom = from<Page> | translation(-3, -4) | scaling<2>(2) | translation(3, 4) | to<Screen>;
    static_assert(std::same_as<decltype(turn), const Rigid<Page, Screen>>);
    static_assert(std::same_as<decltype(zoom), const Similarity<Page, Screen>>);
    EXPECT_NEAR(norm(turn(Point<Page>{3, 4}) - Point<Screen>{3, 4}), 0, 1e-12);
    EXPECT_NEAR(norm(turn(Point<Page>{4, 4}) - Point<Screen>{3, 5}), 0, 1e-12);
    EXPECT_EQ(zoom(Point<Page>{3, 4}), (Point<Screen>{3, 4}));
    EXPECT_EQ(zoom(Point<Page>{4, 4}), (Point<Screen>{5, 4}));
}

TEST(UnboundTest, DoesNotDependOnGrouping) {
    const auto attitude = rotation_around_x(40_deg) | rotation_around_z(35_deg);
    const auto expected = from<Body> | rotation_around_x(40_deg) | rotation_around_z(35_deg) | translation(1, 2, 3) |
                          scaling<3>(2) | to<World>;
    const auto left = from<Body> | attitude;
    const auto right = translation(1, 2, 3) | (scaling<3>(2) | to<World>);
    const auto grouped = left | right;
    static_assert(std::same_as<decltype(grouped), const Similarity<Body, World>>);
    const Point<Body> point{3, -1, 2};
    EXPECT_NEAR(norm(grouped(point) - expected(point)), 0, 1e-12);

    // A stored fragment can serve several frames.
    const auto elsewhere = from<Turned> | attitude | to<AfterX>;
    static_assert(std::same_as<decltype(elsewhere), const Rotation<Turned, AfterX>>);
}

TEST(UnboundTest, ChoosesTheNarrowestFamily) {
    static_assert(std::same_as<decltype(from<Page> | translation(1, 2) | translation(3, 4) | to<Screen>),
                               Translation<Page, Screen>>);
    static_assert(
        std::same_as<decltype(from<Page> | scaling<2>(2) | scaling<2>(3) | to<Screen>), Scaling<Page, Screen>>);
    static_assert(
        std::same_as<decltype(from<Body> | (scaling<3>(2) | scaling<3>(3)) | to<World>), Scaling<Body, World>>);
    static_assert(
        std::same_as<decltype(from<Page> | rotation(1_deg) | axis_scaling(2, 3) | to<Screen>), Affine<Page, Screen>>);
    static_assert(std::same_as<decltype(from<Body> | rotation(Quaternion{}) | axis_scaling(2, 3, 4) | to<World>),
                               Affine<Body, World>>);
    EXPECT_EQ((from<Body> | (scaling<3>(2) | scaling<3>(3)) | to<World>).factor(), 6);
}

TEST(UnboundTest, ReversesTheStepsAndTheirFrames) {
    const auto steps = rotation(30_deg) | scaling<2>(2) | translation(10, 20);
    const auto forward = from<Page> | steps | to<Screen>;
    const auto backward = from<Screen> | inverse(steps) | to<Page>;
    const auto from_partial = from<Screen> | inverse(from<Page> | steps);
    static_assert(std::same_as<decltype(from_partial), const Similarity<Screen, Page>>);
    const Point<Page> point{5, -7};
    EXPECT_NEAR(norm(backward(forward(point)) - point), 0, 1e-12);
    EXPECT_NEAR(norm(from_partial(forward(point)) - point), 0, 1e-12);
    EXPECT_EQ((from<Body> | inverse(scaling<3>(4)) | to<World>).factor(), 0.25);
    EXPECT_THROW((void)inverse(axis_scaling(1, 0)), std::invalid_argument);
}

TEST(UnboundTest, JoinsNamedMapsOnlyThroughNamedFrames) {
    const auto body_to_world = from<Body> | translation(1, 2, 3) | to<World> | rotation_around_z<World, Turned>(90_deg);
    static_assert(std::same_as<decltype(body_to_world), const Rigid<Body, Turned>>);
    EXPECT_NEAR(norm(body_to_world(Point<Body>{}) - Point<Turned>{-2, 1, 3}), 0, 1e-12);

    using Named = Rigid<Body, World>;
    using Step = decltype(translation(1, 2, 3));
    static_assert(!Pipeable<Named, Step> && !Pipeable<Step, Named>);
}

TEST(UnboundTest, RejectsIncompleteAndMismatchedChains) {
    using Step2 = decltype(translation(1, 2));
    using Step3 = decltype(translation(1, 2, 3));
    using FromBody = decltype(from<Body> | translation(1, 2, 3));
    using ToWorld = decltype(translation(1, 2, 3) | to<World>);
    static_assert(Pipeable<FromBody, ToWorld> && Pipeable<Step3, Step3>);

    // Dimensions have to match.
    static_assert(!Pipeable<Step2, Step3> && !Pipeable<From<Page>, Step3> && !Pipeable<Step3, Tag<Page>>);
    // A frame that has a name keeps it.
    static_assert(!Pipeable<From<World>, FromBody> && !Pipeable<ToWorld, Tag<Body>>);
    static_assert(!Pipeable<ToWorld, Step3> && !Pipeable<Step3, FromBody>);
    // A destination is a frame, not an object.
    static_assert(!Pipeable<Step3, Tag<Point<World>>>);
    // An unnamed frame does not accept geometry from a named one.
    static_assert(!Pipeable<Point<Body>, Step3> && !Pipeable<Point<Body>, ToWorld>);
}

TEST(UnboundTest, ChecksValuesLikeTheFactoriesWithFrames) {
    constexpr Scalar nan = std::numeric_limits<Scalar>::quiet_NaN();
    EXPECT_THROW(translation(nan, 0), std::invalid_argument);
    EXPECT_THROW(translation(0, 0, nan), std::invalid_argument);
    EXPECT_THROW(rotation(from_radians(nan)), std::invalid_argument);
    EXPECT_THROW(rotation(Quaternion{0, 0, 0, 0}), std::invalid_argument);
    EXPECT_THROW(rotation(Matrix<2, 2>{1, 0, 0, -1}), std::invalid_argument);
    EXPECT_THROW(rotation_around_x(from_radians(nan)), std::invalid_argument);
    EXPECT_THROW((rotation_around_x<Body, World>(from_radians(nan))), std::invalid_argument);
    EXPECT_THROW(scaling<2>(0), std::invalid_argument);
    EXPECT_THROW(axis_scaling(1, nan), std::invalid_argument);
}

}  // namespace
