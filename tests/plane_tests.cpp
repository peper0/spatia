#include <gtest/gtest.h>

#include <concepts>
#include <stdexcept>

#include "spatia/spatia.hpp"

namespace {
using namespace spatia;
struct World : CoordinateSystem<World, 3> {};
struct Camera : CoordinateSystem<Camera, 3> {};
struct Robot : CoordinateSystem<Robot, 3> {};
struct Image : CoordinateSystem<Image, 2> {};
struct Screen : CoordinateSystem<Screen, 2> {};

template <class T>
concept HasPlane = requires { typename T::Plane; };
template <class L, class P>
concept Intersects = requires(L line, P plane) { intersection(line, plane); };
static_assert(HasPlane<World> && !HasPlane<Image>);
static_assert(!Intersects<World::Line, Camera::Plane>);
static_assert(!std::invocable<Translation<Camera, World>, World::Plane>);
static_assert(!std::invocable<Projective<Camera, Image>, Camera::Plane>);
static_assert(!std::invocable<PerspectiveProjection<Camera, Image>, Camera::Plane>);
static_assert(detail::SpecCount<detail::specs_of<Translation<Image, Screen>>>::value == 4);
static_assert(detail::SpecCount<detail::specs_of<Projective<Camera, Image>>>::value == 2);

static_assert(detail::SpecCount<detail::specs_of<BiAffine<Image, Screen>>>::value == 8);
static_assert(detail::SpecCount<detail::specs_of<BiAffine<Camera, World>>>::value == 10);

template <class Picture>
concept ProjectsOntoImage = requires(const PerspectiveIntrinsics<Picture>& intrinsics) {
    { perspective_projection<Camera>(intrinsics) } -> std::same_as<PerspectiveProjection<Camera, Image>>;
};
static_assert(ProjectsOntoImage<Image> && !ProjectsOntoImage<Screen>);

TEST(PerspectiveIntrinsicsTest, ScalesEachAxisAndRecoversTheViewingDirection) {
    const PerspectiveIntrinsics<Image> intrinsics{
        .focal_length_x = 200, .focal_length_y = -150, .principal_point = Image::Point{100, 60}};
    const auto project = perspective_projection<Camera>(intrinsics);
    const auto unproject = perspective_unprojection<Camera>(intrinsics);
    EXPECT_EQ(to_perspective_intrinsics(perspective_projection<Camera>(200, -150, Image::Point{100, 60})), intrinsics);
    const Camera::Point point{1, 2, 4};
    EXPECT_EQ(project(point), (Image::Point{150, -15}));
    EXPECT_NEAR(norm(to_vector(unproject(project(point))) - to_vector(dir_to(point))), 0, 1e-12);
    EXPECT_EQ(to_perspective_intrinsics(project), intrinsics);
    EXPECT_EQ(to_perspective_intrinsics(inverse(project)), intrinsics);
    EXPECT_EQ(to_perspective_intrinsics(inverse(unproject)), intrinsics);
    EXPECT_EQ(to_perspective_intrinsics(bidirectional(unproject)), intrinsics);
}

TEST(PlaneTest, ProjectsDirectedLinesAndRecoversTheirViewingPlane) {
    const auto project = perspective_projection<Camera>(PerspectiveIntrinsics<Image>{
        .focal_length_x = 200, .focal_length_y = 150, .principal_point = Point<Image>{100, 60}});
    const Camera::Point a{1, 2, 4}, b{3, -1, 6};
    const auto image = line_through(a, b) | project;
    EXPECT_EQ(image, line_through(project(a), project(b)));
    EXPECT_EQ(project(line_through(b, a)), line_through(project(b), project(a)));
    const auto plane = image | inverse(project);
    EXPECT_EQ(plane.offset(), 0);
    for (const auto& point : {a, b}) {
        EXPECT_NEAR(dot(point - Camera::Point{}, to_vector(plane.normal())), 0, 1e-12);
    }
}

TEST(PlaneTest, HandlesZeroDepthAnchorsAndRejectsDegenerateProjections) {
    const auto project = perspective_projection<Camera>(PerspectiveIntrinsics<Image>{
        .focal_length_x = 200, .focal_length_y = 150, .principal_point = Point<Image>{100, 60}});
    const Camera::Point p{1, 0, 0};
    EXPECT_EQ(project(line_through(p, Camera::Point{1, 0, 1})),
              line_through(Image::Point{300, 60}, Image::Point{100, 60}));
    EXPECT_THROW(project(line_through_origin(dir_of(Camera::Vector{1, 2, 3}))), std::invalid_argument);
    EXPECT_THROW(project(line_through(p, Camera::Point{1, 1, 0})), std::invalid_argument);
}

TEST(PlaneTest, ConnectsImageLinesToWorldPlanesThroughTheGraph) {
    const auto projection = bidirectional(perspective_projection<Camera>(PerspectiveIntrinsics<Image>{
        .focal_length_x = 200, .focal_length_y = 150, .principal_point = Point<Image>{100, 60}}));
    const auto pose = bidirectional(translation<Camera>(World::Point{0, 3, 0}));
    const auto graph = combine(projection, pose);
    const auto line = line_through(World::Point{0, 3, 2}, World::Point{1, 3, 2});
    const auto image = line | graph | to<Image::Line>;
    EXPECT_EQ(image, line_through(Image::Point{100, 60}, Image::Point{200, 60}));
    const auto plane = image | graph | to<World::Plane>;
    EXPECT_EQ(to_vector(plane.normal()), (World::Vector{0, 1, 0}));
    EXPECT_EQ(plane.offset(), 3);
}

TEST(PlaneTest, CoordinatePlanesDefaultToTheOriginAndUsePositiveNormals) {
    const auto xy = xy_plane<World>();
    const auto xz = xz_plane<World>();
    const auto yz = yz_plane<World>();
    EXPECT_EQ(xy.offset(), 0);
    EXPECT_EQ(xz.offset(), 0);
    EXPECT_EQ(yz.offset(), 0);
    EXPECT_EQ(to_vector(xy.normal()), (World::Vector{0, 0, 1}));
    EXPECT_EQ(to_vector(xz.normal()), (World::Vector{0, 1, 0}));
    EXPECT_EQ(to_vector(yz.normal()), (World::Vector{1, 0, 0}));
}

TEST(PlaneTest, CoordinatePlanesFixTheMissingCoordinate) {
    EXPECT_EQ(origin_projection_on(xy_plane<World>(-3)), (World::Point{0, 0, -3}));
    EXPECT_EQ(origin_projection_on(xz_plane<World>(2)), (World::Point{0, 2, 0}));
    EXPECT_EQ(origin_projection_on(yz_plane<World>(-1)), (World::Point{-1, 0, 0}));
}

TEST(PlaneTest, IntersectsInEitherOrderAndAlongEitherDirection) {
    const auto plane = plane_through(World::Point{1, 2, 3}, dir_of(World::Vector{1, 1, 1}));
    const World::Point a{0, 0, 9}, b{0, 0, 10};
    const auto hit = intersection(line_through(a, b), plane);
    ASSERT_TRUE(hit);
    EXPECT_NEAR(hit->z(), 6, 1e-12);
    EXPECT_EQ(hit, intersection(plane, line_through(b, a)));
}

TEST(PlaneTest, RejectsParallelAndContainedLines) {
    const auto plane = xy_plane<World>(5);
    const auto line = line_through(World::Point{0, 0, 5}, World::Point{1, 0, 5});
    EXPECT_FALSE(intersection(line, plane));
    EXPECT_FALSE(intersection(xy_plane<World>(), line));
    const auto shallow = line_through(World::Point{}, World::Point{1, 0, 1e-7});
    EXPECT_TRUE(intersection(plane, shallow));
    EXPECT_FALSE(intersection(plane, shallow, 1e-6));
}

TEST(PlaneTest, MapsAPixelToTheGroundInFrontOfTheCamera) {
    const auto project = perspective_projection<Camera>(PerspectiveIntrinsics<Image>{
        .focal_length_x = 200, .focal_length_y = 200, .principal_point = Point<Image>{100, 60}});
    const auto pose = rigid<Camera>(World::Point{3, 1, 2}, rotation_x(from_degrees(-135)));
    const auto direction = Image::Point{140, 20} | inverse(project);
    const auto world_line = line_through_origin(direction) | pose;
    const auto ground = xy_plane<World>();
    const auto hit = intersection(world_line, ground);
    ASSERT_TRUE(hit);
    EXPECT_NEAR(hit->x(), 3.7071067811865475, 1e-12);
    EXPECT_NEAR(hit->y(), 4, 1e-12);
    EXPECT_NEAR(hit->z(), 0, 1e-12);
    const auto camera_point = *hit | inverse(pose);
    EXPECT_GT(camera_point.z(), 0);
    EXPECT_NEAR(project(camera_point).x(), 140, 1e-12);
    EXPECT_NEAR(project(camera_point).y(), 20, 1e-12);
}

TEST(PlaneTest, TransformsPlanesThroughBidirectionalGraphs) {
    const auto lift = bidirectional(translation<Camera>(Robot::Point{0, 0, 2}));
    const auto rotate = bidirectional(rotation<Robot, World>(rotation_x(from_degrees(90))));
    const auto graph = combine(lift, rotate);
    const auto source = xy_plane<Camera>(1);
    const auto world = source | graph | to<World::Plane>;
    EXPECT_NEAR(origin_projection_on(world).y(), -3, 1e-12);
    EXPECT_NEAR(graph.to<Camera::Plane>(world).offset(), 1, 1e-12);
    const auto pose = bidirectional(rigid<Camera>(World::Point{0, 1, 2}, rotation_x(from_degrees(90))));
    const auto transformed = source | pose;
    EXPECT_NEAR(transformed.offset(), 0, 1e-12);
    EXPECT_NEAR((transformed | pose).offset(), 1, 1e-12);
}

TEST(PlaneTest, UsesInverseTransposeForShear) {
    const auto shear = bidirectional(affine<Camera>(World::Point{0, 0, 3}, Matrix<3, 3>{1, 0, 0, 0, 1, 0, 2, 0, 1}));
    const auto plane = xy_plane<Camera>(1) | shear;
    const auto vertical = line_through(World::Point{2, 0, 0}, World::Point{2, 0, 1});
    const auto hit = intersection(plane, vertical);
    ASSERT_TRUE(hit);
    EXPECT_NEAR(hit->z(), 8, 1e-12);
    EXPECT_NEAR((plane | shear).offset(), 1, 1e-12);
    const auto singular = affine<Camera>(World::Point{}, Matrix<3, 3>{});
    EXPECT_THROW(singular(xy_plane<Camera>()), std::invalid_argument);
}

TEST(PlaneTest, MapsProjectivePlanesAndRejectsInfinity) {
    const auto transform = projective<Camera, World>(Matrix<4, 4>{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1});
    const auto plane = xy_plane<Camera>(3) | transform;
    EXPECT_NEAR(origin_projection_on(plane).z(), 0.75, 1e-12);
    EXPECT_NEAR((plane | inverse(transform)).offset(), 3, 1e-12);
    EXPECT_THROW(transform(xy_plane<Camera>(-1)), std::invalid_argument);
}

}  // namespace
