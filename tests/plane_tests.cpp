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

TEST(PlaneTest, ProjectsDirectedLinesAndRecoversTheirViewingPlane) {
    const auto project = make_perspective_projection<Camera, Image>(200, 150, 100, 60);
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
    const auto project = make_perspective_projection<Camera, Image>(200, 150, 100, 60);
    const Camera::Point p{1, 0, 0};
    EXPECT_EQ(project(line_through(p, Camera::Point{1, 0, 1})),
              line_through(Image::Point{300, 60}, Image::Point{100, 60}));
    EXPECT_THROW(project(line_through_origin(dir_of(Camera::Vector{1, 2, 3}))), std::domain_error);
    EXPECT_THROW(project(line_through(p, Camera::Point{1, 1, 0})), std::domain_error);
}

TEST(PlaneTest, ConnectsImageLinesToWorldPlanesThroughTheGraph) {
    const auto projection = to_bidirectional(make_perspective_projection<Camera, Image>(200, 150, 100, 60));
    const auto pose = to_bidirectional(make_translation<Camera>(World::Point{0, 3, 0}));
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
    EXPECT_EQ(closest_point_to_origin(xy_plane<World>(-3)), (World::Point{0, 0, -3}));
    EXPECT_EQ(closest_point_to_origin(xz_plane<World>(2)), (World::Point{0, 2, 0}));
    EXPECT_EQ(closest_point_to_origin(yz_plane<World>(-1)), (World::Point{-1, 0, 0}));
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
    const auto project = make_perspective_projection<Camera, Image>(200, 200, 100, 60);
    const auto pose =
        make_rigid(World::Point{3, 1, 2}, make_rotation<Camera, World>(rotation_x(from_degrees(-135)), checked));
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
    const auto lift = to_bidirectional(make_translation<Camera>(Robot::Point{0, 0, 2}));
    const auto rotate = to_bidirectional(make_rotation<Robot, World>(rotation_x(from_degrees(90)), checked));
    const auto graph = combine(lift, rotate);
    const auto source = xy_plane<Camera>(1);
    const auto world = source | graph | to<World::Plane>;
    EXPECT_NEAR(closest_point_to_origin(world).y(), -3, 1e-12);
    EXPECT_NEAR(graph.to<Camera::Plane>(world).offset(), 1, 1e-12);
    const auto pose = to_bidirectional(
        make_rigid(World::Point{0, 1, 2}, make_rotation<Camera, World>(rotation_x(from_degrees(90)), checked)));
    const auto transformed = source | pose;
    EXPECT_NEAR(transformed.offset(), 0, 1e-12);
    EXPECT_NEAR((transformed | pose).offset(), 1, 1e-12);
}

TEST(PlaneTest, UsesInverseTransposeForShear) {
    const auto shear =
        to_bidirectional(make_affine<Camera>(World::Point{0, 0, 3}, Matrix<3, 3>{1, 0, 0, 0, 1, 0, 2, 0, 1}));
    const auto plane = xy_plane<Camera>(1) | shear;
    const auto vertical = line_through(World::Point{2, 0, 0}, World::Point{2, 0, 1});
    const auto hit = intersection(plane, vertical);
    ASSERT_TRUE(hit);
    EXPECT_NEAR(hit->z(), 8, 1e-12);
    EXPECT_NEAR((plane | shear).offset(), 1, 1e-12);
    const auto singular = make_affine<Camera>(World::Point{}, Matrix<3, 3>{});
    EXPECT_THROW(singular(xy_plane<Camera>()), std::invalid_argument);
}

TEST(PlaneTest, MapsProjectivePlanesAndRejectsInfinity) {
    const auto transform = make_projective<Camera, World>(Matrix<4, 4>{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1});
    const auto plane = xy_plane<Camera>(3) | transform;
    EXPECT_NEAR(closest_point_to_origin(plane).z(), 0.75, 1e-12);
    EXPECT_NEAR((plane | inverse(transform)).offset(), 3, 1e-12);
    EXPECT_THROW(transform(xy_plane<Camera>(-1)), std::domain_error);
}

}  // namespace
