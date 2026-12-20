#include <cmath>
#include <spatia/spatia.hpp>

using namespace spatia;

int main() {
    //! [raw]
    Matrix<2, 3> xy{1, 0, 0, 0, 1, 0};
    auto pair = xy * Vec<3>{3, 4, 12};  // Drop the last component
    //! [raw]
    if (pair != Vec<2>{3, 4}) return 1;

    //! [alignment]
    Vec<2> tangent{3, 4};
    Vec<2> normal{-4, 3};
    auto alignment = dot(tangent, normal);  // 0 for perpendicular vectors
    //! [alignment]
    if (alignment != 0) return 1;

    //! [solve]
    Matrix<2, 2> scale{2, 0, 0, 4};
    auto input = inverse(scale) * Vec<2>{6, 8};  // (3, 2)
    //! [solve]
    if (input != Vec<2>{3, 2}) return 1;

    {
        //! [map_route]
        //! [frame]
        struct Map : CoordinateSystem<Map, 2> {};

        Map::Point station{3, 2};  // Point<Map>
        //! [frame]
        Map::Point museum{6, 6};
        Map::Vector route = museum - station;
        Map::Point halfway = station + route / 2;  // (4.5, 4)
        //! [map_route]
        if (halfway != Map::Point{4.5, 4}) return 1;
    }

    {
        //! [factory]
        struct Factory : CoordinateSystem<Factory, 3> {};

        Factory::Plane floor = xy_plane<Factory>();
        Factory::Point sensor_position{2, 3, 5};
        Factory::Line vertical = line_through(sensor_position, dir_of(Factory::Vector{0, 0, -1}));
        auto footprint = intersection(vertical, floor);  // (2, 3, 0)
        //! [factory]
        if (footprint != Factory::Point{2, 3, 0}) return 1;
    }

    //! [matrix]
    Matrix<2, 3> m{1, 0, 2, 0, 1, 3};
    auto v = m * Vec<3>{4, 5, 1};  // (6, 8)
    //! [matrix]
    if (v != Vec<2>{6, 8}) return 1;

    //! [vec]
    Vec<2> step{3, 4};
    auto length = norm(step);  // 5
    auto unit = step / length;
    //! [vec]
    if (unit != Vec<2>{0.6, 0.8}) return 1;

    {
        //! [point_arithmetic]
        //! [point]
        struct Image : CoordinateSystem<Image, 2> {};

        Point<Image> a{10, 20};
        Point<Image> b{13, 24};
        Vector<Image> delta = b - a;            // (3, 4)
        Point<Image> end = a + delta;           // (13, 24)
        Point<Image> midpoint = a + delta / 2;  // (11.5, 22)
        //! [point]

        // These expressions do not compile:
        // a + b;  // Cannot add two points
        // a * b;  // Cannot multiply two points
        // a * 2;  // point cannot be scaled
        // 2 * a;
        // a / 2;
        //! [point_arithmetic]
        if (end != b || midpoint != Point<Image>{11.5, 22}) return 1;
    }

    {
        //! [displacement]
        struct Map : CoordinateSystem<Map, 2> {};

        Point<Map> start{1, 2};
        Point<Map> finish{5, 8};
        Vector<Map> step = finish - start;  // (4, 6)
        Point<Map> end = start + step;      // (5, 8)

        Vector<Map> twice = step * 2;  // (8, 12)
        Vector<Map> half = step / 2;   // (2, 3)

        Vector<Map> drift{1, -2};
        Vector<Map> total = step + drift;      // (5, 4)
        Vector<Map> corrected = step - drift;  // (3, 8)
        //! [displacement]
        if (end != finish || twice != Vector<Map>{8, 12} || half != Vector<Map>{2, 3}) return 1;
        if (total != Vector<Map>{5, 4} || corrected != Vector<Map>{3, 8}) return 1;
    }

    {
        //! [direction_2d]
        struct Map : CoordinateSystem<Map, 2> {};

        Dir<Map> heading = dir_of(Vector<Map>{3, 4});
        Dir<Map> longer_step = dir_of(Vector<Map>{6, 8});
        bool same = heading == longer_step;  // true

        Dir<Map> from_angle = to_dir<Map>(degrees(30));
        //! [direction_2d]
        if (!same || std::abs(to_vector(from_angle).dy() - 0.5) > 1e-12) return 1;
    }

    {
        //! [direction_3d]
        struct World : CoordinateSystem<World, 3> {};

        Dir<World> heading = dir_of(Vector<World>{1, 2, 2});
        bool same = heading == dir_of(Vector<World>{2, 4, 4});  // true
        Vector<World> offset = heading * 6;                     // (2, 4, 4)

        EulerZY<World> angles{degrees(90), degrees(30)};  // Angles about Z and the rotated Y axis
        Dir<World> from_angles = to_dir(angles);          // (0, √3/2, -1/2) up to rounding
        //! [direction_3d]
        if (!same || offset != Vector<World>{2, 4, 4}) return 1;
        if (norm(to_vector(from_angles) - Vector<World>{0, std::sqrt(3.0) / 2, -0.5}) > 1e-12) return 1;
    }

    {
        //! [component]
        struct World : CoordinateSystem<World, 3> {};

        Vector<World> travel{3, 4, 0};
        auto east = dir_of(Vector<World>{1, 0, 0});
        auto eastward = dot(travel, to_vector(east));  // 3
        //! [component]
        if (eastward != 3) return 1;
    }

    {
        //! [separation]
        struct World : CoordinateSystem<World, 3> {};

        auto right = dir_of(Vector<World>{1, 0, 0});
        auto left = reversed(right);
        auto separation = angle_between(right, left).to_degrees();  // 180
        //! [separation]
        if (std::abs(separation - 180) > 1e-10) return 1;
    }

    {
        //! [baseline]
        struct World : CoordinateSystem<World, 3> {};

        auto baseline = line_through(Point<World>{1, 2, 0}, Point<World>{3, 2, 0});
        auto foot = closest_point_to_origin(baseline);  // (0, 2, 0), beyond the two points
        //! [baseline]
        if (foot != Point<World>{0, 2, 0}) return 1;
    }

    {
        //! [floor_plane]
        struct World : CoordinateSystem<World, 3> {};

        auto floor_plane = xy_plane<World>(-2);             // Normal +Z, offset -2
        auto below = closest_point_to_origin(floor_plane);  // (0, 0, -2)
        //! [floor_plane]
        if (below != Point<World>{0, 0, -2}) return 1;
    }

    {
        //! [parallel]
        struct World : CoordinateSystem<World, 3> {};

        auto road = line_through(Point<World>{0, 0, 0}, Point<World>{1, 0, 0});
        auto lane = line_through(Point<World>{1, 3, 0}, Point<World>{0, 3, 0});
        bool parallel = are_parallel(road, lane);  // true even with opposite directions
        auto gap = distance(road, lane);           // 3
        //! [parallel]
        if (!parallel || gap != 3) return 1;
    }

    {
        //! [intersection]
        struct World : CoordinateSystem<World, 3> {};

        auto line = line_through(Point<World>{1, 2, 3}, Point<World>{1, 2, 1});
        auto ground = xy_plane<World>();
        auto hit = intersection(line, ground);  // (1, 2, 0)
        //! [intersection]
        if (hit != Point<World>{1, 2, 0}) return 1;
    }

    //! [trigonometry]
    Angle angle = degrees(30);
    Scalar x = cos(angle);  // ≈ 0.866
    Scalar y = sin(angle);  // ≈ 0.5
    //! [trigonometry]
    if (std::abs(x - std::sqrt(3.0) / 2) > 1e-12 || std::abs(y - 0.5) > 1e-12) return 1;

    //! [inverse_trigonometry]
    Angle azimuth = spatia::atan2(1, -1);  // 135° in the second quadrant
    Angle tilt = spatia::asin(0.5);        // 30°
    //! [inverse_trigonometry]
    if (std::abs(azimuth.to_degrees() - 135) > 1e-12 || std::abs(tilt.to_degrees() - 30) > 1e-12) return 1;

    //! [shortest]
    auto change = (degrees(10) - degrees(350)).normalized_signed();
    auto shortest_turn = change.to_degrees();  // +20
    //! [shortest]
    if (std::abs(shortest_turn - 20) > 1e-10) return 1;

    //! [angle]
    auto turn = degrees(350) + degrees(30);
    auto bearing = turn.normalized_signed().to_degrees();  // 20
    //! [angle]
    if (std::abs(bearing - 20) > 1e-10) return 1;

    {
        //! [euler]
        struct Body : CoordinateSystem<Body, 3> {};
        struct World : CoordinateSystem<World, 3> {};

        EulerZYX<Body, World> angles{degrees(90), degrees(0), degrees(0)};
        auto body_to_world = make_rotation(angles);
        Quaternion q = to_quaternion(body_to_world);
        auto restored = make_rotation<Body, World>(q);
        //! [euler]
        if (restored(Vector<Body>{1, 0, 0}).dy() < 0.999) return 1;
    }

    //! [quaternion]
    const double h = std::sqrt(0.5);
    Quaternion quarter_turn{h, 0, 0, h};
    Quaternion along_x{0, 1, 0, 0};
    auto along_y = quarter_turn * along_x * conjugated(quarter_turn);
    //! [quaternion]
    if (std::abs(along_y.y - 1) > 1e-12 || std::abs(along_y.x) > 1e-12) return 1;

    //! [compose_turns]
    auto around_x = Quaternion{0, 1, 0, 0};  // Half turn about X
    auto around_y = Quaternion{0, 0, 1, 0};
    auto combined = around_y * around_x;  // X first, then Y. Half turn about Z.
    //! [compose_turns]
    if (combined != Quaternion{0, 0, 0, -1}) return 1;

    {
        //! [direction_zy]
        struct Ned : CoordinateSystem<Ned, 3> {};  // X north, Y east, Z down

        Angle azimuth = degrees(90);    // East
        Angle elevation = degrees(30);  // Above the horizon
        EulerZY<Ned> sight{azimuth, elevation};
        Dir<Ned> target = to_dir(sight);
        //! [direction_zy]
        const Vector<Ned> expected{0, std::sqrt(3.0) / 2, -0.5};
        if (norm(to_vector(target) - expected) > 1e-12) return 1;
    }

    {
        //! [attitude_angles]
        struct Ned : CoordinateSystem<Ned, 3> {};            // X north, Y east, Z down
        struct Aircraft : CoordinateSystem<Aircraft, 3> {};  // X forward, Y right, Z down

        Angle yaw = degrees(90);    // Heading east
        Angle pitch = degrees(30);  // Nose up
        Angle roll = degrees(20);   // Right wing down
        EulerZYX<Aircraft, Ned> attitude{yaw, pitch, roll};
        auto body_to_ned = make_rotation(attitude);
        auto nose = body_to_ned(Vector<Aircraft>{1, 0, 0});
        //! [attitude_angles]
        if (norm(nose - Vector<Ned>{0, std::sqrt(3.0) / 2, -0.5}) > 1e-12) return 1;
        if (body_to_ned(Vector<Aircraft>{0, 1, 0}).dz() <= 0) return 1;
    }

    {
        //! [translation]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto robot_to_world = make_translation<Robot>(Point<World>{8, 6});
        auto in_world = robot_to_world(Point<Robot>{10, 3});  // (18, 9)
        auto in_robot = inverse(robot_to_world)(in_world);    // (10, 3)
        //! [translation]
        if (in_world != Point<World>{18, 9} || in_robot != Point<Robot>{10, 3}) return 1;
    }

    {
        //! [rotation]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto robot_to_world = make_rotation<Robot, World>(degrees(90));
        auto forward = robot_to_world(Vector<Robot>{1, 0});  // Approximately (0, 1)
        //! [rotation]
        if (forward.dy() < 0.999) return 1;
    }

    {
        //! [compose_transforms]
        struct Gripper : CoordinateSystem<Gripper, 2> {};
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto gripper_to_robot = make_translation<Gripper>(Point<Robot>{6, 2});
        auto robot_to_world = make_translation<Robot>(Point<World>{8, 6});
        Point<Gripper> p{4, 1};

        // operator* applies the right operand first, like a matrix product.
        Translation<Gripper, World> gripper_to_world = robot_to_world * gripper_to_robot;
        auto in_world = gripper_to_world(p);  // (18, 9)

        // operator| applies the left operand first.
        Translation<Gripper, World> same_transform = gripper_to_robot | robot_to_world;
        auto same_point = p | same_transform;                       // Same as same_transform(p)
        auto step_by_step = p | gripper_to_robot | robot_to_world;  // Same position
        //! [compose_transforms]
        const Point<World> expected{18, 9};
        if (in_world != expected || same_point != expected || step_by_step != expected) return 1;
    }

    {
        //! [rigid]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto robot_to_world = make_rigid<Robot>(Point<World>{8, 6}, degrees(90));
        auto position = robot_to_world(Point<Robot>{10, 3});  // Approximately (5, 16)
        auto motion = robot_to_world(Vector<Robot>{1, 0});    // Approximately (0, 1)
        //! [rigid]
        if (norm(position - Point<World>{5, 16}) > 1e-12) return 1;
        if (norm(motion - Vector<World>{0, 1}) > 1e-12) return 1;
    }

    {
        //! [sightline]
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct World : CoordinateSystem<World, 3> {};

        auto camera_to_world = to_rigid(make_translation<Camera>(Point<World>{0, 2, 0}));
        auto forward = dir_of(Vector<Camera>{0, 0, 1});
        auto axis = camera_to_world(forward, Tag<Line<World>>{});  // Through the camera centre in World
        //! [sightline]
        if (closest_point_to_origin(axis) != Point<World>{0, 2, 0}) return 1;
    }

    {
        //! [narrow]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        Affine<Robot, World> robot_to_world = to_affine(make_translation<Robot>(Point<World>{8, 6}));
        auto translation = as_translation(robot_to_world);  // Valid because the linear part is identity
        //! [narrow]
        if (translation(Point<Robot>{}) != Point<World>{8, 6}) return 1;
    }

    {
        //! [affine]
        struct Viewport : CoordinateSystem<Viewport, 2> {};
        struct Scene : CoordinateSystem<Scene, 2> {};

        Affine<Viewport, Scene> viewport_to_scene{Matrix<2, 2>{2, 0, 0, 3}, Vector<Scene>{10, 20}};
        auto in_scene = viewport_to_scene(Point<Viewport>{4, 5});  // (18, 35)
        auto viewport_scene = to_bidirectional(viewport_to_scene);
        auto in_viewport = viewport_scene(in_scene);  // (4, 5)
        //! [affine]
        if (norm(in_viewport - Point<Viewport>{4, 5}) > 1e-10) return 1;
    }

    {
        //! [both_ways]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto robot_world = to_bidirectional(make_translation<Robot>(Point<World>{8, 6}));
        Point<World> in_world = robot_world(Point<Robot>{10, 3});  // (18, 9)
        Point<Robot> in_robot = robot_world(in_world);             // (10, 3)
        //! [both_ways]
        if (in_robot != Point<Robot>{10, 3} || in_world != Point<World>{18, 9}) return 1;
    }

    {
        //! [compose_both_ways]
        struct Gripper : CoordinateSystem<Gripper, 2> {};
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto gripper_robot = to_bidirectional(make_translation<Gripper>(Point<Robot>{6, 2}));
        auto robot_world = to_bidirectional(make_translation<Robot>(Point<World>{8, 6}));

        BiTranslation<Gripper, World> gripper_world = gripper_robot | robot_world;
        // Equivalent to robot_world * gripper_robot

        Point<World> in_world = gripper_world(Point<Gripper>{4, 1});  // (18, 9)
        Point<Gripper> in_gripper = gripper_world(in_world);          // (4, 1)
        //! [compose_both_ways]
        if (in_world != Point<World>{18, 9} || in_gripper != Point<Gripper>{4, 1}) return 1;
        if ((robot_world * gripper_robot)(Point<Gripper>{4, 1}) != in_world) return 1;
    }

    {
        //! [projection]
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct Image : CoordinateSystem<Image, 2> {};

        PerspectiveProjection<Camera, Image> camera_to_image{100, 100, 320, 240};
        auto pixel = camera_to_image(Point<Camera>{2, 1, 5});  // (360, 260)
        Dir<Camera> ray = inverse(camera_to_image)(pixel);
        //! [projection]
        if (norm(camera_to_image(ray) - pixel) > 1e-10) return 1;
    }

    {
        //! [unproject]
        struct Image : CoordinateSystem<Image, 2> {};
        struct Camera : CoordinateSystem<Camera, 3> {};

        PerspectiveUnprojection<Image, Camera> image_to_camera{100, 100, 320, 240};
        auto centre_ray = image_to_camera(Point<Image>{320, 240});  // Along +Z
        //! [unproject]
        if (to_vector(centre_ray) != Vector<Camera>{0, 0, 1}) return 1;
    }

    {
        //! [projective]
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct Image : CoordinateSystem<Image, 2> {};

        PerspectiveProjection<Camera, Image> lens{100, 100, 320, 240};
        Projective<Camera, Image> camera_to_image = to_projective(lens);
        auto pixel = camera_to_image(Point<Camera>{4, 2, 10});  // (360, 260)
        //! [projective]
        if (pixel != Point<Image>{360, 260}) return 1;
    }

    //! [composition]
    auto widen = Transform{[](int n) { return 2.0 * n; }};
    auto halve = make_transform<float, double>([](auto n) { return n / 2; });
    auto pipeline = widen | halve;  // Equivalent to halve * widen
    //! [composition]
    if (pipeline(4) != 4.0f) return 1;

    {
        //! [optional_pipeline]
        struct World : CoordinateSystem<World, 3> {};
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct Image : CoordinateSystem<Image, 2> {};

        auto world_to_camera = make_translation<World>(Point<Camera>{0, 0, 5});
        PerspectiveProjection<Camera, Image> project{100, 100, 320, 240};
        auto path = line_through(Point<World>{0, 0, 3}, Point<World>{1, 0, 2});

        auto hit = intersection(path, xy_plane<World>());  // (3, 0, 0)
        auto pixel = hit | world_to_camera | project;      // std::optional<Point<Image>>, (380, 240)

        auto miss = intersection(path, plane_through(Point<World>{}, dir_of(Vector<World>{1, 0, 1})));
        auto no_pixel = miss | world_to_camera | project;  // std::nullopt, nothing is projected
        //! [optional_pipeline]
        if (!pixel || norm(*pixel - Point<Image>{380, 240}) > 1e-10 || no_pixel) return 1;
    }

    {
        //! [graph]
        struct Robot : CoordinateSystem<Robot, 3> {};
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct Image : CoordinateSystem<Image, 2> {};

        auto camera_robot = to_bidirectional(make_translation<Camera>(Point<Robot>{1, 0, 0}));
        BiPerspectiveProjection<Camera, Image> camera_image{100, 100, 320, 240};
        auto graph = combine(camera_robot, camera_image);

        auto pixel = graph.to<Point<Image>>(Point<Robot>{3, 1, 5});  // (360, 260)
        auto view = pixel | graph | to<Dir<Robot>>;                  // Along (2, 1, 5)
        //! [graph]
        if (norm(pixel - Point<Image>{360, 260}) > 1e-10) return 1;
        if (norm(to_vector(view) - to_vector(dir_of(Vector<Robot>{2, 1, 5}))) > 1e-12) return 1;
    }
}
