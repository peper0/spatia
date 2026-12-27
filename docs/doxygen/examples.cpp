#include <cmath>
#include <limits>
#include <spatia/spatia.hpp>
#include <string>

using namespace spatia;

int main() {
    {
        //! [validation]
        const Angle samples[]{30_deg, from_radians(std::numeric_limits<Scalar>::infinity())};
        Angle total{};
        for (const auto& sample : samples) {
            if (!is_valid(sample)) continue;
            total = total + sample;
        }
        validate(total);  // A non-finite result would throw std::invalid_argument.
        //! [validation]
        if (total != 30_deg) return 1;
    }
    //! [raw]
    Matrix<2, 3> xy{1, 0, 0, 0, 1, 0};
    auto pair = xy * Vec<3>{3, 4, 12};  // Drop the last component
    //! [raw]
    if (pair != Vec<2>{3, 4}) return 1;

    {
        //! [nearest_rotation]
        Matrix<2, 2> rounded{0.866, -0.5, 0.5, 0.866};   // A turn of 30 degrees saved with three decimals
        auto fitted = nearest_rotation_matrix(rounded);  // Proper rotation within 1e-4 of the input
        //! [nearest_rotation]
        if (satisfies<invariant::special_orthogonal>(rounded)) return 1;
        if (!satisfies<invariant::special_orthogonal>(fitted) || std::abs(fitted(0, 0) - 0.866) > 1e-4) return 1;
    }

    {
        //! [assure]
        Constrained<Quaternion, invariant::unit_length> attitude =
            assure<invariant::unit_length>(Quaternion{0.6, 0, 0, 0.8}, "attitude");
        auto step = assure<invariant::positive | invariant::finite>(0.5, "step", "Cannot start tracking");
        //! [assure]
        if (attitude.w != 0.6 || step != 0.5) return 1;
    }

    {
        //! [violation message]
        const Quaternion measured{2, 0, 0, 0};
        const std::string problem = violation_message(violations<invariant::unit_length>(measured), "attitude");
        //! [violation message]
        if (problem != "attitude must have unit length") return 1;
    }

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

        Dir<Map> from_angle = dir<Map>(30_deg);
        //! [direction_2d]
        if (!same || std::abs(to_vector(from_angle).dy() - 0.5) > 1e-12) return 1;
    }

    {
        //! [direction_3d]
        struct World : CoordinateSystem<World, 3> {};

        Dir<World> heading = dir_of(Vector<World>{1, 2, 2});
        bool same = heading == dir_of(Vector<World>{2, 4, 4});  // true
        Vector<World> offset = heading * 6;                     // (2, 4, 4)

        EulerZY<World> angles{90_deg, 30_deg};  // Angles about Z and the rotated Y axis
        Dir<World> from_angles = dir(angles);   // (0, √3/2, -1/2) up to rounding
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
        auto foot = origin_projection_on(baseline);  // (0, 2, 0), beyond the two points
        //! [baseline]
        if (foot != Point<World>{0, 2, 0}) return 1;
    }

    {
        //! [floor_plane]
        struct World : CoordinateSystem<World, 3> {};

        auto floor_plane = xy_plane<World>(-2);          // Normal +Z, offset -2
        auto below = origin_projection_on(floor_plane);  // (0, 0, -2)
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

    {
        double measured_degrees = 12.5;
        double measured_radians = 0.25;
        //! [angle_literals]
        // Constants
        Angle quarter_turn = 90_deg;
        Angle step = -0.5_rad;

        // Values computed or read at run time
        Angle tilt = from_degrees(measured_degrees);
        Angle heading = from_radians(measured_radians);
        //! [angle_literals]
        if (quarter_turn != from_degrees(90) || step != from_radians(-0.5)) return 1;
        if (tilt != 12.5_deg || heading != 0.25_rad) return 1;
    }

    //! [trigonometry]
    Angle angle = 30_deg;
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
    auto change = (10_deg - 350_deg).normalized_signed();
    auto shortest_turn = change.to_degrees();  // +20
    //! [shortest]
    if (std::abs(shortest_turn - 20) > 1e-10) return 1;

    //! [angle]
    auto turn = 350_deg + 30_deg;
    auto bearing = turn.normalized_signed().to_degrees();  // 20
    //! [angle]
    if (std::abs(bearing - 20) > 1e-10) return 1;

    {
        //! [euler]
        struct Body : CoordinateSystem<Body, 3> {};
        struct World : CoordinateSystem<World, 3> {};

        EulerZYX<Body, World> angles{90_deg, 0_deg, 0_deg};
        auto body_to_world = rotation(angles);
        Quaternion q = to_quaternion(body_to_world);
        auto restored = rotation<Body, World>(q);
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
        //! [rotation_angle]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        RotationAngle<Robot, World> turn{.angle = 90_deg};
        auto robot_to_world = rigid(Point<World>{8, 6}, turn);
        auto in_world = robot_to_world(Point<Robot>{2, 0});  // (8, 8)
        //! [rotation_angle]
        if (norm(in_world - Point<World>{8, 8}) > 1e-12) return 1;
    }

    {
        //! [rotation_quaternion]
        struct Imu : CoordinateSystem<Imu, 3> {};
        struct World : CoordinateSystem<World, 3> {};

        Quaternion measured{1, 0, 0, 1};  // w, x, y, z. Quarter turn about Z
        RotationQuaternion<Imu, World> attitude{.quaternion = measured};
        auto imu_to_world = rotation(attitude);
        EulerZYX<Imu, World> angles = to_euler_zyx(imu_to_world);  // angle_z is 90°
        //! [rotation_quaternion]
        if (std::abs(angles.angle_z.to_degrees() - 90) > 1e-12) return 1;
    }

    {
        //! [rotation_matrix]
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct World : CoordinateSystem<World, 3> {};

        Matrix<3, 3> calibration{0, -1, 0,  //
                                 1, 0,  0,  //
                                 0, 0,  1};
        RotationMatrix<Camera, World> axes{.matrix = calibration};
        auto camera_to_world = rigid(Point<World>{0, 0, 2}, axes);
        auto in_world = camera_to_world(Point<Camera>{1, 0, 0});  // (0, 1, 2)
        //! [rotation_matrix]
        if (in_world != Point<World>{0, 1, 2}) return 1;
    }

    {
        //! [direction_zy]
        struct Ned : CoordinateSystem<Ned, 3> {};  // X north, Y east, Z down

        Angle azimuth = 90_deg;    // East
        Angle elevation = 30_deg;  // Above the horizon
        EulerZY<Ned> sight{.angle_z = azimuth, .angle_y = elevation};
        Dir<Ned> target = dir(sight);
        //! [direction_zy]
        const Vector<Ned> expected{0, std::sqrt(3.0) / 2, -0.5};
        if (norm(to_vector(target) - expected) > 1e-12) return 1;
    }

    {
        //! [attitude_angles]
        struct Ned : CoordinateSystem<Ned, 3> {};            // X north, Y east, Z down
        struct Aircraft : CoordinateSystem<Aircraft, 3> {};  // X forward, Y right, Z down

        Angle yaw = 90_deg;    // Heading east
        Angle pitch = 30_deg;  // Nose up
        Angle roll = 20_deg;   // Right wing down
        EulerZYX<Aircraft, Ned> attitude{.angle_z = yaw, .angle_y = pitch, .angle_x = roll};
        auto body_to_ned = rotation(attitude);
        auto nose = body_to_ned(Vector<Aircraft>{1, 0, 0});
        //! [attitude_angles]
        if (norm(nose - Vector<Ned>{0, std::sqrt(3.0) / 2, -0.5}) > 1e-12) return 1;
        if (body_to_ned(Vector<Aircraft>{0, 1, 0}).dz() <= 0) return 1;
    }

    {
        //! [translation]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto robot_to_world = translation<Robot>(Point<World>{8, 6});
        auto in_world = robot_to_world(Point<Robot>{10, 3});  // (18, 9)
        auto in_robot = inverse(robot_to_world)(in_world);    // (10, 3)
        //! [translation]
        if (in_world != Point<World>{18, 9} || in_robot != Point<Robot>{10, 3}) return 1;
    }

    {
        //! [rotation]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto robot_to_world = rotation<Robot, World>(90_deg);
        auto forward = robot_to_world(Vector<Robot>{1, 0});  // Approximately (0, 1)
        //! [rotation]
        if (forward.dy() < 0.999) return 1;
    }

    {
        //! [rotation_around]
        struct Body : CoordinateSystem<Body, 3> {};
        struct World : CoordinateSystem<World, 3> {};

        auto body_to_world = rotation_around_z<Body, World>(90_deg);
        auto direction = body_to_world(Vector<Body>{1, 0, 0});  // Approximately (0, 1, 0)
        //! [rotation_around]
        if (norm(direction - Vector<World>{0, 1, 0}) > 1e-12) return 1;
    }

    {
        //! [unbound]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        Rigid<Robot, World> robot_to_world = from<Robot> | rotation(90_deg) | translation(10, 20) | to<World>;
        auto position = robot_to_world(Point<Robot>{1, 0});  // (10, 21)
        //! [unbound]
        if (norm(position - Point<World>{10, 21}) > 1e-12) return 1;
    }

    {
        //! [reuse_unbound]
        struct Left : CoordinateSystem<Left, 3> {};
        struct Right : CoordinateSystem<Right, 3> {};
        struct Body : CoordinateSystem<Body, 3> {};

        auto tilt = rotation_around_x(10_deg) | rotation_around_z(5_deg);
        auto left_to_body = from<Left> | tilt | translation(0, 0.5, 0) | to<Body>;
        auto right_to_body = from<Right> | tilt | translation(0, -0.5, 0) | to<Body>;
        //! [reuse_unbound]
        if (left_to_body(Point<Left>{}) != Point<Body>{0, 0.5, 0}) return 1;
        if (right_to_body(Point<Right>{}) != Point<Body>{0, -0.5, 0}) return 1;
    }

    {
        //! [compose_transforms]
        struct Gripper : CoordinateSystem<Gripper, 2> {};
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto gripper_to_robot = translation<Gripper>(Point<Robot>{6, 2});
        auto robot_to_world = translation<Robot>(Point<World>{8, 6});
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

        auto robot_to_world = rigid<Robot>(Point<World>{8, 6}, 90_deg);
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

        auto camera_to_world = rigid(translation<Camera>(Point<World>{0, 2, 0}));
        auto forward = dir_of(Vector<Camera>{0, 0, 1});
        auto axis = camera_to_world(forward, Tag<Line<World>>{});  // Through the camera centre in World
        //! [sightline]
        if (origin_projection_on(axis) != Point<World>{0, 2, 0}) return 1;
    }

    {
        //! [narrow]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        Affine<Robot, World> robot_to_world = affine(translation<Robot>(Point<World>{8, 6}));
        auto translation = as_translation(robot_to_world);  // Valid because the linear part is identity
        //! [narrow]
        if (translation(Point<Robot>{}) != Point<World>{8, 6}) return 1;
    }

    {
        //! [affine]
        struct Viewport : CoordinateSystem<Viewport, 2> {};
        struct Scene : CoordinateSystem<Scene, 2> {};

        Affine<Viewport, Scene> viewport_to_scene = affine<Viewport>(Point<Scene>{10, 20}, Matrix<2, 2>{2, 0, 0, 3});
        auto in_scene = viewport_to_scene(Point<Viewport>{4, 5});  // (18, 35)
        auto viewport_scene = bidirectional(viewport_to_scene);
        auto in_viewport = viewport_scene(in_scene);  // (4, 5)
        //! [affine]
        if (norm(in_viewport - Point<Viewport>{4, 5}) > 1e-10) return 1;
    }

    {
        //! [scaling]
        struct Millimetres : CoordinateSystem<Millimetres, 3> {};
        struct Metres : CoordinateSystem<Metres, 3> {};

        Scaling<Metres, Millimetres> to_millimetres = scaling<Metres, Millimetres>(1000);  // One metre is 1000 mm
        auto part = to_millimetres(Point<Metres>{2, 0.5, 1});                              // (2000, 500, 1000)
        auto in_metres = inverse(to_millimetres)(part);                                    // Approximately (2, 0.5, 1)
        //! [scaling]
        if (part != Point<Millimetres>{2000, 500, 1000}) return 1;
        if (norm(in_metres - Point<Metres>{2, 0.5, 1}) > 1e-12) return 1;
    }

    {
        //! [scaling_about_point]
        struct Image : CoordinateSystem<Image, 2> {};
        struct Centred : CoordinateSystem<Centred, 2> {};  // Image axes with the origin at the fixed point
        struct Zoomed : CoordinateSystem<Zoomed, 2> {};

        Point<Image> fixed{4, 3};
        auto centred_to_image = translation<Centred>(fixed);
        Similarity<Image, Zoomed> zoom =
            inverse(centred_to_image) | scaling<Centred, Centred>(2) | translation<Centred>(Point<Zoomed>{4, 3});
        auto stays = zoom(fixed);               // (4, 3)
        auto moves = zoom(Point<Image>{5, 3});  // (6, 3)
        //! [scaling_about_point]
        if (stays != Point<Zoomed>{4, 3} || moves != Point<Zoomed>{6, 3}) return 1;
    }

    {
        //! [axis_scaling]
        struct Grid : CoordinateSystem<Grid, 2> {};
        struct Map : CoordinateSystem<Map, 2> {};

        // Cells are 2 units wide and 5 units tall, with rows counted downward.
        Affine<Grid, Map> grid_to_map = axis_scaling<Grid, Map>(2, -5);
        auto corner = grid_to_map(Point<Grid>{3, 4});  // (6, -20)
        //! [axis_scaling]
        if (corner != Point<Map>{6, -20}) return 1;
    }

    {
        //! [reflection]
        struct Object : CoordinateSystem<Object, 2> {};
        struct Image : CoordinateSystem<Image, 2> {};

        auto mirror = line_through(Point<Image>{2, 0}, Point<Image>{2, 1});  // The line x = 2
        auto object_to_image = reflection_across<Object>(mirror);
        auto image = object_to_image(Point<Object>{5, 7});  // (-1, 7)
        auto object = inverse(object_to_image)(image);      // (5, 7)
        //! [reflection]
        if (image != Point<Image>{-1, 7} || object != Point<Object>{5, 7}) return 1;
    }

    {
        //! [similarity]
        struct FloorPlan : CoordinateSystem<FloorPlan, 2> {};  // Centimetres
        struct City : CoordinateSystem<City, 2> {};            // Metres

        // The plan origin lies at (100, 200) and its X axis points along +Y of the city.
        auto plan_to_city = similarity<FloorPlan>(Point<City>{100, 200}, from_degrees(90), 0.01);
        auto door = plan_to_city(Point<FloorPlan>{500, 0});  // Approximately (100, 205)
        auto plan_city = bidirectional(plan_to_city);
        auto back = plan_city(Point<City>{100, 205});  // Approximately (500, 0)
        //! [similarity]
        if (norm(door - Point<City>{100, 205}) > 1e-10) return 1;
        if (norm(back - Point<FloorPlan>{500, 0}) > 1e-9) return 1;
    }

    {
        //! [similarity_reversed]
        struct Image : CoordinateSystem<Image, 2> {};      // X right, Y down
        struct Upright : CoordinateSystem<Upright, 2> {};  // X right, Y up, in pixels
        struct Map : CoordinateSystem<Map, 2> {};          // X east, Y north, in metres

        auto x_axis = line_through_origin(dir_of(Vector<Upright>{1, 0}));
        Similarity<Image, Map> image_to_map =
            reflection_across<Image>(x_axis) | similarity<Upright>(Point<Map>{30, 80}, from_degrees(0), 0.5);
        auto landmark = image_to_map(Point<Image>{10, 20});  // (35, 70)
        //! [similarity_reversed]
        if (norm(landmark - Point<Map>{35, 70}) > 1e-12 || !image_to_map.reverses_orientation()) return 1;
    }

    {
        //! [biprojective]
        struct Photo : CoordinateSystem<Photo, 2> {};
        struct Ground : CoordinateSystem<Ground, 2> {};

        // The last row makes the scale depend on the position.
        BiProjective<Photo, Ground> photo_ground =
            bidirectional(projective<Photo, Ground>(Matrix<3, 3>{2, 0, 0, 0, 2, 0, 0, 0.5, 1}));
        Point<Ground> on_ground = photo_ground(Point<Photo>{3, 2});  // (3, 2)
        Point<Photo> in_photo = photo_ground(Point<Ground>{3, 2});   // (3, 2)
        //! [biprojective]
        if (norm(on_ground - Point<Ground>{3, 2}) > 1e-12 || norm(in_photo - Point<Photo>{3, 2}) > 1e-12) return 1;
    }

    {
        //! [both_ways]
        struct Robot : CoordinateSystem<Robot, 2> {};
        struct World : CoordinateSystem<World, 2> {};

        auto robot_world = bidirectional(translation<Robot>(Point<World>{8, 6}));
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

        auto gripper_robot = bidirectional(translation<Gripper>(Point<Robot>{6, 2}));
        auto robot_world = bidirectional(translation<Robot>(Point<World>{8, 6}));

        BiTranslation<Gripper, World> gripper_world = gripper_robot | robot_world;
        // Equivalent to robot_world * gripper_robot

        Point<World> in_world = gripper_world(Point<Gripper>{4, 1});  // (18, 9)
        Point<Gripper> in_gripper = gripper_world(in_world);          // (4, 1)
        //! [compose_both_ways]
        if (in_world != Point<World>{18, 9} || in_gripper != Point<Gripper>{4, 1}) return 1;
        if ((robot_world * gripper_robot)(Point<Gripper>{4, 1}) != in_world) return 1;
    }

    {
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct Image : CoordinateSystem<Image, 2> {};

        //! [intrinsics]
        PerspectiveIntrinsics<Image> intrinsics{
            .focal_length_x = 100,
            .focal_length_y = -100,  // Camera +Y points up, image +Y points down
            .principal_point = Point<Image>{320, 240},
        };
        auto project = perspective_projection<Camera>(intrinsics);
        auto pixel = project(Point<Camera>{1, 1, 4});  // (345, 215)
        auto ray = inverse(project)(pixel);            // Along (1, 1, 4)
        //! [intrinsics]
        if (pixel != Point<Image>{345, 215}) return 1;
        if (norm(to_vector(ray) - to_vector(dir_of(Vector<Camera>{1, 1, 4}))) > 1e-12) return 1;
    }

    {
        //! [projection]
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct Image : CoordinateSystem<Image, 2> {};

        auto camera_to_image = perspective_projection<Camera>(PerspectiveIntrinsics<Image>{
            .focal_length_x = 100, .focal_length_y = 100, .principal_point = Point<Image>{320, 240}});
        auto pixel = camera_to_image(Point<Camera>{2, 1, 5});  // (360, 260)
        Dir<Camera> ray = inverse(camera_to_image)(pixel);
        //! [projection]
        if (norm(camera_to_image(ray) - pixel) > 1e-10) return 1;
    }

    {
        //! [unproject]
        struct Image : CoordinateSystem<Image, 2> {};
        struct Camera : CoordinateSystem<Camera, 3> {};

        auto image_to_camera = perspective_unprojection<Camera>(PerspectiveIntrinsics<Image>{
            .focal_length_x = 100, .focal_length_y = 100, .principal_point = Point<Image>{320, 240}});
        auto centre_ray = image_to_camera(Point<Image>{320, 240});  // Along +Z
        //! [unproject]
        if (to_vector(centre_ray) != Vector<Camera>{0, 0, 1}) return 1;
    }

    {
        //! [projective]
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct Image : CoordinateSystem<Image, 2> {};

        auto lens = perspective_projection<Camera>(PerspectiveIntrinsics<Image>{
            .focal_length_x = 100, .focal_length_y = 100, .principal_point = Point<Image>{320, 240}});
        Projective<Camera, Image> camera_to_image = projective(lens);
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

        auto world_to_camera = translation<World>(Point<Camera>{0, 0, 5});
        auto project = perspective_projection<Camera>(PerspectiveIntrinsics<Image>{
            .focal_length_x = 100, .focal_length_y = 100, .principal_point = Point<Image>{320, 240}});
        auto path = line_through(Point<World>{0, 0, 3}, Point<World>{1, 0, 2});

        auto hit = intersection(path, xy_plane<World>());  // (3, 0, 0)
        auto pixel = hit | world_to_camera | project;      // std::optional<Point<Image>>, (380, 240)

        auto miss = intersection(path, plane_through(Point<World>{}, dir_of(Vector<World>{1, 0, 1})));
        auto no_pixel = miss | world_to_camera | project;  // std::nullopt, nothing is projected
        //! [optional_pipeline]
        if (!pixel || norm(*pixel - Point<Image>{380, 240}) > 1e-10 || no_pixel) return 1;
    }

    {
        struct Image : CoordinateSystem<Image, 2> {};
        struct UV : CoordinateSystem<UV, 2> {};

        //! [reversible]
        auto to_uv = [](Point<Image> p) { return Point<UV>{p.x() / 640, p.y() / 480}; };
        auto from_uv = [](Point<UV> p) { return Point<Image>{p.x() * 640, p.y() * 480}; };

        auto normalize = Transform{to_uv, from_uv};
        auto uv = Point<Image>{320, 240} | normalize;  // (0.5, 0.5)
        auto pixel = uv | inverse(normalize);          // (320, 240)
        //! [reversible]
        if (uv != Point<UV>{0.5, 0.5} || pixel != Point<Image>{320, 240}) return 1;

        //! [custom_both_ways]
        auto image_uv = BiTransform{to_uv, from_uv};     // Or bidirectional(normalize)
        auto centre = image_uv(Point<Image>{320, 240});  // Point<UV>
        auto back = image_uv(centre);                    // Point<Image>
        //! [custom_both_ways]
        if (centre != uv || back != pixel) return 1;
    }

    {
        //! [graph]
        struct Robot : CoordinateSystem<Robot, 3> {};
        struct Camera : CoordinateSystem<Camera, 3> {};
        struct Image : CoordinateSystem<Image, 2> {};

        auto camera_robot = bidirectional(translation<Camera>(Point<Robot>{1, 0, 0}));
        auto camera_image = bidirectional(perspective_projection<Camera>(PerspectiveIntrinsics<Image>{
            .focal_length_x = 100, .focal_length_y = 100, .principal_point = Point<Image>{320, 240}}));
        auto graph = combine(camera_robot, camera_image);

        auto pixel = graph.to<Point<Image>>(Point<Robot>{3, 1, 5});  // (360, 260)
        auto view = pixel | graph | to<Dir<Robot>>;                  // Along (2, 1, 5)
        //! [graph]
        if (norm(pixel - Point<Image>{360, 260}) > 1e-10) return 1;
        if (norm(to_vector(view) - to_vector(dir_of(Vector<Robot>{2, 1, 5}))) > 1e-12) return 1;
    }
}
