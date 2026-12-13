#include <gtest/gtest.h>

#include <cmath>
#include <concepts>
#include <limits>
#include <stdexcept>
#include <type_traits>

#include "spatia/spatia.hpp"
#include "spatia/testing/matchers.hpp"

namespace {

using namespace spatia;

constexpr double tolerance = 1e-9;

struct Space {
    static constexpr std::size_t dimension = 3;
};

struct OtherSpace {
    static constexpr std::size_t dimension = 3;
};

struct Plane {
    static constexpr std::size_t dimension = 2;
};

Rigid<Space, OtherSpace> sample_pose() { return {rotation_z(degrees(90.0)), Point<OtherSpace>{1.0, 2.0, 3.0}}; }

TEST(MatrixUtilsTest, InvertsMatricesOfAnyDimension) {
    const SquareMatrix<4> matrix{2.0, 0.0, 0.0, 1.0, 0.0, 3.0, 0.0, -2.0, 0.0, 0.0, 4.0, 5.0, 0.0, 0.0, 0.0, 1.0};
    const auto product = matrix * inverse(matrix);
    const auto identity = identity_matrix<4>();

    EXPECT_THAT(product, matrix_near(identity, tolerance));

    const SquareMatrix<4> singular{1.0, 2.0, 3.0, 4.0, 2.0, 4.0, 6.0, 8.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    EXPECT_THROW(static_cast<void>(inverse(singular)), std::invalid_argument);
}

TEST(ProjectiveTest, AgreesWithTheAffineTransformItWidens) {
    const Affine<Space, OtherSpace> affine{SquareMatrix<3>{2.0, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 4.0},
                                           Vector<OtherSpace>{1.0, 2.0, 3.0}};
    const auto projective = to_projective(affine);
    const Point<Space> input{1.0, 1.0, 1.0};

    const auto expected = affine(input);
    EXPECT_THAT(projective(input), coordinates_near(expected, tolerance));
}

TEST(ProjectiveTest, RoundTripsThroughItsInverse) {
    const auto projective = to_projective(sample_pose());
    const Point<Space> input{4.0, -1.0, 0.5};

    const auto moved = projective(input);
    EXPECT_THAT(projective.inverse()(moved), coordinates_near(input, tolerance));
}

TEST(ProjectiveTest, MapsLinesToLines) {
    const auto projective = to_projective(sample_pose());
    const auto line = line_through(Point<Space>{0.0, 0.0, 1.0}, dir_of(Vector<Space>{1.0, 1.0, 0.0}));

    const auto image = projective(line, Tag<Line<OtherSpace>>{});

    // Points of the original line must land on the image line, which here is
    // exact because the pose is rigid.
    for (const Scalar distance_along : {-2.0, 0.5, 3.0}) {
        const Point<Space> on_line = closest_point_to_origin(line) + dir_of(line) * distance_along;
        const Point<OtherSpace> image_point = projective(on_line);
        const auto offset = image_point - closest_point_to_origin(image);
        const auto along = to_vector(dir_of(image)) * dot(offset, to_vector(dir_of(image)));
        EXPECT_NEAR(norm(offset - along), 0.0, tolerance);
    }
}

TEST(ProjectiveTest, PerspectiveProjectionBecomesProjectiveWhenComposed) {
    const PerspectiveProjection<OtherSpace, Plane> projection{100.0, 100.0, 320.0, 240.0};
    const auto pose = sample_pose();

    const auto composed = projection * pose;
    static_assert(std::same_as<std::remove_cvref_t<decltype(composed)>, Projective<Space, Plane>>);

    const Point<Space> input{2.0, 0.0, 1.0};
    const auto expected = projection(pose(input));
    EXPECT_THAT(composed(input), coordinates_near(expected, tolerance));

    // Composing with a rotation or a plain projective transform also stays
    // projective.
    const auto rotation = to_rotation(EulerZYX<OtherSpace, OtherSpace>{Angle{}, Angle{}, Angle{}});
    static_assert(std::same_as<std::remove_cvref_t<decltype(projection * rotation)>, Projective<OtherSpace, Plane>>);
    static_assert(
        std::same_as<std::remove_cvref_t<decltype(projection * to_projective(pose))>, Projective<Space, Plane>>);
}

TEST(ProjectiveTest, MapsBetweenDimensionsWithNegativeHomogeneousWeight) {
    const Projective<Plane, Space> projective{
        Matrix<4, 3>{2.0, 0.0, 4.0, 0.0, 3.0, -2.0, 0.0, 0.0, 6.0, 0.0, 0.0, -2.0}};

    EXPECT_THAT(projective(Point<Plane>{3.0, 4.0}), coordinates_near(Point<Space>{-5.0, -5.0, -3.0}, tolerance));
}

TEST(ProjectiveTest, RejectsPointsAtInfinity) {
    const Scalar epsilon = std::numeric_limits<Scalar>::epsilon();
    for (const Scalar weight : {Scalar{}, epsilon, -epsilon}) {
        auto matrix = identity_matrix<3>();
        matrix(2, 2) = weight;
        const Projective<Plane, Plane> projective{matrix};

        EXPECT_THROW(static_cast<void>(projective(Point<Plane>{1.0, 2.0})), std::domain_error);
    }
}

TEST(NarrowingConversionTest, AcceptsTransformsThatSatisfyTheNarrowerInvariant) {
    const auto pose = sample_pose();
    const auto affine = to_affine(pose);

    const auto narrowed = as_rigid(affine);
    EXPECT_THAT(narrowed.from_origin_in_to(), coordinates_near(Point<OtherSpace>{1.0, 2.0, 3.0}, tolerance));

    const Translation<Space, OtherSpace> shift{Vector<OtherSpace>{5.0, 6.0, 7.0}};
    const auto only_translation = as_translation(to_rigid(shift));
    EXPECT_THAT(only_translation.translation(), coordinates_near(shift.translation(), tolerance));
    EXPECT_THAT(as_translation(to_affine(shift)).translation(), coordinates_near(shift.translation(), tolerance));

    const Rotation<Space, OtherSpace> rotation{rotation_z(degrees(90.0))};
    const auto only_rotation = as_rotation(to_rigid(rotation));
    EXPECT_THAT(only_rotation.to_matrix(), matrix_near(rotation.to_matrix(), tolerance));
    EXPECT_THAT(as_rotation(to_affine(rotation)).to_matrix(), matrix_near(rotation.to_matrix(), tolerance));
}

TEST(NarrowingConversionTest, RejectsTransformsThatViolateTheNarrowerInvariant) {
    const Affine<Space, OtherSpace> scaling{SquareMatrix<3>{2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0},
                                            Vector<OtherSpace>{}};
    EXPECT_THROW(static_cast<void>(as_rigid(scaling)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(as_rotation(scaling)), std::invalid_argument);

    const auto pose = sample_pose();
    // The pose both rotates and translates, so neither narrowing applies.
    EXPECT_THROW(static_cast<void>(as_rotation(pose)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(as_translation(pose)), std::invalid_argument);

    // A generous tolerance accepts a slightly non-orthonormal linear part.
    const Affine<Space, OtherSpace> almost_rigid{SquareMatrix<3>{1.0 + 1e-7, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0},
                                                 Vector<OtherSpace>{}};
    EXPECT_THROW(static_cast<void>(as_rigid(almost_rigid)), std::invalid_argument);
    EXPECT_NO_THROW(static_cast<void>(as_rigid(almost_rigid, 1e-5)));
}

TEST(PerspectiveProjectionTest, TransformsTheViewingLineToWorldCoordinates) {
    const PerspectiveProjection<Space, Plane> project{200, 200, 100, 60};
    const Point<Space> a{2, -2, 10};
    const Point<Space> b{4, -4, 20};
    const auto sightline = line_through_origin(a | project | inverse(project));
    EXPECT_EQ(sightline, line_through(Point<Space>{}, b));

    const Rigid<Space, OtherSpace> pose{rotation_y(degrees(30)), Point<OtherSpace>{3, 1, 2}};
    const auto world_line = sightline | pose;
    EXPECT_EQ(world_line, line_through(pose(Point<Space>{}), pose(a)));
    EXPECT_EQ(world_line, line_through(pose(a), pose(b)));
}

}  // namespace
