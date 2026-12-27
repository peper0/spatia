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

Rigid<Space, OtherSpace> sample_pose() { return {rotation_z(from_degrees(90.0)), Point<OtherSpace>{1.0, 2.0, 3.0}}; }

TEST(MatrixUtilsTest, InvertsMatricesOfAnyDimension) {
    const SquareMatrix<4> matrix{2.0, 0.0, 0.0, 1.0, 0.0, 3.0, 0.0, -2.0, 0.0, 0.0, 4.0, 5.0, 0.0, 0.0, 0.0, 1.0};
    const auto product = matrix * inverse(matrix);
    const auto identity = identity_matrix<4>();

    EXPECT_THAT(product, matrix_near(identity, tolerance));

    const SquareMatrix<4> singular{1.0, 2.0, 3.0, 4.0, 2.0, 4.0, 6.0, 8.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    EXPECT_THROW(static_cast<void>(inverse(singular)), std::invalid_argument);
}

template <std::size_t Rows, std::size_t Columns>
Matrix<Rows, Columns> scaled(Matrix<Rows, Columns> matrix, Scalar scale) {
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            matrix(row, column) *= scale;
        }
    }
    return matrix;
}

// Whether a matrix can be inverted must not depend on the units of either frame.
TEST(MatrixTest, InvertsMatricesOfAnyScale) {
    const SquareMatrix<2> shear{2.0, 1.0, 0.5, 3.0};
    const SquareMatrix<3> general{2.0, 1.0, 0.0, 0.5, 3.0, -1.0, 1.0, 0.0, 4.0};
    for (const double scale : {1e-30, 1e-8, 1e-6, 1.0, 1e9, 1e30}) {
        EXPECT_THAT(scaled(shear, scale) * inverse(scaled(shear, scale)), matrix_near(identity_matrix<2>(), tolerance))
            << scale;
        EXPECT_THAT(scaled(general, scale) * inverse(scaled(general, scale)),
                    matrix_near(identity_matrix<3>(), tolerance))
            << scale;
    }
    const SquareMatrix<3> uneven{1e-9, 0.0, 0.0, 0.0, 1e-9, 0.0, 0.0, 0.0, 1.0};
    EXPECT_THAT(uneven * inverse(uneven), matrix_near(identity_matrix<3>(), tolerance));
}

TEST(MatrixTest, RejectsSingularMatricesOfAnyScale) {
    const SquareMatrix<2> flat{0.1, 0.3, 0.2, 0.6};
    const SquareMatrix<3> dependent_rows{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9};
    for (const double scale : {1e-6, 1.0, 1e9}) {
        EXPECT_THROW(static_cast<void>(inverse(scaled(flat, scale))), std::invalid_argument) << scale;
        EXPECT_THROW(static_cast<void>(inverse(scaled(dependent_rows, scale))), std::invalid_argument) << scale;
    }
    EXPECT_THROW(static_cast<void>(inverse(SquareMatrix<2>{})), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(inverse(SquareMatrix<3>{})), std::invalid_argument);
}

TEST(AffineTest, ReversesMillimetresToKilometres) {
    const Affine<Space, OtherSpace> to_kilometres{SquareMatrix<3>{1e-6, 0.0, 0.0, 0.0, 1e-6, 0.0, 0.0, 0.0, 1e-6},
                                                  Vector<OtherSpace>{1.0, 2.0, 3.0}};
    const auto both_ways = to_bidirectional(to_kilometres);
    const Point<Space> millimetres{4e6, 5e6, 6e6};
    EXPECT_THAT(both_ways(both_ways(millimetres)), coordinates_near(millimetres, 1e-6));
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

TEST(ProjectiveTest, MapsALineWhoseClosestPointProjectsToInfinity) {
    const PerspectiveProjection<Space, Plane> projection{200, 200, 100, 60};
    const auto line = line_through(Point<Space>{1, 0, 5}, Point<Space>{1, 0, 10});

    EXPECT_EQ(to_projective(projection)(line), projection(line));
}

TEST(ProjectiveTest, PreservesTheDirectionOfALineCrossingTheCameraPlane) {
    const PerspectiveProjection<Space, Plane> projection{200, 200, 100, 60};
    const auto line = line_through(Point<Space>{1, 0, -0.5}, dir_of(Vector<Space>{0.2, 0.1, 1}));

    EXPECT_EQ(to_projective(projection)(line), projection(line));
}

TEST(ProjectiveTest, MapsLinesThroughAComposedCameraPose) {
    const PerspectiveProjection<OtherSpace, Plane> projection{200, 200, 100, 60};
    const Rigid<Space, OtherSpace> pose{identity_matrix<3>(), Point<OtherSpace>{1, 0, 0}};
    const auto line = line_through(Point<Space>{0, 0, 5}, Point<Space>{0, 0, 10});

    EXPECT_EQ(line | (pose | projection), (line | pose) | projection);
}

TEST(ProjectiveTest, MapsLinesIndependentlyOfHomographyScale) {
    const PerspectiveProjection<Space, Plane> projection{200, 200, 100, 60};
    const auto matrix = to_projective(projection).to_matrix();
    const auto line = line_through(Point<Space>{1, 0, -0.5}, dir_of(Vector<Space>{0.2, 0.1, 1}));

    for (const Scalar scale : {1e-200, -1.0, 1e200}) {
        const Projective<Space, Plane> projective{scaled(matrix, scale)};
        EXPECT_EQ(projective(line), projection(line)) << scale;
    }
}

TEST(ProjectiveTest, RejectsLinesAtInfinity) {
    const auto projective = to_projective(PerspectiveProjection<Space, Plane>{200, 200, 100, 60});
    const auto line = line_through(Point<Space>{0, 1, 0}, Point<Space>{1, 1, 0});

    EXPECT_THROW(static_cast<void>(projective(line)), std::invalid_argument);
}

TEST(ProjectiveTest, RejectsLinesThatCollapseToAPoint) {
    const Projective<Plane, Plane> projective{Matrix<3, 3>{0, 0, 2, 0, 0, 3, 0, 0, 1}};
    const auto line = line_through(Point<Plane>{0, 1}, Point<Plane>{1, 1});

    EXPECT_THROW(static_cast<void>(projective(line)), std::invalid_argument);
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
    const auto rotation = make_rotation(EulerZYX<OtherSpace, OtherSpace>{Angle{}, Angle{}, Angle{}});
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

        EXPECT_THROW(static_cast<void>(projective(Point<Plane>{1.0, 2.0})), std::invalid_argument);
    }
}

TEST(NarrowingConversionTest, AcceptsTransformsThatSatisfyTheNarrowerInvariant) {
    const auto pose = sample_pose();
    const auto affine = to_affine(pose);

    const auto narrowed = as_rigid(affine);
    EXPECT_THAT(narrowed.origin_of_from_in_to(), coordinates_near(Point<OtherSpace>{1.0, 2.0, 3.0}, tolerance));

    const Translation<Space, OtherSpace> shift{Vector<OtherSpace>{5.0, 6.0, 7.0}};
    const auto only_translation = as_translation(to_rigid(shift));
    EXPECT_THAT(only_translation.translation(), coordinates_near(shift.translation(), tolerance));
    EXPECT_THAT(as_translation(to_affine(shift)).translation(), coordinates_near(shift.translation(), tolerance));

    const Rotation<Space, OtherSpace> rotation{rotation_z(from_degrees(90.0))};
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

    // A generous tolerance cannot store a matrix that breaks the invariant of the result.
    const Affine<Space, OtherSpace> almost_rigid{SquareMatrix<3>{1.0 + 1e-7, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0},
                                                 Vector<OtherSpace>{}};
    EXPECT_THROW(static_cast<void>(as_rigid(almost_rigid)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(as_rotation(almost_rigid, 1e-5)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(as_similarity(almost_rigid)), std::invalid_argument);
    // A translation stores no matrix, and the offset of a rotation is dropped, so the tolerance applies in full.
    EXPECT_THROW(static_cast<void>(as_translation(almost_rigid)), std::invalid_argument);
    EXPECT_NO_THROW(static_cast<void>(as_translation(almost_rigid, 1e-5)));
    const Rigid<Space, OtherSpace> nudged{rotation_x(0.3), Point<OtherSpace>{1e-6, 0, 0}};
    EXPECT_THROW(static_cast<void>(as_rotation(nudged)), std::invalid_argument);
    EXPECT_EQ(as_rotation(nudged, 1e-5).to_matrix(), nudged.rotation());
}

// Reflections are orthonormal, so only the sign of the determinant tells them apart from rotations.
TEST(NarrowingConversionTest, RejectsReflections) {
    const Affine<Plane, Plane> flipped_y{SquareMatrix<2>{1.0, 0.0, 0.0, -1.0}, Vector<Plane>{}};
    const Affine<Plane, Plane> swapped_xy{SquareMatrix<2>{0.0, 1.0, 1.0, 0.0}, Vector<Plane>{}};
    for (const auto& reflection : {flipped_y, swapped_xy}) {
        EXPECT_THROW(static_cast<void>(as_rigid(reflection)), std::invalid_argument);
        EXPECT_THROW(static_cast<void>(as_rotation(reflection)), std::invalid_argument);
    }

    const SquareMatrix<3> flip_z{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -1.0};
    const SquareMatrix<3> flip_all{-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0};
    const SquareMatrix<3> swap_xy{0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    const auto turn = rotation_x(from_degrees(35)) * rotation_z(from_degrees(110));
    for (const auto& matrix : {flip_z, flip_all, swap_xy, turn * flip_z}) {
        const Affine<Space, OtherSpace> reflection{matrix, Vector<OtherSpace>{}};
        EXPECT_THROW(static_cast<void>(as_rigid(reflection)), std::invalid_argument);
        EXPECT_THROW(static_cast<void>(as_rotation(reflection)), std::invalid_argument);
    }
}

// Negative or zero entries on the diagonal do not make a rotation a reflection.
TEST(NarrowingConversionTest, AcceptsRotationsWithNegativeOrZeroDiagonalEntries) {
    const SquareMatrix<3> half_turn{-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0};
    const SquareMatrix<3> cycle_axes{0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    const auto turn = rotation_x(from_degrees(35)) * rotation_z(from_degrees(110));
    for (const auto& matrix : {half_turn, cycle_axes, turn}) {
        const Affine<Space, OtherSpace> rotation{matrix, Vector<OtherSpace>{}};
        EXPECT_THAT(as_rotation(rotation).to_matrix(), matrix_near(matrix, tolerance));
    }
    const Affine<Plane, Plane> quarter_turn{SquareMatrix<2>{0.0, -1.0, 1.0, 0.0}, Vector<Plane>{}};
    EXPECT_NO_THROW(static_cast<void>(as_rigid(quarter_turn)));
}

TEST(PerspectiveProjectionTest, TransformsTheViewingLineToWorldCoordinates) {
    const PerspectiveProjection<Space, Plane> project{200, 200, 100, 60};
    const Point<Space> a{2, -2, 10};
    const Point<Space> b{4, -4, 20};
    const auto sightline = line_through_origin(a | project | inverse(project));
    EXPECT_EQ(sightline, line_through(Point<Space>{}, b));

    const Rigid<Space, OtherSpace> pose{rotation_y(from_degrees(30)), Point<OtherSpace>{3, 1, 2}};
    const auto world_line = sightline | pose;
    EXPECT_EQ(world_line, line_through(pose(Point<Space>{}), pose(a)));
    EXPECT_EQ(world_line, line_through(pose(a), pose(b)));
}

}  // namespace
