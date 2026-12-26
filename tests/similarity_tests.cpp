#include <gtest/gtest.h>

#include <concepts>
#include <limits>
#include <stdexcept>

#include "spatia/spatia.hpp"
#include "spatia/testing/matchers.hpp"

// Scaling, Reflection, Similarity and BiProjective.

namespace {

using namespace spatia;

constexpr double tolerance = 1e-9;

struct A2 {
    static constexpr std::size_t dimension = 2;
};
struct B2 {
    static constexpr std::size_t dimension = 2;
};
struct C2 {
    static constexpr std::size_t dimension = 2;
};
struct A3 {
    static constexpr std::size_t dimension = 3;
};
struct B3 {
    static constexpr std::size_t dimension = 3;
};
struct C3 {
    static constexpr std::size_t dimension = 3;
};

template <class S>
Point<S> sample_point() {
    if constexpr (dimension_v<S> == 2) {
        return Point<S>{3.0, -1.5};
    } else {
        return Point<S>{3.0, -1.5, 0.5};
    }
}

template <class S>
Dir<S> sample_dir() {
    if constexpr (dimension_v<S> == 2) {
        return dir_of(Vector<S>{2.0, 1.0});
    } else {
        return dir_of(Vector<S>{2.0, 1.0, -3.0});
    }
}

template <class S>
void expect_same(const Dir<S>& actual, const Dir<S>& expected) {
    EXPECT_THAT(to_vector(actual), coordinates_near(to_vector(expected), tolerance));
}

template <class S>
void expect_same(const Line<S>& actual, const Line<S>& expected) {
    expect_same(dir_of(actual), dir_of(expected));
    EXPECT_THAT(closest_point_to_origin(actual), coordinates_near(closest_point_to_origin(expected), tolerance));
}

template <class S>
void expect_same(const Plane<S>& actual, const Plane<S>& expected) {
    expect_same(actual.normal(), expected.normal());
    EXPECT_NEAR(actual.offset(), expected.offset(), tolerance);
}

// Two maps of the same frames agree on every kind of object they accept.
template <class From, class To>
void expect_same_map(const auto& actual, const auto& expected) {
    const auto point = sample_point<From>();
    const auto direction = sample_dir<From>();
    EXPECT_THAT(actual(point), coordinates_near(expected(point), tolerance));
    EXPECT_THAT(actual(direction * 2.5), coordinates_near(expected(direction * 2.5), tolerance));
    expect_same(actual(direction), expected(direction));
    expect_same(actual(line_through(point, direction)), expected(line_through(point, direction)));
    if constexpr (dimension_v<From> == 3) {
        expect_same(actual(plane_through(point, direction)), expected(plane_through(point, direction)));
    }
}

// The forward map, its inverse and both halves of the bidirectional map agree with the affine equivalent.
template <class From, class To>
void expect_matches_affine(const auto& transform, const Affine<From, To>& affine) {
    expect_same_map<From, To>(transform, affine);
    expect_same_map<From, To>(to_affine(transform), affine);
    expect_same_map<To, From>(inverse(transform), inverse(affine));

    const auto both_ways = to_bidirectional(transform);
    expect_same_map<From, To>(both_ways, affine);
    expect_same_map<To, From>(both_ways, inverse(affine));
    expect_same_map<To, From>(inverse(both_ways), inverse(affine));

    const auto point = sample_point<From>();
    EXPECT_THAT(both_ways(both_ways(point)), coordinates_near(point, tolerance));
    EXPECT_THAT(to_projective(transform)(point), coordinates_near(affine(point), tolerance));

    const auto graph = combine(both_ways);
    EXPECT_THAT(graph.template to<Point<To>>(point), coordinates_near(affine(point), tolerance));
    EXPECT_THAT(graph.template to<Point<From>>(affine(point)), coordinates_near(point, tolerance));
}

Similarity<A3, B3> sample_similarity() {
    return make_similarity(Point<B3>{1.0, 2.0, 3.0},
                           EulerZYX<A3, B3>{from_degrees(30.0), from_degrees(-20.0), from_degrees(50.0)}, 2.5);
}

TEST(ScalingTest, MatchesAffine) {
    expect_matches_affine(make_scaling<A2, B2>(2.5),
                          make_affine<A2>(Point<B2>{0.0, 0.0}, Matrix<2, 2>{2.5, 0.0, 0.0, 2.5}));
    expect_matches_affine(make_scaling<A3, B3>(0.25),
                          make_affine<A3>(Point<B3>{0.0, 0.0, 0.0}, Matrix<3, 3>{0.25, 0, 0, 0, 0.25, 0, 0, 0, 0.25}));
}

TEST(ScalingTest, RejectsFactorsThatAreNotPositiveAndFinite) {
    using Limits = std::numeric_limits<double>;
    for (const double factor : {0.0, -0.0, -2.0, Limits::infinity(), Limits::quiet_NaN()}) {
        EXPECT_THROW((make_scaling<A2, B2>(factor)), std::invalid_argument) << factor;
        EXPECT_THROW((to_bidirectional(make_scaling<A2, B2>(factor))), std::invalid_argument) << factor;
        EXPECT_THROW((make_similarity<A2>(Point<B2>{}, Angle{}, factor)), std::invalid_argument) << factor;
    }
    EXPECT_THROW(static_cast<void>(inverse(make_scaling<A2, B2>(Limits::denorm_min()))), std::invalid_argument);
}

TEST(ScalingTest, WorksInConstantExpressions) {
    constexpr auto scaling = make_scaling<A2, B2>(2.0);
    static_assert(scaling(Point<A2>{1.0, 3.0}) == Point<B2>{2.0, 6.0});
    static_assert(inverse(scaling).factor() == 0.5);
    constexpr Similarity<A2, B2> similarity = to_similarity(scaling);
    static_assert(similarity.scale() == 2.0 && !similarity.reverses_orientation());
}

TEST(AxisScalingTest, ScalesNormalsByTheReciprocalFactors) {
    const auto scaling = make_axis_scaling<A3, B3>(Vec<3>{2.0, 4.0, 1.0});
    static_assert(std::same_as<decltype(scaling), const Affine<A3, B3>>);
    EXPECT_THAT(scaling(Point<A3>{1.0, 1.0, 1.0}), coordinates_near(Point<B3>{2.0, 4.0, 1.0}, tolerance));
    expect_same(scaling(dir_of(Vector<A3>{1.0, 1.0, 0.0})), dir_of(Vector<B3>{1.0, 2.0, 0.0}));

    // x + y = 1 becomes x/2 + y/4 = 1.
    const auto plane = scaling(plane_through(Point<A3>{1.0, 0.0, 0.0}, dir_of(Vector<A3>{1.0, 1.0, 0.0})));
    expect_same(plane, plane_through(Point<B3>{2.0, 0.0, 0.0}, dir_of(Vector<B3>{2.0, 1.0, 0.0})));
    EXPECT_THAT(inverse(scaling)(scaling(sample_point<A3>())), coordinates_near(sample_point<A3>(), tolerance));
}

TEST(AxisScalingTest, NegativeFactorReversesAnAxis) {
    const auto flip = make_axis_scaling<A2, B2>(Vec<2>{1.0, -1.0});
    expect_same_map<A2, B2>(flip, make_reflection<A2>(line_through(Point<B2>{0.0, 0.0}, dir_of(Vector<B2>{1.0, 0.0}))));
}

TEST(AxisScalingTest, ZeroFactorFlattensAndHasNoInverse) {
    const auto flatten = make_axis_scaling<A3, B3>(Vec<3>{1.0, 1.0, 0.0});
    EXPECT_THAT(flatten(Point<A3>{1.0, 2.0, 3.0}), coordinates_near(Point<B3>{1.0, 2.0, 0.0}, tolerance));
    EXPECT_THAT(flatten(Vector<A3>{0.0, 0.0, 3.0}), coordinates_near(Vector<B3>{0.0, 0.0, 0.0}, tolerance));
    expect_same(flatten(dir_of(Vector<A3>{1.0, 0.0, 1.0})), dir_of(Vector<B3>{1.0, 0.0, 0.0}));

    const auto collapsing = dir_of(Vector<A3>{0.0, 0.0, 1.0});
    EXPECT_THROW(static_cast<void>(flatten(collapsing)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(flatten(line_through(Point<A3>{1.0, 0.0, 0.0}, collapsing))), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(flatten(xy_plane<A3>(1.0))), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(inverse(flatten)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(to_bidirectional(flatten)), std::invalid_argument);
}

TEST(ReflectionTest, ReflectsAcrossALineThatMissesTheOrigin) {
    // Across x = 2
    const auto mirror = line_through(Point<B2>{2.0, 0.0}, dir_of(Vector<B2>{0.0, 1.0}));
    const auto reflection = make_reflection<A2>(mirror);
    static_assert(std::same_as<decltype(reflection), const Reflection<A2, B2>>);
    EXPECT_THAT(reflection(Point<A2>{5.0, 7.0}), coordinates_near(Point<B2>{-1.0, 7.0}, tolerance));
    EXPECT_THAT(reflection(Point<A2>{2.0, 3.0}), coordinates_near(Point<B2>{2.0, 3.0}, tolerance));
    EXPECT_THAT(reflection(Vector<A2>{5.0, 7.0}), coordinates_near(Vector<B2>{-5.0, 7.0}, tolerance));
    expect_matches_affine(reflection, make_affine<A2>(Point<B2>{4.0, 0.0}, Matrix<2, 2>{-1.0, 0.0, 0.0, 1.0}));
}

TEST(ReflectionTest, ReflectsAcrossAPlaneThatMissesTheOrigin) {
    // Across x + y = 2, which exchanges x and y up to sign.
    const auto mirror = plane_through(Point<B3>{2.0, 0.0, 0.0}, dir_of(Vector<B3>{1.0, 1.0, 0.0}));
    const auto reflection = make_reflection<A3>(mirror);
    expect_matches_affine(reflection,
                          make_affine<A3>(Point<B3>{2.0, 2.0, 0.0}, Matrix<3, 3>{0, -1, 0, -1, 0, 0, 0, 0, 1}));
}

TEST(ReflectionTest, IgnoresTheOrientationOfTheMirror) {
    const auto normal = dir_of(Vector<B3>{1.0, 2.0, 3.0});
    const Point<B3> on_mirror{1.0, 1.0, 1.0};
    expect_same_map<A3, B3>(make_reflection<A3>(plane_through(on_mirror, normal)),
                            make_reflection<A3>(plane_through(on_mirror, reversed(normal))));
}

TEST(ReflectionTest, TwoReflectionsGiveARigidMotion) {
    const auto first = make_reflection<A2>(line_through(Point<B2>{1.0, 0.0}, dir_of(Vector<B2>{0.0, 1.0})));
    const auto parallel = make_reflection<B2>(line_through(Point<C2>{3.0, 0.0}, dir_of(Vector<C2>{0.0, 1.0})));
    const Rigid<A2, C2> shift = first | parallel;
    // Parallel mirrors translate by twice their distance.
    EXPECT_THAT(as_translation(shift).translation(), coordinates_near(Vector<C2>{4.0, 0.0}, tolerance));

    const auto diagonal = make_reflection<B2>(line_through(Point<C2>{1.0, 0.0}, dir_of(Vector<C2>{1.0, 1.0})));
    const BiRigid<A2, C2> turn = to_bidirectional(diagonal) * to_bidirectional(first);
    // Mirrors at 45 degrees give a quarter turn about their intersection.
    EXPECT_THAT(turn(Point<A2>{1.0, 0.0}), coordinates_near(Point<C2>{1.0, 0.0}, tolerance));
    EXPECT_THAT(turn(Vector<A2>{1.0, 0.0}), coordinates_near(Vector<C2>{0.0, -1.0}, tolerance));
}

TEST(SimilarityTest, MatchesAffine) {
    // A quarter turn, twice the units and an offset
    expect_matches_affine(make_similarity<A2>(Point<B2>{10.0, 20.0}, from_degrees(90.0), 2.0),
                          make_affine<A2>(Point<B2>{10.0, 20.0}, Matrix<2, 2>{0.0, -2.0, 2.0, 0.0}));

    const auto similarity = sample_similarity();
    const auto rotation = make_rotation(EulerZYX<A3, B3>{from_degrees(30.0), from_degrees(-20.0), from_degrees(50.0)});
    Matrix<3, 3> linear = rotation.to_matrix();
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            linear(row, column) *= 2.5;
        }
    }
    const auto affine = make_affine<A3>(Point<B3>{1.0, 2.0, 3.0}, linear);
    expect_matches_affine(similarity, affine);
    expect_same_map<A3, B3>(make_similarity<A3>(Point<B3>{1.0, 2.0, 3.0}, to_quaternion(rotation), 2.5), affine);
}

TEST(SimilarityTest, KeepsAReflection) {
    const auto mirror = make_reflection<A3>(plane_through(Point<B3>{0.0, 0.0, 2.0}, sample_dir<B3>()));
    const auto scaling = make_scaling<B3, C3>(3.0);
    const Similarity<A3, C3> product = mirror | scaling;
    EXPECT_TRUE(product.reverses_orientation());
    EXPECT_FALSE(sample_similarity().reverses_orientation());
    expect_matches_affine(product, to_affine(scaling) * to_affine(mirror));
}

TEST(SimilarityTest, NarrowsOnlyCompatibleMaps) {
    const auto similarity = sample_similarity();
    const auto restored = as_similarity(to_affine(similarity));
    EXPECT_NEAR(restored.scale(), similarity.scale(), tolerance);
    EXPECT_THAT(restored.orthogonal(), matrix_near(similarity.orthogonal(), tolerance));

    // The tolerance is relative to the scale.
    const auto tiny = make_affine<A3>(Point<B3>{}, Matrix<3, 3>{1e-12, 0, 0, 0, 1e-12, 0, 0, 0, 2e-12});
    EXPECT_THROW(static_cast<void>(as_similarity(tiny)), std::invalid_argument);
    EXPECT_DOUBLE_EQ(as_similarity(to_affine(make_scaling<A3, B3>(1e-12))).scale(), 1e-12);

    const auto axis_scaling = make_axis_scaling<A3, B3>(Vec<3>{1.0, 2.0, 1.0});
    EXPECT_THROW(static_cast<void>(as_similarity(axis_scaling)), std::invalid_argument);
    const auto zero = make_axis_scaling<A3, B3>(Vec<3>{0.0, 0.0, 0.0});
    EXPECT_THROW(static_cast<void>(as_similarity(zero)), std::invalid_argument);

    const auto pose = make_rigid<A2>(Point<B2>{1.0, 2.0}, from_degrees(30.0));
    expect_same_map<A2, B2>(as_rigid(to_similarity(pose)), pose);
    EXPECT_THROW(static_cast<void>(as_rigid(similarity)), std::invalid_argument);
    const auto mirror = make_reflection<A3>(xy_plane<B3>());
    EXPECT_THROW(static_cast<void>(as_rigid(to_similarity(mirror))), std::invalid_argument);
}

// Checks the result types of the product and its bidirectional version, and that they apply `ab` before `bc`.
template <class Expected, class BiExpected>
void expect_product(const auto& ab, const auto& bc) {
    const auto ac = bc * ab;
    static_assert(std::same_as<decltype(ac), const Expected>);
    static_assert(std::same_as<decltype(ab | bc), Expected>);
    const auto bi_ac = to_bidirectional(bc) * to_bidirectional(ab);
    static_assert(std::same_as<decltype(bi_ac), const BiExpected>);

    const auto point = sample_point<A2>();
    EXPECT_THAT(ac(point), coordinates_near(bc(ab(point)), tolerance));
    EXPECT_THAT(bi_ac(point), coordinates_near(bc(ab(point)), tolerance));
    EXPECT_THAT(bi_ac(bi_ac(point)), coordinates_near(point, tolerance));
    const auto line = line_through(point, sample_dir<A2>());
    expect_same(ac(line), bc(ab(line)));
}

template <class S, class D>
auto reflection() {
    return make_reflection<S>(line_through(Point<D>{1.0, 2.0}, dir_of(Vector<D>{1.0, 3.0})));
}
template <class S, class D>
auto rotation() {
    return make_rotation<S, D>(from_degrees(25.0));
}
template <class S, class D>
auto translation() {
    return make_translation<S>(Point<D>{4.0, -2.0});
}
template <class S, class D>
auto rigid() {
    return make_rigid<S>(Point<D>{4.0, -2.0}, from_degrees(25.0));
}
template <class S, class D>
auto similarity() {
    return make_similarity<S>(Point<D>{4.0, -2.0}, from_degrees(25.0), 3.0);
}
template <class S, class D>
auto affine() {
    return make_affine<S>(Point<D>{1.0, 1.0}, Matrix<2, 2>{1.0, 2.0, 0.0, 3.0});
}
template <class S, class D>
auto projective() {
    return make_projective<S, D>(Matrix<3, 3>{1.0, 0.2, 3.0, 0.0, 2.0, 1.0, 0.01, 0.02, 1.0});
}

TEST(CompositionTest, KeepsTheMostSpecificType) {
    const auto scale_ab = make_scaling<A2, B2>(2.0);
    const auto scale_bc = make_scaling<B2, C2>(3.0);
    using S = Similarity<A2, C2>;
    using BiS = BiSimilarity<A2, C2>;
    using Aff = Affine<A2, C2>;
    using BiAff = BiAffine<A2, C2>;
    using P = Projective<A2, C2>;
    using BiP = BiProjective<A2, C2>;

    expect_product<Scaling<A2, C2>, BiScaling<A2, C2>>(scale_ab, scale_bc);
    expect_product<Rigid<A2, C2>, BiRigid<A2, C2>>(reflection<A2, B2>(), reflection<B2, C2>());
    expect_product<S, BiS>(similarity<A2, B2>(), similarity<B2, C2>());

    const auto with_every_kind = [](const auto& ab, const auto& bc) {
        expect_product<S, BiS>(ab, rotation<B2, C2>());
        expect_product<S, BiS>(rotation<A2, B2>(), bc);
        expect_product<S, BiS>(ab, translation<B2, C2>());
        expect_product<S, BiS>(translation<A2, B2>(), bc);
        expect_product<S, BiS>(ab, rigid<B2, C2>());
        expect_product<S, BiS>(rigid<A2, B2>(), bc);
        expect_product<Aff, BiAff>(ab, affine<B2, C2>());
        expect_product<Aff, BiAff>(affine<A2, B2>(), bc);
        expect_product<P, BiP>(ab, projective<B2, C2>());
        expect_product<P, BiP>(projective<A2, B2>(), bc);
    };
    with_every_kind(scale_ab, scale_bc);
    with_every_kind(reflection<A2, B2>(), reflection<B2, C2>());
    with_every_kind(similarity<A2, B2>(), similarity<B2, C2>());

    expect_product<S, BiS>(scale_ab, reflection<B2, C2>());
    expect_product<S, BiS>(reflection<A2, B2>(), scale_bc);
    expect_product<S, BiS>(scale_ab, similarity<B2, C2>());
    expect_product<S, BiS>(similarity<A2, B2>(), reflection<B2, C2>());
}

TEST(CompositionTest, ProjectiveProductsWithExistingKindsGainAReverse) {
    using P = Projective<A2, C2>;
    using BiP = BiProjective<A2, C2>;
    expect_product<P, BiP>(projective<A2, B2>(), projective<B2, C2>());
    expect_product<P, BiP>(projective<A2, B2>(), rotation<B2, C2>());
    expect_product<P, BiP>(translation<A2, B2>(), projective<B2, C2>());
    expect_product<P, BiP>(projective<A2, B2>(), rigid<B2, C2>());
    expect_product<P, BiP>(affine<A2, B2>(), projective<B2, C2>());
}

TEST(CompositionTest, ScalesTheInputAndOutputOfAPerspectiveProjection) {
    const auto lens = make_perspective_projection<B3, A2>(100.0, 100.0, 320.0, 240.0);
    const Projective<A3, A2> from_other_units = make_scaling<A3, B3>(0.001) | lens;
    EXPECT_THAT(from_other_units(Point<A3>{2000.0, 1000.0, 5000.0}),
                coordinates_near(Point<A2>{360.0, 260.0}, tolerance));
    const Projective<B3, B2> thumbnail = lens | make_scaling<A2, B2>(0.5);
    EXPECT_THAT(thumbnail(Point<B3>{2.0, 1.0, 5.0}), coordinates_near(Point<B2>{180.0, 130.0}, tolerance));
}

template <class Second, class First>
concept Multipliable = requires(const Second& second, const First& first) { second * first; };

template <class Transform, class Object>
concept Maps = requires(const Transform& transform, const Object& object) { transform(object); };

TEST(CompositionTest, RejectsMismatchedFrames) {
    static_assert(Multipliable<Scaling<B2, C2>, Reflection<A2, B2>>);
    static_assert(!Multipliable<Scaling<B2, C2>, Scaling<B2, C2>>);
    static_assert(!Multipliable<Scaling<A2, B2>, Rotation<B2, C2>>);
    static_assert(!Multipliable<Similarity<B2, C2>, Reflection<A2, C2>>);
    static_assert(!Multipliable<BiSimilarity<B2, C2>, BiReflection<A2, C2>>);
    static_assert(!Multipliable<BiProjective<B3, C3>, BiProjective<A3, C3>>);

    static_assert(!Maps<Scaling<A2, B2>, Point<B2>>);
    static_assert(!Maps<Reflection<A3, B3>, Plane<B3>>);
    static_assert(!Maps<BiSimilarity<A2, B2>, Point<C2>>);
    // A homography has no unique action on displacements.
    static_assert(Maps<BiProjective<A3, B3>, Plane<B3>>);
    static_assert(!Maps<BiProjective<A3, B3>, Vector<A3>>);
}

TEST(GraphTest, TraversesEveryKindBothWays) {
    const auto mirror = to_bidirectional(make_reflection<A3>(xy_plane<B3>(1.0)));
    const auto map = to_bidirectional(
        make_similarity<B3>(Point<C3>{5.0, 0.0, 0.0}, EulerZYX<B3, C3>{from_degrees(90.0), Angle{}, Angle{}}, 2.0));
    const auto graph = combine(mirror, map);

    const Point<A3> start{1.0, 2.0, 3.0};
    const auto end = graph.to<Point<C3>>(start);
    EXPECT_THAT(end, coordinates_near(Point<C3>{1.0, 2.0, -2.0}, tolerance));
    EXPECT_THAT(graph.to<Point<A3>>(end), coordinates_near(start, tolerance));

    const auto plane = plane_through(start, sample_dir<A3>());
    expect_same(graph.to<Plane<A3>>(graph.to<Plane<C3>>(plane)), plane);
}

// A perspective change of 3D coordinates with a nonconstant weight.
SquareMatrix<4> homography() {
    return SquareMatrix<4>{1.0, 0.2, 0.0, 1.0, 0.0, 2.0, 0.3, -1.0, 0.1, 0.0, 1.5, 2.0, 0.05, 0.1, 0.02, 1.0};
}

TEST(BiProjectiveTest, MapsBothWays) {
    const auto forward = make_projective<A3, B3>(homography());
    const auto both_ways = to_bidirectional(forward);
    static_assert(std::same_as<decltype(both_ways), const BiProjective<A3, B3>>);

    const auto point = sample_point<A3>();
    EXPECT_THAT(both_ways(point), coordinates_near(forward(point), tolerance));
    EXPECT_THAT(both_ways(both_ways(point)), coordinates_near(point, tolerance));
    EXPECT_THAT(inverse(both_ways)(forward(point)), coordinates_near(point, tolerance));

    const auto line = line_through(point, sample_dir<A3>());
    const Line<B3> image = both_ways(line);
    EXPECT_LT(distance(both_ways(image), line), tolerance);
    EXPECT_TRUE(are_parallel(both_ways(image), line));

    const auto plane = plane_through(point, sample_dir<A3>());
    const Plane<B3> image_plane = both_ways(plane);
    EXPECT_NEAR(dot(both_ways(point) - Point<B3>{}, to_vector(image_plane.normal())), image_plane.offset(), tolerance);
    expect_same(both_ways(image_plane), plane);

    const auto graph = combine(both_ways, to_bidirectional(make_scaling<B3, C3>(2.0)));
    EXPECT_THAT(graph.to<Point<A3>>(graph.to<Point<C3>>(point)), coordinates_near(point, tolerance));
}

TEST(BiProjectiveTest, RejectsSingularMatricesOfAnyScale) {
    const SquareMatrix<4> dependent{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 0.3, 0.1, 0.4, 0.1};
    for (const double scale : {1e-9, 1.0, 1e9}) {
        auto singular = dependent;
        auto regular = homography();
        for (std::size_t row = 0; row < 4; ++row) {
            for (std::size_t column = 0; column < 4; ++column) {
                singular(row, column) *= scale;
                regular(row, column) *= scale;
            }
        }
        EXPECT_THROW((to_bidirectional(make_projective<A3, B3>(singular))), std::invalid_argument) << scale;
        const auto both_ways = to_bidirectional(make_projective<A3, B3>(regular));
        EXPECT_THAT(both_ways(both_ways(sample_point<A3>())), coordinates_near(sample_point<A3>(), tolerance));
    }
    EXPECT_THROW((to_bidirectional(make_projective<A3, B3>(SquareMatrix<4>{}))), std::invalid_argument);
    EXPECT_THROW((to_bidirectional(make_projective<A2, B2>(SquareMatrix<3>{}))), std::invalid_argument);
}

TEST(BiProjectiveTest, AcceptsUnevenUnits) {
    // A tiny linear part next to a large offset is still invertible.
    const auto affine = make_affine<A3>(Point<B3>{1e9, 0.0, 0.0}, Matrix<3, 3>{1e-9, 0, 0, 0, 1e-9, 0, 0, 0, 1e-9});
    EXPECT_NO_THROW(static_cast<void>(to_bidirectional(to_projective(affine))));
}

template <class T>
concept Reversible = requires(const T& transform) { to_bidirectional(transform); };

TEST(BiProjectiveTest, ExcludesDimensionChangingMaps) {
    static_assert(Reversible<Projective<A3, B3>>);
    static_assert(!Reversible<Projective<A3, B2>>);
}

}  // namespace
