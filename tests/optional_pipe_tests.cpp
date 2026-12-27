#include <gtest/gtest.h>

#include <concepts>
#include <optional>
#include <stdexcept>
#include <utility>

#include "spatia/spatia.hpp"

namespace {

struct World : spatia::CoordinateSystem<World, 3> {};
struct Camera : spatia::CoordinateSystem<Camera, 3> {};
struct Image : spatia::CoordinateSystem<Image, 2> {};

// Found through the arguments, without a using directive.
TEST(OptionalPipeTest, ProjectsAnIntersection) {
    const auto world_to_camera = spatia::translation<World>(Camera::Point{0, 0, 5});
    const auto project = spatia::perspective_projection<Camera>(spatia::PerspectiveIntrinsics<Image>{
        .focal_length_x = 100, .focal_length_y = 100, .principal_point = Image::Point{320, 240}});
    const auto path = spatia::line_through(World::Point{0, 0, 3}, World::Point{1, 0, 2});

    const auto pixel = spatia::intersection(path, spatia::xy_plane<World>()) | world_to_camera | project;
    static_assert(std::same_as<decltype(pixel), const std::optional<Image::Point>>);
    ASSERT_TRUE(pixel);
    EXPECT_NEAR(pixel->x(), 380, 1e-10);
    EXPECT_NEAR(pixel->y(), 240, 1e-10);

    const auto parallel = spatia::line_through(World::Point{0, 0, 1}, World::Point{1, 0, 1});
    EXPECT_FALSE(spatia::intersection(parallel, spatia::xy_plane<World>()) | world_to_camera | project);
}

using namespace spatia;

struct A : CoordinateSystem<A, 2> {};
struct B : CoordinateSystem<B, 2> {};
struct C : CoordinateSystem<C, 2> {};

template <class L, class R>
concept Pipes = requires(L&& l, R&& r) { std::forward<L>(l) | std::forward<R>(r); };

constexpr std::optional<A::Point> at(Scalar x, Scalar y) { return A::Point{x, y}; }

const auto a_to_b = translation<A>(B::Point{1, 0});
const auto b_to_c = translation<B>(C::Point{2, 0});

TEST(OptionalPipeTest, SkipsStagesForAnEmptyInput) {
    int calls = 0;
    const auto count = [&](A::Point p) {
        ++calls;
        return p;
    };
    const std::optional<A::Point> empty;
    const auto result = empty | count | Transform{count} | a_to_b;
    static_assert(std::same_as<decltype(result), const std::optional<B::Point>>);
    EXPECT_FALSE(result);
    EXPECT_EQ(calls, 0);
    EXPECT_EQ(at(3, 5) | count | Transform{count} | a_to_b, (B::Point{4, 5}));
    EXPECT_EQ(calls, 2);
}

TEST(OptionalPipeTest, FlattensOptionalStagesAndStopsAtTheFirstEmptyResult) {
    int calls = 0;
    const auto positive = [](const A::Point& p) { return p.x() > 0 ? std::optional{p} : std::nullopt; };
    const auto count = [&](const A::Point& p) {
        ++calls;
        return p;
    };
    const auto run = [&](std::optional<A::Point> p) { return p | positive | count | a_to_b; };
    static_assert(std::same_as<decltype(run(std::nullopt)), std::optional<B::Point>>);
    static_assert(std::same_as<decltype(std::optional<A::Point>{} | positive), std::optional<A::Point>>);
    EXPECT_EQ(run(A::Point{3, 5}), (B::Point{4, 5}));
    EXPECT_EQ(calls, 1);
    EXPECT_FALSE(run(A::Point{-3, 5}));
    EXPECT_EQ(calls, 1);

    // A plain value enters the same pipeline through a stage returning an optional.
    EXPECT_EQ((A::Point{3, 5} | positive | a_to_b), (B::Point{4, 5}));
}

TEST(OptionalPipeTest, CopiesReferencesAndForwardsTheContainedValue) {
    const std::optional<A::Point> source{A::Point{3, 5}};
    const auto same = source | [](const A::Point& p) -> const A::Point& { return p; };
    static_assert(std::same_as<decltype(same), const std::optional<A::Point>>);
    EXPECT_EQ(same, source);

    struct Category {
        int operator()(const A::Point&) const { return 1; }
        int operator()(A::Point&&) const { return 2; }
    };
    EXPECT_EQ(source | Category{}, 1);
    EXPECT_EQ(at(3, 5) | Category{}, 2);
}

TEST(OptionalPipeTest, PassesTheOptionalToATransformThatAcceptsIt) {
    const auto or_origin = Transform{[](const std::optional<A::Point>& p) { return p.value_or(A::Point{}); }};
    const auto result = std::optional<A::Point>{} | or_origin;
    static_assert(std::same_as<decltype(result), const A::Point>);
    EXPECT_EQ(result, A::Point{});
}

TEST(OptionalPipeTest, PropagatesExceptions) {
    const auto project = perspective_projection<Camera>(PerspectiveIntrinsics<Image>{
        .focal_length_x = 100, .focal_length_y = 100, .principal_point = Point<Image>{320, 240}});
    const std::optional<Camera::Point> on_image_plane{Camera::Point{1, 1, 0}};
    EXPECT_THROW(static_cast<void>(on_image_plane | project), std::invalid_argument);
    EXPECT_FALSE(std::optional<Camera::Point>{} | project);
}

TEST(OptionalPipeTest, SelectsGraphDestinations) {
    const auto graph = combine(a_to_b, b_to_c);
    const std::optional<A::Point> present{A::Point{3, 5}};
    const std::optional<A::Point> empty;

    const auto c = present | graph | to<C::Point>;
    static_assert(std::same_as<decltype(c), const std::optional<C::Point>>);
    EXPECT_EQ(c, (C::Point{6, 5}));
    EXPECT_FALSE(empty | graph | to<C::Point>);

    const auto pending = present | combine(a_to_b, b_to_c);  // Owns the temporary graph.
    EXPECT_EQ(pending | to<B::Point>, (B::Point{4, 5}));
    const std::optional<C::Point> converted = pending;
    EXPECT_EQ(converted, (C::Point{6, 5}));
    const std::optional<C::Point> still_empty = empty | graph;
    EXPECT_FALSE(still_empty);
}

TEST(OptionalPipeTest, ConvertsImmediatelyForASingleGraphDestination) {
    const auto convert = [](const A::Point& p) { return B::Point{p.x() + 1, p.y()}; };
    const auto graph = combine(convert);
    const auto b = at(3, 5) | graph | b_to_c;
    static_assert(std::same_as<decltype(b), const std::optional<C::Point>>);
    EXPECT_EQ(b, (C::Point{6, 5}));
    EXPECT_FALSE(std::optional<A::Point>{} | graph);
}

TEST(OptionalPipeTest, FlattensOptionalGraphEdges) {
    const auto positive = [](const A::Point& p) {
        return p.x() > 0 ? std::optional{B::Point{p.x(), p.y()}} : std::nullopt;
    };
    const auto single = combine(positive);
    static_assert(std::same_as<decltype(std::optional<A::Point>{} | single), std::optional<B::Point>>);
    EXPECT_EQ(at(3, 5) | single, (B::Point{3, 5}));
    EXPECT_FALSE(at(-3, 5) | single);

    const auto several = combine(positive, [](const A::Point& p) { return C::Point{p.x(), p.y()}; });
    const auto selected = at(3, 5) | several | to<std::optional<B::Point>>;
    static_assert(std::same_as<decltype(selected), const std::optional<B::Point>>);
    EXPECT_EQ(selected, (B::Point{3, 5}));
}

TEST(OptionalPipeTest, PrefersAGraphConversionFromTheOptional) {
    const auto graph = combine([](const std::optional<A::Point>& p) { return p ? 1 : 0; },
                               [](const A::Point& p) { return B::Point{p.x(), p.y()}; });
    const auto result = std::optional<A::Point>{} | graph;
    static_assert(std::same_as<decltype(result), const int>);
    EXPECT_EQ(result, 0);
}

using AToB = Translation<A, B>;
using Graph = decltype(combine(a_to_b, b_to_c));
using PendingA = decltype(std::declval<const std::optional<A::Point>&>() | std::declval<const Graph&>());

// Frames are checked as for a plain value.
static_assert(Pipes<std::optional<A::Point>, AToB>);
static_assert(!Pipes<std::optional<B::Point>, AToB>);
static_assert(!Pipes<std::optional<B::Point>, decltype([](A::Point p) { return p; })>);
static_assert(!Pipes<std::optional<C::Point>, const Graph&>);
static_assert(Pipes<PendingA, Tag<C::Point>>);
static_assert(!Pipes<PendingA, Tag<World::Point>>);
static_assert(!std::convertible_to<PendingA, std::optional<World::Point>>);

// Plain callables still need a spatia value, and unrelated optionals gain no operator.
static_assert(!Pipes<std::optional<int>, decltype([](int i) { return i; })>);
static_assert(!Pipes<std::optional<int>, int>);
static_assert(!Pipes<std::optional<A::Point>, decltype([](A::Point) {})>);
static_assert(!Pipes<std::nullopt_t, AToB>);

// Pipelines stay usable in constant expressions.
static_assert((std::optional{3} | Transform{[](int i) { return i + 1; }}) == 4);
static_assert(!(std::optional<int>{} | Transform{[](int i) { return i + 1; }}));

}  // namespace
