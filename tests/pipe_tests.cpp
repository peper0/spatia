#include <gtest/gtest.h>

#include "spatia/spatia.hpp"

namespace {

struct A : spatia::CoordinateSystem<A, 2> {};
struct B : spatia::CoordinateSystem<B, 2> {};
struct C : spatia::CoordinateSystem<C, 2> {};

constexpr B::Point convert(const A::Point& p) noexcept { return B::Point{p.x() + 1, p.y()}; }

TEST(PipeTest, AdaptsFunctionsAndCapturingLambdasWithoutUsingNamespace) {
    const auto ab = spatia::Transform{convert};
    const auto bc = spatia::Transform{[scale = 2](B::Point p) { return C::Point{scale * p.x(), p.y()}; }};
    const A::Point p{3, 5};
    EXPECT_EQ((p | ab | bc).x(), 8);
    EXPECT_EQ((ab | bc)(p).x(), 8);
    EXPECT_EQ((bc * ab)(p).x(), 8);
    EXPECT_EQ(spatia::combine(ab, bc).to<C::Point>(p).x(), 8);
    EXPECT_EQ((p | convert).x(), 4);
}

using namespace spatia;

template <class L, class R>
concept Pipes = requires(L l, R r) { l | r; };

template <class L, class R>
concept Multiplies = requires(L l, R r) { l * r; };

struct Number {
    Number operator*(Number) const;
};

constexpr auto square = [](int i) { return i * i; };
constexpr auto increment = [](int i) { return i + 1; };
constexpr auto ab = Transform{convert};
constexpr auto bc = [](B::Point p) { return C::Point{p.x(), p.y()}; };

static_assert(!Pipes<Number, Number>);
static_assert(!Pipes<int, decltype(square)>);
static_assert(!Pipes<decltype(square), decltype(increment)>);
static_assert(!Multiplies<decltype(increment), decltype(square)>);
static_assert((Transform{square} | increment)(3) == 10);
static_assert((increment | Transform{square})(3) == 16);
static_assert(!Pipes<B::Point, decltype(ab)>);
static_assert(!Pipes<A::Point, decltype(bc)>);
static_assert(!Pipes<decltype(bc), decltype(ab)>);
static_assert(!Multiplies<decltype(ab), decltype(bc)>);
static_assert(!Pipes<Translation<B, C>, Translation<A, B>>);
static_assert(!Pipes<decltype(ab), decltype([]() {})>);
static_assert(!Pipes<decltype(ab), decltype([](B::Point, int) {})>);

TEST(PipeTest, ComposesNativeTransformsAndMatchingCallableEdges) {
    const auto first = make_translation<A>(B::Point{1, 0});
    const auto second = make_translation<B>(C::Point{2, 0});
    const A::Point p{3, 5};
    static_assert(std::same_as<decltype(first | second), Translation<A, C>>);
    EXPECT_EQ((first | second)(p).x(), 6);
    EXPECT_EQ((first | bc)(p).x(), 4);
    EXPECT_EQ((convert | second)(p).x(), 6);
    EXPECT_EQ((ab | second)(p).x(), 6);
    EXPECT_EQ((p | first | second).x(), 6);
    EXPECT_EQ((p | [](const auto& value) { return value.x(); }), 3);
}

template <class F, class B>
concept CanReverse = requires(F f, B b) { Transform{f, b}; };
template <class F, class B>
concept CanDispatch = requires(F f, B b) { BiTransform{f, b}; };
template <class T>
concept CanInvert = requires(const T& t) { inverse(t); };

static_assert(!CanInvert<decltype(ab)>);
static_assert(!CanReverse<decltype(ab), decltype(bc)>);
static_assert(!CanDispatch<decltype(ab), decltype(bc)>);
static_assert(!CanDispatch<decltype(square), decltype(increment)>);

TEST(PipeTest, ReversesOnlyWhenRequested) {
    const auto back = [dx = 1](B::Point p) { return A::Point{p.x() - dx, p.y()}; };
    const auto map = Transform{convert, back};
    static_assert(!Pipes<B::Point, decltype(map)>);
    static_assert(SingleConversionTransform<decltype(map)>);
    const A::Point p{3, 5};
    EXPECT_EQ((p | map | inverse(map)), p);
    EXPECT_EQ((p | inverse(inverse(map)) | bc).x(), 4);
    EXPECT_EQ((map | bc)(p).x(), 4);

    EXPECT_EQ((p | map | spatia::to_bidirectional(map)), p);
    const auto both = BiTransform{convert, back};
    EXPECT_EQ((p | both | both), p);
    const auto graph = combine(both, bc);
    EXPECT_EQ(graph.to<A::Point>(B::Point{4, 5}), p);
    EXPECT_EQ(graph.to<C::Point>(p).x(), 4);
}

}  // namespace
