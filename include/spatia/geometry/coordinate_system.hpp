#pragma once

#include <cstddef>

#include "spatia/geometry/dir.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/geometry/vector.hpp"

namespace spatia {

namespace detail {
template <class Derived, std::size_t Dimension>
struct CoordinateSystemBase {
    static constexpr std::size_t dimension = Dimension;
    using Point = spatia::Point<Derived>;
    using Vector = spatia::Vector<Derived>;
    using Dir = spatia::Dir<Derived>;
    using Line = spatia::Line<Derived>;
};
}  // namespace detail

/// Optional base that supplies a frame dimension and aliases for Point, Vector, Dir and Line.
/// For example, `struct World : CoordinateSystem<World, 2> {};` makes `World::Point`
/// an alias of `Point<World>`. A frame can also declare its own static constexpr dimension.
template <class Derived, std::size_t Dimension>
struct CoordinateSystem : detail::CoordinateSystemBase<Derived, Dimension> {};

/// Three-dimensional frame with an additional alias for oriented planes.
template <class Derived>
struct CoordinateSystem<Derived, 3> : detail::CoordinateSystemBase<Derived, 3> {
    /// An oriented plane expressed in the derived frame.
    using Plane = spatia::Plane<Derived>;
};

}  // namespace spatia
