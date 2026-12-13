#pragma once

#include <cstddef>

#include "spatia/geometry/dir.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/geometry/vector.hpp"

namespace spatia {

namespace detail {
template <class System, std::size_t Dimension>
struct PlaneAlias {};

template <class System>
struct PlaneAlias<System, 3> {
    using Plane = spatia::Plane<System>;
};
}  // namespace detail

/// Optional facade for declaring a coordinate system together with aliases of
/// the geometric types expressed in it. Deriving from it is equivalent to
/// declaring only `static constexpr std::size_t dimension`.
template <class Derived, std::size_t Dimension>
struct CoordinateSystem : detail::PlaneAlias<Derived, Dimension> {
    static constexpr std::size_t dimension = Dimension;
    using Point = spatia::Point<Derived>;
    using Vector = spatia::Vector<Derived>;
    using Dir = spatia::Dir<Derived>;
    using Line = spatia::Line<Derived>;
};

}  // namespace spatia
