#pragma once

#include <cstddef>

#include "spatia/geometry/dir.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/geometry/vector.hpp"

namespace spatia {

/// @addtogroup coordinate_system
/// @{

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

/// A base class for defining a named coordinate frame of a given dimension.
///
/// Pass the frame itself as the first argument and its dimension as the second.
/// Here `Map::Point` means `Point<Map>`. Subtracting two map positions gives a displacement
/// in the same frame. A point in a different frame must be converted to map coordinates first.
/// @snippet{trimleft} examples.cpp map_route
///
/// A frame can also declare its own static constexpr dimension.
template <class Derived, std::size_t Dimension>
struct CoordinateSystem : detail::CoordinateSystemBase<Derived, Dimension> {};

/// A base class for defining a three-dimensional coordinate frame.
///
/// The frame also defines a Plane alias for oriented planes.
///
/// Locate the point on the factory floor directly below a sensor.
/// @snippet{trimleft} examples.cpp factory
template <class Derived>
struct CoordinateSystem<Derived, 3> : detail::CoordinateSystemBase<Derived, 3> {
    /// An oriented plane expressed in the derived frame.
    using Plane = spatia::Plane<Derived>;
};

/// @}

}  // namespace spatia
