#pragma once

#include <cstddef>

#include "spatia/geometry/coordinate_system.hpp"

namespace spatia {

/// @addtogroup composition
/// @{

/// A frame that has no name yet.
///
/// Call a factory without frames to leave both ends of a transformation unnamed. For example, `rotation(90_deg)` is a
/// `Rotation<Unbound<2>, Unbound<2>>`. Join such transformations with `|`, in the order they act on coordinates.
/// Then name the outer frames with @ref spatia::from "from" and @ref spatia::to "to".
/// @snippet{trimleft} examples.cpp unbound
///
/// An unnamed frame joins only another unnamed one, so it never hides a mismatch between two named frames.
/// A transformation without frames can be stored and reused.
/// @snippet{trimleft} examples.cpp reuse_unbound
template <std::size_t Dimension>
struct Unbound : CoordinateSystem<Unbound<Dimension>, Dimension> {};

/// @}

}  // namespace spatia
