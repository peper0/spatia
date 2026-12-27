#pragma once

#include <concepts>

#include "spatia/transforms/conversions.hpp"

namespace spatia {

/// @addtogroup parameters
/// @{

/// Parameters that describe the axes of one frame in another, such as EulerZYX or RotationMatrix.
///
/// The type names both frames as `FromSystem` and `ToSystem`, and `rotation(value)` gives a
/// @ref spatia::Rotation "Rotation" between them. An application type that meets these requirements works with
/// @ref spatia::rigid "rigid" and @ref spatia::similarity "similarity" as well.
/// A Rotation does not qualify, because it already places the source origin.
template <class T>
concept OrientationParameters = requires(const T& orientation) {
    { rotation(orientation) } -> std::same_as<Rotation<typename T::FromSystem, typename T::ToSystem>>;
};

/// Place the source frame by the position of its origin and the orientation of its axes, both in the destination frame.
/// @throws std::invalid_argument If the parameters are invalid or an origin coordinate is non-finite.
template <OrientationParameters Orientation>
Rigid<typename Orientation::FromSystem, typename Orientation::ToSystem> rigid(
    const Point<typename Orientation::ToSystem>& origin, const Orientation& orientation);

/// Place the source frame as in @ref spatia::rigid "rigid" and give the length of one source unit in destination units.
/// @throws std::invalid_argument If the parameters are invalid, an origin coordinate is non-finite or the scale is not
/// positive and finite.
template <OrientationParameters Orientation>
Similarity<typename Orientation::FromSystem, typename Orientation::ToSystem> similarity(
    const Point<typename Orientation::ToSystem>& origin, const Orientation& orientation, Scalar scale);

/// @}

// Implementation ======================================================================================================

template <OrientationParameters Orientation>
Rigid<typename Orientation::FromSystem, typename Orientation::ToSystem> rigid(
    const Point<typename Orientation::ToSystem>& origin, const Orientation& orientation) {
    return rigid<typename Orientation::FromSystem>(origin, to_matrix(rotation(orientation)));
}

template <OrientationParameters Orientation>
Similarity<typename Orientation::FromSystem, typename Orientation::ToSystem> similarity(
    const Point<typename Orientation::ToSystem>& origin, const Orientation& orientation, Scalar scale) {
    return similarity<typename Orientation::FromSystem>(origin, to_matrix(rotation(orientation)), scale);
}

}  // namespace spatia
