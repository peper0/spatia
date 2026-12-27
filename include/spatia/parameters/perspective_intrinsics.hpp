#pragma once

#include "spatia/config.hpp"
#include "spatia/geometry/coordinate_system.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/transforms/perspective_projection.hpp"
#include "spatia/transforms/pipe.hpp"

namespace spatia {

/// @addtogroup transforms
/// @{

/// The parameters of a perspective projection onto the image frame Picture.
///
/// Name the fields when filling them in, so that the focal lengths and the principal point cannot be swapped.
/// @snippet{trimleft} examples.cpp intrinsics
///
/// @par Related functions
/// - Create a transform with @ref spatia::perspective_projection "perspective_projection" or
///   @ref spatia::perspective_unprojection "perspective_unprojection".
template <class Picture>
struct PerspectiveIntrinsics {
    static_assert(dimension_v<Picture> == 2);

    /// Ratio of the focal length to the horizontal pixel pitch. For example, 10 mm / 0.01 mm = 1000.
    /// A negative value flips the image along X.
    Scalar focal_length_x{};
    /// Ratio of the focal length to the vertical pixel pitch. A negative value flips the image along Y.
    Scalar focal_length_y{};
    /// Image of the optical axis, usually near the centre of the picture.
    Point<Picture> principal_point{};

    /// Compare all parameters exactly.
    constexpr bool operator==(const PerspectiveIntrinsics&) const = default;
};

/// @name Constructing a perspective projection from camera intrinsics
/// Project a 3D camera frame onto an image, or recover viewing directions from the image. Both functions take the
/// parameters of the forward projection. The image frame follows from them, so only the camera frame is given.
/// @throws std::invalid_argument If the parameters fail `is_valid`.
/// @snippet{trimleft} examples.cpp intrinsics
/// @{
template <class Space, class Picture>
PerspectiveProjection<Space, Picture> perspective_projection(const PerspectiveIntrinsics<Picture>& intrinsics);

template <class Space, class Picture>
PerspectiveUnprojection<Picture, Space> perspective_unprojection(const PerspectiveIntrinsics<Picture>& intrinsics);
/// @}

/// @name Reading camera intrinsics (to_perspective_intrinsics)
/// Return the parameters of the forward projection. An unprojection has the same ones.
/// @{
template <class Space, class Picture>
constexpr PerspectiveIntrinsics<Picture> to_perspective_intrinsics(
    const PerspectiveProjection<Space, Picture>& transform) noexcept;

template <class Space, class Picture>
constexpr PerspectiveIntrinsics<Picture> to_perspective_intrinsics(
    const PerspectiveUnprojection<Picture, Space>& transform) noexcept;

template <class Space, class Picture>
constexpr PerspectiveIntrinsics<Picture> to_perspective_intrinsics(
    const BiPerspectiveProjection<Space, Picture>& transform) noexcept;
/// @}

/// @ingroup validation
/// Require a finite principal point and nonzero finite focal lengths whose reciprocals are finite.
template <class Picture>
constexpr bool is_valid(const PerspectiveIntrinsics<Picture>& intrinsics) noexcept {
    return detail::is_valid_projection(intrinsics.focal_length_x, intrinsics.focal_length_y,
                                       intrinsics.principal_point);
}

/// @}

namespace detail {

template <class S>
inline constexpr bool is_value<PerspectiveIntrinsics<S>> = true;

}  // namespace detail

// Implementation ======================================================================================================

template <class Space, class Picture>
PerspectiveProjection<Space, Picture> perspective_projection(const PerspectiveIntrinsics<Picture>& intrinsics) {
    return perspective_projection<Space>(intrinsics.focal_length_x, intrinsics.focal_length_y,
                                         intrinsics.principal_point);
}

template <class Space, class Picture>
PerspectiveUnprojection<Picture, Space> perspective_unprojection(const PerspectiveIntrinsics<Picture>& intrinsics) {
    return perspective_unprojection<Space>(intrinsics.focal_length_x, intrinsics.focal_length_y,
                                           intrinsics.principal_point);
}

template <class Space, class Picture>
constexpr PerspectiveIntrinsics<Picture> to_perspective_intrinsics(
    const PerspectiveProjection<Space, Picture>& transform) noexcept {
    return {.focal_length_x = transform.focal_length_x(),
            .focal_length_y = transform.focal_length_y(),
            .principal_point = transform.principal_point()};
}

template <class Space, class Picture>
constexpr PerspectiveIntrinsics<Picture> to_perspective_intrinsics(
    const PerspectiveUnprojection<Picture, Space>& transform) noexcept {
    return {.focal_length_x = transform.focal_length_x(),
            .focal_length_y = transform.focal_length_y(),
            .principal_point = transform.principal_point()};
}

template <class Space, class Picture>
constexpr PerspectiveIntrinsics<Picture> to_perspective_intrinsics(
    const BiPerspectiveProjection<Space, Picture>& transform) noexcept {
    return {.focal_length_x = transform.focal_length_x(),
            .focal_length_y = transform.focal_length_y(),
            .principal_point = transform.principal_point()};
}

}  // namespace spatia
