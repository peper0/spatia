#pragma once

namespace spatia {

/// @addtogroup transforms
/// @{

/// Map from the destination frame back to the source frame.
/// For a perspective projection the reverse maps a pixel to a direction.
template <class T>
    requires requires(const T& transform) {
        typename T::Transformations;
        transform.inverse();
    }
[[nodiscard]] constexpr decltype(auto) inverse(const T& transform) noexcept(noexcept(transform.inverse())) {
    return transform.inverse();
}

/// @}

}  // namespace spatia
