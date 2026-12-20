#pragma once

#include <optional>
#include <type_traits>
#include <utility>

namespace spatia::detail {

template <class T>
inline constexpr bool is_optional = false;
template <class T>
inline constexpr bool is_optional<std::optional<T>> = true;

template <class T>
concept Optional = is_optional<std::remove_cvref_t<T>>;

// The contained value with the constness and value category of the optional.
template <Optional T>
using contained_t = decltype(*std::declval<T>());

// Wrap a stage result, keeping a result that is already optional flat.
template <class T>
struct Flattened {
    using Type = std::optional<T>;
};

template <class T>
struct Flattened<std::optional<T>> {
    using Type = std::optional<T>;
};

// Run the stage on the contained value, or skip it when there is none.
template <Optional T, class Stage>
constexpr auto apply_if_present(T&& value, Stage&& stage) {
    using Result = typename Flattened<std::remove_cvref_t<std::invoke_result_t<Stage, contained_t<T>>>>::Type;
    if (!value.has_value()) return Result{};
    return Result(std::forward<Stage>(stage)(*std::forward<T>(value)));
}

}  // namespace spatia::detail
