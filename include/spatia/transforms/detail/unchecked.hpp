#pragma once

#include <utility>

namespace spatia::detail {

/// Constructs an object through its private constructor, without checking the Constrained parameters.
/// The constructor takes this type as a tag and still has to check every other parameter.
///
/// Use it for values derived from valid ones, such as products and inverses. Accumulated roundoff can take them
/// slightly past the tolerance for new input, so checking them again would make long compositions throw.
struct Unchecked {
    template <class T, class... Args>
    static constexpr T construct(Args&&... args) {
        return T(Unchecked{}, std::forward<Args>(args)...);
    }
};

}  // namespace spatia::detail
