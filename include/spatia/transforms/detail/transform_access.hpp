#pragma once

#include <utility>

namespace spatia::detail {

// Used by factories and operations whose inputs already establish the transform's invariants.
struct TransformAccess {
    template <class T, class... Args>
    static constexpr T make(Args&&... args) {
        return T(std::forward<Args>(args)...);
    }
};

}  // namespace spatia::detail
