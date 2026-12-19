#pragma once

#include <cstddef>
#include <stdexcept>
#include <utility>

#include "spatia/geometry/point.hpp"
#include "spatia/geometry/vector.hpp"

namespace spatia {

/// Normalized direction in a concrete coordinate system. Construction
/// normalizes; the coordinates are read through `to_vector()`, so the
/// invariant cannot be broken.
template <class System>
class Dir {
    static_assert(dimension_v<System> > 0);

   public:
    /// Number of axes in the frame.
    static constexpr std::size_t dimension = dimension_v<System>;

    /// Normalize raw coordinates. A zero vector throws std::invalid_argument.
    static Dir from_vec(const Vec<dimension>& coordinates) { return dir_of(Vector<System>{coordinates}); }
    /// Normalize a displacement. A zero vector throws std::invalid_argument.
    static Dir from_vector(const Vector<System>& vector) { return dir_of(vector); }

    /// Compare normalized components exactly.
    constexpr bool operator==(const Dir&) const = default;

   private:
    explicit constexpr Dir(Vector<System> unit) : unit_(std::move(unit)) {}

    Vector<System> unit_;

    template <class S>
    friend Dir<S> dir_of(const Vector<S>&);

    template <class S>
    friend constexpr const Vector<S>& to_vector(const Dir<S>&);
};

/// Return the direction of a displacement. Throws std::invalid_argument for zero length.
template <class System>
Dir<System> dir_of(const Vector<System>& vector);

/// Point from the frame origin toward the given point. The origin itself throws std::invalid_argument.
template <class System>
Dir<System> dir_to(const Point<System>& point);

/// Borrow the unit vector for the lifetime of the direction.
template <class System>
constexpr const Vector<System>& to_vector(const Dir<System>& direction);

/// Form a displacement of signed length along the direction.
template <class System>
constexpr Vector<System> operator*(const Dir<System>& direction, Scalar length);

/// Scale the unit vector, reversing it for negative lengths.
template <class System>
constexpr Vector<System> operator*(Scalar length, const Dir<System>& direction);

// Implementation ======================================================================================================

template <class System>
Dir<System> dir_of(const Vector<System>& vector) {
    const Scalar length = norm(vector);
    if (!(length > Scalar{})) {
        throw std::invalid_argument("Cannot create Dir from a zero vector");
    }
    return Dir<System>{vector / length};
}

template <class System>
Dir<System> dir_to(const Point<System>& point) {
    return dir_of(point - Point<System>{});
}

template <class System>
constexpr const Vector<System>& to_vector(const Dir<System>& direction) {
    return direction.unit_;
}

template <class System>
constexpr Vector<System> operator*(const Dir<System>& direction, Scalar length) {
    return to_vector(direction) * length;
}

template <class System>
constexpr Vector<System> operator*(Scalar length, const Dir<System>& direction) {
    return direction * length;
}

}  // namespace spatia
