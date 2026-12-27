#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>

#include "spatia/algebra/invariants.hpp"
#include "spatia/geometry/point.hpp"
#include "spatia/geometry/vector.hpp"

namespace spatia {

/// @addtogroup dir
/// @{

/// A direction in a named coordinate frame, represented by a unit vector.
///
/// Cartesian components avoid angle wraparound and let a matrix act directly on the direction
/// without trigonometric conversions.
///
/// @par 2D directions
/// Two nonzero vectors pointing the same way have the same direction, regardless of length.
/// For a signed angle from +X toward +Y, pass the frame explicitly to @ref spatia::to_dir(Angle) "to_dir".
/// @snippet{trimleft} examples.cpp direction_2d
///
/// @par 3D directions
/// Supply a vector or use @ref spatia::EulerZY with @ref spatia::to_dir(const EulerZY<System>&) "to_dir".
/// A positive angle about Z turns +X toward +Y. A positive angle about the rotated Y axis tilts +X′ toward −Z.
/// @snippet{trimleft} examples.cpp direction_3d
///
/// Equality compares unit components exactly. Allow for rounding when comparing directions
/// computed from angles with those obtained from vectors.
///
/// @par Related functions
/// There is no public constructor, because every direction must have unit length.
/// - Create from a displacement with @ref spatia::dir_of(const Vector<System>&) "dir_of". Give raw components a frame
///   first, as in `dir_of(Vector<Map>{components})`.
/// - Create from a position with @ref spatia::dir_to "dir_to".
/// - Create from angles with @ref spatia::to_dir(Angle) "to_dir" (2D) or
///   @ref spatia::to_dir(const EulerZY<System>&) "to_dir" (3D).
/// - Read the components with @ref spatia::to_vector "to_vector".
template <class System>
class Dir {
    static_assert(dimension_v<System> > 0);

   public:
    /// Number of axes in the frame.
    static constexpr std::size_t dimension = dimension_v<System>;

    /// Compare normalized components exactly.
    constexpr bool operator==(const Dir&) const = default;

   private:
    using UnitVector = Constrained<Vec<dimension>, invariant::unit_length>;
    explicit constexpr Dir(UnitVector unit) : unit_(std::move(unit)) {}

    Vector<System> unit_;

    template <class S>
    friend Dir<S> dir_of(const Vector<S>&);

    template <class S>
    friend constexpr const Vector<S>& to_vector(const Dir<S>&);
};

/// Return the direction of a displacement.
/// @throws std::invalid_argument If the computed length is zero or non-finite.
template <class System>
Dir<System> dir_of(const Vector<System>& vector);

/// Point from the frame origin toward the given point. The origin itself throws std::invalid_argument.
template <class System>
Dir<System> dir_to(const Point<System>& point);

/// Express the direction as a unit displacement. The reference is valid for the lifetime of the direction.
template <class System>
constexpr const Vector<System>& to_vector(const Dir<System>& direction);

/// @name Displacement along a direction (operator*)
/// Multiply a direction by a signed length in either order to obtain a vector in the same frame. A negative
/// length reverses the direction.
/// @{
template <class System>
constexpr Vector<System> operator*(const Dir<System>& direction, Scalar length);

template <class System>
constexpr Vector<System> operator*(Scalar length, const Dir<System>& direction);
/// @}

/// @}

// Implementation ======================================================================================================

namespace detail {

template <std::size_t Dimension>
Constrained<Vec<Dimension>, invariant::unit_length> normalized_vector(const Vec<Dimension>& vector) {
    const Scalar length = norm(vector);
    if (!satisfies<invariant::positive>(length)) {
        throw std::invalid_argument("A direction requires a positive finite length");
    }
    // A subnormal sum of squares can lose most of its significant bits.
    if (length < std::sqrt(std::numeric_limits<Scalar>::min())) {
        const auto scaled = vector / length;
        return scaled / norm(scaled);
    }
    return vector / length;
}

}  // namespace detail

template <class System>
Dir<System> dir_of(const Vector<System>& vector) {
    return Dir<System>{detail::normalized_vector(vector.to_vec())};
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
