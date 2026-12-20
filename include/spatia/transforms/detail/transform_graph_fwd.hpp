#pragma once

#include <type_traits>

// Lightweight declarations of the transform-graph vocabulary. Canonical
// transform headers only need these types; the full graph engine lives in
// "spatia/transforms/compose.hpp".

namespace spatia {

/// @addtogroup composition
/// @{

/// A type tag identifying the requested result of a transformation.
template <class T>
struct Tag {};

/// A directed conversion from `Source` to `Destination`.
template <class Destination, class Source>
struct TransformSpec {
    /// Type produced by the conversion.
    using Dst = Destination;
    /// Type accepted by the conversion.
    using Src = Source;
};

namespace detail {
struct Omitted {};
}  // namespace detail

/// Include Spec in a transform's conversion list only when Condition holds.
template <bool Condition, class Spec>
using If = std::conditional_t<Condition, Spec, detail::Omitted>;

/// The set of conversions supported by one callable.
///
/// Declare this list as the `Transformations` member type when the signature cannot be inferred.
template <class... Specifications>
struct TransformList {};

/// @}

}  // namespace spatia
