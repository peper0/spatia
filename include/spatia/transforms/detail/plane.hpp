#pragma once

#include <type_traits>

#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"

namespace spatia::detail {

// Keep planes out of the graph unless both frames are three-dimensional.
template <class From, class To, class... Specs>
using WithPlane =
    std::conditional_t<dimension_v<From> == 3 && dimension_v<To> == 3,
                       TransformList<Specs..., TransformSpec<Plane<To>, Plane<From>>>, TransformList<Specs...>>;

template <class A, class B, class... Specs>
using WithBidirectionalPlane =
    std::conditional_t<dimension_v<A> == 3 && dimension_v<B> == 3,
                       TransformList<Specs..., TransformSpec<Plane<B>, Plane<A>>, TransformSpec<Plane<A>, Plane<B>>>,
                       TransformList<Specs...>>;

}  // namespace spatia::detail
