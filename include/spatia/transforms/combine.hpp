#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <tuple>
#include <type_traits>
#include <utility>

#include "spatia/transforms/detail/optional.hpp"
#include "spatia/transforms/detail/transform_traits.hpp"
#include "spatia/transforms/transform.hpp"

namespace spatia {

/// @addtogroup composition
/// @{

/// Selects one overload of an ordinary function by its exact signature.
template <class Signature>
constexpr Signature* overload_cast(Signature* fn) noexcept {
    return fn;
}

namespace detail {

// A conversion edge bound to the transform stored at Index in the tuple.
template <std::size_t Index, class Source, class Destination>
struct Edge {
    static constexpr std::size_t index = Index;
    using Src = Source;
    using Dst = Destination;
};

template <class... Edges>
struct EdgeList {};

template <class... Lists>
struct Concat;

template <>
struct Concat<> {
    using Type = EdgeList<>;
};

template <class List>
struct Concat<List> {
    using Type = List;
};

template <class... As, class... Bs, class... Rest>
struct Concat<EdgeList<As...>, EdgeList<Bs...>, Rest...> : Concat<EdgeList<As..., Bs...>, Rest...> {};

template <std::size_t Index, class SpecList>
struct EdgesOfOne;

template <std::size_t Index, class... Specs>
struct EdgesOfOne<Index, TransformList<Specs...>> {
    using Type = EdgeList<Edge<Index, typename Specs::Src, typename Specs::Dst>...>;
};

template <class Seq, class... Ts>
struct EdgesOfAll;

template <std::size_t... Is, class... Ts>
struct EdgesOfAll<std::index_sequence<Is...>, Ts...> {
    using Type = typename Concat<typename EdgesOfOne<Is, typename SpecsOf<Ts>::Type>::Type...>::Type;
};

// The list of distinct types appearing in the edges; a type's position in it
// is its node id in the value-level graph below.
template <class... Ts>
struct TypeList {
    template <std::size_t Index>
    using At = std::tuple_element_t<Index, std::tuple<Ts...>>;
};

template <class List>
struct ListSize;

template <class... Ts>
struct ListSize<TypeList<Ts...>> : std::integral_constant<std::size_t, sizeof...(Ts)> {};

template <class List, class T>
struct AddUnique;

template <class... Ts, class T>
struct AddUnique<TypeList<Ts...>, T> {
    using Type = std::conditional_t<(std::is_same_v<T, Ts> || ... || false), TypeList<Ts...>, TypeList<Ts..., T>>;
};

template <class List, class Edges>
struct CollectNodes;

template <class List>
struct CollectNodes<List, EdgeList<>> {
    using Type = List;
};

template <class List, class E, class... Rest>
struct CollectNodes<List, EdgeList<E, Rest...>>
    : CollectNodes<typename AddUnique<typename AddUnique<List, typename E::Src>::Type, typename E::Dst>::Type,
                   EdgeList<Rest...>> {};

template <class Edges>
struct NodesOf : CollectNodes<TypeList<>, Edges> {};

template <std::size_t N>
constexpr std::size_t first_true(const std::array<bool, N>& flags) {
    for (std::size_t i = 0; i < N; ++i) {
        if (flags[i]) {
            return i;
        }
    }
    return N;
}

// Node id of T, or the node count when T does not occur in the graph.
template <class T, class List>
struct IndexOf;

template <class T, class... Ts>
struct IndexOf<T, TypeList<Ts...>> {
    static constexpr std::size_t value = first_true(std::array<bool, sizeof...(Ts)>{std::is_same_v<T, Ts>...});
};

// The graph as plain values. All path searching happens on this table inside
// constexpr evaluation, which is far cheaper for the compiler than a search
// spelled with template instantiations: no visited-set types, no
// per-candidate-edge instantiations, and intermediate search states leave
// nothing behind in the instantiation cache.
struct EdgeDesc {
    std::size_t src;
    std::size_t dst;
};

template <class Nodes, class Edges>
struct EdgeTable;

template <class Nodes, class... Es>
struct EdgeTable<Nodes, EdgeList<Es...>> {
    static constexpr std::array<EdgeDesc, sizeof...(Es)> edges = {
        EdgeDesc{IndexOf<typename Es::Src, Nodes>::value, IndexOf<typename Es::Dst, Nodes>::value}...};
};

// A simple path visits every node at most once, so NodeCount bounds its
// length. Structural type, so a constexpr result can be a template argument.
template <std::size_t NodeCount>
struct PathResult {
    std::array<std::size_t, NodeCount> edges{};
    std::size_t length = 0;
    bool found = false;
};

// Breadth-first search from node `from` to node `to`; returns the edge
// indices of a shortest path.
template <std::size_t NodeCount, std::size_t EdgeCount>
constexpr PathResult<NodeCount> find_path(const std::array<EdgeDesc, EdgeCount>& edges, std::size_t from,
                                          std::size_t to) {
    PathResult<NodeCount> result{};
    if (from >= NodeCount || to >= NodeCount || from == to) {
        result.found = from == to && from < NodeCount;
        return result;
    }
    std::array<std::size_t, NodeCount> parent_edge{};
    std::array<bool, NodeCount> reached{};
    std::array<std::size_t, NodeCount> queue{};
    std::size_t head = 0;
    std::size_t tail = 0;
    reached[from] = true;
    queue[tail++] = from;
    while (head < tail && !result.found) {
        const std::size_t node = queue[head++];
        for (std::size_t e = 0; e < EdgeCount; ++e) {
            if (edges[e].src != node || reached[edges[e].dst]) {
                continue;
            }
            reached[edges[e].dst] = true;
            parent_edge[edges[e].dst] = e;
            if (edges[e].dst == to) {
                result.found = true;
                break;
            }
            queue[tail++] = edges[e].dst;
        }
    }
    if (result.found) {
        std::size_t length = 0;
        for (std::size_t n = to; n != from; n = edges[parent_edge[n]].src) {
            ++length;
        }
        result.length = length;
        for (std::size_t n = to; n != from; n = edges[parent_edge[n]].src) {
            result.edges[--length] = parent_edge[n];
        }
    }
    return result;
}

// Lifts the found path back to compile time as a pack of edge indices.
template <auto Path, std::size_t... Is>
constexpr auto path_edge_seq(std::index_sequence<Is...>) -> std::index_sequence<Path.edges[Is]...>;

// Calls one transform, preferring the tagged form so that overloaded
// callables resolve to the requested destination.
template <class Destination, class T, class Source>
Destination apply_one(const T& t, const Source& p) {
    if constexpr (std::is_invocable_v<const T&, const Source&, Tag<Destination>>) {
        return t(p, Tag<Destination>{});
    } else {
        return t(p);
    }
}

template <class Edges>
struct PathRunner;

template <class... Es>
struct PathRunner<EdgeList<Es...>> {
    using EdgeTuple = std::tuple<Es...>;

    template <class Tuple, class P>
    static const P& run(std::index_sequence<>, const Tuple&, const P& p) {
        return p;
    }

    template <std::size_t First, std::size_t... Rest, class Tuple, class P>
    static auto run(std::index_sequence<First, Rest...>, const Tuple& transforms, const P& p) {
        using E = std::tuple_element_t<First, EdgeTuple>;
        return run(std::index_sequence<Rest...>{}, transforms,
                   apply_one<typename E::Dst>(std::get<E::index>(transforms), p));
    }
};

}  // namespace detail

/// Select the destination of a graph conversion in a pipeline.
template <class Destination>
inline constexpr Tag<Destination> to{};

/// A graph of conversions between types, including destinations reachable through intermediate frames.
///
/// Use @ref spatia::combine to connect the mappings. Request a destination with
/// to<Destination>() to follow a shortest path from the input type.
/// A camera mounted on a robot connects robot and image coordinates. The two paths below pass through the camera frame.
/// @snippet{trimleft} examples.cpp graph
template <class... Transforms>
class Composed {
    using Edges = typename detail::EdgesOfAll<std::index_sequence_for<Transforms...>, Transforms...>::Type;
    using Nodes = typename detail::NodesOf<Edges>::Type;
    static constexpr std::size_t node_count = detail::ListSize<Nodes>::value;
    using Table = detail::EdgeTable<Nodes, Edges>;

    // Ignore identity paths. If there is only one direct destination,
    // every path to a different destination must leave that neighbour.
    template <class Source>
    static consteval std::size_t unique_destination() {
        constexpr auto src = detail::IndexOf<Source, Nodes>::value;
        std::size_t dst = node_count;
        for (auto edge : Table::edges) {
            if (edge.src != src || edge.dst == src) continue;
            if (dst != node_count && dst != edge.dst) return node_count;
            dst = edge.dst;
        }
        for (auto edge : Table::edges) {
            if (edge.src == dst && edge.dst != src && edge.dst != dst) return node_count;
        }
        return dst;
    }

    template <class Source>
    static consteval bool has_destination() {
        constexpr auto src = detail::IndexOf<Source, Nodes>::value;
        for (auto edge : Table::edges)
            if (edge.src == src && edge.dst != src) return true;
        return false;
    }

    template <class Source, class Destination>
    static constexpr bool reachable = !std::is_same_v<Source, Destination> &&
                                      detail::find_path<node_count>(Table::edges, detail::IndexOf<Source, Nodes>::value,
                                                                    detail::IndexOf<Destination, Nodes>::value)
                                          .found;

    /// @cond
    // Snapshot the input, borrow named graphs, and keep temporary graphs alive.
    template <class Source, class GraphStorage>
    struct Pending {
        Source source;
        GraphStorage graph;

        template <class Destination>
            requires reachable<Source, Destination>
        operator Destination() const {
            return graph.template to<Destination>(source);
        }

        template <class Destination>
            requires reachable<Source, Destination>
        friend Destination operator|(const Pending& pending, Tag<Destination>) {
            return pending.graph.template to<Destination>(pending.source);
        }

        // Deduce the optional so that a plain Pending never converts to this parameter.
        template <class OptionalPending, class Destination>
            requires(std::is_same_v<OptionalPending, std::optional<Pending>> && reachable<Source, Destination>)
        friend auto operator|(const OptionalPending& pending, Tag<Destination> destination) {
            return detail::apply_if_present(pending, [&](const Pending& present) { return present | destination; });
        }
    };
    /// @endcond

   public:
    /// Convert immediately when the graph has a single reachable destination other than the source.
    template <class Source>
        requires(unique_destination<Source>() != node_count)
    friend auto operator|(const Source& source, const Composed& graph) {
        using Destination = typename Nodes::template At<unique_destination<Source>()>;
        return graph.template to<Destination>(source);
    }

    /// Defer an ambiguous conversion until an output type or `to<T>` is supplied. The result borrows named graphs
    /// and owns temporaries.
    template <class Source, class Graph>
        requires(std::is_same_v<std::remove_cvref_t<Graph>, Composed> &&
                 !std::is_volatile_v<std::remove_reference_t<Graph>> && has_destination<Source>() &&
                 unique_destination<Source>() == node_count &&
                 (std::is_lvalue_reference_v<Graph> || std::is_constructible_v<Composed, Graph&&>))
    friend auto operator|(Source source, Graph&& graph) {
        using Storage = std::conditional_t<std::is_lvalue_reference_v<Graph>, const Composed&, Composed>;
        return Pending<Source, Storage>{std::move(source), std::forward<Graph>(graph)};
    }

    /// Convert the value in a `std::optional`, or skip the conversion when the optional is empty. The result is
    /// optional.
    ///
    /// An ambiguous conversion is deferred as for a plain value. Select its destination with `to<T>` or by
    /// initializing a `std::optional<T>`. A graph with a conversion from the optional type itself uses that instead.
    template <class Source, class Graph>
        requires(detail::Optional<Source> && std::is_same_v<std::remove_cvref_t<Graph>, Composed> &&
                 !has_destination<std::remove_cvref_t<Source>>()) &&
                requires(Source&& source, Graph&& graph) { *std::forward<Source>(source) | std::forward<Graph>(graph); }
    friend auto operator|(Source&& source, Graph&& graph) {
        return detail::apply_if_present(std::forward<Source>(source), [&]<class Value>(Value&& value) {
            return std::forward<Value>(value) | std::forward<Graph>(graph);
        });
    }

    /// Connect the supplied transformations into one graph of available conversions.
    explicit Composed(Transforms... transforms) : transforms_(std::move(transforms)...) {}

    /// Apply a shortest path or copy a same-type input. An unreachable destination is a compile-time error.
    template <class Destination, class Source>
    Destination to(const Source& p) const {
        if constexpr (std::is_same_v<Destination, Source>) {
            return p;
        } else {
            static constexpr auto path = detail::find_path<node_count>(
                Table::edges, detail::IndexOf<Source, Nodes>::value, detail::IndexOf<Destination, Nodes>::value);
            static_assert(path.found,
                          "no composition of the given transforms leads from the "
                          "source type to the destination type");
            using Seq = decltype(detail::path_edge_seq<path>(std::make_index_sequence<path.length>{}));
            return detail::PathRunner<Edges>::run(Seq{}, transforms_, p);
        }
    }

    /// Select the conversion using a destination tag, equivalent to `to<Destination>(p)`.
    template <class Destination, class Source>
    Destination operator()(const Source& p, Tag<Destination>) const {
        return to<Destination>(p);
    }

   private:
    std::tuple<Transforms...> transforms_;
};

/// Build a graph from any number of transforms. Each conversion remains available
/// individually and as part of a path. Supply reverse edges explicitly or use bidirectional transforms.
/// @see spatia::Composed for an example with two bidirectional mappings.
template <class... Transforms>
Composed<std::decay_t<Transforms>...> combine(Transforms&&... transforms) {
    return Composed<std::decay_t<Transforms>...>(std::forward<Transforms>(transforms)...);
}

/// @}

}  // namespace spatia
