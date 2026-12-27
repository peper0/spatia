# Design conventions

Use these rules when adding a public type or operation. **Planned** marks an
agreed change that the current API does not yet fully support. Remove the
marker and its issue link when the change lands. Keep open questions in issues.

## Where to document a decision

Write each rule as close as possible to the code it governs. Keep a rule here
only if it applies across the project or to a family of types.

- Document a type or operation at its [declaration](building.md#document-a-public-symbol).
  Its units, formulas, tolerances and failure cases belong in the [API reference](../reference.rst).
- Teach workflows in the [guide](../guide/index.rst). Keep C++ formatting and
  spelling rules in [Coding style](coding_style.md).

## Architecture and representations

A direction is a geometric object. Angles can represent it, while the
numbers used to calculate them carry no frame information.

**Planned** ([#40], [#42]) — Keep geometry and transforms usable with algebra
alone. Put optional representations and their conversions in separate headers
that depend only on public core APIs. Applications can then add their own.

| Layer | Frames | Responsibility |
| --- | --- | --- |
| Algebra | None | Allow edits and check numerical properties on demand. |
| Geometry and transforms | Named frames | Protect geometric invariants during construction and operations. |
| Optional representations | Relevant frames | Callers edit public fields. Factories validate them before use. |

## Frames and orientation

- Order frame parameters as `<From, To>`. Infer frames from typed arguments
  and require missing frames explicitly. Reject conflicting frames at compile time.
- Matrices act on column vectors. The columns of a rotation are the source
  axes expressed in the destination frame. Positive turns follow the
  [right-hand rule](../guide/transformations.md#rotations-about-the-coordinate-axes) in 3D and take +X toward +Y in 2D.
- Express the source origin as a point in the destination frame. Orientation
  describes the axes alone. A rotation that maps points assumes a shared origin.

**Planned** ([#33], [#43]) — Give pose factories the origin first, then
orientation data and any uniform scale. A complete rotation already fixes the
origin, so accept it only when preserving that mapping.

## Construction and conversion

Prefer free functions. Keep the order of geometric operations explicit.
Widening preserves the mapping. Checked narrowing asks whether the **whole**
mapping fits the target within tolerance. Extracting a component discards
the other parts.

**Planned** ([#33], [#49]) — Hide storage constructors in geometry and
transforms. Keep direct coordinate construction for points and vectors,
meaningful defaults, copying and moving.

**Planned** ([#14], [#18]) — Name the result first as existing `make_*`
and `to_*` functions migrate. Add a qualifier when it clarifies a geometric
relation. Keep `as_*` for checked narrowing.

| Intent | Example |
| --- | --- |
| Construct, widen or change representation | `line_through(a, b)`, `rigid(r)`, `rotation_matrix(r)` |
| Extract a component | `origin_of(pose)` |
| Narrow with a check | `as_rotation(pose)` throws on failure, `try_as_rotation(pose)` returns an empty optional |

**Planned** ([#18], [#42]) — Change representations explicitly through the
geometric object. Require an explicit operation to drop frame information.

## Transforms and composition

- For compatible maps, `ab | bc` and `bc * ab` both apply `ab` first.
  For built-in maps, choose the narrowest concrete family that covers all
  products of the operand types. A rotation followed by a translation yields
  a rigid map.
- A one-way transform can have an inverse. A `Bi` transform accepts inputs
  from either frame. If a projection loses information, specify what the
  reverse operation recovers.
- In a [transform graph](../guide/transform_graphs.md), declare multiple
  conversion edges in `Transformations`. Use `Tag<Destination>` to disambiguate
  calls. `combine` connects reachable conversions and `graph.to<T>(value)`
  selects a destination.

**Planned** ([#44]) — Use verbs for ordered steps without named intermediate
frames. Endpoints only bind frames. Write every translation explicitly.
Only completed maps can transform objects or enter a graph.

## Validation and numerical invariants

**Planned** ([#46]) — Annotate internal algebraic requirements with
`Constrained`. The initial alias erases its properties. Check them explicitly
with `satisfies`.

**Planned** ([#25], [#31], [#41]) — Provide a non-throwing `is_valid` and one
`validate` that calls it and throws `GeometryError` on failure. Public factories
check their inputs even after earlier validation. Keep assertions for internal
preconditions.

**Planned** ([#30], [#37], [#48]) — Use one criterion per invariant across
validation, construction and operations. Each operation must preserve the
invariants of its result, correcting roundoff internally when necessary.
Fitting external data to a geometric model requires an explicit request.

## Before adding a type

Identify its layer and frames, who maintains each invariant and which
conversions preserve information. Test incompatible frames, numerical
boundaries and failure cases. Document the contract at the declaration.

[#14]: https://github.com/peper0/spatia/issues/14
[#18]: https://github.com/peper0/spatia/issues/18
[#25]: https://github.com/peper0/spatia/issues/25
[#30]: https://github.com/peper0/spatia/issues/30
[#31]: https://github.com/peper0/spatia/issues/31
[#33]: https://github.com/peper0/spatia/issues/33
[#37]: https://github.com/peper0/spatia/issues/37
[#40]: https://github.com/peper0/spatia/issues/40
[#41]: https://github.com/peper0/spatia/issues/41
[#42]: https://github.com/peper0/spatia/issues/42
[#43]: https://github.com/peper0/spatia/issues/43
[#44]: https://github.com/peper0/spatia/issues/44
[#46]: https://github.com/peper0/spatia/issues/46
[#48]: https://github.com/peper0/spatia/issues/48
[#49]: https://github.com/peper0/spatia/issues/49
