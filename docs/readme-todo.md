# spatia TODO

## Before merging the README

The basic callable adapter and typed pipes shipped in [#1](https://github.com/peper0/spatia/pull/1). The free `inverse(t)` function is covered by [#3](https://github.com/peper0/spatia/pull/3).

- [ ] **Transform graphs** — Support `value | graph | to<T>`. When several destinations are reachable, keep the conversion pending until a destination is specified. Allow an assignment target or a function parameter to supply that type. Reject unreachable destinations and ambiguous overloads at compile time. Test stored results and temporary graphs for lifetime safety.
- [ ] **Viewing lines** — Add `line_through_origin(Dir<S>)` returning `Line<S>`. Verify that the transformed line contains the camera centre and both example points in world coordinates.
- [ ] **Custom transforms** — Keep `Transform{forward}` one-way. Add `Transform{forward, backward}` with an explicit inverse and `BiTransform{forward, backward}` with dispatch by input type. Check both signatures, reject ambiguous directions and test composition with `combine`.
- [ ] **Example tests** — Compile the README examples against the public C++20 headers in CI. Check the numerical results and verify that each commented invalid expression fails for the intended reason.

## Follow-up work

- [ ] Extend `to_bidirectional(t)` to custom invertible transforms while preserving the built-in overloads. Document the customization contract for user-defined types.
- [ ] Review the existing `Dir` to `Line` conversion in `Rigid` and `BiRigid`. Prefer explicit line construction and check how removing the graph edge would affect existing users.
- [ ] Benchmark point translations against direct component-wise addition for single and composed translations. Verify equivalent outputs and report compiler, flags and measurements before making performance claims in the README.
- [ ] Explore a 3D plane type and line–plane intersection. Cover parallel and coincident cases and show how a known ground plane can resolve depth in the camera example.
