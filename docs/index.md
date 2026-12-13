# Geometry with typed coordinate systems

::::{container} spatia-hero

:::{container} spatia-intro

spatia is a header-only C++23 library for 2D and 3D geometry. The compiler checks that points, vectors, and transforms use compatible coordinate systems.

[Get started](getting_started.md) [API reference](reference.md)

:::

:::{container} spatia-example

**Body → World**

```cpp
using namespace spatia;

Translation<Body, World> place{
    Point<World>{10, 20, 30}};

Point<World> sensor =
    place(Point<Body>{1, 2, 3});
// (11, 22, 33) in World
```

:::

::::

## Explore spatia

::::{container} spatia-links

:::{container} spatia-card

[Step-by-step guide](guide.md)

Work with rotations, rigid transforms, and graphs of connected coordinate systems.

:::

:::{container} spatia-card

[Conventions](conventions.md)

Look up axis order, angle units, and the rules for composing transforms.

:::

:::{container} spatia-card

[API reference](reference.md)

Find public types, conversion functions, and their declarations.

:::

::::
