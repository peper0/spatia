# API reference

Include `<spatia/spatia.hpp>` to use the full library. Public types and functions are in the `spatia` namespace.

<a href="api/index.html">Open the generated API reference</a> to search declarations, browse headers, or inspect a member signature.

## Algebra

- <a href="api/structspatia_1_1Vec.html"><code>Vec</code></a> and <a href="api/classspatia_1_1Matrix.html"><code>Matrix</code></a> are fixed-size numerical types.
- <a href="api/structspatia_1_1Quaternion.html"><code>Quaternion</code></a> supports quaternion algebra and 3D rotation conversions.

## Geometry

- <a href="api/classspatia_1_1Point.html"><code>Point</code></a>, <a href="api/classspatia_1_1Vector.html"><code>Vector</code></a>, <a href="api/classspatia_1_1Dir.html"><code>Dir</code></a>, and <a href="api/classspatia_1_1Line.html"><code>Line</code></a> carry a coordinate-system type.
- <a href="api/classspatia_1_1Angle.html"><code>Angle</code></a> represents an angle. <a href="api/euler_8hpp.html">The Euler types</a> represent an orientation or direction.
- <a href="api/classspatia_1_1Plane.html"><code>Plane</code></a> represents an oriented plane in a 3D frame. See [line–plane intersection](guide.md#intersect-a-line-with-a-plane).

## Transforms

- <a href="api/classspatia_1_1Translation.html"><code>Translation</code></a>, <a href="api/classspatia_1_1Rotation.html"><code>Rotation</code></a>, and <a href="api/classspatia_1_1Rigid.html"><code>Rigid</code></a> handle offsets and orientations.
- <a href="api/classspatia_1_1Affine.html"><code>Affine</code></a>, <a href="api/classspatia_1_1Projective.html"><code>Projective</code></a>, and <a href="api/classspatia_1_1PerspectiveProjection.html"><code>PerspectiveProjection</code></a> cover more general mappings and camera projection.
- <a href="api/compose_8hpp.html"><code>operator*</code></a> composes two transforms. <a href="api/combine_8hpp.html"><code>combine</code></a> finds paths through a graph of transforms.

See [Conventions](conventions.md) for the mathematical contract and representation rules.
