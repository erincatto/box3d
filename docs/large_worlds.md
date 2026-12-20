# Large Worlds {#large-worlds}

Box3D can handle worlds that extend up to 20 kilometers from the origin, depending on the shape
sizes used. Optionally, you can build Box3D with double-precision world positions. With
double-precision, worlds that extend to about 10,000 kilometers from the origin are feasible. The
main limitation is the broad-phase bounding boxes remain single-precision, so they start to become
excessively sized beyond that. See [Operating range](@ref operating-range).

This trade-off works well and using double-precision body positions only costs a few percent in
performance. All the heavy math — velocities, forces, shapes, contact manifolds, the contact solver,
and SIMD operations — is done in relative coordinates in single-precision.

The Box3D implementation of double-precision is inspired by
[Jolt](https://jrouwe.github.io/JoltPhysics/index.html#big-worlds).

## Enabling large world support

Set the CMake option:

```cmake
set(BOX3D_DOUBLE_PRECISION ON)
```

Alternatively you can enable `BOX3D_DOUBLE_PRECISION` in `include/box3d/config.h`. CMake propagates
the define as a `PUBLIC` compile definition so consumers cannot mismatch. For non-CMake consumers a
link-time guard prevents linking a float application against a double-precision library (or vice
versa). At runtime `b3IsDoublePrecision()` reports which precision mode the library was built with.

## Double-precision math

Double-precision adds two types and leaves the existing math types alone:

- `b3Pos` is a world position. Three doubles in large world mode, an alias for `b3Vec3` otherwise.
- `b3WorldTransform` is a world transform: a `b3Pos` translation and a float `b3Quat` rotation. An
  alias for `b3Transform` otherwise.

`b3Vec3`, `b3Quat`, `b3Transform`, and `b3AABB` stay float in both modes. `b3Transform` remains the
type for local and relative frames. `b3WorldTransform` is used for world-space. Rotations are float
quaternions in both modes, so the trig and cross-platform determinism properties are unchanged.

The public API uses these types wherever it accepts or returns a world position such as
`b3BodyDef::position`, `b3Body_GetPosition` / `b3Body_GetTransform`, and `b3Body_SetTransform`. The
ray-cast, shape overlap, shape cast, and mover queries also specify an origin in double-precision.

With double-precision **on**, `b3Pos` and `b3Vec3` are distinct structs for type safety. Code that
passed a `b3Vec3` where a world position is now required no longer compiles. Boundary helpers convert
between them:

```c
b3Vec3 v = {1.0f, 2.0f, 3.0f};
b3Pos p = b3ToPos(v);
b3Vec3 b = b3ToVec3(p);             // lossy far from origin
b3Vec3 c = b3SubPos(p, b3Pos_zero); // difference demoted to float
b3Pos q = b3OffsetPos(p, c);        // p + c
float x = b3RoundDownFloat(p.x);    // conservative narrowing
```

## Operating range {#operating-range}

While double-precision can handle extremely large values, the practical limit comes from the
broad-phase, which still uses single-precision and stores conservative outward-rounded bounds. Far
from the origin the float bound quantization gets large: about one meter at 1e7 and sixteen meters
at 1e8. Overlapping shapes always still produce a pair, so correctness is preserved, but beyond
roughly 1e7 to 1e8 meters the broad-phase reports a lot of false pairs and loses margin hysteresis,
which makes performance dip.

## Query origins

`b3World_OverlapShape`, `b3World_CastShape`, `b3World_CastRay`, `b3World_CastRayClosest`,
`b3Shape_RayCast`, `b3World_CastMover`, and `b3World_CollideMover` all take a `b3Pos` origin, and
the query geometry is relative to that origin: the proxy points, the ray translation (whose origin
is the ray start), the mover capsule, and the planes `b3World_CollideMover` returns.

<!-- todo_doc: Box2D also takes a b2Pos origin in OverlapAABB. Update this section if b3World_OverlapAABB gains a b3Pos origin parameter. -->

I recommend using an origin that is close to the query shape and making the shape relative to that
origin. Do this even when not using double-precision to make it easier to switch to double-precision
in the future. For example, this shape overlap query uses a distant point as the origin and the
sphere has small coordinates relative to that origin:

```c
// A precise overlap around a distant point
b3Pos origin = {1000.0, 0.0, -2000.0};
b3Sphere sphere = {b3Vec3_zero, 0.2f};
b3ShapeProxy proxy = b3MakeProxy(&sphere.center, 1, sphere.radius);
b3World_OverlapShape(worldId, origin, &proxy, filter, MyCallback, &ctx);
```

Internally, broad-phase bounds are converted to world float with outward rounding so they are
conservative and an overlapping shape is always found. Ray and shape casts traverse the tree with
float bounds, while the detailed narrow-phase collision is done in local relative coordinates to
preserve accuracy. Hit points from `b3World_CastRay`, `b3World_CastRayClosest`, `b3World_CastShape`,
and `b3Shape_RayCast` (via `b3WorldCastOutput`) come back as world `b3Pos`.

## Debug drawing

`b3World_Draw` passes world coordinates in `b3Pos` and `b3WorldTransform` to your callbacks so the
engine stays camera agnostic. Shift positions into your camera frame in double precision inside the
callbacks before demoting to float, so distant scenes render without jitter. See the
**World : Far Stack**, **World : Far Pyramid**, **World : Far Ragdolls**, and
**World : Far Mesh Drop** samples.

## Recordings and determinism

Both precision modes are internally deterministic and reproduce across worker counts, though single
and double precision builds produce different numerical trajectories (`DeterminismTest` checks each
mode separately). Recordings store world positions at the build precision, so precision differences
make recordings incompatible.
