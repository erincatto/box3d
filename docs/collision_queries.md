# Queries {#collision-queries}

You can perform geometric queries directly on individual shapes or pairs of shapes without a physics
world. For world-level spatial queries against simulated shapes, see [Spatial Queries](@ref spatial).

## Shape overlap and point test

Box3D expresses point and shape overlap through `b3ShapeProxy` (a point cloud with an external
radius). A single point with zero radius serves as a point test:

```c
b3Vec3 queryPoint = {5.0f, 2.0f, 1.0f};
b3ShapeProxy proxy;
proxy.points = &queryPoint;
proxy.count = 1;
proxy.radius = 0.0f;

b3Transform shapeTransform = b3Transform_identity;
bool hit = b3OverlapHull(&myHull, shapeTransform, &proxy);
```

See also `b3OverlapSphere()`, `b3OverlapCapsule()`, `b3OverlapMesh()`, `b3OverlapHeightField()`,
and `b3OverlapCompound()`.

## Ray cast

You can cast a ray at a shape in local space to get the point of first intersection and normal
vector.

```c
b3RayCastInput input = {0};
input.origin = (b3Vec3){0.0f, 10.0f, 0.0f};
input.translation = (b3Vec3){0.0f, -20.0f, 0.0f};
input.maxFraction = 1.0f;

b3CastOutput output = b3CastRayHull(&myHull, &input);
if (output.hit == true)
{
    // do something
}
```

Per-shape ray cast functions are `b3CastRaySphere()`, `b3CastRayHollowSphere()`,
`b3CastRayCapsule()`, `b3CastRayHull()`, `b3CastRayMesh()`, `b3CastRayHeightField()`, and
`b3CastRayCompound()`. Use `b3IsValidRayCastInput()` to validate the input.

> [!note]
> Shape-specific ray casts against solid convex shapes (spheres, capsules, hulls, and
> compound children) return a hit with fraction 0 and zero normal if the origin is inside the shape.
> Meshes and height fields are thin surfaces with no interior.

## Shape cast

You can also cast a shape at another shape. This uses an abstract way of describing the moving
shape: a `b3ShapeProxy`, which is a point cloud with a radius. This implies a convex shape even if
the input data is not convex. The internal algorithm (GJK) only uses the convex hull of the points.

```c
b3Vec3 proxyPoints[] = {{1.0f, 0.0f, 0.0f}, {2.0f, -3.0f, 0.0f}};

b3ShapeCastInput input = {0};
input.proxy.points = proxyPoints;
input.proxy.radius = 0.2f;
input.proxy.count = 2;
input.translation = (b3Vec3){1.0f, 0.0f, 0.0f};
input.maxFraction = 1.0f;

b3CastOutput output = b3CastShapeHull(&myHull, &input);
if (output.hit == true)
{
    // do something
}
```

Per-shape cast functions are `b3CastShapeSphere()`, `b3CastShapeCapsule()`, `b3CastShapeHull()`,
`b3CastShapeMesh()`, `b3CastShapeHeightField()`, and `b3CastShapeCompound()`.

Even more generic, you can use `b3CastShape()` to linearly cast one point cloud at another point
cloud. All shape cast functions use this internally.

## Distance

The `b3ComputeShapeDistance()` function can be used to compute the distance between two shapes. The
distance function needs both shapes to be converted into a `b3ShapeProxy` (point clouds with radii)
and a relative transform placing shape B in shape A's frame. The witness points and normal are
returned in shape A's frame. There is also a `b3SimplexCache` used to warm start the distance
function for repeated calls. This can improve performance when the shapes move by small amounts.

![Distance Function](images/distance.svg)

```c
b3DistanceInput input = {0};
input.proxyA = proxyA;
input.proxyB = proxyB;
input.transform = b3InvMulWorldTransforms(worldA, worldB);
input.useRadii = true;

b3SimplexCache cache = b3_emptySimplexCache;
b3DistanceOutput output = b3ComputeShapeDistance(&input, &cache, NULL, 0);
```

## Time of impact

If two shapes are moving fast, they may *tunnel* through each other in a single time step.

![Tunneling](images/tunneling2.svg)

The `b3ComputeTimeOfImpact()` function is used to determine the time when two moving shapes collide. This
is called the *time of impact* (TOI). The main purpose of `b3ComputeTimeOfImpact()` is for tunnel
prevention. Box3D uses this internally to prevent moving objects from tunneling through static
shapes.

`b3ComputeTimeOfImpact()` identifies an initial separating axis and ensures the shapes do not cross on that
axis. This process is repeated as shapes are moved closer together, until they touch or pass by each
other.

The TOI function might miss collisions that are clear at the final positions. Nevertheless, it is
very fast and adequate for tunnel prevention.

![Captured Collision](images/captured_toi.svg)

![Missed Collision](images/missed_toi.svg)

It is difficult to put a restriction on the rotation magnitude. There may be cases where collisions
are missed for small rotations. Normally, these missed rotational collisions should not harm game
play. They tend to be glancing collisions.

The function requires two shapes (converted to `b3ShapeProxy`) and two `b3Sweep` structures. The
sweep structure defines the initial and final center-of-mass positions and quaternion rotations of
the shapes. Use `b3GetSweepTransform()` to evaluate a sweep at any time fraction.

You can use fixed rotations to perform a *shape cast*. In this case, the time of impact function
will not miss any collisions.

## Contact manifolds

Box3D has functions to compute contact points for overlapping shapes. Sphere-sphere and sphere-hull
produce a single contact point and normal, while hull-hull contact can produce up to
`B3_MAX_MANIFOLD_POINTS` (4) points. These points share the same normal vector so Box3D groups them
into a manifold structure. The contact solver takes advantage of this to improve stacking
stability.

![Contact Manifold](images/manifolds.svg)

Normally you don't need to compute contact manifolds directly, however you will likely use the
results produced in the simulation.

The `b3Manifold` structure holds a normal vector, up to 4 contact points, and accumulated friction,
twist, and rolling impulses computed in the rigid body simulation. Low-level collide functions such
as `b3CollideSpheres()`, `b3CollideCapsules()`, `b3CollideHullAndSphere()`,
`b3CollideHullAndCapsule()`, `b3CollideHulls()`, and `b3CollideTriangleAnd*()` fill a
`b3LocalManifold` in the frame of shape A.
