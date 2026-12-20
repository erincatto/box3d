# Collision {#collision}

Box3D provides geometric types and functions. These include:

- primitives: spheres, capsules, and convex hulls
- triangle meshes, height fields, and baked compounds for static geometry
- convex hull construction from point clouds
- mass and bounding box computation
- local ray and shape casts
- contact manifolds
- shape distance
- time of impact
- dynamic bounding volume tree
- character movement solver

The collision interface is designed to be usable outside of rigid body simulation. For example, you
can use the dynamic tree for other aspects of your game besides physics.

However, the main purpose of Box3D is to be a rigid body physics engine. So the collision interface
only contains features that are also useful in the physics simulation.

## Shape primitives

Shape primitives describe collision geometry and may be used independently of physics simulation. At
a minimum, you should understand how to create primitives that can be later attached to rigid
bodies.

Box3D shape primitives support several operations:

- Test a point or shape proxy for overlap with the primitive
- Perform a ray cast or shape cast against the primitive
- Compute the primitive's bounding box
- Compute the mass properties of the primitive (for convex primitives)

### Spheres

Spheres have a center and radius. Spheres are solid.

<!-- todo_doc: add 3D sphere diagram -->

```c
b3Sphere sphere;
sphere.center = (b3Vec3){2.0f, 3.0f, 0.0f};
sphere.radius = 0.5f;
```

You can also initialize a sphere and other structures inline. This is an equivalent sphere:

```c
b3Sphere sphere = {{2.0f, 3.0f, 0.0f}, 0.5f};
```

### Capsules

Capsules have two center points and a radius. The center points are the centers of two hemispheres
that are connected by a cylinder.

<!-- todo_doc: consider replacing 2D capsule.svg with a 3D capsule diagram -->
![Capsule](images/capsule.svg)

```c
b3Capsule capsule;
capsule.center1 = (b3Vec3){0.0f, -1.0f, 0.0f};
capsule.center2 = (b3Vec3){0.0f, 1.0f, 0.0f};
capsule.radius = 0.25f;
```

@anchor hulls

### Convex hulls

Box3D convex hulls are solid convex polyhedra. A shape is convex when all line segments connecting
two points in the interior do not cross any face of the shape. Hulls are solid and never hollow.

<!-- todo_doc: add 3D convex hull diagram -->

The geometry lives in an immutable `b3HullData` structure. The world shares identical hull data
through a reference-counted database, so many shapes built from the same hull hold one copy.

The most common hull is a box. Use `b3MakeBoxHull()` for an axis-aligned box and `b3MakeCubeHull()`
for a cube:

```c
b3BoxHull box = b3MakeBoxHull(0.5f, 1.0f, 0.5f);
b3BoxHull cube = b3MakeCubeHull(0.5f);
```

The values provided to these functions are *extents*, which are half-widths. This corresponds with
spheres and capsules using radii instead of diameters.

`b3BoxHull` stores everything inline, so do not call `b3DestroyHull()` on one. Its `.base` member is
the `b3HullData` that you pass to shape creation:

```c
b3CreateHullShape(bodyId, &shapeDef, &box.base);
```

If you want a box that is not centered on the body origin or is rotated, you can use
`b3MakeOffsetBoxHull()` or `b3MakeTransformedBoxHull()`:

```c
b3Transform localTransform = {offset, rotation};
b3BoxHull rotatedBox = b3MakeTransformedBoxHull(0.5f, 1.0f, 0.5f, localTransform);
```

For a more general convex hull, provide a point cloud and let Box3D compute the hull with
`b3CreateHull()`:

```c
b3HullData* data = b3CreateHull(points, pointCount, maxVertexCount);
if (data != NULL)
{
    b3CreateHullShape(bodyId, &shapeDef, data);

    // The world keeps its own copy, so you may free yours immediately
    b3DestroyHull(data);
}
```

`maxVertexCount` limits the output complexity, clamped to `[4, B3_MAX_HULL_VERTICES]`.
`b3CreateHull()` returns `NULL` on degenerate input:

- fewer than four points, or points that are coincident or coplanar
- a hull thinner than the larger of `B3_LINEAR_SLOP` (5 mm by default) and 0.1% of its largest
  extent; for example, a 10 meter wide plate must be at least 1 cm thick
- a result that exceeds `B3_MAX_HULL_VERTICES`, `B3_MAX_HULL_FACES`, or `B3_MAX_HULL_EDGES`

Always check for `NULL` before using the returned hull. For a thin box use `b3MakeBoxHull()`, which
allows half-widths down to 20% of `B3_LINEAR_SLOP`.

Box3D also provides helpers to create tessellated cylinder, cone, and rock hulls:

```c
b3HullData* cylinder = b3CreateCylinder(height, radius, yOffset, sides);
b3HullData* cone = b3CreateCone(height, radius1, radius2, slices);
b3DestroyHull(cylinder);
b3DestroyHull(cone);
```

Hulls returned by `b3CreateHull()`, `b3CreateCylinder()`, `b3CreateCone()`, `b3CreateRock()`, and
`b3CreateComplexHull()` are heap-allocated and must be freed with `b3DestroyHull()`.

@anchor ghost-collisions

### Triangle meshes

Triangle meshes describe arbitrary static surfaces as a triangle soup. Meshes are one-sided and only
create contacts on static bodies.

The mesh is built from a `b3MeshDef` and cooked into a `b3MeshData` that contains an internal BVH
for efficient collision queries:

```c
b3MeshDef def = {0};
def.vertices = myVerts;
def.vertexCount = myVertCount;
def.indices = myIndices;         // 3 per triangle
def.triangleCount = myTriCount;
def.weldVertices = true;
def.identifyEdges = true;        // adjacency info for smooth inter-triangle normals

b3MeshData* mesh = b3CreateMesh(&def, NULL, 0);
```

When shapes slide across a mesh of triangles, they can snag on internal edges between adjacent
triangles, producing unexpected *ghost collisions*. Setting `identifyEdges = true` computes edge
adjacency and vertex flags so Box3D can suppress internal-edge collisions and keep contact normals
smooth across adjacent triangles.

The `b3Mesh` struct pairs a `b3MeshData` pointer with a scale vector:

```c
b3Mesh meshShape;
meshShape.data = mesh;
meshShape.scale = (b3Vec3){1.0f, 1.0f, 1.0f};
```

Scale may be non-uniform and may have negative components, but no component may be close to zero.

Per-triangle surface materials are supported. Provide a `b3SurfaceMaterial` array in
`b3ShapeDef::materials` and an index array in `b3MeshDef::materialIndices`:

```c
b3SurfaceMaterial materials[2] = { ... };
def.materialIndices = perTriangleMaterialIndex; // uint8_t, 1 per triangle

b3ShapeDef shapeDef = b3DefaultShapeDef();
shapeDef.materials = materials;
shapeDef.materialCount = 2;

b3ShapeId id = b3CreateMeshShape(bodyId, &shapeDef, mesh, scale);
```

Because `b3CreateMeshShape()` keeps a reference to `mesh`, you must keep the `b3MeshData` alive
until all shapes referencing it are destroyed, then free it:

```c
b3DestroyMesh(mesh);
```

Box3D provides factory helpers for common meshes: `b3CreateGridMesh()`, `b3CreateWaveMesh()`,
`b3CreateTorusMesh()`, `b3CreateBoxMesh()`, `b3CreateHollowBoxMesh()`, and `b3CreatePlatformMesh()`.

### Height fields

Height fields describe static terrain as a regular grid of compressed height samples. Like meshes,
they are one-sided and only allowed on static bodies.

```c
b3HeightFieldDef def = {0};
def.heights = heightSamples;   // float[countX * countZ]
def.countX = 256;
def.countZ = 256;
def.scale = (b3Vec3){1.0f, 1.0f, 1.0f};
def.globalMinimumHeight = -10.0f;
def.globalMaximumHeight = 50.0f;

b3HeightFieldData* hf = b3CreateHeightField(&def);
b3ShapeId id = b3CreateHeightFieldShape(bodyId, &shapeDef, hf);
```

`scale` controls cell spacing (x/z) and height scale (y). Setting a cell's material index to
`B3_HEIGHT_FIELD_HOLE` (`0xFF`) punches a hole in that grid cell, useful for cave entrances and
tunnels.

When placing multiple height fields side by side, give all of them the same `globalMinimumHeight`
and `globalMaximumHeight` so compressed heights quantize identically and the seams line up.

Keep the `b3HeightFieldData` alive until all shapes referencing it are destroyed, then free it:

```c
b3DestroyHeightField(hf);
```

### Baked compound shapes

A baked compound shape aggregates spheres, capsules, hulls, and meshes into a single static
collision shape with its own internal BVH. Compounds are designed for offline baking and open-world
streaming. See [Compound Shapes](@ref compound).

## Geometric queries

You can perform geometric queries on a single shape.

### Shape overlap and point test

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

### Ray cast

You can cast a ray at a shape in local space to get the point of first intersection and normal
vector.

```c
b3RayCastInput input = {0};
input.origin = (b3Vec3){0.0f, 10.0f, 0.0f};
input.translation = (b3Vec3){0.0f, -20.0f, 0.0f};
input.maxFraction = 1.0f;

b3CastOutput output = b3RayCastHull(&myHull, &input);
if (output.hit == true)
{
    // do something
}
```

Per-shape ray cast functions are `b3RayCastSphere()`, `b3RayCastHollowSphere()`,
`b3RayCastCapsule()`, `b3RayCastHull()`, `b3RayCastMesh()`, `b3RayCastHeightField()`, and
`b3RayCastCompound()`. Use `b3IsValidRay()` to validate the input.

> [!note]
> Shape-specific ray casts against solid convex shapes (spheres, capsules, hulls, and
> compound children) return a hit with fraction 0 and zero normal if the origin is inside the shape.
> Meshes and height fields are thin surfaces with no interior.

### Shape cast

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

b3CastOutput output = b3ShapeCastHull(&myHull, &input);
if (output.hit == true)
{
    // do something
}
```

Per-shape cast functions are `b3ShapeCastSphere()`, `b3ShapeCastCapsule()`, `b3ShapeCastHull()`,
`b3ShapeCastMesh()`, `b3ShapeCastHeightField()`, and `b3ShapeCastCompound()`.

Even more generic, you can use `b3ShapeCast()` to linearly cast one point cloud at another point
cloud. All shape cast functions use this internally.

### Distance

The `b3ShapeDistance()` function can be used to compute the distance between two shapes. The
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

b3SimplexCache cache = b3_emptyDistanceCache;
b3DistanceOutput output = b3ShapeDistance(&input, &cache, NULL, 0);
```

### Time of impact

If two shapes are moving fast, they may *tunnel* through each other in a single time step.

![Tunneling](images/tunneling2.svg)

The `b3TimeOfImpact()` function is used to determine the time when two moving shapes collide. This
is called the *time of impact* (TOI). The main purpose of `b3TimeOfImpact()` is for tunnel
prevention. Box3D uses this internally to prevent moving objects from tunneling through static
shapes.

`b3TimeOfImpact()` identifies an initial separating axis and ensures the shapes do not cross on that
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

### Contact manifolds

Box3D has functions to compute contact points for overlapping shapes. Sphere-sphere and sphere-hull
produce a single contact point and normal, while hull-hull contact can produce up to
`B3_MAX_MANIFOLD_POINTS` (4) points. These points share the same normal vector so Box3D groups them
into a manifold structure. The contact solver takes advantage of this to improve stacking
stability.

<!-- todo_doc: consider replacing 2D manifolds.svg with a 3D manifold diagram showing up to 4 points -->
![Contact Manifold](images/manifolds.svg)

Normally you don't need to compute contact manifolds directly, however you will likely use the
results produced in the simulation.

The `b3Manifold` structure holds a normal vector, up to 4 contact points, and accumulated friction,
twist, and rolling impulses computed in the rigid body simulation. Low-level collide functions such
as `b3CollideSpheres()`, `b3CollideCapsules()`, `b3CollideHullAndSphere()`,
`b3CollideHullAndCapsule()`, `b3CollideHulls()`, and `b3CollideTriangleAnd*()` fill a
`b3LocalManifold` in the frame of shape A.

## Dynamic tree

`b3DynamicTree` is used by Box3D to organize large numbers of shapes efficiently. The object does
not know directly about shapes. Instead it operates on axis-aligned bounding boxes (`b3AABB`) with
64-bit user data integers and category bits.

The dynamic tree is a hierarchical AABB tree. Each internal node in the tree has two children. A
leaf node is a single user AABB. The tree uses rotations and incremental rebuilds to stay balanced,
even in the case of degenerate input.

<!-- todo_doc: note Box3D currently keeps b3DynamicTree_* names rather than Box2D's b2CreateDynamicTree/b2DynamicTree_OverlapAABB/etc. -->

```c
b3DynamicTree tree = b3DynamicTree_Create(256);

b3AABB aabb = {lowerBound, upperBound};
int proxyId = b3DynamicTree_CreateProxy(&tree, aabb, categoryBits, userData);
b3DynamicTree_MoveProxy(&tree, proxyId, newAabb);
b3DynamicTree_DestroyProxy(&tree, proxyId);

b3DynamicTree_Destroy(&tree);
```

The tree structure allows for efficient ray casts and region queries. For example, you may have
hundreds of shapes in your scene. You could perform a ray cast against the scene in a brute force
manner by ray casting each shape. This would be inefficient because it does not take advantage of
shapes being spread out. Instead, you can maintain a dynamic tree and perform ray casts against the
tree with `b3DynamicTree_RayCast()`. This traverses the ray through the tree skipping large numbers
of shapes.

A region query (`b3DynamicTree_Query()`) uses the tree to find all leaf AABBs that overlap a query
AABB. You can also search for the closest proxy to a point with `b3DynamicTree_QueryClosest()`.

![Ray cast](images/raycast.svg)

![Overlap Test](images/overlap_test.svg)

The tree also supports a box cast (`b3DynamicTree_BoxCast()`) which can be used for shape casts
where the shape is fully contained in the box.

Normally you will not use the dynamic tree directly. Rather you will go through the `b3World`
functions for ray casts and region queries. If you plan to instantiate your own dynamic tree, you
can learn how to use it by looking at how Box3D uses it. Also see the **Tree : Benchmark** sample.
