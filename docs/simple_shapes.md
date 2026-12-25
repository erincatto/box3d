# Simple Shapes {#simple-shapes}

Simple shapes are solid convex primitives that describe collision geometry and may be used
independently of physics simulation. They can be attached to static, kinematic, or dynamic rigid
bodies.

Box3D simple shapes support several operations:

- Test a point or shape proxy for overlap with the primitive
- Perform a ray cast or shape cast against the primitive
- Compute the primitive's bounding box
- Compute the mass properties of the primitive

## Spheres

Spheres have a center and radius. Spheres are solid.

![Sphere](images/sphere.svg)

```c
b3Sphere sphere;
sphere.center = (b3Vec3){2.0f, 3.0f, 0.0f};
sphere.radius = 0.5f;
```

You can also initialize a sphere and other structures inline. This is an equivalent sphere:

```c
b3Sphere sphere = {{2.0f, 3.0f, 0.0f}, 0.5f};
```

## Capsules

Capsules have two center points and a radius. The center points are the centers of two hemispheres
that are connected by a cylinder.

![Capsule](images/capsule.svg)

```c
b3Capsule capsule;
capsule.center1 = (b3Vec3){0.0f, -1.0f, 0.0f};
capsule.center2 = (b3Vec3){0.0f, 1.0f, 0.0f};
capsule.radius = 0.25f;
```

## Convex hulls {#hulls}

Box3D convex hulls are solid convex polyhedra. A shape is convex when all line segments connecting
two points in the interior do not cross any face of the shape. Hulls are solid and never hollow.

![Convex Hull](images/convex_hull.svg)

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
