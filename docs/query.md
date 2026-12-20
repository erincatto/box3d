# Spatial Queries {#spatial}

Spatial queries allow you to inspect the world geometrically. There are overlap queries, ray-casts,
and shape-casts. These allow you to do things like:

- find a treasure chest near the player
- shoot a laser beam and destroy all asteroids in the path
- throw a grenade that is represented as a sphere moving along a parabolic path

## Query filtering

A basic understanding of query filtering is needed before considering the specific queries. Shape
versus shape filtering was discussed [here](@ref filtering). A similar setup is used for queries.
This lets your queries only consider certain categories of shapes, and also lets your shapes ignore
certain queries.

Just like shapes, queries themselves can have a category. For example, you can have a `CAMERA` or
`PROJECTILE` category.

```c
enum MyCategories
{
    STATIC = 0x00000001,
    PLAYER = 0x00000002,
    MONSTER = 0x00000004,
    WINDOW = 0x00000008,
    CAMERA = 0x00000010,
    PROJECTILE = 0x00000020,
};

// Grenades collide with the static world, monsters, and windows but
// not players or other projectiles.
b3QueryFilter grenadeFilter = b3DefaultQueryFilter();
grenadeFilter.categoryBits = PROJECTILE;
grenadeFilter.maskBits = STATIC | MONSTER | WINDOW;

// The view collides with the static world, monsters, and players.
b3QueryFilter viewFilter = b3DefaultQueryFilter();
viewFilter.categoryBits = CAMERA;
viewFilter.maskBits = STATIC | PLAYER | MONSTER;
```

If you want to query everything you can use `b3DefaultQueryFilter()`.

`b3QueryFilter` also has optional `id` and `name` fields for tagging queries when
[recording](@ref recording). They are ignored when no recording is active.

## Overlap queries

Sometimes you want to determine all the shapes in a region. The world has a fast log(N) method for
this using the broad-phase data structure. Box3D provides these overlap tests:

- axis-aligned bounding box (AABB) overlap
- shape proxy overlap

![Overlap Test](images/overlap_test.svg)

### AABB overlap

You provide an AABB in world coordinates and an implementation of `b3OverlapResultFcn`. The world
calls your function with each shape whose AABB overlaps the query AABB. Return true to continue the
query, otherwise return false. For example, the following code finds all the shapes that potentially
intersect a specified AABB and wakes up all of the associated bodies.

```c
bool MyOverlapCallback(b3ShapeId shapeId, void* context)
{
    b3BodyId bodyId = b3Shape_GetBody(shapeId);
    b3Body_SetAwake(bodyId, true);

    // Return true to continue the query.
    return true;
}

// Elsewhere ...
b3AABB aabb;
aabb.lowerBound = (b3Vec3){-1.0f, -1.0f, -1.0f};
aabb.upperBound = (b3Vec3){1.0f, 1.0f, 1.0f};
b3QueryFilter filter = b3DefaultQueryFilter();
b3World_OverlapAABB(myWorldId, aabb, filter, MyOverlapCallback, &myGame);
```

<!-- todo_doc: Box2D added a b2Pos origin argument to OverlapAABB for large-world precision. Update this section and large_worlds.md if Box3D adds b3Pos origin to b3World_OverlapAABB. -->

Do not make any assumptions about the order of the callback. The order shapes are returned to your
callback may seem arbitrary.

### Shape overlap

The AABB overlap is very fast but not very accurate because it only considers the shape bounding
box. If you want an accurate overlap test, you can use a shape overlap query.

The overlap function uses a `b3ShapeProxy` which is an abstract shape consisting of some points and
a radius. You can think of it as a cloud of spheres that has been _shrink wrapped_. This can
represent a point, a sphere, a line segment, a capsule, a convex hull, a rounded box, and so on.
The helper function `b3MakeProxy` takes an array of points and a radius.

In this example, I'm creating a shape proxy from a sphere and then calling `b3World_OverlapShape()`.
This takes a `b3OverlapResultFcn` to receive results and control the search progress.

```c
b3Sphere sphere = {b3Vec3_zero, 0.2f};
b3ShapeProxy proxy = b3MakeProxy(&sphere.center, 1, sphere.radius);
b3World_OverlapShape(myWorldId, b3Pos_zero, &proxy, grenadeFilter, MyOverlapCallback, &myGame);
```

The query geometry is relative to the `b3Pos` origin. Near the world origin pass `b3Pos_zero` and
world coordinates, as here. The origin matters for [large worlds](@ref large-worlds), where it keeps
distant queries precise.

See the **Collision : Overlap World** sample for details.

## Ray-casts {#ray-casts}

You can use ray-casts to do line-of-sight checks, fire guns, etc. You perform a ray-cast by
implementing the `b3CastResultFcn` callback function and providing the origin point and translation.
The world calls your function with each shape hit by the ray. Your callback is provided with the
shape, the point of intersection, the unit normal vector, the fractional distance along the ray, the
user material id, the triangle index (for meshes and height fields), and the child index (for baked
compounds). Back-side hits on meshes and height fields are ignored. You cannot make any assumptions
about the order of the points sent to the callback. The callback may receive points that are further
away before receiving points that are closer.

You control the continuation of the ray-cast by returning a fraction. Returning a fraction of zero
indicates the ray-cast should be terminated. A fraction of one indicates the ray-cast should
continue as if no hit occurred. If you return the fraction from the argument list, the ray will be
clipped to the current intersection point. So you can ray-cast any shape, ray-cast all shapes, or
ray-cast the closest shape by returning the appropriate fraction.

You may also return a fraction of -1 to filter the shape. Then the ray-cast will proceed as if the
shape does not exist.

Here is an example:

```c
// This struct captures the closest hit shape
typedef struct MyRayCastContext
{
    b3ShapeId shapeId;
    b3Pos point;
    b3Vec3 normal;
    float fraction;
    uint64_t userMaterialId;
    int triangleIndex;
    int childIndex;
} MyRayCastContext;

float MyCastCallback(b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction,
                     uint64_t userMaterialId, int triangleIndex, int childIndex, void* context)
{
    MyRayCastContext* myContext = context;
    myContext->shapeId = shapeId;
    myContext->point = point;
    myContext->normal = normal;
    myContext->fraction = fraction;
    myContext->userMaterialId = userMaterialId;
    myContext->triangleIndex = triangleIndex;
    myContext->childIndex = childIndex;
    return fraction;
}

// Elsewhere ...
MyRayCastContext context = {0};
b3Vec3 origin = {-1.0f, 0.0f, 0.0f};
b3Vec3 end = {3.0f, 1.0f, 0.0f};
b3Vec3 translation = b3Sub(end, origin);
b3World_CastRay(myWorldId, b3ToPos(origin), translation, viewFilter, MyCastCallback, &context);
```

For the common case of finding the single closest hit without custom filtering, use the convenience
function `b3World_CastRayClosest()`, which returns a `b3RayResult`.

Ray-cast results may be delivered in an arbitrary order. This doesn't affect the result for closest
point ray-casts (except in ties). When you are collecting multiple hits along the ray, you may want
to sort them according to the hit fraction. See the **Collision : Cast World** sample for details.

## Shape-casts

Shape-casts are similar to ray-casts. You can view a ray-cast as tracing a point along a line. A
shape-cast allows you to trace a shape along a line. Like the shape overlap query, the shape cast
uses a `b3ShapeProxy` to represent an arbitrary shape.

```c
MyRayCastContext context = {0};
b3Sphere sphere = {{-1.0f, 0.0f, 0.0f}, 0.05f};
b3ShapeProxy proxy = b3MakeProxy(&sphere.center, 1, sphere.radius);
b3Vec3 translation = {10.0f, -5.0f, 0.0f};
b3World_CastShape(myWorldId, b3Pos_zero, &proxy, translation, grenadeFilter, MyCastCallback, &context);
```

Otherwise, shape-casts are set up similarly to ray-casts. You can expect shape-casts to generally be
slower than ray-casts. So only use a shape-cast if a ray-cast won't do.

Just like ray-casts, shape-cast results may be sent to the callback in any order. If you need
multiple sorted results, you will need to write some code to collect and sort the results. See the
**Collision : Shape Cast** sample for details.
