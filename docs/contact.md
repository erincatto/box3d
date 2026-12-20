# Contacts {#contacts}

Contacts are internal objects created by Box3D to manage collision between pairs of shapes. They are
fundamental to rigid body simulation in games.

## Terminology

Contacts have a fair bit of terminology that is important to review.

### contact point

A contact point is a point where two shapes touch. Box3D approximates contact between two convex
shapes with a small number of points: 0 to 4 points (`B3_MAX_MANIFOLD_POINTS`). This is sufficient
to stabilize face-to-face contact between convex shapes in 3D.

### contact normal

A contact normal is a unit vector that points from one shape to another. By convention, the normal
points from shapeA to shapeB.

### contact separation

Separation is the opposite of penetration. Separation is negative when shapes overlap.

### contact manifold

Contact between two convex shapes may generate up to 4 contact points sharing the same normal, so
they are grouped into a contact manifold, which is an approximation of a continuous region of
contact. A contact pair involving a triangle mesh, height field, or baked compound may produce up to
8 manifolds (`B3_MAX_MANIFOLDS`).

### normal impulse

The normal force is the force applied at a contact point to prevent the shapes from penetrating. For
convenience, Box3D uses impulses. The normal impulse is just the normal force multiplied by the time
step. Since Box3D uses sub-stepping, this is the sub-step time step.

### tangent impulse

The tangent force is generated at a contact point to simulate friction along two orthogonal tangent
directions in the contact plane. For convenience, this is stored as an impulse.

### contact point id

Box3D tries to re-use the contact impulse results from a time step as the initial guess for the next
time step. Box3D uses contact point ids to match contact points across time steps. The ids contain
geometric feature indices that help to distinguish one contact point from another.

### speculative contact

When two shapes are close together, Box3D will create contact points even if the shapes are not
touching. This lets Box3D anticipate collision to improve behavior. Speculative contact points have
positive separation.

## Contact lifetime

Contacts are created when two shapes' AABBs (bounding boxes) begin to overlap. Sometimes collision
filtering will prevent the creation of contacts. Contacts are destroyed when the AABBs cease to
overlap.

So you might gather that there may be contacts created for shapes that are not touching (just their
AABBs). Well, this is correct. It's a "chicken or egg" problem. We don't know if we need a contact
object until one is created to analyze the collision. We could delete the contact right away if the
shapes are not touching, or we can just wait until the AABBs stop overlapping. Box3D takes the
latter approach because it lets the system cache information to improve performance.

## Contact recycling {#contact-recycling}

Performance is improved by recycling contact data across time steps. This is called _contact
recycling_. It has a large impact on performance and also improves stacking stability.

Contact recycling considers the relative movement between shapes and adjusts the contact point
separation to account for the movement. If the relative movement is larger than the _contact
recycling distance_, or either body has rotated more than about 10 degrees since the contact points
were computed, then the contact points are computed from scratch.

Sometimes stacks of objects can become too stable. You can adjust the recycling distance to tune
stability:

```c
// Set the recycling distance to 1 centimeter.
b3World_SetContactRecycleDistance(myWorldId, 0.01f);
```

The default is 5 centimeters (`B3_CONTACT_RECYCLE_DISTANCE`). This value makes a good trade-off
between performance and realistic simulation.

You can completely disable contact recycling by setting it to zero. I don't recommend this.
Performance and stability will drop significantly. A better option is to disable recycling on
specific bodies as needed.

```c
// Disable contact recycling for a single body.
bodyDef.enableContactRecycling = false;
```

A contact is only recycled when both bodies have recycling enabled, so disabling it on either body
is enough.

> [!note]
> Recycled contacts skip friction and restitution updates. They also skip pre-solve
> callbacks.

A small body resting on a larger rotating body can drift when the contact is recycled. See
[Known Limitations](@ref recycling-drift).

## Contact data

As mentioned before, the contact is created and destroyed by Box3D automatically. Contact data is
not created by the user. However, you are able to access the contact data.

You can get contact data from shapes or bodies. The contact data on a shape is a subset of the
contact data on a body. The contact data is only returned for touching contacts. Contacts that are
not touching provide no meaningful information for an application.

Contact data is returned in arrays. So first you can ask a shape or body how much space you'll need
in your array. This number is conservative and the actual number of contacts you'll receive may be
less than this number, but never more.

```c
int shapeContactCapacity = b3Shape_GetContactCapacity(myShapeId);
int bodyContactCapacity = b3Body_GetContactCapacity(myBodyId);
```

You could allocate array space to get all the contact data in all cases, or you could use a fixed
size array and get a limited number of results.

```c
b3ContactData contactData[10];
int shapeContactCount = b3Shape_GetContactData(myShapeId, contactData, 10);
int bodyContactCount = b3Body_GetContactData(myBodyId, contactData, 10);
```

`b3ContactData` contains the two shape ids, the contact id, and a pointer to the contact manifolds
(one manifold for convex pairs, or multiple manifolds for meshes, height fields, and baked
compounds).

```c
for (int i = 0; i < bodyContactCount; ++i)
{
    b3ContactData* data = contactData + i;
    for (int m = 0; m < data->manifoldCount; ++m)
    {
        printf("manifold %d point count = %d\n", m, data->manifolds[m].pointCount);
    }
}
```

Getting contact data off shapes and bodies is not the most efficient way to handle contact data.
Instead you should use contact events.

Contact data also contains a `b3ContactId` you can use to track a contact over time.

```c
// Store a contact id.
b3ContactId myContactId = contactData[0].contactId;

// At some later time step.
if (b3Contact_IsValid(myContactId))
{
    b3ContactData data = b3Contact_GetData(myContactId);
    // do stuff with data
}
```

## Contact events

Contact events report when shapes begin and end touching and when they hit each other at high
speed. They are disabled by default. See [Contact events](@ref contact-events).

## Contact filtering

Often in a game you don't want all objects to collide. For example, you may want to create a door
that only certain characters can pass through. This is called contact filtering, because some
interactions are filtered out.

Contact filtering is set up on shapes and is covered [here](@ref filtering).

## Advanced contact handling

### Custom filtering callback

For the best performance, use the contact filtering provided by `b3Filter`. However, in some cases
you may need custom filtering. You can do this by registering a custom filter callback that
implements `b3CustomFilterFcn`.

```c
bool MyCustomFilter(b3ShapeId shapeIdA, b3ShapeId shapeIdB, void* context)
{
    MyGame* myGame = context;
    return myGame->WantsCollision(shapeIdA, shapeIdB);
}

// Elsewhere
b3World_SetCustomFilterCallback(myWorldId, MyCustomFilter, myGame);

// At shape creation
myShapeDef.enableCustomFiltering = true;
```

This function must be [thread-safe](https://en.wikipedia.org/wiki/Thread_safety) and must not read
from or write to the Box3D world. Otherwise you will get a [race
condition](https://en.wikipedia.org/wiki/Race_condition).

@anchor pre-solve

### Pre-solve callback

This is called after collision detection, but before collision resolution. This gives you a chance
to disable a contact based on its contact geometry. For example, you can implement a one-sided
platform using this callback.

`b3PreSolveFcn` receives the two shape ids, a contact point, and the contact normal. Return `false`
to disable the contact for this step. The same callback is used for both discrete contacts and
continuous collision detection.

```c
bool MyPreSolve(b3ShapeId shapeIdA, b3ShapeId shapeIdB, b3Pos point, b3Vec3 normal, void* context)
{
    MyGame* myGame = (MyGame*)context;

    if (myGame->ShouldDisableContact(shapeIdA, shapeIdB, point, normal))
    {
        return false;
    }

    return true;
}

// Elsewhere
b3World_SetPreSolveCallback(myWorldId, MyPreSolve, myGame);

// At shape creation
myShapeDef.enablePreSolveEvents = true;
```

<!-- todo_doc: Box2D v3.2 split pre-solve into b2PreSolveCallbackFcn (with mutable manifold) and b2PreContinuousCallbackFcn. Update this section if Box3D adopts the same split, and add a sample reference if a pre-solve sample is added. -->

The contact will be re-enabled each time through collision processing (unless recycled), so you will
need to disable the contact every time-step. This function must be thread-safe and must not read
from or write to the Box3D world. It is safe to read data on the shapes and bodies involved, but
don't modify them.
