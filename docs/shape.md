# Shapes {#shapes}

A body may have zero or more shapes. A body with multiple shapes is called a *compound body*.

Shapes hold the following:

- geometry (sphere, capsule, convex hull, triangle mesh, height field, or baked compound)
- density, friction, restitution, rolling resistance
- user material id
- tangent velocity
- collision filtering flags
- parent body id
- user data
- sensor flag

## Shape creation and geometry

Shapes are created by initializing a shape definition and a shape primitive. These are passed to a
creation function specific to each shape type:

- `b3CreateSphereShape()`
- `b3CreateCapsuleShape()`
- `b3CreateHullShape()` and `b3CreateTransformedHullShape()`
- `b3CreateMeshShape()` (static bodies only)
- `b3CreateHeightFieldShape()` (static bodies only)
- `b3CreateBakedCompoundShape()` (static bodies only)

See [Simple Shapes](@ref simple-shapes) and [Complex Shapes](@ref complex-shapes) for geometry
creation details.

```c
b3ShapeDef shapeDef = b3DefaultShapeDef();
shapeDef.density = 1000.0f;
shapeDef.baseMaterial.friction = 0.7f;

b3BoxHull box = b3MakeBoxHull(0.5f, 1.0f, 0.5f);
b3ShapeId myShapeId = b3CreateHullShape(myBodyId, &shapeDef, &box.hull);
```

This creates a box hull shape and attaches it to the body. You do not need to store the shape id
since the shape will automatically be destroyed when the parent body is destroyed. However, you may
wish to store the shape id if you plan to change properties on it later.

> [!note]
> Convex shape geometry (`b3Sphere`, `b3Capsule`, `b3HullData`) is cloned when attached to a body,
> whereas triangle meshes (`b3MeshData`), height fields (`b3HeightFieldData`), and baked compounds
> (`b3CompoundData`) are referenced and must stay alive for the lifetime of the shape.

You can create multiple shapes on a single body. They all can contribute to the mass properties of
the body. These shapes never collide with each other and may overlap.

You can destroy a shape on the parent body. You may do this to model a breakable object. Otherwise
you can just leave the shape alone and let the body destruction take care of destroying the attached
shapes.

```c
bool updateBodyMass = false;
b3DestroyShape(myShapeId, updateBodyMass);
```

Material properties such as density, friction, and restitution are associated with shapes instead of
bodies. Since you can attach multiple shapes to a body, this allows for more possible setups. For
example, you can make a vehicle that is heavier in the front.

## Density

The shape density is used to compute the mass properties of the parent body. Density is in kg/m^3
and defaults to `1000.0f` (the density of water). The density can be zero or positive. You should
generally use similar densities for all your shapes. This will improve stacking stability.

Usually you should set the density in the shape definition.

```c
b3ShapeDef shapeDef = b3DefaultShapeDef();
shapeDef.density = 500.0f;
```

You can change the density after creation and optionally update the body mass properties
immediately. Keep in mind that body mass property computation has a cost that grows proportional to
the number of shapes on the body.

```c
bool updateBodyMass = true;
b3Shape_SetDensity(myShapeId, 500.0f, updateBodyMass);
```

## Surface material

Surface properties are combined in a `b3SurfaceMaterial` structure. This is mainly a convenience
because game editing environments tend to bundle material properties.

```c
b3SurfaceMaterial myMaterial = b3DefaultSurfaceMaterial();
myMaterial.restitution = 0.4f;
shapeDef.baseMaterial = myMaterial;
```

Triangle meshes and height fields can also assign a `b3SurfaceMaterial` per triangle by populating
`shapeDef.materials` and `shapeDef.materialCount`, and referencing those indices from the triangle
material indices. You can update mesh materials later with `b3Shape_SetMeshSurfaceMaterial()`.

## Friction

Friction is used to make objects slide along each other realistically. Box3D supports static and
dynamic friction, but uses the same parameter for both. Box3D attempts to simulate friction
accurately and the friction strength is proportional to the normal force. This is called [Coulomb
friction](https://en.wikipedia.org/wiki/Friction). The friction parameter is usually set between 0
and 1 (default `0.6f`), but can be any non-negative value. A friction value of 0 turns off friction
and a value of 1 makes the friction strong. When the friction force is computed between two shapes,
Box3D must combine the friction parameters of the two parent shapes. This is done with the [geometric
mean](https://en.wikipedia.org/wiki/Geometric_mean):

```c
float mixedFriction = sqrtf(b3Shape_GetFriction(shapeIdA) * b3Shape_GetFriction(shapeIdB));
```

If one shape has zero friction then the mixed friction will be zero.

## Restitution {#restitution}

[Restitution](https://en.wikipedia.org/wiki/Coefficient_of_restitution) is used to make objects
bounce. The restitution value is usually set to be between 0 and 1. Consider dropping a ball on a
table. A value of zero means the ball won't bounce. This is called an *inelastic* collision. A value
of one means the ball's velocity will be exactly reflected. This is called a *perfectly elastic*
collision. Restitution is combined using the following formula.

```c
float restitutionA = b3Shape_GetRestitution(shapeIdA);
float restitutionB = b3Shape_GetRestitution(shapeIdB);
float mixedRestitution = b3MaxFloat(restitutionA, restitutionB);
```

Restitution is combined this way so that you can have a bouncy super ball without having a bouncy
floor.

When a shape develops multiple contacts, restitution is simulated approximately. This is because
Box3D uses a sequential solver. Box3D also uses inelastic collisions when the collision velocity is
small. This is done to prevent jitter. See `b3WorldDef::restitutionThreshold`.

Restitution is solved after the main solver pass using the pre-solve approach velocity. It uses an
iterative loop across all awake bodies. You can control the number of iterations in the world
definition.

```c
// Number of restitution iterations. A higher number can improve accuracy.
worldDef.restitutionIterations = 2;
```

For scenarios like Newton's cradle where impulses need to propagate through a chain of touching
bodies in a single step, you can enable `worldDef.enableRestitutionPropagation` (at higher CPU
cost). See the **Restitution : Restitution Propagation** sample for details.

## Rolling resistance

Normally in a physics engine a sphere or capsule will seem to roll forever on a flat plane. There
can be friction, but without slipping this doesn't remove energy, so the sphere keeps rolling.

Realistic rolling involves some flattening of the contact patch. This leads to rolling resistance
that makes round shapes slow down. The slow down is proportional to the relative size of the contact
patch, which in turn is proportional to the vertical force.

Box3D simulates rolling resistance for spheres and capsules using a non-dimensional parameter. The
maximum torque is computed using that parameter, the shape radius, and the contact normal forces.

```c
max_torque = rolling_resistance * radius * normal_force
```

Then rolling resistance applies a constraint to drive the relative angular velocity to zero, but the
effort is capped by the maximum torque computed above.

This means a sphere can stop rolling, even when on an inclined surface. See the
**Shapes : Rolling Resistance** sample for details.

## User material

Shapes hold a user material identifier. This number can be used for whatever you like. Typically it is used
to identify surface type, such as rock, sand, or wood. Then collision queries and events can be used
to play the appropriate sounds.

The material is set during shape creation:

```c
shapeDef.baseMaterial.userMaterial = 24;
```

Later you can retrieve that material directly from query results or hit events, which also
resolves per-triangle materials on meshes and height fields:

```c
b3RayResult result = b3World_CastRayClosest(myWorldId, origin, translation, b3DefaultQueryFilter());
if (result.hit == true)
{
    uint64_t surfaceType = result.userMaterial;
    MyPlaySound(result.point, surfaceType);
}
```

For convex shapes you can also inspect `b3Shape_GetUserMaterial(shapeId)` or `b3Shape_GetSurfaceMaterial(shapeId).userMaterial`.

## Friction and restitution callbacks {#material-callbacks}

Advanced users can override friction and restitution mixing using `b3FrictionFcn` and
`b3RestitutionFcn`. These should be very lightweight functions because they are called
frequently. See the API reference for details.

```c
float MyFrictionCallback(float frictionA, uint64_t userMaterialA, float frictionB, uint64_t userMaterialB)
{
    if (userMaterialA > userMaterialB)
    {
        return frictionA;
    }

    return frictionB;
}

b3WorldDef worldDef = b3DefaultWorldDef();
worldDef.frictionCallback = MyFrictionCallback;
```

## Tangent velocity

You can assign a local tangent velocity vector (`b3Vec3`) to a shape's surface material. Box3D
projects it onto the contact surface, allowing you to use a shape or mesh triangle as a conveyor
belt. This effect is basically free in the solver and can be useful in some cases.

```c
conveyorBeltShapeDef.baseMaterial.tangentVelocity = (b3Vec3){10.0f, 0.0f, 0.0f};
```

See the **Shapes : Conveyor Belt** and **Shapes : Conveyor Mesh** samples for details.

## Filtering {#filtering}

Collision filtering allows you to efficiently prevent collision between shapes. For example, say you
make a character that rides a bicycle. You want the bicycle to collide with the terrain and the
character to collide with the terrain, but you don't want the character to collide with the bicycle
(because they must overlap). Box3D supports such collision filtering using categories, masks, and
groups.

Box3D supports 64 collision categories. For each shape you can specify which category it belongs to.
You can also specify what other categories this shape can collide with. For example, you could
specify in a multiplayer game that players don't collide with each other. Rather than identifying
all the situations where things should not collide, I recommend identifying all the situations where
things should collide. This way you don't get into situations where you are using [double
negatives](https://en.wikipedia.org/wiki/Double_negative). You can specify which things can collide
using mask bits. For example:

```c
enum MyCategories
{
    PLAYER = 0x00000002,
    MONSTER = 0x00000004,
};

b3ShapeDef playerShapeDef = b3DefaultShapeDef();
b3ShapeDef monsterShapeDef = b3DefaultShapeDef();
playerShapeDef.filter.categoryBits = PLAYER;
monsterShapeDef.filter.categoryBits = MONSTER;

// Players collide with monsters, but not with other players
playerShapeDef.filter.maskBits = MONSTER;

// Monsters collide with players and other monsters
monsterShapeDef.filter.maskBits = PLAYER | MONSTER;
```

Here is the rule for a collision to occur:

```c
uint64_t catA = shapeA.filter.categoryBits;
uint64_t maskA = shapeA.filter.maskBits;
uint64_t catB = shapeB.filter.categoryBits;
uint64_t maskB = shapeB.filter.maskBits;

if ((catA & maskB) != 0 && (catB & maskA) != 0)
{
    // shapes can collide
}
```

Another filtering feature is *collision group*. Collision groups let you specify a group index. You
can have all shapes with the same group index always collide (positive index) or never collide
(negative index). Group indices are usually used for things that are somehow related, like the parts
of a bicycle. In the following example, shape1 and shape2 always collide, but shape3 and shape4
never collide.

```c
shape1Def.filter.groupIndex = 2;
shape2Def.filter.groupIndex = 2;
shape3Def.filter.groupIndex = -8;
shape4Def.filter.groupIndex = -8;
```

Collisions between shapes of different group indices are filtered according to the category and mask
bits. If two shapes have the same non-zero group index, then this overrides the category and mask.
Collision groups have a higher priority than categories and masks.

Note that additional collision filtering occurs automatically in Box3D. Here is a list:

- A shape on a static body can only collide with a dynamic body.
- A shape on a kinematic body can only collide with a dynamic body.
- Shapes on the same body never collide with each other.
- You can optionally enable/disable collision between bodies connected by a joint.

Sometimes you might need to change collision filtering after a shape has already been created. You
can get and set the `b3Filter` structure on an existing shape using `b3Shape_GetFilter()` and
`b3Shape_SetFilter(shapeId, filter, invokeContacts)`. Changing the filter is expensive because it
causes contacts to be destroyed and optionally recreated on the next step.

## Sensors {#sensors}

Sometimes game logic needs to know when two shapes overlap yet there should be no collision
response. This is done by using sensors. A sensor is a shape that detects overlap but does not
produce a response.

You can flag any shape as being a sensor. Sensors may be static, kinematic, or dynamic. Remember
that you may have multiple shapes per body and you can have any mix of sensors and solid shapes.
Sensors can also detect other sensors. Only convex shapes (spheres, capsules, and hulls) may act as
sensor visitors. Sensor shapes have mass like regular shapes. You can set the density to zero if you
don't want a sensor to have mass.

```c
b3ShapeDef shapeDef = b3DefaultShapeDef();
shapeDef.isSensor = true;
```

For both sensors and non-sensors, sensor events must also be enabled. There is a performance cost to
generate sensor events, so they are disabled by default.

```c
shapeDef.enableSensorEvents = true;
```

Both shapes involved must have this flag set to true. This allows a game to disable a specific
sensor using `b3Shape_EnableSensorEvents`.

Sensors are processed at the end of the world step and generate begin and end events without delay.
User operations may cause overlaps to begin or end. These are processed the next time step. Such
operations include:

- destroying a body or shape
- changing a shape filter
- disabling or enabling a body
- setting a body transform
- disabling or enabling sensor events on a shape

Continuous collision sweeps fast shapes against static sensors, and bullets against sensors on any
body that isn't a bullet. So a fast shape passing through one of these sensors still generates a
begin event. The sensor itself is not swept. If you need reliable events for a fast moving sensor, I
recommend using a ray or shape cast. See [Sensors are not swept](@ref sensors-not-swept).

You can access the current sensor overlaps from the previous world step. Be careful because some
shape ids may be invalid due to a shape being destroyed. Use `b3Shape_IsValid` to ensure an
overlapping shape is still valid.

```cpp
// First determine the required array capacity to hold all the overlapping shape ids.
int capacity = b3Shape_GetSensorCapacity(sensorShapeId);
std::vector<b3ShapeId> overlaps;
overlaps.resize(capacity);

// Now get all overlaps and record the actual count
int count = b3Shape_GetSensorData(sensorShapeId, overlaps.data(), capacity);
overlaps.resize(count);

for (int i = 0; i < count; ++i)
{
    b3ShapeId visitorId = overlaps[i];

    // Ensure the visitorId is valid
    if (b3Shape_IsValid(visitorId) == false)
    {
        continue;
    }

    // process overlap using game logic
}
```

Sensor overlap can also be determined using [sensor events](@ref sensor-events).

> [!note]
> A shape cannot start or stop being a sensor. Such a feature would break sensor events,
> potentially causing bugs in game logic.
