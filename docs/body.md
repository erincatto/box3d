# Rigid Bodies {#bodies}

Rigid bodies, or just *bodies*, have position and velocity. You can apply forces, torques, and
impulses to bodies. Bodies have mass and rotational inertia. A rigid body cannot deform. This
assumption greatly simplifies the engine and improves performance.

Bodies carry shapes and move them around in the world. Bodies are always rigid bodies in Box3D. That
means that two shapes attached to the same rigid body never move relative to each other and shapes
attached to the same body don't collide.

Shapes have collision geometry and density. Normally, bodies acquire their mass properties from the
shapes. However, you can override the mass properties after a body is constructed.

You usually keep ids to all the bodies you create. This way you can query the body positions to
update the positions of your graphical entities. You should also keep body ids so you can destroy
them when you are done with them.

Most body properties can be set in the body definition when the body is created and changed later
through the body id. The sections below cover both for each property. `b3BodyDef` documents every
field.

## Creating a body

Before a body is created you must create a body definition (`b3BodyDef`). The body definition holds
the data needed to create and initialize a body correctly.

Because Box3D uses a C API, a function is provided to create a default body definition.

```c
b3BodyDef myBodyDef = b3DefaultBodyDef();
```

This ensures the body definition is valid and this initialization is **mandatory**.

Bodies are created and destroyed using a world id. This lets the world create the body with an
efficient allocator and add the body to the world data structure.

```c
b3BodyId myBodyId = b3CreateBody(myWorldId, &myBodyDef);

// ... do stuff ...

b3DestroyBody(myBodyId);

// Nullify body id for safety
myBodyId = b3_nullBodyId;
```

Box3D does not keep a reference to the body definition or any of the data it holds (except user data
pointers). So you can create temporary body definitions and reuse the same body definitions.

Box3D allows you to avoid destroying bodies by destroying the world directly using
`b3DestroyWorld()`, which does all the cleanup work for you. However, you should be mindful to
nullify body ids that you keep in your application.

When you destroy a body, the attached shapes and joints are automatically destroyed. This has
important implications for how you manage shape and joint ids. You should nullify these ids after
destroying a body.

## Body type {#body-types}

There are three different body types: static, kinematic, and dynamic. `b3_staticBody` is the default.

`b3_staticBody`: A static body does not move under simulation and behaves as if it has infinite
mass. Internally, Box3D stores zero for the mass and the inverse mass. A static body has zero
velocity. Static bodies do not collide with other static or kinematic bodies.

`b3_kinematicBody`: A kinematic body moves under simulation according to its velocity. Kinematic
bodies do not respond to forces. A kinematic body is moved by setting its velocity. A kinematic body
behaves as if it has infinite mass, however, Box3D stores zero for the mass and the inverse mass.
Kinematic bodies do not collide with other kinematic or static bodies. Generally you should use a
kinematic body if you want a shape to be animated and not affected by forces or collisions.

`b3_dynamicBody`: A dynamic body is fully simulated and moves according to forces and torques. A
dynamic body can collide with all body types. A dynamic body should always have finite, non-zero
mass.

```c
b3BodyDef bodyDef = b3DefaultBodyDef();
bodyDef.type = b3_dynamicBody;
```

You should establish the body type at creation because changing the body type later is expensive.

```c
b3Body_SetType(myBodyId, b3_kinematicBody);
b3BodyType bodyType = b3Body_GetType(myBodyId);
```

## Position and rotation {#body-position}

You can initialize the body position and rotation in the body definition. This has far better
performance than creating the body at the world origin and then moving the body.

> [!warning]
> Do not create a body at the origin and then move it. If you create several bodies at
> the origin, then performance will suffer.

A body has two main points of interest. The first point is the body's origin. Shapes and joints are
attached relative to the body's origin. The second point is the center of mass. The center of mass
is determined from the mass distribution of the attached shapes or is explicitly set using
`b3MassData`. Many of Box3D's internal computations use the center of mass position. For example
the body stores the linear velocity for the center of mass, not the body origin.

![Body Origin and Center of Mass](images/center_of_mass.svg)

When you are building the body definition, you may not know where the center of mass is located.
Therefore you specify the position of the body's origin. You may also specify the body's rotation as
a unit quaternion (`b3Quat`). If you later change the mass properties of the body, then the center of
mass may move on the body, but the origin position and body rotation do not change and the attached
shapes and joints do not move.

```c
b3BodyDef bodyDef = b3DefaultBodyDef();
bodyDef.position = b3ToPos((b3Vec3){0.0f, 2.0f, 0.0f});
bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.25f * B3_PI);
```

A rigid body is a frame of reference. You can define shapes and joints in that frame. Those shapes
and joint anchors never move in the local frame of the body.

You can access the position and rotation of a body. This is common when rendering your associated
game object. You can also set the position and rotation, although this is less common since you will
normally use Box3D to simulate movement.

Keep in mind that the Box3D interface uses *radians*.

```c
b3WorldTransform transform = {position, rotation};
b3Body_SetTransform(myBodyId, transform);
transform = b3Body_GetTransform(myBodyId);
b3Pos position = b3Body_GetPosition(myBodyId);
b3Quat rotation = b3Body_GetRotation(myBodyId);
```

> [!important]
> Avoid setting the transform on bodies after creation. Box3D treats this as a teleport
> and may result in undesirable behavior and/or performance problems.

World positions use `b3Pos` and world transforms use `b3WorldTransform`. In the default build these
are aliases for `b3Vec3` and `b3Transform`. They become double precision types in [large world
mode](@ref large-worlds).

You can access the center of mass position in local and world coordinates. Much of the internal
simulation in Box3D uses the center of mass. However, you should normally not need to access it.
Instead you will usually work with the body transform. For example, you may have a body that is a
box whose origin is at one corner, while its center of mass is at the geometric center.

```c
b3Pos worldCenter = b3Body_GetWorldCenter(myBodyId);
b3Vec3 localCenter = b3Body_GetLocalCenter(myBodyId);
```

You can drive a body to a specific transform. This is useful for kinematic bodies.

```c
b3Pos targetPosition = b3ToPos((b3Vec3){42.0f, 10.0f, -100.0f});
b3Quat targetRotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, B3_PI);
b3WorldTransform target = {targetPosition, targetRotation};
float timeStep = 1.0f / 60.0f;
b3Body_SetTargetTransform(myBodyId, target, timeStep, true);
```

## Velocity

You can set the initial linear and angular velocity in the body definition and access them later.
The linear velocity is for the center of mass. Therefore, the linear velocity may change if the mass
properties change. In 3D, angular velocity is a `b3Vec3` whose direction is the axis of rotation and
whose magnitude is the rotation rate in radians per second.

```c
bodyDef.linearVelocity = (b3Vec3){5.0f, 0.0f, 0.0f};
bodyDef.angularVelocity = (b3Vec3){0.0f, 1.0f, 0.0f};

b3Body_SetLinearVelocity(myBodyId, linearVelocity);
b3Body_SetAngularVelocity(myBodyId, angularVelocity);
b3Vec3 linearVelocity = b3Body_GetLinearVelocity(myBodyId);
b3Vec3 angularVelocity = b3Body_GetAngularVelocity(myBodyId);
```

## Mass data {#mass-data}

A body in 3D has mass (scalar), center of mass (`b3Vec3`), and a rotational inertia tensor
(`b3Matrix3`) about the center of mass. For static and kinematic bodies, the mass and rotational
inertia are set to zero.

Normally the mass properties of a body are established automatically when shapes are added to the
body. You can also adjust the mass of a body at run-time. This is usually done when you have special
game scenarios that require altering the mass.

```c
b3MassData myMassData = {0};
myMassData.mass = 10.0f;
myMassData.center = (b3Vec3){0.0f, 0.0f, 0.0f};
myMassData.inertia = (b3Matrix3){
    .cx = {10.0f, 0.0f, 0.0f},
    .cy = {0.0f, 10.0f, 0.0f},
    .cz = {0.0f, 0.0f, 10.0f},
};
b3Body_SetMassData(myBodyId, myMassData);
```

After setting a body's mass directly, you may wish to revert to the mass determined by the shapes.
You can do this with:

```c
b3Body_UpdateMassFromShapes(myBodyId);
```

The body's mass data is available through the following functions:

```c
float mass = b3Body_GetMass(myBodyId);
b3Matrix3 localInertia = b3Body_GetLocalRotationalInertia(myBodyId);
b3Vec3 localCenter = b3Body_GetLocalCenter(myBodyId);
b3MassData massData = b3Body_GetMassData(myBodyId);
```

Computing the mass data can become expensive if a body has many shapes. In that case you can defer
mass computation so it is done all at once after all shapes have been created:

```c
b3ShapeDef shapeDef = b3DefaultShapeDef();
shapeDef.updateBodyMass = false;
for (int i = 0; i < 100; ++i)
{
    b3Sphere sphere = {.center = {2.0f * i, 0.0f, 0.0f}, .radius = 0.5f};
    b3CreateSphereShape(myBodyId, &shapeDef, &sphere);
}
b3Body_UpdateMassFromShapes(myBodyId);
```

This turns an O(N^2) computation into an O(N) computation.

## Damping

Damping is used to reduce the world velocity of bodies. Damping is different than friction because
friction only occurs with contact. Damping is not a replacement for friction and the two effects are
used together.

Damping parameters are non-negative. Normally you will use a damping value between 0 and 1. I
generally do not use linear damping because it makes bodies look like they are floating.

```c
bodyDef.linearDamping = 0.0f;
bodyDef.angularDamping = 0.1f;

b3Body_SetLinearDamping(myBodyId, 0.0f);
b3Body_SetAngularDamping(myBodyId, 0.1f);
```

Damping is approximated to improve performance. At small damping values the damping effect is mostly
independent of the time step. At larger damping values, the damping effect will vary with the time
step. This is not an issue if you use a fixed time step (recommended).

Here's some math for the curious. A first-order differential equation for velocity damping is:

\f[ \frac{dv}{dt} + c v = 0 \f]

The solution with initial velocity \f$v_0\f$ is \f[ v = v_0 e^{-c t} \f]

Across a single time step \f$h\f$ the velocity evolves like so \f[ v(t + h) = v_0 e^{-c (t + h)} =
v_0 e^{-c t} e^{-c h} = v(t) e^{-c h} \f]

Using the [Pade approximation](https://en.wikipedia.org/wiki/Pad%C3%A9_table) for the exponential
function gives the update formula: \f[ v(t + h) \approx \frac{1}{1 + c h} v(t) \f]

This is the formula used in the Box3D solver.

## Gravity scale

You can use the gravity scale to adjust the gravity on a single body. Be careful though, a large
gravity magnitude can decrease stability.

```c
// Set the gravity scale to zero so this body will float
bodyDef.gravityScale = 0.0f;

b3Body_SetGravityScale(myBodyId, 0.0f);
```

## Sleep {#sleep}

What does sleep mean? Well it is expensive to simulate bodies, so the less we have to simulate the
better. When a body comes to rest we would like to stop simulating it.

When Box3D determines that a body (or group of bodies) has come to rest, the body enters a sleep
state which has very little CPU overhead. If a body is awake and collides with a sleeping body, then
the sleeping body wakes up. Bodies will also wake up if a joint or contact attached to them is
destroyed. You can also wake a body manually.

The body definition lets you specify whether a body can sleep and whether a body is created
sleeping.

```c
bodyDef.enableSleep = true;
bodyDef.isAwake = true;
```

The `isAwake` flag is ignored if `enableSleep` is false.

You can change these later.

```c
b3Body_EnableSleep(myBodyId, false);
bool isSleepEnabled = b3Body_IsSleepEnabled(myBodyId);
b3Body_SetAwake(myBodyId, true);
bool isAwake = b3Body_IsAwake(myBodyId);
```

## Fixed rotation {#fixed-rotation}

You may want a body that translates but never rotates, such as a character. Set `isRotationFixed` on
the body definition:

```c
bodyDef.isRotationFixed = true;
```

Fixed rotation gives the body zero inverse rotational inertia, so contacts and joints cannot spin
it. The body still has its full mass and rotational inertia, so turning fixed rotation off later
restores the original behavior.

```c
b3Body_SetRotationFixed(myBodyId, false);
bool isFixedRotation = b3Body_IsRotationFixed(myBodyId);
```

To restrict a body to a point, a line, or a plane, use a [motion lock joint](@ref motion-lock-joint).

## Bullets {#bullets}

Game simulation usually generates a sequence of transforms that are played at some frame rate. This
is called discrete simulation. In discrete simulation, rigid bodies can move by a large amount in
one time step. If a physics engine doesn't account for the large motion, you may see some objects
incorrectly pass through each other. This effect is called *tunneling*.

By default, Box3D uses continuous collision detection (CCD) to prevent dynamic bodies from tunneling
through static bodies. This is done by sweeping shapes from their old position to their new
positions. The engine looks for new collisions during the sweep and computes the time of impact
(TOI) for these collisions. Bodies are moved to their first TOI at the end of the time step.

Normally CCD is not used between dynamic bodies. This is done to keep performance reasonable. In
some game scenarios you need dynamic bodies to use CCD. For example, you may want to shoot a high
speed bullet at a stack of dynamic bricks. Without CCD, the bullet might tunnel through the bricks.

Fast moving objects in Box3D can be configured as *bullets*. Bullets will perform CCD with all body
types, but **not** other bullets. You should decide what bodies should be bullets based on your game
design. If you decide a body should be treated as a bullet, use the following setting.

```c
bodyDef.isBullet = true;

b3Body_SetBullet(myBodyId, true);
bool isBullet = b3Body_IsBullet(myBodyId);
```

The bullet flag only affects dynamic bodies. I recommend using bullets sparingly. See the
**Continuous : Bullet vs Stack** sample for an example.

### Safety factor

Box3D speeds up continuous collision detection (CCD) by skipping expensive work when shapes are
moving slowly and have no risk of tunneling. In some cases you may wish a body to use CCD even when
moving slowly. Or perhaps you want a body to never use CCD. You can achieve both of these using the
non-dimensional safety factor:

```c
// Engage CCD when movement is a hundred times slower than the tunneling speed.
bodyDef.safetyFactor = 0.01f;

// Effectively disable CCD using a large safety factor.
b3Body_SetSafetyFactor(myBodyId, 1000.0f);
```

See the **Continuous : Safety Factor** sample for details.

### Fast rotation

Normally angular speed per step is clamped to `B3_MAX_ROTATION` (45 degrees) to keep continuous
collision reliable. For axially symmetric bodies that spin rapidly around their axis of symmetry,
such as vehicle wheels, you can disable this clamp with `bodyDef.allowFastRotation = true` or
`b3Body_AllowFastRotation()`.

## Disabling

You may wish a body to be created but not participate in collision or simulation. This state is
similar to sleeping except the body will not be woken by other bodies and the body's shapes will not
collide with anything. This means the body will not participate in collisions, ray casts, etc.

You can create a body as disabled and later enable it.

```c
bodyDef.isEnabled = false;

// Later ...
b3Body_SetEnabled(myBodyId, true);
b3Body_SetEnabled(myBodyId, false);
bool isEnabled = b3Body_IsEnabled(myBodyId);
```

Joints may be connected to disabled bodies. These joints will not be simulated. You should be
careful when you enable a body that its joints are not distorted.

Note that enabling a body is almost as expensive as creating the body from scratch. So you should
not use body disabling for streaming worlds. Instead, use creation/destruction for streaming worlds
to save memory.

Body disabling is a convenience and is generally not good for performance.

## User data {#user-data}

Worlds, bodies, shapes, and joints allow you to attach user data as a `void*`. This is handy when
you are examining Box3D data structures and you want to determine how they relate to the objects in
your game engine.

For example, it is typical to attach an entity pointer to the rigid body on that entity. This sets
up a circular reference. If you have the entity, you can get the body. If you have the body, you can
get the entity.

```c
GameEntity* entity = GameCreateEntity();
b3BodyDef bodyDef = b3DefaultBodyDef();
bodyDef.userData = entity;
entity->bodyId = b3CreateBody(myWorldId, &bodyDef);
```

This is useful when you receive results from a query such as a ray-cast or event and you want to get
back to your game object. You can acquire the user data from a body using `b3Body_GetUserData()`
and change it with `b3Body_SetUserData()`. Worlds, shapes, and joints provide matching
`SetUserData()` and `GetUserData()` functions. Here are some examples of cases where you would need
the user data:

- Applying damage to an entity using a collision result.
- Playing a scripted event if the player is inside an axis-aligned box.
- Accessing a game structure from a body movement event.

Keep in mind that user data is optional and you can put anything in it. However, you should be
consistent. For example, if you want to store an entity pointer on one body, you should keep an
entity pointer on all bodies. Don't store a `GameEntity` pointer on one body, and a `ParticleSystem`
pointer on another body. Casting a `GameEntity` to a `ParticleSystem` pointer may lead to a crash.

Box3D never frees user data. Destroying a body, or the world, does not delete what user data points
to. So don't allocate user data just for the body:

```c
// Leaks when the body is destroyed.
bodyDef.userData = new MyBodyData;
```

Point user data at an object your game already owns and destroys, such as the entity. Or store an
integer id with a cast, which needs no lifetime management.

## Forces and impulses

You can apply forces, torques, and impulses to a body. When you apply a force or an impulse, you can
provide a world point where the load is applied. This often results in a torque about the center of
mass.

```c
b3Body_ApplyForce(myBodyId, force, worldPoint, wake);
b3Body_ApplyTorque(myBodyId, torque, wake);
b3Body_ApplyLinearImpulse(myBodyId, linearImpulse, worldPoint, wake);
b3Body_ApplyAngularImpulse(myBodyId, angularImpulse, wake);
```

Applying a force, torque, or impulse optionally wakes the body. If you don't wake the body and it is
asleep, then the force or impulse will be ignored.

You can also apply a force and linear impulse to the center of mass to avoid rotation.

```c
b3Body_ApplyForceToCenter(myBodyId, force, wake);
b3Body_ApplyLinearImpulseToCenter(myBodyId, linearImpulse, wake);
```

> [!warning]
> Since Box3D uses sub-stepping, you should not apply a steady impulse for several
> frames. Instead you should apply a force which Box3D will spread out evenly across the sub-steps,
> resulting in smoother movement.

You can also apply aerodynamic wind using `b3Shape_ApplyWind()` (**Shapes : Wind**), which considers
the projected area of the shape and generates drag and lift forces, and water buoyancy using
`b3Shape_ApplyBuoyancy()` (**Shapes : Buoyancy**).

`b3World_Explode()` efficiently applies a radial explosion in a spherical region and uses each
shape's projected area and `explosionScale`.

## Coordinate transformations

The body has some utility functions to help you transform points and vectors between local and world
space. If you don't understand these concepts, I recommend reading "Essential Mathematics for Games
and Interactive Applications" by Jim Van Verth and Lars Bishop.

```c
b3Pos worldPoint = b3Body_GetWorldPoint(myBodyId, localPoint);
b3Vec3 worldVector = b3Body_GetWorldVector(myBodyId, localVector);
b3Vec3 localPoint = b3Body_GetLocalPoint(myBodyId, worldPoint);
b3Vec3 localVector = b3Body_GetLocalVector(myBodyId, worldVector);
```

## Accessing shapes and joints

You can access the shapes on a body. You can get the number of shapes first.

```c
int shapeCount = b3Body_GetShapeCount(myBodyId);
```

If you have bodies with many shapes, you can allocate an array or if you know the number is limited
you can use a fixed size array.

```c
b3ShapeId shapeIds[10];
int returnCount = b3Body_GetShapes(myBodyId, shapeIds, 10);

for (int i = 0; i < returnCount; ++i)
{
    b3ShapeId shapeId = shapeIds[i];

    // do something with shapeId
}
```

You can similarly get an array of the joints on a body using `b3Body_GetJointCount()` and
`b3Body_GetJoints()`.

## Body events

Box3D can report the bodies that moved during each time step, which is more efficient than reading
the transform of every body. See [Body events](@ref body-events).
