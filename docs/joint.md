# Joints {#joints}

Joints are used to constrain bodies to the world or to each other. Typical examples in games include
ragdolls, doors, vehicles, and chains. Joints can be combined in many different ways to create
interesting motions.

Some joints provide limits so you can control the range of motion. Some joints provide motors which
can be used to drive the joint at a prescribed speed until a prescribed force/torque is exceeded.
And some joints provide springs with damping.

Joint motors can be used in many ways. You can use motors to control position by specifying a joint
velocity that is proportional to the difference between the actual and desired position. You can
also use motors to simulate joint friction, as shown for the [revolute joint](@ref revolute-joint).

## Creating a joint {#joint-lifetime}

Each joint type has an associated joint definition. Joints are created using creation functions
supplied for each joint type. They are destroyed with a shared function. All joint types share a
single id type `b3JointId`.

Here's an example of the lifetime of a revolute joint:

```c
b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
jointDef.base.bodyIdA = myBodyA;
jointDef.base.bodyIdB = myBodyB;
jointDef.base.localFrameA.p = (b3Vec3){0.0f, 0.0f, 0.0f};
jointDef.base.localFrameB.p = (b3Vec3){1.0f, 2.0f, 0.0f};

b3JointId myJointId = b3CreateRevoluteJoint(myWorldId, &jointDef);

// ... do stuff ...

bool wakeAttached = true;
b3DestroyJoint(myJointId, wakeAttached);
myJointId = b3_nullJointId;
```

It is always good to nullify your ids after they are destroyed.

Joint lifetime is related to body lifetime. Joints cannot exist detached from a body. So when a body
is destroyed, all joints attached to that body are automatically destroyed. This means you need to
be careful to avoid using joint ids when the attached body was destroyed. Box3D will assert if you
use a dangling joint id.

> [!important]
> Joints are destroyed when an attached body is destroyed.

Fortunately you can check if your joint id is valid.

```c
if (b3Joint_IsValid(myJointId) == false)
{
    myJointId = b3_nullJointId;
}
```

This is certainly useful, but should not be overused because if you are creating and destroying many
joints, this may eventually alias to a different joint. Joint ids have a limit of 64k generations.

If a joint is connected to a disabled body, that joint is effectively disabled. When both bodies on
a joint become enabled, the joint will automatically be enabled as well. In other words, you do not
need to explicitly enable or disable a joint.

## Common joint properties

Every joint definition holds a base `b3JointDef` with the properties shared by all joint types. Most
of these can also be accessed after creation using the `b3Joint_*` functions. The rest of the joint
definition data depends on the joint type. I cover these in the joint sections below.

### Bodies and local frames

All joints are connected between two different bodies. One body may be static. Joints between
static and/or kinematic bodies are allowed, but have no effect.

Many joint definitions require that you provide some geometric data. A joint is defined by two local
frames, one fixed in each attached body (`base.localFrameA` and `base.localFrameB`). The frame
origin is the anchor point and the frame rotation orients the joint axes and reference frame. Box3D
requires these frames to be specified in local coordinates. This way the joint can be specified even
when the current body transforms violate the joint constraint.

You can get the type and bodies of a joint, and get or change the local frames.

```c
b3JointType jointType = b3Joint_GetType(myJointId);
b3BodyId bodyIdA = b3Joint_GetBodyA(myJointId);
b3BodyId bodyIdB = b3Joint_GetBodyB(myJointId);
b3Transform localFrameA = b3Joint_GetLocalFrameA(myJointId);
b3Transform localFrameB = b3Joint_GetLocalFrameB(myJointId);
b3Joint_SetLocalFrameA(myJointId, localFrameA);
b3Joint_SetLocalFrameB(myJointId, localFrameB);
```

Changing a local frame does not wake the attached bodies. Use `b3Joint_WakeBodies()` if they may be
asleep.

### Connected collision

By default the bodies attached to a joint don't collide with each other. Set `enableCollision` to
allow collision between two connected bodies.

```c
jointDef.base.enableCollision = true;

b3Joint_EnableCollision(myJointId, false);
bool isCollisionEnabled = b3Joint_IsCollisionEnabled(myJointId);
```

### User data

You can specify user data for any joint type.

```c
jointDef.base.userData = myGameJoint;

b3Joint_SetUserData(myJointId, myGameJoint);
void* myUserData = b3Joint_GetUserData(myJointId);
```

### Constraint tuning

Joints are soft constraints. The stiffness of the constraint is set by `constraintHertz` and
`constraintDampingRatio`, which default to 60 Hertz and a damping ratio of 2. This is an advanced
feature and you should normally keep the defaults. See
[Soft joints and mass ratios](@ref soft-joints) for when to change them.

```c
jointDef.base.constraintHertz = 30.0f;
jointDef.base.constraintDampingRatio = 2.0f;

b3Joint_SetConstraintTuning(myJointId, 30.0f, 2.0f);
```

You can measure how far a joint is from satisfying its constraint. This does not include movement
the joint allows, such as sliding within a limit.

```c
float linearSeparation = b3Joint_GetLinearSeparation(myJointId);
float angularSeparation = b3Joint_GetAngularSeparation(myJointId);
```

### Reaction force

All joints have a reaction force and torque. Reaction forces are related to the [free body
diagram](https://en.wikipedia.org/wiki/Free_body_diagram). The Box3D convention is that the reaction
force is applied to body B at the anchor point. You can use reaction forces to break joints or
trigger other game events. These functions may do some computations, so don't call them if you don't
need the result.

```c
b3Vec3 force = b3Joint_GetConstraintForce(myJointId);
b3Vec3 torque = b3Joint_GetConstraintTorque(myJointId);
```

### Force and torque thresholds

You can use joint force and torque thresholds to get joint events when those thresholds are
exceeded. Set them with `forceThreshold` and `torqueThreshold` in the definition, or later with
`b3Joint_SetForceThreshold()` and `b3Joint_SetTorqueThreshold()`. See
[Joint events](@ref joint-events).

### Draw scale

`drawScale` sets the size of the joint in debug drawing. The default matches the length units per
meter.

## Distance joint {#distance-joint}

One of the simplest joints is a distance joint which says that the distance between two points on
two bodies must be constant. When you specify a distance joint the two bodies should already be in
place. Then you specify the two anchor points in local coordinates. The first anchor point is
connected to body A, and the second anchor point is connected to body B. These points imply the
length of the distance constraint.

![Distance Joint](images/distance_joint.svg)

Here is an example of a distance joint definition. In this case I decided to allow the bodies to
collide.

```c
b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = (b3Vec3){1.0f, -3.0f, 0.0f};
jointDef.base.localFrameB.p = (b3Vec3){0.0f, 0.5f, 0.0f};
b3Pos anchorA = b3Body_GetWorldPoint(myBodyIdA, jointDef.base.localFrameA.p);
b3Pos anchorB = b3Body_GetWorldPoint(myBodyIdB, jointDef.base.localFrameB.p);
jointDef.restLength = b3Length(b3SubPos(anchorB, anchorA));
jointDef.base.enableCollision = true;

b3JointId myJointId = b3CreateDistanceJoint(myWorldId, &jointDef);
```

The distance joint can also be made soft, like a spring-damper connection. Softness is achieved by
enabling the spring and tuning two values in the definition: Hertz and damping ratio.

```c
jointDef.enableSpring = true;
jointDef.hertz = 2.0f;
jointDef.dampingRatio = 0.5f;
```

The hertz is the frequency of a [harmonic
oscillator](https://en.wikipedia.org/wiki/Harmonic_oscillator) (like a guitar string). Typically the
frequency should be less than half the frequency of the time step. So if you are using a 60Hz time
step, the frequency of the distance joint should be less than 30Hz. The reason is related to the
[Nyquist frequency](https://en.wikipedia.org/wiki/Nyquist_frequency).

The damping ratio controls how fast the oscillations dissipate. A damping ratio of one is [critical
damping](https://en.wikipedia.org/wiki/Damping) and prevents oscillation.

It is also possible to define a minimum and maximum length for the distance joint. You can even
motorize the distance joint to adjust its length dynamically. See `b3DistanceJointDef` and the
**Joints : Distance Joint** sample for details.

## Filter joint {#filter-joint}

Sometimes you want to prevent collision between two specific bodies and `b3Filter` is too broad.
This is common in ragdolls where shapes can overlap even when not connected by other types of
joints. The filter joint solves this problem. It applies no constraint, but uses the ability of all
joint types to disable collision between connected bodies.

The filter joint doesn't have any per-step computation, so it is essentially free. The main cost is
memory.

```c
b3FilterJointDef jointDef = b3DefaultFilterJointDef();
jointDef.base.bodyIdA = bodyId1;
jointDef.base.bodyIdB = bodyId2;
b3CreateFilterJoint(myWorldId, &jointDef);
```

See the **Joints : Filter** sample for details.

## Motion lock joint {#motion-lock-joint}

The motion lock joint restricts the motion of body B relative to frame A. Each linear lock keeps
the origin of frame B from moving along that axis of frame A, so locking two axes gives a point on
a line, one axis gives a point on a plane, and all three give a point to point lock. The angular
lock keeps the z-axis of frame B parallel to the z-axis of frame A and leaves spin about that axis
free. A linear lock along z plus the angular lock gives planar 2D motion. Use
[fixed rotation](@ref fixed-rotation) on the body to stop all rotation.

```c
b3MotionLockJointDef jointDef = b3DefaultMotionLockJointDef();
jointDef.base.bodyIdA = myGroundId;
jointDef.base.bodyIdB = myBodyId;
jointDef.base.localFrameA.p = b3Body_GetLocalPoint(myGroundId, b3Body_GetWorldCenter(myBodyId));
jointDef.base.localFrameB.p = b3Body_GetLocalCenter(myBodyId);
jointDef.lockLinearZ = true;
jointDef.lockAngularXY = true;

b3JointId myJointId = b3CreateMotionLockJoint(myWorldId, &jointDef);
```

Locks can be toggled at runtime. Toggling a lock clears its accumulated impulse.

```c
b3MotionLockJoint_EnableLinearLock(myJointId, 0, true);
bool isLocked = b3MotionLockJoint_IsLinearLockEnabled(myJointId, 1);
b3MotionLockJoint_EnableAngularLock(myJointId, false);
```

Anchor frame B at the center of mass when you can. Against a static body this lets the solver
handle each locked axis independently with no rotational coupling. See the
**Joints : Motion Lock Joint** sample for details.

### Zero inverse mass instability

Fixed rotation is implemented by giving a body zero inverse rotational inertia. This works well and
has no drawbacks. It is tempting to lock translation the same way, by giving the body zero inverse
mass. Unfortunately, this can destabilize joints attached to the body.

![Zero Inverse Mass](images/zero_inverse_mass.svg)

Consider a body with zero inverse mass. Setting the inverse mass to zero pins the center of mass
while letting the body rotate freely. Attaching a revolute joint to the body adds a second pin.
These two pins can fight each other with infinite force. Understanding this requires diving into the
constraint math.

The joint pivot \f$\mathbf{p}_B\f$ sits on the body at an offset \f$\mathbf{r}\f$ from the center of
mass and the target pivot \f$\mathbf{p}_A\f$ sits on the ground at a distance \f$w\f$ from the
center of mass. Rotation moves \f$\mathbf{p}_B\f$ along a circle of radius
\f$r = \|\mathbf{r}\|\f$, so if \f$w \neq r\f$ no rotation can bring the pivots together. This is a
door slightly too narrow for its frame.

The joint solver builds an effective mass matrix \f$K\f$ for the pivot. With zero inverse mass
only the angular part remains. The separation \f$\mathbf{d}\f$ points from \f$\mathbf{p}_B\f$ to
\f$\mathbf{p}_A\f$. Its length is the position error \f$C\f$ and its direction is \f$\mathbf{n}\f$.

\f[
\mathbf{d} = \mathbf{p}_A - \mathbf{p}_B, \qquad C = \|\mathbf{d}\|, \qquad \mathbf{n} = \frac{\mathbf{d}}{\|\mathbf{d}\|}
\f]

The stiffness along \f$\mathbf{n}\f$ is

\f[
k = \mathbf{n}^T K \mathbf{n} = (\mathbf{r} \times \mathbf{n})^T I^{-1} (\mathbf{r} \times \mathbf{n})
\f]

![Stiffness and Impulse](images/zero_inverse_stiffness.svg)

The impulse that removes the position error is \f$|\lambda| = C / k\f$. As the body swings,
\f$\mathbf{p}_B\f$ and \f$\mathbf{p}_A\f$ come into radial alignment with the center of mass and
\f$\mathbf{n}\f$ turns parallel to \f$\mathbf{r}\f$. Rotation loses influence on the error,
\f$k \to 0\f$, and \f$|\lambda| \to \infty\f$ while \f$C\f$ stays finite. The solver applies
enormous impulses and the body jitters or explodes. Any joint that reaches the body through an
offset suffers the same failure, including the prismatic and distance joints.

The motion lock joint avoids this problem by not setting the inverse mass to zero. The lock is a
separate constraint, so the center of mass can translate slightly as the solver seeks to balance all
the constraints. The pivot can then move along \f$\mathbf{r}\f$, \f$k \geq m^{-1}\f$, and the
conflict settles as a small error instead of exploding.

## Motor joint {#motor-joint}

A motor joint lets you control the motion of a body using a linear and angular spring. You can set
the maximum spring force and torque that will be applied to reach the target position and rotation.
If the body is blocked, it will stop and the contact forces will be proportional to the maximum
motor force and torque.

My preferred way of achieving movement control is to connect a dynamic body to a kinematic body
using a motor joint. Then drive the kinematic body using `b3Body_SetTargetTransform()`. This way no
transforms or joint frames are set directly, which lets the simulation smooth out the forces.

You can also use the motor joint to control the velocity of a body. This is useful in cases where
you don't care about the precise position or rotation. For example, when the player is applying
input to move a body you can use a motor joint with a specified velocity and maximum force to move
the body according to the player's goals while still respecting collision.

See `b3MotorJointDef` and the **Joints : Motor Joint** sample for details.

### Mouse dragging

There is no dedicated mouse joint. The samples drag bodies by creating a kinematic body at the
picked world point and attaching a motor joint with a linear spring between the kinematic body and
the picked body. Each frame the kinematic body is driven along the camera plane toward the cursor
with `b3Body_SetTargetTransform()` and the motor spring pulls the picked body along. The maximum
spring force limits violent reactions when multiple dynamic bodies interact. See `Sample::MouseDown()`
in the samples for the details.

## Mover joint

The mover joint moves a body using velocity commands. It is only intended for use with the dynamic
character mover, so it is documented there. See [Mover joint](@ref mover-joint).

## Parallel joint {#parallel-joint}

The parallel joint constrains the z-axis of frame B to remain parallel to the z-axis of frame A
using a damped spring with a maximum torque limit. This is useful for keeping a body upright without
constraining its translation or spin about the aligned axis.

![Parallel Joint](images/parallel_joint.svg)

```c
b3ParallelJointDef jointDef = b3DefaultParallelJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.hertz = 5.0f;
jointDef.dampingRatio = 0.7f;
jointDef.maxTorque = 200.0f;

b3JointId myJointId = b3CreateParallelJoint(myWorldId, &jointDef);
```

You can adjust the spring and torque limit at runtime:

```c
b3ParallelJoint_SetSpringHertz(myJointId, 8.0f);
b3ParallelJoint_SetSpringDampingRatio(myJointId, 0.5f);
b3ParallelJoint_SetMaxTorque(myJointId, 500.0f);
```

See the **Joints : Parallel Spring** sample for details.

## Pogo joint

The pogo joint is a damped spring that holds a body above the ground. It is only intended for use
with the dynamic character mover, so it is documented there. See [Pogo joint](@ref pogo-joint).

## Prismatic joint {#prismatic-joint}

A prismatic joint (also called a *slider* joint) allows for relative translation of two bodies along
the x-axis of local frame A. A prismatic joint prevents relative rotation. Therefore, a prismatic
joint has a single degree of freedom.

![Prismatic Joint](images/prismatic_joint.svg)

The prismatic joint definition is similar to the [revolute joint](@ref revolute-joint) description;
just substitute translation for angle and force for torque. Using this analogy provides an example
prismatic joint definition with a joint limit and a friction motor:

```c
b3Pos worldPivot = b3ToPos((b3Vec3){10.0f, -4.0f, 0.0f});
b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = b3Body_GetLocalPoint(myBodyIdA, worldPivot);
jointDef.base.localFrameB.p = b3Body_GetLocalPoint(myBodyIdB, worldPivot);
jointDef.lowerTranslation = -5.0f;
jointDef.upperTranslation = 2.5f;
jointDef.enableLimit = true;
jointDef.maxMotorForce = 1.0f;
jointDef.motorVelocity = 0.0f;
jointDef.enableMotor = true;

b3JointId myJointId = b3CreatePrismaticJoint(myWorldId, &jointDef);
```

Orient `localFrameA.q` and `localFrameB.q` so that the local x-axis aligns with your desired sliding
direction.

The prismatic joint translation is zero when the local frame origins coincide. I recommend having
the prismatic anchor points close to the center of mass of the two bodies. This will improve joint
stiffness.

Using a prismatic joint is similar to using a revolute joint. Here are the relevant functions:

```c
float b3PrismaticJoint_GetTranslation(b3JointId jointId);
float b3PrismaticJoint_GetVelocity(b3JointId jointId);
float b3PrismaticJoint_GetMotorForce(b3JointId jointId);
void b3PrismaticJoint_SetMotorVelocity(b3JointId jointId, float motorVelocity);
void b3PrismaticJoint_SetMaxMotorForce(b3JointId jointId, float force);
```

See the **Joints : Prismatic** sample for details.

## Revolute joint {#revolute-joint}

A revolute joint (also called a *hinge* or *pin* joint) forces two bodies to share a common anchor
point and allows relative rotation about a single axis — the z-axis of the local frames. The
revolute joint has a single rotational degree of freedom, called the joint angle.

![Revolute Joint](images/revolute_joint.svg)

Like all joints, the anchor points and frame orientations are specified in local coordinates.
However, you can use the body utility functions to simplify this.

```c
b3Pos worldPivot = b3ToPos((b3Vec3){10.0f, -4.0f, 0.0f});
b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = b3Body_GetLocalPoint(myBodyIdA, worldPivot);
jointDef.base.localFrameB.p = b3Body_GetLocalPoint(myBodyIdB, worldPivot);

b3JointId myJointId = b3CreateRevoluteJoint(myWorldId, &jointDef);
```

The revolute joint angle is measured as the rotation of frame B relative to frame A about the shared
z-axis, following the right-hand rule. Like all angles in Box3D, the revolute angle is measured in
radians. By convention the revolute joint angle is zero when the two joint frames have equal world
rotations. You can offset this by rotating one of the local frames.

In some cases you might wish to control the joint angle. For this, the revolute joint can simulate a
joint limit and/or a motor.

A joint limit forces the joint angle to remain between a lower and upper angle. The limit will apply
as much torque as needed to make this happen. The lower and upper limit are defined in the joint
frame of body A and control the relative rotation of the joint frame of body B.

A joint motor allows you to specify the joint speed. The speed can be negative or positive. A motor
can have infinite torque, but this is usually not desirable. Recall the eternal question:

> *What happens when an irresistible force meets an immovable object?*

I can tell you it's not pretty. So you can provide a maximum torque for the joint motor. The joint
motor will maintain the specified speed unless the required torque exceeds the specified maximum.
When the maximum torque is exceeded, the joint will slow down and can even reverse.

You can use a joint motor to simulate joint friction. Just set the joint speed to zero, and set the
maximum torque to some small, but significant value. The motor will try to prevent the joint from
rotating, but will yield to a significant load.

Here's a revision of the revolute joint definition above; this time the joint has a limit and a
motor enabled. The motor is set up to simulate joint friction.

```c
b3Pos worldPivot = b3ToPos((b3Vec3){10.0f, -4.0f, 0.0f});
b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = b3Body_GetLocalPoint(myBodyIdA, worldPivot);
jointDef.base.localFrameB.p = b3Body_GetLocalPoint(myBodyIdB, worldPivot);
jointDef.lowerAngle = -0.5f * B3_PI; // -90 degrees
jointDef.upperAngle = 0.25f * B3_PI; // 45 degrees
jointDef.enableLimit = true;
jointDef.maxMotorTorque = 10.0f;
jointDef.motorVelocity = 0.0f;
jointDef.enableMotor = true;
```

You can access a revolute joint's current angle, angular velocity, motor velocity, and motor torque.

```c
float angleInRadians = b3RevoluteJoint_GetAngle(myJointId);
float velocity = b3RevoluteJoint_GetVelocity(myJointId);
float motorVelocity = b3RevoluteJoint_GetMotorVelocity(myJointId);
float currentTorque = b3RevoluteJoint_GetMotorTorque(myJointId);
```

You can also update the motor parameters each step.

```c
b3RevoluteJoint_SetMotorVelocity(myJointId, 20.0f);
b3RevoluteJoint_SetMaxMotorTorque(myJointId, 100.0f);
```

Joint motors have some interesting abilities. You can update the joint speed every time step so you
can make the joint move back-and-forth like a sine-wave or according to whatever function you want.

```c
// ... Game Loop Begin ...

b3RevoluteJoint_SetMotorVelocity(myJointId, cosf(0.5f * time));

// ... Game Loop End ...
```

You can also use joint motors to track a desired joint angle. For example:

```c
// ... Game Loop Begin ...

float angleError = b3RevoluteJoint_GetAngle(myJointId) - angleTarget;
float gain = 0.1f;
b3RevoluteJoint_SetMotorVelocity(myJointId, -gain * angleError);

// ... Game Loop End ...
```

Generally your gain parameter should not be too large. Otherwise your joint may become unstable. See
the **Joints : Revolute**, **Joints : Door**, and **Joints : Bridge** samples for details.

## Spherical joint {#spherical-joint}

A spherical joint (also called a *ball-in-socket* or *point-to-point* joint) fixes a point on body B
to a point on body A and allows free rotation about all three axes. This gives 3 rotational degrees
of freedom with no relative translation.

![Spherical Joint](images/spherical_joint.svg)

The cone limit restricts how far the z-axis of frame B can swing away from the z-axis of frame A.
The twist limit restricts rotation about the z-axis of frame B.

```c
b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;

// Cone limit: allows 45 degrees of swing in any direction
jointDef.enableConeLimit = true;
jointDef.coneAngle = 0.25f * B3_PI; // half-angle, radians

// Twist limit: +/- 30 degrees of twist about z
jointDef.enableTwistLimit = true;
jointDef.lowerTwistAngle = -B3_PI / 6.0f;
jointDef.upperTwistAngle = B3_PI / 6.0f;

b3JointId myJointId = b3CreateSphericalJoint(myWorldId, &jointDef);
```

At runtime you can query and adjust the limits:

```c
b3SphericalJoint_EnableConeLimit(myJointId, true);
b3SphericalJoint_SetConeLimit(myJointId, 0.3f);
float currentConeAngle = b3SphericalJoint_GetConeAngle(myJointId);

b3SphericalJoint_EnableTwistLimit(myJointId, true);
b3SphericalJoint_SetTwistLimits(myJointId, -0.5f, 0.5f);
float twistAngle = b3SphericalJoint_GetTwistAngle(myJointId);
```

The spherical joint also supports an optional alignment spring toward a target quaternion
(`enableSpring`, `hertz`, `dampingRatio`, `targetRotation`) and a 3D angular velocity motor
(`enableMotor`, `motorVelocity`, `maxMotorTorque`). See `b3SphericalJointDef` and the
**Joints : Spherical** sample for details.

## Tire joint {#tire-joint}

The tire joint holds a vehicle chassis on the ground under one wheel without a wheel body. Body A is
the ground under the wheel, which may be static, kinematic, or dynamic. Body B is the chassis. The
joint does no collision. The caller casts the wheel against the world each step and gives the joint
the contact point and normal, much like the [pogo joint](@ref pogo-joint).

![Tire Joint](images/tire_joint.svg)

- The origin of frame A is the contact point on the ground body. The contact normal is given in
  world space.
- The origin of frame B is the wheel mount, where the hub sits at full compression. The x-axis of
  frame B is the suspension axis and points up into the chassis. The z-axis is the axle. Steering is
  a rotation of frame B about its x-axis, set with `b3Joint_SetLocalFrameB()`.

Each grounded wheel solves four rows inside the sub-steps:

- a soft suspension spring along the normal that only pushes, using `suspensionHertz`, `restLength`
  and `maxSuspensionForce`. It lets go once the wheel would hang past `maxSuspensionLength`. The
  spring is damped with `bumpDampingRatio` while it compresses and `suspensionDampingRatio` while it
  extends. Light bump damping with heavier rebound damping takes an edge without throwing the chassis
  up and still settles quickly.
- a bump stop along the normal at full compression. With `bumpStopHertz` at zero it acts like a rigid
  contact. Otherwise it is a soft spring with `bumpStopDampingRatio` that lets the wheel sink past
  full compression. A soft stop takes a fast hit on a rock or curb without throwing the chassis, so
  keep a collision shape on the chassis near the wheel mount as the hard stop behind it.
- lateral friction along the axle, limited by `lateralFriction` times the normal impulse.
- rolling friction along the rolling direction. It is limited by `rollingFriction` times the normal
  impulse, the tire grip, and by `brakeForce` plus `rollingResistance` times the normal force. With
  no brake and a small rolling resistance the wheel rolls freely.

The wheel is a ring of `radius` minus `halfWidth`, rounded by `halfWidth`, the shape a rounded disc
cast finds. When the ground normal leans along the axle the wheel touches the ground closer to the
hub than `radius`, and the joint uses that distance. A zero `halfWidth` is a thin disc.

The two friction rows share an ellipse, so a locked wheel loses its side grip. `tireForceHeight`
lifts the point where friction acts on the chassis from the contact toward the hub. Zero is
physical. Raising it reduces the roll moment of the tire forces.

```c
b3TireJointDef jointDef = b3DefaultTireJointDef();
jointDef.base.bodyIdA = groundBodyId;
jointDef.base.bodyIdB = chassisBodyId;
jointDef.base.localFrameA.p = b3Body_GetLocalPoint(groundBodyId, hitPoint);
jointDef.base.localFrameB.p = wheelMount;
jointDef.base.localFrameB.q = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
jointDef.base.enableCollision = true;
jointDef.normal = hitNormal;
jointDef.radius = 0.55f;
jointDef.maxSuspensionLength = 0.06f;
jointDef.restLength = 0.06f;
jointDef.suspensionHertz = 3.0f;
jointDef.suspensionDampingRatio = 0.5f;

b3JointId myJointId = b3CreateTireJoint(myWorldId, &jointDef);
```

Keep `enableCollision` true so the chassis still collides with the ground under it. While the
wheel stays on the same ground body, update the joint in place each step with
`b3TireJoint_SetContact()` and `b3TireJoint_SetBrakeForce()`. When the ground body changes, destroy
the joint and create a new one, carrying the impulses from `b3TireJoint_GetSuspensionImpulse()` and
the other impulse getters into the definition so the wheel does not drop. When the cast finds
nothing, destroy the joint. A joint to a static body links no other island to the chassis, so a
parked vehicle sleeps like any other body. Skip the casts while the chassis sleeps.

The normal, lateral, and rolling forces, the suspension length, and whether the friction ellipse is
saturated are available for wheel visuals, skid sounds, and debugging. See `shared/wagon.c` and the
**Vehicle : Wagon** sample for a horse drawn wagon built on this joint.

## Weld joint {#weld-joint}

The weld joint attempts to constrain all relative motion between two bodies. Both translation and
rotation can have spring-damper softness. See `b3WeldJointDef` and the **Joints : Weld** sample for
details.

![Weld Joint](images/weld_joint.svg)

It is tempting to use the weld joint to define breakable structures. However, the Box3D solver is
approximate so the joints can be soft in some cases regardless of the joint settings. So chains of
bodies connected by weld joints may flex.

See the **Events : Contact** sample for an example of how to merge and split bodies without using
the weld joint.

## Wheel joint {#wheel-joint}

The wheel joint is designed specifically for vehicles with rigid body wheels. Body A is the chassis
and body B is the wheel. The wheel:

- translates along the x-axis of frame A (suspension direction),
- spins about the z-axis of frame B,
- optionally steers about the suspension axis.

![Wheel Joint](images/wheel_joint.svg)

The translation has a spring and damper to simulate the vehicle suspension. The spin allows the
wheel to rotate, with a rotational motor to drive the wheel and apply braking. Steering adds a
spring-driven rotation about the suspension axis. See `b3WheelJointDef` and the **Joints : Wheel**
and **Joints : Driving** samples for details.

The wheel joint is suitable for slow vehicles. Continuous collision can snag wheels as the chassis
lurches ahead. Also rigid body wheels can have undesirable collision with rough terrain. So using
the wheel joint on fast vehicles may be problematic. Many games use ray cast or shape cast wheels
for this reason — see the [tire joint](@ref tire-joint) and the **Vehicle : Raycast Vehicle** sample.
