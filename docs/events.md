# Events {#events}

Box3D reports what happened during a time step using events. After each call to `b3World_Step()`
you can get body, contact, sensor, and joint events from the world. Event data is stored in
contiguous arrays, so it is cache friendly and much more efficient than polling bodies and shapes.

Box3D limits the usage of callbacks as much as possible to avoid bugs, simplify control flow,
improve performance, and maintain determinism. Events make this possible.

## Processing events

All event types follow the same rules:

- Body move events are always generated. The other event types are disabled by default. Enable only
  the events you need because they have a performance cost.
- The event arrays are reset at the start of every `b3World_Step()`. Process events after the world
  step and before other game logic. Otherwise you may be accessing orphaned/invalid data.
- End events may refer to shapes that were destroyed. Check ids with `b3Shape_IsValid()` before
  using them.
- Events are reported in a deterministic order, independent of the worker count.

If you step the world more than once per frame, such as in a fixed time step loop, read the events
after every step. Otherwise events from the earlier steps are lost and you may see an end touch
event without the matching begin touch event.

```c
while (accumulator >= timeStep)
{
    b3World_Step(myWorldId, timeStep, subStepCount);
    ProcessContactEvents(b3World_GetContactEvents(myWorldId));
    ProcessSensorEvents(b3World_GetSensorEvents(myWorldId));
    accumulator -= timeStep;
}
```

## Body events {#body-events}

While you can gather transforms from all your bodies after every time step, this is inefficient.
Many bodies may not have moved because they are sleeping. Also iterating across many bodies will
have lots of cache misses.

Box3D provides `b3BodyEvents` that you can access after every call to `b3World_Step()` to get an
array of body movement events.

```c
b3BodyEvents events = b3World_GetBodyEvents(myWorldId);
for (int i = 0; i < events.moveCount; ++i)
{
    const b3BodyMoveEvent* event = events.moveEvents + i;
    MyGameObject* gameObject = event->userData;
    MoveGameObject(gameObject, event->transform);
    if (event->fellAsleep)
    {
        SleepGameObject(gameObject);
    }
}
```

The body event also indicates if the body fell asleep this time step. This might be useful to
optimize your application.

See the **Events : Move** sample for more details.

## Contact events {#contact-events}

Contact events tell you when shapes begin and end touching and when they hit each other hard.
You can access all contact events in a single data structure. This is much more efficient than
using functions like `b3Body_GetContactData()`.

```c
b3ContactEvents contactEvents = b3World_GetContactEvents(myWorldId);
```

None of this data applies to sensors because they are handled separately. All events involve at
least one dynamic body.

There are three kinds of contact events:

1. Begin touch events
2. End touch events
3. Hit events

### Contact touch events

Begin and end touch events are disabled by default. Enable them with
`b3ShapeDef::enableContactEvents` or `b3Shape_EnableContactEvents()`. Only one of the two shapes
needs this flag. For example, you can enable contact events on the player and leave them disabled on
the level geometry.

```c
b3ShapeDef shapeDef = b3DefaultShapeDef();
shapeDef.enableContactEvents = true;
```

`b3ContactBeginTouchEvent` is recorded when two shapes begin touching. These contain the two shape
ids and the contact id.

```c
for (int i = 0; i < contactEvents.beginCount; ++i)
{
    b3ContactBeginTouchEvent* beginEvent = contactEvents.beginEvents + i;
    ShapesStartTouching(beginEvent->shapeIdA, beginEvent->shapeIdB);
}
```

`b3ContactEndTouchEvent` is recorded when two shapes stop touching. These contain the two shape ids
and the contact id. The contact has likely been destroyed, so make sure the contact id is valid
before using it to get contact data.

```c
for (int i = 0; i < contactEvents.endCount; ++i)
{
    b3ContactEndTouchEvent* endEvent = contactEvents.endEvents + i;

    // Use b3Shape_IsValid because a shape may have been destroyed
    if (b3Shape_IsValid(endEvent->shapeIdA) && b3Shape_IsValid(endEvent->shapeIdB))
    {
        ShapesStopTouching(endEvent->shapeIdA, endEvent->shapeIdB);
    }
}
```

Similar to `b3SensorEndTouchEvent`, `b3ContactEndTouchEvent` may be generated due to a user
operation, such as destroying a body or shape. These events are included with simulation events
after the next `b3World_Step`.

Begin and end touch events are always paired. An end touch event is only generated for a contact
that previously generated a begin touch event. Both events carry the same contact id, so you can use
it to match them up.

Continuous collision does not generate contact events. Instead they are generated the next time
step. See [Contact event timing](@ref contact-event-timing).

### Hit events

Typically in games you are mainly concerned about getting contact events for when two shapes collide
at a significant speed so you can play a sound and/or particle effect. Hit events are the answer for
this.

```c
for (int i = 0; i < contactEvents.hitCount; ++i)
{
    b3ContactHitEvent* hitEvent = contactEvents.hitEvents + i;
    if (hitEvent->approachSpeed > 10.0f)
    {
        // play sound using hitEvent->userMaterialIdA and hitEvent->userMaterialIdB
    }
}
```

Hit events are disabled by default. Enable them with `b3ShapeDef::enableHitEvents`,
`b3Shape_EnableHitEvents()`, or `b3Body_EnableHitEvents()`. Like touch events, only one of the two
shapes needs this flag. I recommend you only enable this for shapes that need hit events because it
creates some overhead. Box3D also only reports hit events that have an approach speed larger than
`b3WorldDef::hitEventThreshold`.

By the time you read a hit event, the solver has already resolved the collision, so the velocity of
a body you read with `b3Body_GetLinearVelocity()` has already lost speed. `b3ContactHitEvent`
carries each body's pre-solve linear and angular velocity (`linearVelocityA`, `angularVelocityA`,
`linearVelocityB`, `angularVelocityB`) from the beginning of the time step, as well as
`userMaterialIdA` and `userMaterialIdB` (resolved per-triangle for meshes and height fields). Use
the pre-solve velocities to carry motion forward, for example when spawning debris that shatters on
impact.

See the **Events : Contact**, **Events : Hit**, and **Events : Shatter** samples for more details.

## Sensor events {#sensor-events}

Sensor events are the best way to get information about [sensor](@ref sensors) overlaps. Sensor
events are disabled by default, even for sensor shapes. Enable them with
`b3ShapeDef::enableSensorEvents` or `b3Shape_EnableSensorEvents()`. Both the sensor shape and the
visiting shape must have this flag set to true. This allows a game to disable a specific sensor or
make a specific shape invisible to sensors.

```c
b3ShapeDef shapeDef = b3DefaultShapeDef();
shapeDef.enableSensorEvents = true;
```

There are events for when a shape begins to overlap with a sensor.

```c
b3SensorEvents sensorEvents = b3World_GetSensorEvents(myWorldId);
for (int i = 0; i < sensorEvents.beginCount; ++i)
{
    b3SensorBeginTouchEvent* beginTouch = sensorEvents.beginEvents + i;
    void* myUserData = b3Shape_GetUserData(beginTouch->visitorShapeId);
    // process begin event
}
```

And there are events when a shape stops overlapping with a sensor. Be careful with end touch events
because they may be generated when shapes are destroyed. Test the shape ids with `b3Shape_IsValid`.

```c
for (int i = 0; i < sensorEvents.endCount; ++i)
{
    b3SensorEndTouchEvent* endTouch = sensorEvents.endEvents + i;
    if (b3Shape_IsValid(endTouch->visitorShapeId))
    {
        void* myUserData = b3Shape_GetUserData(endTouch->visitorShapeId);
        // process end event
    }
}
```

Sensors are processed at the end of the world step and generate begin and end events without delay.
User operations that cause overlaps to begin or end are processed the next time step. See
[Sensors](@ref sensors) for the list of these operations and for how continuous collision interacts
with sensors.

See the **Events : Sensor Visit** and **Events : Sensor Hits** samples for more details.

## Joint events {#joint-events}

You can use joint force and torque thresholds to get joint events when those thresholds are
exceeded. This can be more convenient than polling. The thresholds default to `FLT_MAX`, so joints
don't generate events unless you set a threshold.

```c
jointDef.base.forceThreshold = forceThreshold;
jointDef.base.torqueThreshold = torqueThreshold;
```

You can also change the thresholds later with `b3Joint_SetForceThreshold()` and
`b3Joint_SetTorqueThreshold()`.

Then after calling `b3World_Step` you can process the joint events. For example, you can destroy the
joints that exceeded the threshold.

```c
b3JointEvents events = b3World_GetJointEvents(myWorldId);
for (int i = 0; i < events.count; ++i)
{
    const b3JointEvent* event = events.jointEvents + i;
    if (b3Joint_IsValid(event->jointId))
    {
        b3DestroyJoint(event->jointId, true);
    }
}
```

See the **Events : Joint** sample for more details.
