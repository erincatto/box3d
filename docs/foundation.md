# Foundations {#foundation}

Box3D provides base functionality for hooks and vector math. The C interface allows most of the
runtime data and types to be defined internally in the `src` folder.

## Assertions

Box3D may assert on bad input. This includes things like sending in NaN or infinity for values. It
may assert if you use negative values for things that should only be positive, such as density. When
asserts are disabled, bad input may be rejected and a message may be logged.

Box3D will also assert if an internal bug is detected. For this reason, it is advisable to build
Box3D from source. The Box3D library compiles quickly.

<!-- todo_doc: verify if b3SetAssertCallback will be renamed to b3SetAssertCallback to match Box2D -->
You may wish to capture assertions in your application. In this case you can use `b3SetAssertCallback()`.
This allows you to override the debugger break and/or perform your own error handling.

## Allocation

Box3D uses memory efficiently and minimizes per frame allocations by pooling memory. The engine
quickly adapts to the simulation size.

As bodies, shapes, and joints are created and destroyed, their memory will be recycled. Internally
all this data is stored in contiguous arrays. When an object is destroyed, the array element will be
marked as empty. And when an object is created it will use empty slots in the array using an
efficient free list.

Once the internal memory pools are initially filled, the only allocations should be for sleeping
islands since their data is copied out of the main simulation. These allocations should be
infrequent.

You can provide a custom allocator using `b3SetAllocator()` and you can get the number of bytes
allocated using `b3GetByteCount()`.

## Logging

<!-- todo_doc: verify if b3SetLogCallback will be renamed to b3SetLogCallback to match Box2D -->
You can get logging from Box3D using `b3SetLogCallback()`. Logging in Box3D is basic. It is just a
substitute for `printf`. Logging is mainly used to report invalid input data.

## Version

The `b3Version` structure holds the current version so you can query this at run-time using
`b3GetVersion()`.

```c
b3Version version = b3GetVersion();
printf("Box3D version %d.%d.%d\n", version.major, version.minor, version.revision);
```

<!-- todo_doc: Box2D also exposes compile-time B2_VERSION_MAJOR/MINOR/REVISION macros; add B3_VERSION_* macros or leave runtime-only -->

## Configuration

Box3D can be configured in CMake and all the settings are shown using cmake-gui. If you vendor Box3D
you can edit `box3d/config.h` to define compile time options. For example, you can enable double
precision body positions with this macro:

```c
#define BOX3D_DOUBLE_PRECISION
```

Alternatively, you can define the C preprocessor value `BOX3D_USER_CONFIG` to provide your own
configuration file. This is a convenient way to override some values in `box3d/constants.h`. Not all
values can or should be overridden.

## Vector math

Box3D includes a small vector math library including types `b3Vec3`, `b3Quat`, `b3Transform`,
`b3Matrix3`, and `b3AABB`. This has been designed to suit the internal needs of Box3D and the
interface. All the members are exposed, so you may use them freely in your application.

The math library is kept simple to make Box3D easy to port and maintain.

### b3Vec3

Three-component float vector with fields `x`, `y`, `z`.

```c
b3Vec3 a = {1.0f, 0.0f, 0.0f};
b3Vec3 z = b3Vec3_zero;
b3Vec3 c = b3Add(a, b);
b3Vec3 d = b3Sub(a, b);
b3Vec3 e = b3MulSV(2.0f, a);
float f = b3Dot(a, b);
b3Vec3 g = b3Cross(a, b);
float h = b3Length(a);
b3Vec3 n = b3Normalize(a);
b3Vec3 p = b3Perp(a);
b3Vec3 q = b3Lerp(a, b, 0.5f);
```

### b3Quat

Unit quaternion representing orientation. Stored as a vector part `q.v` (`x`, `y`, `z`) and a scalar
part `q.s`. The identity quaternion is `b3Quat_identity`.

```c
// Construct from axis (must be unit) and angle in radians
b3Quat q = b3MakeQuatFromAxisAngle(axis, radians);

// Rotate and inverse-rotate a vector
b3Vec3 r = b3RotateVector(q, v);
b3Vec3 s = b3InvRotateVector(q, v);

// Compose two rotations: apply q2 first, then q1
b3Quat qc = b3MulQuat(q1, q2);

// Conjugate (same as inverse for a unit quaternion)
b3Quat qi = b3Conjugate(q);

// Extract axis-angle
float angle;
b3Vec3 outAxis = b3GetAxisAngle(q, &angle);

// Convert to rotation matrix
b3Matrix3 m = b3MakeMatrixFromQuat(q);

// Normalized linear interpolation
b3Quat qInterp = b3NLerp(q1, q2, alpha);
```

### b3Transform

A rigid transform: a position vector `t.p` (`b3Vec3`) combined with an orientation `t.q` (`b3Quat`).
The identity transform is `b3Transform_identity`. For world-space transforms that widen in
[large world mode](@ref large-worlds), see `b3WorldTransform`.

```c
b3Vec3 world = b3TransformPoint(t, localPoint);
b3Vec3 local = b3InvTransformPoint(t, worldPoint);
b3Transform combined = b3MulTransforms(tParent, tChild);
b3Transform rel = b3InvMulTransforms(tA, tB);
b3Transform inv = b3InvertTransform(t);
```

### b3Matrix3

3x3 matrix stored as three column vectors `cx`, `cy`, `cz`. Primarily used for inertia tensors and
rotation matrices. Useful operations include `b3MulMV`, `b3MulMM`, `b3Transpose`, `b3InvertMatrix3`,
and `b3MakeMatrixFromQuat`.

### b3AABB

Axis-aligned bounding box with `lowerBound` and `upperBound` as `b3Vec3`. Helpers include
`b3AABB_Overlaps`, `b3AABB_Contains`, `b3AABB_ContainsPoint`, `b3AABB_Union`, `b3AABB_GetCenter`,
`b3AABB_GetExtents`, `b3AABB_Inflate`, and `b3AABB_Transform`.

## Multithreading {#multi}

Box3D has been highly optimized for multithreading. Multithreading is not required and by default
Box3D will run single-threaded. If performance is important for your application, you should
consider using multithreading.

Box3D has a built-in task scheduler that creates threads. You can optionally connect your own task
scheduler if you want more control.

Multithreading is established for each Box3D world you create and must be configured in the world
definition. See `b3TaskFcn()`, `b3EnqueueTaskFcn()`, and `b3FinishTaskFcn()` for more
details. Also see `b3WorldDef::workerCount`, `b3WorldDef::enqueueTask`, and
`b3WorldDef::finishTask`.

You can change the worker count using `b3World_SetWorkerCount()`.

### Using the built-in task scheduler

You can use the built-in scheduler simply by setting the worker count. I recommend using the
performance core count of the CPU as the worker count, not counting hyper-threads or efficiency
cores.

```c
b3WorldDef def = b3DefaultWorldDef();

// Use 5 workers. Box3D will create 4 additional threads. Worker 0 is
// the thread that calls b3World_Step.
def.workerCount = 5;
```

### Using an external task scheduler

You can hook up an external task scheduler using callbacks. You still need to specify the worker
count. Box3D uses the worker count to allocate and access per thread data.

```c
b3WorldDef def = b3DefaultWorldDef();

// Use 5 workers. Box3D assumes you will have 4 additional threads to
// process tasks.
def.workerCount = 5;

// MyEnqueueTask is a function you implement that has the signature of
// b3EnqueueTaskFcn.
def.enqueueTask = MyEnqueueTask;

// MyFinishTask is a function you implement that has the signature of
// b3FinishTaskFcn.
def.finishTask = MyFinishTask;

// myTaskContext is a void pointer to your data that you get access to in the
// above callbacks. Typically this is a pointer to your task scheduler.
def.userTaskContext = myTaskContext;
```

The worker count is a target. If your threads are busy, Box3D can still finish its work with a
single thread.

The finish callback is optional. Without it `b3World_Step()` waits on an internal semaphore that
the last task of each phase signals. This suits task systems that can launch work but cannot wait
on a single task.

### Stepping without blocking

`b3World_Step()` holds the calling thread until the step is done. Some task systems cannot allow
this, for example a phased or wavefront scheduler where a thread that joins a parallel job cannot
leave it. For these you can drive the step yourself with `b3World_BeginStep()` and
`b3World_ContinueStep()`. Each call runs the serial work between two phases and returns the next
batch of tasks. An empty batch means the step is complete.

```c
b3TaskBatch batch = b3World_BeginStep(worldId, timeStep, subStepCount);
while (batch.count > 0)
{
    // Run every task in the batch on any threads, in any order, then wait for them.
    // MyRunTasks is a function you implement.
    MyRunTasks(batch.tasks, batch.count);

    batch = b3World_ContinueStep(worldId);
}
```

No callbacks are needed and the built-in scheduler is never created. The worker count still sets
the most tasks in a batch, `workerCount + 2`, and the size of the per-worker data. Each parallel
task claims blocks of work from a shared counter until none are left, so the tasks that run first
do most of the work and a task that starts late returns right away. Fewer threads than tasks costs
only the extra task launches, and you can adjust the worker count with `b3World_SetWorkerCount()` at
runtime.

The rules:

- Call each task function exactly once. Tasks in a batch may run concurrently on any threads.
- Begin and continue may be called from any thread, but never while a task of the current batch is
  running.
- The world is locked until the step completes. Do not read or write it in between.
- The tasks of the constraint solver wait on each other. They work with any number of threads,
  even when run one after another on a single thread, but a solver task that has started must not
  be suspended indefinitely.

One task may be marked `b3Task::deferred`. This is the rebuild of the dynamic tree, which overlaps
the narrow phase and the solver. You may leave it running across continue calls. A later batch
lists it in `b3TaskBatch::joinTasks` and it must be complete before the continue that follows that
batch. If you ignore the flag and run it with the rest of its batch, the step is still correct, it
just loses the overlap.

@anchor threading

### Thread safety

The multithreading design for Box3D is focused on [data
parallelism](https://en.wikipedia.org/wiki/Data_parallelism). The idea is to use multiple cores to
complete the world simulation as fast as possible. Box3D multithreading is not designed for [task
parallelism](https://en.wikipedia.org/wiki/Task_parallelism). Often in games you may have a render
thread and an audio thread that do work in isolation from the main thread. Those are examples of
task parallelism.

So when you design your game loop, you should let Box3D *go wide* and use multiple cores to finish
its work quickly, without other threads trying to interact with the Box3D world.

In a multithreaded environment you must be careful to avoid [race
conditions](https://en.wikipedia.org/wiki/Race_condition). Modifying the world while it is
simulating will lead to unpredictable behavior and this is never safe. It is also not safe to read
data from a Box3D world while it is simulating. Box3D may move data structures to improve cache
performance. So it is very likely that you will read garbage data.

> [!warning]
> Do not perform read or write operations on a Box3D world during `b3World_Step()`.
> Do not write to the Box3D world from multiple threads.

It *is safe* to do ray-casts, shape-casts, and overlap tests from multiple threads outside of
`b3World_Step()`. Generally, any read-only operation is safe to do multithreaded outside of
`b3World_Step()`. This can be very useful if you have multithreaded game logic.

### Multiple worlds

Some applications may wish to create multiple Box3D worlds and simulate them on different threads.
This works fine because Box3D has very limited use of globals.

There are a few caveats:

- You will get a race condition if you create or destroy Box3D worlds from multiple threads. You
  should use a mutex to guard this.
- If you simulate multiple Box3D worlds simultaneously, they should probably not share a task
  system. Otherwise you're likely to get oversubscription.
- Any callbacks you hook up to Box3D must be thread-safe, such as memory allocators.
- All of the limitations for single world simulation still apply.

## SIMD

Box3D uses [SIMD](https://en.wikipedia.org/wiki/Single_instruction%2C_multiple_data) instructions to
improve performance. On x64 CPUs it will use AVX2 if possible and otherwise fall back to SSE2. This
decision is made at runtime using the [CPUID](https://en.wikipedia.org/wiki/CPUID) instruction. On
ARM64 and Apple Silicon Box3D will use Neon instructions. You can completely disable SIMD using the
preprocessor argument `BOX3D_DISABLE_SIMD`.
