# FAQ {#faq}

## What is Box3D?

Box3D is a feature rich 3D rigid body physics engine, written in C17 by Erin Catto. It is the 3D
counterpart to the well-established Box2D engine.

Box3D uses the [MIT license](https://en.wikipedia.org/wiki/MIT_License) and can be used free of
charge. Credit should be included if possible. Support is
[appreciated](https://github.com/sponsors/erincatto).

<!-- todo_doc: Add Box3D logo link once hosted (Box2D links https://box2d.org/images/logo.svg). -->

## Platform support

Box3D is developed using C17 and can be compiled for any platform with a conforming C17 compiler.

Erin Catto maintains the C version, but provides no support for other languages. Ports and bindings
for other languages are maintained by the community.

## Who makes it?

Erin Catto is the creator and primary author of Box3D. It is an open source project and accepts
community feedback via [GitHub Issues](https://github.com/erincatto/box3d/issues) and
[GitHub Discussions](https://github.com/erincatto/box3d/discussions).

## How do I get help?

You should read the documentation and the rest of this FAQ first. Also, you should study the
examples included in the source distribution. Then you can visit the
[Discord](https://discord.gg/NKYgCBP) to ask any remaining questions.

Please do not message or email Erin Catto directly for support. It is best to ask questions on the
Discord server so that everyone can benefit from the discussion.

## Documentation

### Why isn't a feature documented?

If you grab the latest code from the git main branch you will likely find features that are not
documented in the manual. New features are added to the manual after they are mature and a release
is imminent. However, all major features added to Box3D are accompanied by example code in the
samples application to test the feature and show the intended usage.

## Working with Unreal

You can use Box3D in Unreal as a plug-in. Here is the module file I use:

[Box3D module](https://gist.github.com/erincatto/6f08df5f1e6e9a79fb4be6298a3e1125)

Unreal uses centimeters as units while Box3D has tolerances tuned for meters. You can either scale
dimensions you send and receive from Box3D or you can use this to set the length units:

```c
b3SetLengthUnitsPerMeter(100.0f);
```

This doesn't scale the units. Instead it scales the tolerances used internally in Box3D to be more
appropriate for centimeters.

Another issue is that Box3D is right-handed while Unreal is left-handed. Box3D has way too much math
for it to be reasonable to support a left-handed option. However, it doesn't matter. In practice you
don't need to do any conversions. Box3D will run in a mirrored world and the outputs from Box3D are
fully compatible with the Unreal coordinates.

I would just be careful about using Box3D math functions like `b3Cross` and expecting it to give the
same result as the Unreal cross product.

## API

### What units does Box3D use?

Box3D is tuned for meters-kilograms-seconds (MKS). This is recommended as the units for your game.
However, you may use different units if you are careful. See [Units](@ref units).

### What coordinate system does Box3D use?

Box3D uses a right-handed coordinate system with no built-in notion of up. The gravity vector in
`b3WorldDef` can point in any direction. The default is `(0, -10, 0)` (negative Y is down) and you
can set it to whatever suits your application.

### Why don't you use this awesome language?

Box3D is designed to be portable and easy to wrap with other languages, so I decided to use C17. I
used C17 to get support for atomics. But that didn't work out because MSVC is behind.

### Can I use Box3D in a DLL?

Yes. See the CMake option `BUILD_SHARED_LIBS`.

### Is there an infinite ground plane?

No. Use a large static box, a triangle mesh, or a height field. Split very large static geometry
across several bodies. See [Units and scale](@ref units-and-scale).

### Can I add other shape types?

Box3D has spheres, capsules, convex hulls, triangle meshes, height fields, and baked compounds, and
there are no plans for more. Approximate other shapes with convex hulls or multiple convex shapes on
one body.

### Why doesn't Box3D have a cylinder shape?

Cylinders look simple but they are one of the hardest shapes to make work well in a 3D physics
engine. Other engines that support cylinders tend to document them as their least stable shape. A
cylinder combines three kinds of geometry that each need different handling:

- flat caps, like a polytope
- a sharp circular rim, like an edge that is curved
- a curved side, like a capsule that has no rounded ends

These cause several problems:

**Collision algorithms don't fit.** The other shapes in Box3D fall into two families. Spheres and
capsules are a point or a segment with a radius, so their collision is closed form and exact. Convex
hulls have a finite set of faces and edges, so Box3D can find the separating axis directly and clip
faces to build a contact manifold. A cylinder belongs to neither family. Its side has infinitely
many face normals, and the rim is a curved edge. Testing the rim against a box edge means solving a
quartic. So engines fall back on GJK with a support function, which converges slowly on smooth
shapes. They also need extra machinery such as EPA or shrunken cores with margins for overlapping
shapes.

GJK only gives one contact point but a cylinder resting on the end cap needs at least 4 points. Some
physics engines just clip a predefined polygon. In this case it is not really a cylinder being
simulated.

### What should I use instead of a cylinder?

It depends on what the cylinder is for:

- **Barrels, logs, and pipes that roll:** a capsule rolls perfectly smoothly on its side. The
  rounded ends are often not noticeable. Box3D supports rolling resistance for capsules as well.
- **Wheels:** use a sphere for wheel collision together with a wheel joint or revolute joint. A
  sphere rolls perfectly and is the cheapest shape to collide. Box3D can reject ghost collisions
  between spheres and internal mesh edges. Many vehicle setups instead skip wheel collision entirely
  and use ray casts or shape casts with the [tire joint](@ref tire-joint).
- **Pillars, coins, and anything that mostly rests on its cap:** use a hull from
  `b3CreateCylinder()`. It makes a tessellated cylinder along the y-axis with between 3 and 32
  sides. Use the fewest sides that looks acceptable.

### How many worlds can I create?

Up to `B3_MAX_WORLDS`, which is 128 by default. It is a compile-time constant, so define it when
building the library to change it.

### Is Box3D thread-safe?

No. Box3D will likely never be thread-safe. Box3D has a large API and trying to make such an API
thread-safe would have a large performance and complexity impact. However, you can call read only
functions from multiple threads. For example, all the [spatial query](@ref spatial) functions are
read only. See [Thread safety](@ref threading).

## Build issues

### Why doesn't my code compile and/or link?

There are many reasons why a build can go bad. Here are a few that have come up:

- Using old Box3D headers with new code
- Not linking the Box3D library with your application
- Using old project files that don't include some new source files

### Can I compile Box3D as C++?

No. Box3D is written in C17 and must be compiled with a C compiler. The headers work in C++, so
build the library as C and link it to your C++ code.

## Rendering

### What are Box3D's rendering capabilities?

Box3D is only a physics engine. How you draw stuff is up to you.

### But the samples application draws stuff

Visualization is very important for debugging collision and physics. I wrote the samples application
to help me test Box3D and give you examples of how to use Box3D. The samples are not part of the
Box3D library.

### How do I draw shapes?

Implement the `b3DebugDraw` interface (and the `createDebugShape` / `destroyDebugShape` callbacks on
`b3WorldDef`) and call `b3World_Draw(worldId, &draw, maskBits)`. See [Debug drawing](@ref debug-draw).

## Accuracy

Box3D uses approximate methods for a few reasons.

- Performance
- Some differential equations don't have exact solutions
- Some constraints cannot be determined uniquely

What this means is that constraints are not perfectly rigid and sometimes you will see some bounce
even when the restitution is zero. Box3D uses
[Gauss-Seidel](https://en.wikipedia.org/wiki/Gauss%E2%80%93Seidel_method) to approximately solve
constraints. Box3D also uses [Semi-implicit
Euler](https://en.wikipedia.org/wiki/Semi-implicit_Euler_method) to approximately solve the
differential equations. Box3D also does not have exact collision. See [Known
Limitations](@ref known-limitations) for the specific behaviors and how to work around them.

## Making games

### Destructible terrain

Arbitrarily destructible terrain is beyond the scope of Box3D, so you will have to manage mesh or
shape updates in your own application code.

### Tile / voxel based environments

Using many separate boxes for terrain may not work well because box-like characters can get snagged
on internal corners. Build merged triangle meshes with `b3MeshDef::identifyEdges` enabled or
[baked compounds](@ref compound) for static geometry. In general you should avoid using a box for a
character because collision tolerances will still lead to snagging. Capsules and the
[character mover](@ref character) work much better.

### Asteroid type coordinate systems

Box3D does not have any support for coordinate frame wrapping. You would likely need to customize
Box3D for this purpose. You may need to use a different broad-phase for this to work.

## Determinism

### Is Box3D deterministic?

For the same input Box3D will reproduce any simulation. Box3D does not use any random numbers nor
base any computation on random events (such as timers). See [Determinism](@ref determinism).

Box3D is also deterministic under multithreading. A simulation using two threads will give the same
result as eight threads.

Box3D is designed for cross-platform determinism on 64-bit platforms. This assumes precision is not
mixed (single versus double precision).

<!-- todo_doc: Update this paragraph and the lockstep entry below once Box3D exposes the standalone snapshot API. -->

Box3D does not yet expose a standalone snapshot / rollback API outside of [recordings](@ref recording).

### What breaks determinism?

Cross-platform determinism holds when:

- Every platform runs the same Box3D version and game code, and makes the same calls in the same order.
- Box3D is built without fast-math and without fused multiply-add. The Box3D CMake build sets
  `-ffp-contract=off` for GCC and Clang. If you compile Box3D in your own build system, set it
  yourself.
- Simulation inputs are computed with Box3D's math functions, such as `b3MakeQuatFromAxisAngle()`
  and `b3Atan2()`. The standard `sinf`, `cosf` and `atan2f` give different results on different
  platforms.

<!-- todo_doc: Mention b3World_GetStateHash() here once exposed in the public Box3D API. -->

Determinism is brittle. A compiler upgrade or a small code change can break it. Test it regularly
with `DeterminismTest` or by replaying [recordings](@ref recording) across your platforms.

### Can I do lockstep multiplayer?

Sending only inputs works if you don't support joining a game in progress. Every input has to reach
every client and be applied at the same step, which adds latency. Joining in progress and client
prediction require snapshots and rollback, which are not yet exposed publicly in Box3D.
