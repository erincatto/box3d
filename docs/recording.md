# Recording and Replay {#recording}

Box3D can record a simulation into a memory buffer and replay it later, reproducing the original run
exactly. A recording is a snapshot of the world at the moment recording starts followed by a log of
every world-mutating API call after that. Replaying it re-runs the engine from the snapshot over
those same calls, so the bodies follow the same paths and end up in the same state.

The main use is for debugging. You can record a session, save the buffer to a file, then load it in
the sample app and view the Box3D state as the simulation progresses. You can zip it and upload it
into a GitHub issue to report a bug.

You own the recording buffer. Box3D records into it and grows it as needed. You save it to disk and
free it. You can use the convenience helpers `b3SaveRecordingToFile()` and
`b3LoadRecordingFromFile()`.

A recording can start before the first step, capturing the whole session, or mid-session. Either way
the buffer opens with a snapshot of the world from when recording started.

A recording is self-contained. Shape geometry that cannot ride along as plain data — convex hulls,
triangle meshes, height fields, and baked compounds — is interned once into a trailing geometry
registry stored in the recording, so no external mesh assets are needed to replay.

## Recording

Create a recording buffer, start recording the world into it, then run the simulation as usual.
Start before the first step to capture everything.

```c
b3WorldId worldId = b3CreateWorld(&worldDef);

b3Recording* recording = b3CreateRecording(0); // 0 = default capacity (64 KiB)
b3World_StartRecording(worldId, recording);    // snapshots the world, then logs calls

// ... create bodies, step the world as usual ...

b3World_StopRecording(worldId);
```

`b3CreateRecording` takes a byte capacity to pre-size the buffer. The buffer grows on demand, so any
value is safe. Pre-sizing just avoids reallocations during a long session. Pass `0` for a default
initial capacity.

`b3World_StartRecording` must be called between world steps. It serializes a snapshot of the current
world as the seed, so it works whether you call it before any bodies exist or deep into a running
simulation. It has no effect if the world is already recording.

<!-- todo_doc: Box2D blocks recording when pre-solve or custom filter callbacks are installed and documents that with a warning callout. Decide whether Box3D should match that behavior and update this note accordingly. -->

When you are done, save the buffer and free it. The convenience helper writes the raw bytes:

```c
b3SaveRecordingToFile(recording, "session.b3rec");

// or fwrite the bytes yourself:
// const uint8_t* data = b3Recording_GetData(recording);
// int size = b3Recording_GetSize(recording);

b3DestroyRecording(recording);
```

Stopping is optional: `b3DestroyWorld` detaches an active recording for you. The recording buffer
outlives the world, so you can still save it after the world is gone. You can also keep simulating
after `b3World_StopRecording` without recording, and reuse the same handle for a fresh recording
with another `b3World_StartRecording`.

## Snapshots

A recording starts with an internal snapshot: a serialized image of the world's simulation state
including bodies, shapes, joints, contacts with warm-start impulses, islands, broad-phase trees, and
interned geometry.

<!-- todo_doc: Add snapshot.md and link @ref snapshots here once Box3D exposes the standalone snapshot API. -->

Box3D does not yet expose a standalone save-state and restore API outside of recordings.

## Viewing a recording

The samples app has a **Replay : Viewer** sample you can use to open a recording.

- The viewer loads a `.b3rec` file using `b3RecPlayer`. It supports play, pause, single-step,
  scrubbing and backward seeking via keyframes, restart, worker-count switching, and camera control.
  A `DIVERGED` marker appears if a recorded state hash fails to reproduce, which is a real
  determinism break.
- You can also record any sample from its **Recording** panel.

<!-- todo_doc: Add a screenshot of the Box3D replay viewer (Box2D uses images/replay_viewer.png). -->

You can pass the recording on the command line, which boots the samples app directly into the viewer
with the file pre-loaded:

```sh
samples --replay path/to/my_recording.b3rec
```

For headless validation or building a custom viewer, Box3D exposes `b3ValidateReplay()` and the
incremental `b3RecPlayer` API (`b3CreatePlayer()`, `b3DestroyPlayer()`, `b3RecPlayer_StepFrame()`,
`b3RecPlayer_SeekFrame()`, `b3RecPlayer_SetKeyframePolicy()`, and `b3RecPlayer_SetWorkerCount()`).
Because the player creates its replay world internally, 3D renderers must also call
`b3RecPlayer_SetDebugShapeCallbacks()` right after `b3CreatePlayer()` so GPU debug-shape handles are
created for replayed shapes.

## Determinism

Replay is only guaranteed to reproduce the original when the Box3D source is identical for the
recorder and player. It is possible it could work across different source builds, but that is going
to be luck. The general rules are in [Determinism](@ref determinism). Additional caveats:

- Floating-point environment must match. Box3D builds with `-ffp-contract=off` so fused
  multiply-add does not change results. Building with `-ffast-math` is unsupported. The writer and
  reader builds must use the same [floating point precision](@ref large-worlds).

## Spatial queries

Overlap and cast queries issued during a recording (ray casts, shape casts, overlap tests, and the
character mover casts) are recorded too. On replay each query is re-issued against the replayed
world and its results are compared against what was recorded, so a query that returns different hits
is flagged like any other divergence.

You can optionally tag queries via `b3QueryFilter::id` and `b3QueryFilter::name` so the replay
viewer can track and label the same query across frames. Queries are visualized via
`b3RecPlayer_DrawFrameQueries()`.

## Limitations

- Recordings require a matching struct layout. A recording is seeded by a raw struct-image
  snapshot gated on an exact layout hash, so it will not load into a build whose internal layout
  changed (including a change in SIMD width), even if the float environment and architecture match.
- User data is not preserved. `userData` pointers are host addresses with no meaning in the
  replay process, so they are written as zero. Code that keys off user data during replay will not
  see the original pointers.
- Host callbacks are not captured. Custom friction and restitution mixers, pre-solve callbacks, and
  custom filter callbacks are host functions and are not stored in the recording. A session that
  relies on them will diverge on replay unless identical callbacks are installed.
