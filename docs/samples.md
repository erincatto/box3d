# Samples {#samples_app}

Once you have conquered the [HelloWorld](@ref hello) example, you should start looking at Box3D's
samples application. The samples application is a testing framework and demo environment. Here are
some of the features:

- 3D camera with orbit, fly, pan, and zoom.
- Mouse dragging of dynamic bodies.
- GUI for selecting samples, parameter tuning, and debug drawing options.
- Pause and single step simulation.
- Multithreading and performance data.
- Replay viewer for debugging recordings from your game.

<!-- todo_doc: refresh images/samples.png if the samples UI has changed since the last capture -->
[![Box3D Samples](images/samples.png)](samples.png)

The samples application has many examples of Box3D usage in the test cases and the framework itself.
I encourage you to explore and tinker with the samples as you learn Box3D.

> [!note]
> The samples application is written using [sokol](https://github.com/floooh/sokol) and
> [imgui](https://github.com/ocornut/imgui). The samples app is not part of the Box3D library. The
> Box3D library is agnostic about rendering. As shown by the HelloWorld example, you don't need a
> renderer to use Box3D.
