# Impulse — real-time 3D rigid-body physics engine (C++20)

Revised 2026-11-30 from a spec drafted in another chat. The changes are listed in "Revision notes" at the end. Numbers marked *initial* are starting targets: replace them with measured values when they turn out to be wrong, and record the measurements in `docs/measurements.md`.

## Goal

A physics sandbox where rigid bodies (spheres and boxes; convex hulls as an extension) fall, collide, stack and come to rest stably, with a debug UI to spawn objects, tune parameters, pause/step the simulation and inspect timings. The project demonstrates modern C++, 3D math, numerical integration, collision detection, constraint solving and performance engineering.

## Tech constraints

- **Language and build**: C++20, CMake (3.25 or newer, with `CMakePresets.json`), Ninja.
- **Platforms**:
  - macOS 26 or later on Apple Silicon. Builds must be native arm64. Configuration stops with an error when the target architecture is x86_64 on an Apple Silicon host (`sysctl -n hw.optional.arm64` returns 1 even under Rosetta), because a Rosetta toolchain silently produces x86_64 binaries.
  - Linux x86-64 (Ubuntu LTS).
- **Rendering**: OpenGL 4.1 core profile, the highest version macOS provides (Apple deprecated OpenGL in macOS 10.14 but it still works). GLFW for windowing; glad as the loader (generated once for GL 4.1 core and committed under `third_party/glad/`).
  - GL 4.1 has no compute shaders, SSBOs, debug output or indirect drawing. Debug builds wrap GL calls in a `glGetError` check macro instead of a debug callback. All simulation runs on the CPU, including the SPH extension.
- **No game engines and no physics libraries.**
- **Math**: a custom library (Vec3, Mat3, Mat4, Quaternion) used throughout the engine. glm is used only as a reference in tests.
- **UI and tests**: Dear ImGui (GLFW + OpenGL3 backends), Catch2 v3.
- **Dependencies**: CMake `FetchContent`, pinned to exact release tags (GLFW, Dear ImGui, Catch2, glm). glad is committed.
- **Tooling**:
  - Warnings as errors on the project's own targets only. Third-party code is included as `SYSTEM` and excluded from clang-tidy.
  - clang-format and clang-tidy. Xcode does not ship clang-tidy. Both tools, CMake and Ninja are pinned in `tools/requirements.txt` and installed from PyPI into `.venv`, on every platform and in CI.
  - Presets: `debug`, `release`, `asan` (AddressSanitizer + UndefinedBehaviorSanitizer), `tidy` (a debug build that runs clang-tidy).
  - GitHub Actions CI on macOS (arm64) and Linux (x86-64).

## Architecture

| Target | Kind | May depend on | Notes |
|---|---|---|---|
| `impulse_math` | static library | nothing | Vec3, Mat3, Mat4, Quaternion, AABB, transforms, fly camera, mesh generation |
| `impulse_physics` | static library | `impulse_math` | No OpenGL, GLFW, ImGui, file I/O or global state |
| `impulse_render` | static library | `impulse_math`, OpenGL, GLFW | GPU meshes, shaders, renderer, debug lines |
| `impulse` | executable | all of the above, ImGui | Window, main loop, UI |
| `impulse_tests` | executable | `impulse_math`, `impulse_physics`, Catch2, glm | Headless; this is what CI runs |
| `impulse_bench` | executable (M3) | `impulse_math`, `impulse_physics` | Headless benchmarks |

Rule: everything that can be tested without a window lives in `impulse_math` or `impulse_physics`. GitHub's standard runners have no usable GPU, so CI builds the app but never runs it.

Repository layout:

```
impulse/
  CMakeLists.txt  CMakePresets.json  .clang-format  .clang-tidy
  CLAUDE.md  README.md  LICENSE
  .github/workflows/ci.yml
  cmake/                 # warnings, sanitizers, clang-tidy, dependencies, architecture check
  tools/                 # requirements.txt: pinned build and lint tools
  third_party/glad/      # generated, committed
  src/
    math/                # impulse_math
    physics/             # impulse_physics
    render/              # impulse_render
    app/                 # impulse executable
  shaders/
  tests/
    math/  physics/
  bench/                 # M3
  docs/
    spec/impulse.md  measurements.md  media/
```

### Conventions

- SI units (m, kg, s). Y is up. Right-handed coordinates.
- Column vectors; matrices stored column-major, which matches OpenGL.
- Quaternion fields are `x, y, z, w`; the constructor takes them in the same order. Orientation quaternions are unit length after every step.
- Projection: an OpenGL variant (depth −1 to 1) and a zero-to-one variant (depth 0 to 1) so the library can be reused by Lumen. Both are tested against glm, the second with `GLM_FORCE_DEPTH_ZERO_TO_ONE`.
- Simulation uses `float`.

## Simulation loop

- Fixed timestep Δt = 1/60 s by default, adjustable from 1/30 s to 1/240 s.
- An accumulator runs at most 8 steps per rendered frame. Time beyond that is dropped and the UI shows a "Slowed" badge, so a slow frame cannot snowball.
- Rendering interpolates between the previous and current state with α = accumulator / Δt (lerp for position, slerp for orientation).
- UI actions (spawn, reset, parameter changes) are queued and applied at the start of the next step, or at once while the simulation is paused. The queue is recorded so a run can be replayed.
- Integration is semi-implicit Euler:
  - v ← v + Δt · F / m
  - ω ← ω + Δt · I_w⁻¹ · τ
  - x ← x + Δt · v
  - q ← normalize(q + ½ Δt · (ω, 0) ⊗ q)
- The world-space inverse inertia I_w⁻¹ = R · I_b⁻¹ · Rᵀ is recomputed every step. The gyroscopic term is ignored, which is a documented simplification.

## Determinism

- **Goal**: the same platform, the same build and the same inputs give a bitwise-identical state.
- **Not a goal**: identical results across macOS arm64 and Linux x86-64. Clang contracts multiply-adds into FMA instructions by default (`-ffp-contract=on`), and arm64 has FMA while the default x86-64 target does not. `std::sin` and similar functions also differ between standard libraries. If cross-platform reproducibility becomes a goal later, start with `-ffp-contract=off` and the project's own trigonometric functions.
- **Rules**:
  - Never let the iteration order of an unordered container affect results. Pair and contact lists are sorted by body ID.
  - Any randomness uses a seeded PRNG.
  - Single-threaded until M3. Any parallelism added in M3 must keep the result order.
- **Tests**: run a scenario twice in one process and compare state hashes; replay a recorded input queue and compare hashes. Hashes are not compared across platforms.

## Milestones

### M0 Setup

- Repository layout, CMake presets, `FetchContent` dependencies, committed glad, architecture check.
- A window with a render loop and an ImGui panel. A "Build" section shows the architecture, compiler, build type and the GL version string.
- macOS specifics: GLFW hints for a 4.1 core, forward-compatible context. `glViewport` uses the framebuffer size, not the window size (they differ on Retina displays).
- A test target with one passing test.
- CI jobs:
  - macOS + Linux: configure, build, run the tests
  - format check
  - ASan/UBSan tests on both
  - clang-tidy on Linux

Done when:

1. The app opens a window with an ImGui panel on the Mac, and the Build section says `arm64`.
2. CI is green on macOS and Linux.
3. The `asan` preset runs the tests with no sanitizer reports.

### M1 First playable version

Suggested order, one Claude Code session per part:

- **M1a**: math library and its tests
- **M1b**: loop, camera and rendering
- **M1c**: rigid bodies and collisions
- **M1d**: UI, README and GIF

Scope:

- **Math library** with unit tests against glm.
- **Rendering**: fly camera; meshes for spheres, boxes and the ground; Blinn-Phong lighting. Boxes are drawn but do not collide until M2.
- **Rigid bodies**: mass and inverse mass, body-space inertia (sphere and box formulas), position, orientation, linear and angular velocity. Static bodies have inverse mass 0.
- **Loop**: the fixed-step loop with interpolation described above.
- **Collisions**:
  - Gravity; sphere–sphere and sphere–plane collisions.
  - Planes are half-spaces (signed distance), so a sphere cannot pass through the ground.
  - Several planes can form a pit.
  - The broad phase is brute force O(n²) until M3; this is documented.
- **Contact resolution**:
  - Impulse-based, with restitution and Coulomb friction, including the angular terms. The friction impulse is clamped to μ times the normal impulse.
  - Restitution threshold: below 1.0 m/s of normal approach speed, restitution is treated as 0, so resting bodies do not micro-bounce (*initial*).
  - Positional correction: Baumgarte (β = 0.2) or split impulse, with a penetration slop of 0.005 m (*initial*).
- **Tunnelling envelope**: there is no continuous collision detection. While the relative displacement per step is smaller than the smaller radius, spheres cannot pass through each other's centre region: only a grazing contact can be missed, with an overlap below 0.064 r for equal radii r. The UI clamps spawn speeds to this envelope.
- **Debug drawing** (line renderer): contact points, contact normals and velocity vectors, each toggleable. Moved here from M4 because it is needed while building collisions.
- **ImGui panel**:
  - Spawn a sphere (radius, mass, initial velocity); spawn a shower of N spheres.
  - Pause / Step / Reset.
  - Gravity, restitution, friction, Δt.
  - FPS; physics step time (mean and max over the last 120 steps); body and contact counts.
- **README**:
  - A GIF.
  - Build instructions for macOS and Linux.
  - A design overview, including the derivation of the collision impulse.
  - Known limitations.

Done when (*initial* values):

1. A sphere resting on the ground for 10 s stays within the slop of the surface, with speed below 1e-3 m/s.
2. Head-on and oblique sphere–sphere collisions with restitution 1, friction 0 and no gravity, starting from non-overlapping positions, conserve linear momentum and kinetic energy within a relative error of 1e-4. The approach speed along the normal is above the restitution threshold.
3. A sphere moving at the edge of the tunnelling envelope never passes through another sphere, and a sphere at 100 m/s never passes through the ground.
4. The determinism tests pass.
5. The step time for 500 spheres in a pit is recorded in `docs/measurements.md` (no target yet; the broad phase is still brute force).
6. CI is green, and the `asan` preset reports nothing.

### M2 Box collisions

Split into three parts. The scope and the criteria below are for M2 as a whole.

- **M2a**: narrow phase for boxes with feature IDs. Done when the face, edge and corner cases are tested, a dropped box comes to rest on the ground, and boxes can be spawned in the app.
- **M2b**: persistent contacts and warm starting. Done when criteria 1 and 3 are met.
- **M2c**: islands and sleeping. Done when criteria 2 and 4 are met.

- **Narrow phase**: oriented boxes with SAT (15 axes), then clipping against the reference face (Sutherland–Hodgman) to build a manifold of up to 4 points; edge–edge contacts give one point. Box–plane and box–sphere are added too. SAT with clipping is chosen over GJK + EPA because EPA yields one point per step, which needs extra persistent-manifold machinery and stacks less stably.
- **Persistent contacts**: each contact point carries a feature ID, and manifolds are matched across steps by these IDs, or by position where an ID has changed. Warm starting depends on this.
- **Solver**: sequential impulses (normal plus two friction directions) with accumulated-impulse clamping, warm starting and 10 velocity iterations by default, plus position correction. The normal impulses of one manifold are solved together.
- **Sleeping**:
  - Bodies connected by contacts form islands (union-find), and islands sleep as a whole.
  - An island sleeps when the speed of every point of its bodies stays below 0.05 m/s for 0.5 s (*initial*).
  - Contact with an awake body, an applied impulse or a UI action wakes the island. In the app, clicking a body applies an impulse.
- **Debug drawing**: manifold points coloured by feature, islands coloured, sleeping bodies dimmed.

Done when (*initial* values):

1. A stack of 10 boxes at 60 Hz with 10 iterations, with sleeping disabled, has its top box drift less than 1 cm horizontally over 10 s.
2. With sleeping enabled, the same stack falls asleep within 3 s.
3. A 20-box pyramid stays standing.
4. Pushing the bottom box wakes the whole island.

### M3 Scale and performance

Split into two parts. The scope and the criteria below are for M3 as a whole.

- **M3a**: profiling and benchmarks. Done when criterion 2 is met.
- **M3b**: broad phase. Done when criterion 1 is met and the table shows the new times.

- **Broad phase**: a dynamic AABB tree with fattened AABBs. It is preferred to a spatial hash because the sizes of the bodies differ by a factor of 20, which makes it hard to choose a cell size. The pair order stays deterministic. The fattened boxes only preselect: the pairs are those whose exact bounding boxes overlap.
- **Profiling**: scoped timers for broad phase, narrow phase, solver and integration, shown in ImGui. Tracy is optional and was not needed.
- **Benchmarks**: `impulse_bench` runs fixed headless scenarios (1,000 and 5,000 spheres; a pile of 1,000 boxes) with sleeping disabled and prints milliseconds per step. Results go in a README table together with machine and build details.
- **Parallelism**: optional, and only if determinism is preserved. Not done: a step with 5,000 spheres fits into 1/60 s on one thread.

Done when:

1. The broad phase produces the same pair set as brute force on randomised scenes (test).
2. The benchmark table is in the README.

### M4 Rendering

Split into two parts.

- **M4a**: instanced rendering, and debug drawing of AABBs and broad-phase tree nodes, in addition to the contact drawing from M1 and M2.
- **M4b**: shadow mapping for a directional light.

Done when:

1. (M4a) Bodies are drawn with one call per shape, however many there are, and the drawing time before and after is recorded.
2. (M4a) AABBs and tree nodes can be switched on in the panel.
3. (M4b) Bodies cast shadows on the ground and on each other. Screenshots show no conspicuous stripes (shadow acne) and no gap between a body and its shadow.
4. (M4b) The time that shadows take is recorded, and the README has a new GIF.

### M5 Extensions

1. Joints in the sequential-impulse framework: ball-socket, then hinge with limits and a motor.
2. Convex hulls: hull building (Quickhull) and SAT for general convex polyhedra.
3. Then either an SPH fluid or position-based-dynamics cloth, on the CPU.

## Quality bar

- **Unit tests**: the math library (against glm) and the collision routines: sphere–sphere, sphere–plane, box SAT cases including edge–edge, and manifold contents.
- **Simulation tests**, by milestone:

| Milestone | Tests |
|---|---|
| M1 | momentum and energy in elastic collisions; resting sphere; tunnelling envelope; determinism |
| M2 | stack drift; island sleeping; waking |
| M3 | broad phase equals brute force |

- **Determinism** as defined above.
- **CI**: all tests run headless; the app never needs to run in CI.
- **History and docs**: small, focused commits. Design decisions and trade-offs go in the README.

## How to start

Start with M0: propose the repository structure and CMake setup before writing code.

## Revision notes (2026-11-30)

Changes from the original chat spec:

1. Split the physics and math into libraries with no OpenGL dependency, so CI can test them on runners without a GPU.
2. Defined determinism as same platform and same build. Cross-platform bit-equality is excluded because of FMA contraction and libm differences.
3. Added the M1 items that a stable impulse solver needs: rotation (inertia tensor, quaternion integration), positional correction with slop, and a restitution threshold.
4. Added interpolated rendering and a cap on steps per frame to the fixed-step loop.
5. Defined the tunnelling guarantee as an explicit envelope (there is no CCD), and treated the ground as a half-space.
6. Stated the conditions of the momentum test: no gravity, no ground, no initial overlap.
7. Moved contact and normal debug drawing from M4 to M1.
8. Chose SAT with face clipping for boxes, and added feature IDs (needed for warm starting) and island-based sleeping.
9. Added measurable done-criteria to each milestone.
10. Moved convex hulls to M5, since the original Goal mentioned them but no milestone did.
11. Documented the limits of OpenGL 4.1 (no compute shaders, no debug output).
12. Added macOS build pitfalls: native arm64 check, Retina framebuffer size, GLFW context hints, clang-tidy from Homebrew LLVM, warnings-as-errors only on own targets.
