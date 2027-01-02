# Impulse

A real-time 3D rigid-body physics engine with its own OpenGL renderer, written in C++20 without a game engine or a physics library.

![Spheres and boxes fall into a pit and pile up; then a heavy sphere knocks down a pyramid of boxes, and contact points and normals are shown](docs/media/bodies.gif)

## Status

**M4 (rendering) is done.** Spheres and boxes fall, collide and come to rest in a pit. Towers and pyramids of boxes stand, and bodies at rest fall asleep. A tree finds the bodies that are close to each other, so a step with 5,000 spheres takes less than 10 ms. Bodies cast shadows, and all bodies of one shape are drawn with a single call. M5 (joints, convex hulls, and a fluid or cloth) comes next.

The milestones are defined in [docs/spec/impulse.md](docs/spec/impulse.md#milestones). Measurements are logged in [docs/measurements.md](docs/measurements.md). How the work is organised is described in [CONTRIBUTING.md](CONTRIBUTING.md).

## Build

You need Python 3 and a C++20 Clang: the Xcode Command Line Tools on macOS (Apple Silicon), or Clang on Linux. On Ubuntu, GLFW also needs `libwayland-dev libxkbcommon-dev xorg-dev`; set `CC=clang CXX=clang++` there.

```sh
python3 -m venv .venv
.venv/bin/pip install -r tools/requirements.txt   # pinned CMake, Ninja, clang-format, clang-tidy
source .venv/bin/activate

cmake --workflow --preset debug                   # configure, build and test
./build/debug/src/app/impulse
```

The other presets are `release`, `asan` (AddressSanitizer and UndefinedBehaviorSanitizer) and `tidy` (clang-tidy). The first configuration downloads the dependencies.

### Using the app

Hold the right mouse button to look around, move with W A S D, go up with Space or E and down with left Ctrl or Q, and hold Shift to move faster. Click a body with the left mouse button to push it away from you. Sleeping bodies are darker.

The panel shows how long a step takes and how this time is divided: finding pairs of bodies that are close (broad phase), finding their contacts (narrow phase), the solver with sleeping, and moving the bodies. Its controls are:

- **Pause, Step, Reset**: Step advances a paused simulation by one time step. Reset brings back the first scene and keeps the parameters.
- **Tower, Pyramid**: replace all bodies with 10 or 21 stacked boxes.
- **Spawn**: adds one sphere or box with the given size, mass, position and velocity, or a shower of random ones.
- **Parameters**: gravity, restitution, friction, the time step and whether bodies can sleep.
- **Debug drawing**: contact points (one of eight colors for each feature, see [Boxes](#boxes)), contact normals (cyan), velocities (pink), islands (bodies that touch have the same color, see [Sleeping](#sleeping)), bounding boxes (yellow) and the tree that finds close bodies (one color for each level, see [Broad phase](#broad-phase)).

Ctrl-click a slider to type a value.

If the configuration stops because the compiler does not target arm64, an x86_64 CMake is being used, usually from an Intel Homebrew. Use the one in `.venv` and delete the build directory.

## Benchmarks

```sh
cmake --workflow --preset release
./build/release/bench/impulse_bench
```

Random bodies fall into a pit for ten seconds. The table gives the mean time per step over the last two seconds, when they have piled up. Sleeping is switched off, because a pile that sleeps takes no time.

| Scenario | Contact points | Step | Broad phase | Narrow phase | Solver | Integration |
|---|---|---|---|---|---|---|
| 1,000 spheres | 2,657 | 1.84 ms | 0.01 ms | 0.07 ms | 1.75 ms | 0.01 ms |
| 5,000 spheres | 13,633 | 9.63 ms | 0.10 ms | 0.40 ms | 9.09 ms | 0.05 ms |
| 1,000 boxes | 5,425 | 4.21 ms | 0.04 ms | 0.86 ms | 3.29 ms | 0.01 ms |

Apple M3, macOS 27.2.1, Apple Clang 21, release build, one thread, 2027-01-01. Before the tree was added, every pair of bodies was compared. The broad phase then took 0.69 ms, 16.68 ms and 0.77 ms, and a step with 5,000 spheres 26.41 ms.

## How it works

| Library | Contents |
|---|---|
| `src/math` | vectors, matrices, quaternions, camera, mesh generation |
| `src/physics` | bodies, collision detection, contact solver, recording and replay |
| `src/render` | OpenGL meshes, shaders and lines |
| `src/app` | window, main loop and panel |
| `bench` | benchmarks without a window |

`math` and `physics` know nothing about the window or OpenGL, so CI tests them without a display.

Each time step does the following:

1. Apply the actions that the user queued.
2. Find the pairs of bodies that are close to each other, and then the contacts of these pairs and of the planes.
3. Let groups of touching bodies fall asleep or wake up. Sleeping bodies skip the other steps.
4. Add gravity to the velocities.
5. Solve the contacts: change the velocities so that bodies stop moving into each other.
6. Move the bodies with the new velocities.

### The collision impulse

Bodies A and B touch at a point. $n$ is the unit normal from B towards A, and $r_A$ and $r_B$ point from the centres of mass to the contact. The material of A at the contact moves with $v_A + \omega_A \times r_A$, so the relative speed along the normal is

$$v_n = n \cdot (v_A + \omega_A \times r_A - v_B - \omega_B \times r_B),$$

which is negative while the bodies approach. A collision is so short that only the contact force matters. Its effect is an impulse $j n$ on A and, by Newton's third law, $-j n$ on B:

$$v_A' = v_A + \frac{j}{m_A} n, \qquad \omega_A' = \omega_A + I_A^{-1}(r_A \times j n),$$

$$v_B' = v_B - \frac{j}{m_B} n, \qquad \omega_B' = \omega_B - I_B^{-1}(r_B \times j n).$$

Put these into the formula for the relative speed. With $n \cdot (\omega \times r) = \omega \cdot (r \times n)$, the new speed is linear in $j$:

$$v_n' = v_n + k j, \qquad k = \frac{1}{m_A} + \frac{1}{m_B} + (r_A \times n) \cdot I_A^{-1}(r_A \times n) + (r_B \times n) \cdot I_B^{-1}(r_B \times n).$$

$1/k$ is the mass that the contact feels. Restitution $e$ demands that the bodies separate at $v_n' = -e v_n$, which gives

$$j = -\frac{(1 + e) v_n}{k}.$$

A plane or a static body has $1/m = 0$ and $I^{-1} = 0$, so its terms vanish. For two equal spheres that meet head-on with $e = 1$, $r \times n = 0$ and $k = 2/m$, so $j = -m v_n$: they exchange their velocities.

**Friction** works in the same way along a tangent $t$. The impulse that stops the sliding is $j_t = -v_t / k_t$, with $k_t$ defined like $k$. Coulomb's law limits it to $|j_t| \le \mu j$. For a solid sphere of radius $r$ on the ground, $I = \frac{2}{5} m r^2$ gives $k_t = \frac{1}{m} + \frac{r^2}{I} = \frac{7}{2m}$. Stopping the slip therefore takes 2/7 of the momentum, and a sliding sphere ends up rolling at 5/7 of its initial speed. A test checks this.

**Several contacts** affect each other, because an impulse at one contact changes the speeds at its neighbours. The solver goes through all contacts ten times and corrects the impulses in turn. It starts from the impulses of the last step, which are almost right for bodies at rest. It is in [contact_solver.cpp](src/physics/contact_solver.cpp).

## Known limitations

- Towers of ten boxes smaller than 0.25 m are not stable at 60 steps per second. They fall asleep before they tilt, but fall over when something keeps them awake. With 120 steps per second, ten boxes of 0.1 m stand without sleeping. A stack of five usually falls over when the top box is 100 times heavier than the others.
- A tall tower that is made to sway by a strong push settles slowly at 60 steps per second and can still fall over much later. With 120 steps per second the sway dies down.
- The solver takes most of the time and runs on one thread. The app stops at 2,000 bodies, because a pile of more boxes cannot be simulated and drawn in real time.
- There is no continuous collision detection. The panel limits the speed of new bodies so that they cannot pass through others, but a grazing contact can be missed, and bodies can get faster later.
- A collision of boxes can add a little energy, in less than 0.1 % of the steps with contact. Restitution together with friction, or at several points at once, does not guarantee a loss, and a position correction can turn a body without changing its spin.
- There is no rolling resistance, and nothing slows a body that turns about the line through its contact points, such as a sphere that spins in place. One such body keeps everything that it touches awake, so piles with spheres often do not fall asleep. Piles of boxes do.
- A body that moves more slowly than 5 cm/s for half a second stops when it falls asleep, even without gravity.
- The gyroscopic term is ignored.
- One shadow map covers everything, so shadows get blurred while bodies are spread over a large height.
- Results are identical only for the same build on the same platform.

## Design notes

- **Dependencies** are fetched as release archives with a SHA-256 hash rather than by Git tag. This avoids cloning the history and detects a tag that has been moved.
- **glad** is generated by glad2 for OpenGL 4.1 core without extensions, and committed. The command is in [third_party/glad/README.md](third_party/glad/README.md).
- **Clang on both platforms**, so that warnings, floating-point contraction and clang-tidy behave alike. CI uses the same major version as clang-tidy on Linux.
- **Build tools are pinned** in `tools/requirements.txt`, because clang-format output can differ even between minor versions.
- **clang-tidy and warnings as errors** are set per target on the project's own code only, so third-party code is never checked.
- **Sanitizers cover the dependencies too**. Mixing instrumented and uninstrumented code gives false container-overflow reports.
- **CI also builds `release`**, which catches variables that are used only in `assert`.
- **OpenGL errors**: OpenGL 4.1 has no debug output, so debug builds call `glGetError` after every call wrapped in `IMPULSE_GL_CHECK`.

### Math library

- **Small operations are inline in the headers**, because collision code calls them constantly. Inverses, projections and slerp are in `.cpp` files.
- **Matrices are one contiguous column-major array**, so they can be passed to OpenGL without conversion. Elements are read as `m(row, column)`.
- **`normalize` requires a non-zero vector** and asserts it. Where the length can be zero, `normalize_or(v, fallback)` makes the caller choose a direction instead of spreading NaN.
- **`slerp` takes the shorter arc** and switches to normalised linear interpolation for nearly equal rotations, where dividing by sin θ would fail.
- **`Transform` has no scale.** Rigid bodies do not scale, and the inverse stays simple. Rendering uses `Mat4::scaling`.
- **`==` is exact**, which the determinism tests need. Approximate comparison exists only in the tests.

### Loop and rendering

- **The simulation runs in fixed steps** and the picture is interpolated between the last two, so motion is smooth at any frame rate. It is therefore up to one step (1/60 s) behind.
- **At most 8 steps run per frame.** Whole steps beyond that are dropped and the panel shows "Slowed"; the fraction of a step is kept, so the interpolation does not jump.
- **Camera math, mesh generation and the timestep contain no OpenGL** and live in `impulse_math` and `impulse_physics`, where CI can test them. `impulse_render` only uploads and draws.
- **All bodies of one shape are drawn with one call** (instancing). For each body the GPU gets its position, orientation as a quaternion, size and color, and the vertex shader does the rest. This is less than half the data of two matrices, and the CPU computes none.
- **Draw calls only collect what to draw**, and everything appears at the end of the frame, so the same data serves for the shadows too.
- **Bounding boxes are drawn around the bodies as they appear on the screen.** The boxes of the tree are those of the last step, so a fast body can be slightly ahead of its box.
- **Shadows come from a shadow map**: the scene is first drawn from the light, which keeps only the depth of 4096 x 4096 points. A point of the picture is in shadow if the map has something nearer to the light. Nine lookups are averaged to make the edges soft.
- **The shadow map is fitted around the bodies in every frame**, so its points are as dense as possible. Their size changes only in steps of 19 %, and they stay on a fixed grid. The edges of shadows would otherwise flicker while bodies move.
- **Lookups are moved away from the surface** by up to three points of the map. Without this, lit surfaces show stripes, because neighbouring points of a sloped surface are nearer to the light ([measurements](docs/measurements.md)).
- **Shaders are embedded in the program** when it is built, so it runs from any directory.
- **Colors are linear** in the code and converted to sRGB (gamma 2.2) at the end of the fragment shader.

### Physics

- **Overlap is corrected with split impulses, not Baumgarte stabilisation.** The correction is a separate velocity that moves the bodies for one step and is then discarded. Baumgarte adds it to the real velocity, which gives energy to the bodies. Bodies that already separate fast enough are not pushed; without this rule, a ball with restitution 1 dropped from 10 m rose to 10.19 m within two minutes.
- **A bounce uses the speed before gravity is applied in that step.** Using the speed afterwards added g Δt to every bounce, so a ball with restitution 1 rose higher each time.
- **Contacts are solved in 10 iterations with accumulated impulses.** Only the total impulse of a contact must push, so later iterations can correct earlier ones. Without warm starting (see [Stacking](#stacking)) this left a residual speed of about 0.1 m/s in a pile of 500 spheres.
- **Friction uses two directions with one shared limit**, μ times the normal impulse, so it is equally strong in every direction.
- **Restitution and friction are set for the whole world**, which avoids rules for combining the values of two bodies.
- **Planes are not bodies.** They are infinite, so they have no bounding box that could go into the tree of the broad phase.
- **User actions are commands** that take effect between two steps and are recorded. Replaying them gives a bitwise-identical state. They are applied while the simulation is paused too, so that the result is visible at once.
- **New bodies never overlap others.** If the place is taken, the body starts above it.
- **The speed of a new body is limited** to the inner radius of the smallest body per time step, the range in which it cannot pass through a resting one.

### Boxes

- **Two boxes are tested along 15 directions** (separating axis test): the three face normals of each and the nine cross products of their edges. If they overlap along all of them, they are pushed apart along the one with the least overlap.
- **Faces are preferred to edges, and the first box to the second**, unless the other direction is better by more than 1 mm. For boxes at rest several directions are almost equally good. Without a fixed preference the choice could change in every step, and all contact points with it.
- **When a face touches, the nearest face of the other box is clipped to its outline** (Sutherland–Hodgman). At most four points are kept: the deepest one and those that span the largest area.
- **Each point has a feature number** that says which two edges it lies on. It stays the same while the boxes move a little, so a contact can be recognised in the next step.
- **Pairs are first compared by their bounding boxes** (see [Broad phase](#broad-phase)), which is much cheaper than testing 15 directions.

### Stacking

Ten iterations cannot carry the weight of a tower from the top to the ground. Five measures together make it stand; without any one of them, some towers of ten boxes fall or lean ([measurements](docs/measurements.md)).

- **Warm starting.** Each contact starts with its impulse from the last step, so the solver converges over many steps instead of starting again in each one. When the time step changes, the impulses are scaled with it.
- **Contacts are recognised by their feature, or else by their position.** Where the corners of two equal boxes meet, the edges that form a contact point can change although the point hardly moves. Such a point takes the impulse of the nearest one within 5 cm, after subtracting the movement of the body.
- **The points of one manifold are solved together.** One after the other, the first corner takes too much load and tilts the box. Four points on a plane have no unique solution, so the solver takes the one that changes the impulses least. If a point would have to pull, the points are solved in turn after all.
- **Corners up to 1 mm above a surface count as contacts** if another point touches. Rounding errors otherwise remove the support of some corners of a flat box. The solver lets such a corner fall until the gap is closed.
- **The first of the four points kept is a corner of the overlap.** Two equal boxes that are turned slightly also cross in the middle of their edges, and starting from such a point lost a corner.

Splitting each step into ten substeps was tried as well. It held taller towers than plain warm starting, but let ten boxes move by 1 cm to 4 cm, so it was not needed once the measures above were in place.

### Sleeping

- **Bodies that touch form an island, and islands sleep as a whole.** They are found again in every step from the contacts (union-find). Planes and static bodies do not connect islands, or everything on the ground would be one.
- **An island falls asleep when no point of its bodies has moved faster than 5 cm/s for half a second.** The limit covers rotation and position correction too. Piles of boxes fall asleep about equally fast with limits from 1 cm/s to 10 cm/s; spheres need a higher one.
- **Islands fall asleep between finding the contacts and moving the bodies.** The contacts and impulses that are kept then fit the poses exactly, so a tower that wakes up goes on standing.
- **A sleeping island wakes up when an active body touches it or when one of its bodies is pushed.** Changing a parameter wakes everything, because it can affect every body, and so does adding a plane or a static body.
- **Contacts between sleeping bodies are kept instead of found again.** When everything sleeps, a step does nothing at all.
- **Clicking a body pushes it** with an impulse along the line of sight, at the point that was clicked. The impulse gives a free body 2 m/s. It is a recorded command like all other actions.

### Broad phase

- **The bounding boxes of all bodies are the leaves of a tree** in which every node encloses its two children. A search skips everything below a box that it does not overlap. A grid would need one cell size for bodies whose sizes differ by a factor of 20.
- **The boxes in the tree are 5 cm larger on each side** than the bodies. A body at rest stays inside its box, so the tree and the list of neighbours only change for bodies that have moved further. Smaller margins make falling bodies slower to update, and larger ones give more neighbours to check.
- **The pairs are exactly those that comparing all bounding boxes would give.** The larger boxes only preselect, and comparing numbers has no rounding errors, so no pair is lost. Pairs are sorted by the IDs of their bodies. The shape of the tree therefore never affects the simulation, and all results are the same as before the tree was added.
- **A new box goes where the surfaces of the nodes grow the least.** On the way back up, a child changes places with a grandchild from the other side if that makes a box smaller. Without these rotations, 5,000 boxes that are added in a row make a tree with 3,997 levels instead of 15.
- **The simulation still uses one thread.** After this change the solver takes most of each step, and solving contacts in parallel would change the results or need a fixed order of its own. A step with 5,000 spheres fits into 1/60 s without it.

### Profiling

- **A step is split into phases that run one after the other**, so that each can be timed on its own. The broad phase makes a list of pairs, and the narrow phase goes through it.
- **The world measures its own steps** with the monotonic clock of the standard library and keeps only the last result. The times never influence the simulation.
- **The benchmark prints a hash of each final state.** A change that should only make the engine faster must not change it.
- **CI runs the benchmark for two steps** to check that it works. Its machines are too noisy to compare times.

## License

[MIT](LICENSE)
