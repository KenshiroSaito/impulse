# Impulse

A real-time 3D rigid-body physics engine with its own OpenGL renderer, written in C++20 without a game engine or a physics library.

![Spheres fall into a pit and pile up, then contact points, contact normals and velocities are shown](docs/media/spheres.gif)

## Status

**M2b (stacking) is done.** Spheres and boxes fall, collide and come to rest in a pit. Towers and pyramids of boxes stand. M2c (sleeping) comes next.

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

Hold the right mouse button to look around, move with W A S D, go up with Space or E and down with left Ctrl or Q, and hold Shift to move faster.

The panel has these parts:

- **Pause, Step, Reset**: Step advances a paused simulation by one time step. Reset brings back the first scene and keeps the parameters.
- **Tower, Pyramid**: replace all bodies with 10 or 21 stacked boxes.
- **Spawn**: adds one sphere or box with the given size, mass, position and velocity, or a shower of random ones.
- **Parameters**: gravity, restitution, friction and the time step.
- **Debug drawing**: contact points (one of eight colors for each feature, see [Boxes](#boxes)), contact normals (cyan) and velocities (pink).

Ctrl-click a slider to type a value.

If the configuration stops because the compiler does not target arm64, an x86_64 CMake is being used, usually from an Intel Homebrew. Use the one in `.venv` and delete the build directory.

## How it works

| Library | Contents |
|---|---|
| `src/math` | vectors, matrices, quaternions, camera, mesh generation |
| `src/physics` | bodies, collision detection, contact solver, recording and replay |
| `src/render` | OpenGL meshes, shaders and lines |
| `src/app` | window, main loop and panel |

`math` and `physics` know nothing about the window or OpenGL, so CI tests them without a display.

Each time step does the following:

1. Apply the actions that the user queued.
2. Find the contacts between all bodies and planes.
3. Add gravity to the velocities.
4. Solve the contacts: change the velocities so that bodies stop moving into each other.
5. Move the bodies with the new velocities.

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

- Towers of ten boxes smaller than 0.25 m fall over at 60 steps per second, and so does a stack of five when the top box is 100 times heavier than the others. With 120 steps per second, ten boxes of 0.1 m stand.
- Every pair of bodies is compared, so the time per step grows with the square of their number. The app stops at 1,500 bodies. M3 adds a broad phase.
- There is no continuous collision detection. The panel limits the speed of new bodies so that they cannot pass through others, but a grazing contact can be missed, and bodies can get faster later.
- A collision of boxes can add a little energy, in less than 0.1 % of the steps with contact. Restitution together with friction, or at several points at once, does not guarantee a loss, and a position correction can turn a body without changing its spin.
- There is no rolling resistance, so a sphere on a level floor keeps rolling, and piles with spheres can take long to come to rest. The gyroscopic term is ignored.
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
- **Shaders are embedded in the program** when it is built, so it runs from any directory.
- **Colors are linear** in the code and converted to sRGB (gamma 2.2) at the end of the fragment shader.

### Physics

- **Overlap is corrected with split impulses, not Baumgarte stabilisation.** The correction is a separate velocity that moves the bodies for one step and is then discarded. Baumgarte adds it to the real velocity, which gives energy to the bodies. Bodies that already separate fast enough are not pushed; without this rule, a ball with restitution 1 dropped from 10 m rose to 10.19 m within two minutes.
- **A bounce uses the speed before gravity is applied in that step.** Using the speed afterwards added g Δt to every bounce, so a ball with restitution 1 rose higher each time.
- **Contacts are solved in 10 iterations with accumulated impulses.** Only the total impulse of a contact must push, so later iterations can correct earlier ones. Without warm starting (see [Stacking](#stacking)) this left a residual speed of about 0.1 m/s in a pile of 500 spheres.
- **Friction uses two directions with one shared limit**, μ times the normal impulse, so it is equally strong in every direction.
- **Restitution and friction are set for the whole world**, which avoids rules for combining the values of two bodies.
- **Planes are not bodies.** They are infinite, so they cannot go into the broad phase that M3 adds.
- **User actions are commands** that take effect between two steps and are recorded. Replaying them gives a bitwise-identical state. They are applied while the simulation is paused too, so that the result is visible at once.
- **New bodies never overlap others.** If the place is taken, the body starts above it.
- **The speed of a new body is limited** to the inner radius of the smallest body per time step, the range in which it cannot pass through a resting one.

### Boxes

- **Two boxes are tested along 15 directions** (separating axis test): the three face normals of each and the nine cross products of their edges. If they overlap along all of them, they are pushed apart along the one with the least overlap.
- **Faces are preferred to edges, and the first box to the second**, unless the other direction is better by more than 1 mm. For boxes at rest several directions are almost equally good. Without a fixed preference the choice could change in every step, and all contact points with it.
- **When a face touches, the nearest face of the other box is clipped to its outline** (Sutherland–Hodgman). At most four points are kept: the deepest one and those that span the largest area.
- **Each point has a feature number** that says which two edges it lies on. It stays the same while the boxes move a little, so a contact can be recognised in the next step.
- **Pairs are first compared by the spheres around them**, which is much cheaper than testing 15 directions.

### Stacking

Ten iterations cannot carry the weight of a tower from the top to the ground. Five measures together make it stand; without any one of them, some towers of ten boxes fall or lean ([measurements](docs/measurements.md)).

- **Warm starting.** Each contact starts with its impulse from the last step, so the solver converges over many steps instead of starting again in each one. When the time step changes, the impulses are scaled with it.
- **Contacts are recognised by their feature, or else by their position.** Where the corners of two equal boxes meet, the edges that form a contact point can change although the point hardly moves. Such a point takes the impulse of the nearest one within 5 cm, after subtracting the movement of the body.
- **The points of one manifold are solved together.** One after the other, the first corner takes too much load and tilts the box. Four points on a plane have no unique solution, so the solver takes the one that changes the impulses least. If a point would have to pull, the points are solved in turn after all.
- **Corners up to 1 mm above a surface count as contacts** if another point touches. Rounding errors otherwise remove the support of some corners of a flat box. The solver lets such a corner fall until the gap is closed.
- **The first of the four points kept is a corner of the overlap.** Two equal boxes that are turned slightly also cross in the middle of their edges, and starting from such a point lost a corner.

Splitting each step into ten substeps was tried as well. It held taller towers than plain warm starting, but let ten boxes move by 1 cm to 4 cm, so it was not needed once the measures above were in place.

## License

[MIT](LICENSE)
