# Measurements

Each entry gives the date, the machine and the build type.

## 2026-12-23: M0 setup

Machine: Apple M3 (8 cores, 16 GB), macOS 27.2.1, macOS SDK 26.4.1.
Tools: Apple Clang 21.0.0, CMake 4.5.1, Ninja 1.13.2, clang-format and clang-tidy 23.1.8.

| What | Build | Result |
|---|---|---|
| `GL_VERSION` | debug + ASan/UBSan | `4.1 Metal - 91.7` |
| `GL_SHADING_LANGUAGE_VERSION` | debug + ASan/UBSan | `4.10` |
| `GL_RENDERER` | debug + ASan/UBSan | `Apple M3` |
| Window / framebuffer size | debug + ASan/UBSan | 1280 x 720 / 2560 x 1440 |
| Clean build, dependencies already downloaded, 3 runs | debug | 9.88 s, 9.53 s, 9.19 s |

## 2026-12-23: M1a math library

Machine and tools: as for M0. Largest absolute difference in any component over 1,000 random cases with fixed seeds. The debug and release builds give the same values.

| What | Inputs | Largest difference |
|---|---|---|
| Vec3 dot, cross, length against glm | components up to 10 | 1.5e-5 |
| Mat3 operations against glm | elements up to 2 | 9.5e-7 |
| Mat3 inverse against glm | elements up to 1, abs(det) at least 0.1 | 5.7e-6 |
| Mat4 product, translation, scaling against glm | elements up to 2 | 9.5e-7 |
| `look_at` against glm | eye components up to 10 | 2.9e-6 |
| Both projections against glm | near 0.05 to 1, far 50 to 1000 | 4.8e-7 |
| Quaternion operations against glm | unit quaternions | 1.2e-7 |
| `slerp` against glm | unit quaternions | 1.8e-7 |
| Transform against glm | positions up to 5 | 1.9e-6 |

## 2026-12-23: M1b loop and rendering

Machine and tools: as for M0. The scene is the ground, three spheres and two boxes, plus the panel, at 2560 x 1440 with 4x MSAA. Vertical sync was off and `glFinish` ended each frame.

| What | Build | Result |
|---|---|---|
| Whole frame, mean of 2,000 frames, 3 runs | release | 2.58 ms, 2.59 ms, 2.78 ms |
| First frame, which includes showing the window, 2 runs | debug | 83 ms, 67 ms |

## 2026-12-24: M1c rigid bodies and collisions

Machine and tools: as for M0. The time step is 1/60 s and the solver runs 10 iterations unless noted. All values are from a release build.

| What | Result |
|---|---|
| 1,000 elastic collisions without friction: largest relative error of momentum / kinetic energy | 1.7e-7 / 3.3e-7 |
| Sphere dropped from 2.5 m, 5 s to 15 s later: distance from the surface / speed | at most 0.0050 m / 0 |
| Restitution 1, dropped from 0.3 m, 2 m and 10 m, 2 minutes: height of the last bounce | 0.300 m, 2.000 m, 10.000 m |
| Equal spheres of radius r, 0.999 r per step: deepest contact that was missed | 0.062 r |

500 spheres (radius 0.25 m to 0.5 m) in a pit 8 m wide, 20 s of simulation, brute-force broad phase, 1,566 contacts at the end:

| What | Result |
|---|---|
| Step time, mean, 3 runs | 1.03 ms, 1.02 ms, 1.03 ms |
| Step time, mean of the last 10 s, 3 runs | 1.10 ms, 1.10 ms, 1.10 ms |
| Step time, maximum, 3 runs | 1.19 ms, 1.16 ms, 1.17 ms |

A pile with the same number and range of sizes but other random values, with different numbers of iterations, mean over the last 5 s:

| Iterations | RMS speed | Deepest overlap |
|---|---|---|
| 1 | 0.57 m/s | 0.506 m |
| 10 | 0.11 m/s | 0.031 m |
| 40 | 0.02 m/s | 0.007 m |

## 2026-12-25: M1d user interface

Machine and tools: as for M0. Spheres from a shower (radius 0.2 m to 0.45 m) in the pit of the app, 6 m wide. Mean of each run and maximum of both, over the last 5 s of 10 s of simulation (of 20 s for 80 and 500 spheres).

| Spheres | Contacts | Mean step time | Maximum | Build |
|---|---|---|---|---|
| 80 | 142 | 0.08 ms, 0.08 ms | 0.10 ms | release |
| 500 | 1,649 | 1.18 ms, 1.17 ms | 1.27 ms | release |
| 1,000 | 3,885 | 3.12 ms, 3.12 ms | 3.48 ms | release |
| 2,000 (the limit in the app) | 9,073 | 8.77 ms, 8.74 ms | 9.24 ms | release |
