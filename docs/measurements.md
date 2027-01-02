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

## 2026-12-26: M2a box contacts

Machine and tools: as for M0. The time step is 1/60 s; all values are from a release build.

Boxes from a shower (edges 0.25 m to 0.51 m) in the pit of the app, 6 m wide. Mean over the last 5 s of 10 s of simulation (of 20 s for 80 and 500 boxes):

| Boxes | Contacts | Mean step time |
|---|---|---|
| 80 | 336 | 0.19 ms |
| 500 | 3,366 | 2.50 ms |
| 1,000 | 8,462 | 6.60 ms |
| 1,500 (the new limit in the app) | 14,944 | 12.35 ms, 12.29 ms |
| 2,000 | 22,597 | 18.56 ms, 18.42 ms |

2,000 boxes take longer than the 16.7 ms that one step lasts, so the limit went down from 2,000 to 1,500 bodies.

Stacks of 1 m cubes with restitution 0, placed exactly on top of each other: horizontal drift of the top box after 10 s. This is the starting point for M2b.

| Boxes | 10 iterations | 100 iterations | 1,000 iterations |
|---|---|---|---|
| 2 | 0.031 m | 0.000 m | 0.002 m |
| 3 | 0.993 m | 0.006 m | 0.003 m |
| 5 | fell over | 0.015 m | 0.009 m |
| 10 | fell over | fell over | 0.019 m |

The contacts themselves are therefore good enough for a stack; the solver does not converge in ten iterations.

Energy in 20,000 random collisions of two boxes without gravity, with random restitution. A step counts as a gain when the kinetic energy grows by more than 0.1 %:

| Friction | Position correction | Steps with contact | Gains | Largest gain |
|---|---|---|---|---|
| 0.5 | on | 97,997 | 81 | 9.5 % |
| 0.5 | off | 103,047 | 64 | 9.5 % |
| 0 | on | 143,661 | 65 (15 with one contact point) | 3.2 % |
| 0 | off | 147,777 | 43 (0 with one contact point) | 3.2 % |

## 2026-12-28: M2b stacking

Machine and tools: as for M0. The time step is 1/60 s with 10 iterations, unless stated otherwise; all values are from a release build. Sleeping does not exist yet.

| Criterion | Result |
|---|---|
| Tower of 10 boxes of 1 m, horizontal drift of the top box after 10 s | 0.001 mm |
| The same, placed with gaps of -4 mm to 20 mm and errors of 1 mm and 1 mrad, 16 variants: largest movement of any box at any time | 1.2 mm |
| Pyramid of 21 boxes, largest drift of any box after 10 s and 60 s | 2.1 mm, 2.1 mm |

A complete pyramid with a base of 6 has 21 boxes, one more than the criterion asks for.

What each measure contributes: 40 towers of ten boxes for each edge length, one exact and 39 with random errors of 0.1 % of the edge. The table counts the towers whose top box is less than 1 cm from its place after 10 s.

| Left out | 0.25 m | 0.4 m | 0.5 m | 0.7 m | 1 m | Total of 200 |
|---|---|---|---|---|---|---|
| nothing | 40 | 40 | 40 | 40 | 40 | 200 |
| warm starting | 0 | 0 | 0 | 0 | 0 | 0 |
| solving a manifold together | 0 | 2 | 0 | 1 | 0 | 3 |
| contacts with a gap of up to 1 mm | 39 | 0 | 39 | 34 | 39 | 151 |
| matching by position | 33 | 32 | 39 | 37 | 39 | 180 |
| starting from a corner | 38 | 37 | 39 | 40 | 39 | 193 |

Limits, 8 towers of ten boxes with random errors, drift of the top box after 10 s:

| Edge | 60 Hz, median | 60 Hz, largest | 120 Hz, largest |
|---|---|---|---|
| 0.1 m | 1.17 m | 3.38 m | 0.0001 m |
| 0.2 m | 0.94 m | 3.63 m | 0.0001 m |

Stacks of five boxes of 1 m with a heavier one on top, 6 variants, largest movement within 10 s: 0.5 mm for 10 times the mass, 1.3 mm for 20 times, 8 mm for 50 times. With 100 times the mass they fall.

Boxes and spheres from a shower in the pit of the app. Mean step time over the last 5 s of 10 s of simulation (of 20 s for 80 and 500 bodies), two runs. The runs with 80 boxes were repeated because other programs had interrupted them.

| Bodies | Boxes, M2a | Boxes, M2b | Spheres, M2a | Spheres, M2b |
|---|---|---|---|---|
| 80 | 0.21 ms | 0.20 ms, 0.20 ms | 0.11 ms | 0.14 ms, 0.14 ms |
| 500 | 2.75 ms | 2.12 ms, 1.98 ms | 1.13 ms | 1.12 ms, 1.05 ms |
| 1,000 | 6.87 ms | 5.53 ms, 5.03 ms | 2.92 ms | 2.48 ms, 2.44 ms |
| 1,500 | 12.38 ms | 9.37 ms, 9.90 ms | 5.13 ms | 4.64 ms, 4.20 ms |

An iteration costs more than before, but the piles have fewer contacts because the bodies no longer sink into each other. After 20 s, 500 boxes are at rest (RMS speed below 0.000001 m/s, 0.05 m/s in M2a) and 500 spheres move at 0.0015 m/s.

Energy in the random collisions of M2a, with friction and correction: 81 of 97,674 steps with contact gain energy, by up to 9.5 %, as before.

## 2026-12-29: M2c sleeping

Machine and tools: as for M0. The time step is 1/60 s with 10 iterations; all values are from a release build.

| Criterion | Result |
|---|---|
| Tower of 10 boxes of 1 m, the 16 variants of M2b: time until all boxes sleep | at most 1.22 s |
| Towers of 10 boxes with edges of 0.25 m to 1 m, the 200 variants of M2b | at most 0.83 s |
| Pyramid of 21 boxes | 0.58 s |
| The bottom box of a sleeping tower is pushed at 0.2 m/s, 5 times for each of these 217 stacks | all boxes of the stack wake in the next step and sleep again within 3 s |
| Largest horizontal movement of any box after the 5 pushes | 2.0 mm |

Time until every body in the pit of the app sleeps, 5 random showers each, stopped after 30 s. If some bodies stay awake, the table gives the number that sleep at the end:

| Bodies | Boxes | Boxes and spheres | Spheres |
|---|---|---|---|
| 80 | 3.1 s to 3.6 s | 72 to 75 of 80 | 12.6 s, 21.1 s, 24.4 s, 79 of 80 twice |
| 500 | 4.2 s to 5.6 s | 8.1 s, 9.4 s, 20.1 s, 8 and 10 of 500 | 9.0 s, 498 of 500 twice, 7 and 10 of 500 |

1,000 boxes took 7.4 s and 11.3 s, and 1,500 boxes 13.7 s, 14.2 s and 20.4 s. The bodies that stay awake are mostly spheres that spin about the vertical axis, and a few boxes that swing about the line through two contact points. The model has nothing that slows them. When such a body touches a pile, the whole pile stays awake.

The speed limit was chosen from 0.01, 0.02, 0.05 and 0.1 m/s. For boxes it makes little difference (500 boxes slept after 6.6, 5.9, 5.3 and 5.3 s). With spheres, more bodies fall asleep with 0.05 m/s than with 0.02 m/s: 75 and 78 instead of 70 and 74 of 80 mixed bodies after 60 s.

Mean step time over the last 5 s, two copies of the same shower stepped in turn. All boxes were asleep by then; of the 500 spheres, 497 were.

| Bodies | Awake | Sleeping |
|---|---|---|
| 80 boxes | 0.20 ms | below 0.0001 ms |
| 500 boxes | 1.96 ms, 1.98 ms | 0.0002 ms |
| 1,000 boxes | 4.98 ms | 0.0006 ms |
| 1,500 boxes | 8.62 ms | 0.0010 ms |
| 500 spheres | 1.08 ms, 1.05 ms | 0.17 ms |

While nothing sleeps, looking for islands costs too little to measure (1,500 boxes: 8.92 ms with sleeping, 8.90 ms without).

Towers of ten boxes of 0.1 m to 0.2 m, 8 variants each, after 10 s: with sleeping all 24 stand, without it 1 of 24. With sleeping, 1 of 6 stacks of five boxes with a 100 times heavier one on top stands, and 6 of 6 with 50 times the mass.

Box 5 of a sleeping tower of ten boxes is pushed, 24 variants with differences of 0.01 mm. The table counts the towers that stand after 60 s, and how many of these sleep. Swaying towers stay awake: for 5 m/s, 40 variants gave the same results after 15 s with and without sleeping.

| Push | Edge | Rate | Standing | Asleep |
|---|---|---|---|---|
| 1 m/s | 1 m | 60 Hz | 24 | 24 |
| 2 m/s | 1 m | 60 Hz | 24 | 24 |
| 3 m/s | 1 m | 60 Hz | 3 | 2 |
| 4 m/s | 1 m | 60 Hz | 13 | 2 |
| 5 m/s | 1 m | 60 Hz | 3 | 0 |
| 5 m/s | 1 m | 120 Hz | 24 | 24 |
| 2 m/s | 0.5 m | 60 Hz | 3 | 3 |

Up to 20 s after the push of 3 m/s all 24 towers still stood, so the sway itself makes them fall later.

## 2027-01-01: M3a profiling and benchmarks

Machine and tools: as for M0. `impulse_bench` from a release build, mean of steps 481 to 600, before the broad phase of M3b:

| Scenario | Contact points | Step | Broad phase | Narrow phase | Solver | Integration |
|---|---|---|---|---|---|---|
| 1,000 spheres | 2,657 | 2.56 ms | 0.69 ms | 0.06 ms | 1.81 ms | 0.01 ms |
| 5,000 spheres | 13,633 | 26.41 ms | 16.68 ms | 0.30 ms | 9.39 ms | 0.04 ms |
| 1,000 boxes | 5,425 | 4.90 ms | 0.77 ms | 0.84 ms | 3.28 ms | 0.01 ms |

A second run gave 2.56 ms, 26.96 ms and 4.86 ms, so differences below 3 % mean nothing. The slowest step is not listed here because other programs disturb it: it was 26.7 ms in one run with 5,000 spheres and 80 ms in the other.

Splitting the step into separate phases did not change any result: 36 random scenes with 80 and 300 bodies, pushes and sleeping gave the same poses, velocities and contacts as before in each of 900 steps.

## 2027-01-01: M3b broad phase

Machine and tools: as for M0. `impulse_bench` from a release build, mean of steps 481 to 600, with the tree:

| Scenario | Contact points | Step | Broad phase | Narrow phase | Solver | Integration |
|---|---|---|---|---|---|---|
| 1,000 spheres | 2,657 | 1.84 ms | 0.01 ms | 0.07 ms | 1.75 ms | 0.01 ms |
| 5,000 spheres | 13,633 | 9.63 ms | 0.10 ms | 0.40 ms | 9.09 ms | 0.05 ms |
| 1,000 boxes | 5,425 | 4.21 ms | 0.04 ms | 0.86 ms | 3.29 ms | 0.01 ms |

A second run gave 1.83 ms, 9.61 ms and 4.20 ms. The hashes of the final states are the same as in M3a. The 36 random scenes of M3a also gave the same poses, velocities and contacts as before in each of 900 steps.

The margin was chosen from the time of the broad phase while the bodies fall (steps 1 to 120), when most of them leave their boxes in every step, and after they have piled up (steps 481 to 600). These runs also compared the spheres around the bodies, which was removed afterwards because it saved only about 1 % of a step.

| Margin | 5,000 spheres, falling | 5,000 spheres, piled up | 1,000 boxes, falling | 1,000 boxes, piled up |
|---|---|---|---|---|
| 0.01 m | 3.57 ms | 0.17 ms | 0.53 ms | 0.05 ms |
| 0.02 m | 3.34 ms | 0.14 ms | 0.50 ms | 0.05 ms |
| 0.05 m | 3.00 ms | 0.13 ms | 0.43 ms | 0.06 ms |
| 0.1 m | 3.03 ms | 0.20 ms | 0.38 ms | 0.08 ms |
| 0.2 m | 3.71 ms | 0.43 ms | 0.45 ms | 0.15 ms |

Rotations make no difference in these scenes, but they do when boxes are added in order. 5,000 boxes of 1 m, 1.1 m apart:

| Order | Rotations | Levels | Adding all | One search per box |
|---|---|---|---|---|
| in a row | yes | 15 | 3.3 ms | 1.4 ms |
| in a row | no | 3,997 | 226 ms | 65 ms |
| random places | yes | 17 | 1.9 ms | 3.6 ms |
| random places | no | 37 | 1.8 ms | 4.2 ms |

The limit of the app was raised from 1,500 to 2,000 bodies. Whole frames of the app with boxes in the pit, sleeping disabled and no vertical synchronisation, mean of 200 frames in a window of 2560 x 1440 pixels:

| Boxes | Frame | Step |
|---|---|---|
| 1,500 | 8.4 ms | 7.0 ms |
| 2,000 | 12.4 ms | 10.3 ms |
| 2,500 | 16.7 ms | 14.0 ms |

## 2027-01-01: M4a instancing

Machine and tools: as for M0, release build, window of 2560 x 1440 pixels with 4 samples per pixel. Time to draw the scene without the panel, mean of 100 frames while the bodies pile up in the pit. "CPU" ends when the last call returns, "CPU and GPU" when `glFinish` returns. Each value is from two runs.

| Bodies | Draw calls before | now | CPU before | now | CPU and GPU before | now |
|---|---|---|---|---|---|---|
| 500 spheres | 505 | 3 | 0.50 ms, 0.52 ms | 0.02 ms | 2.58 ms, 2.64 ms | 1.87 ms, 1.91 ms |
| 2,000 spheres | 2,005 | 3 | 1.48 ms, 1.50 ms | 0.04 ms | 7.03 ms, 7.29 ms | 4.84 ms, 5.32 ms |
| 500 boxes | 505 | 2 | 0.41 ms | 0.04 ms | 1.66 ms, 1.68 ms | 1.29 ms, 1.30 ms |
| 2,000 boxes | 2,005 | 2 | 1.43 ms, 1.41 ms | 0.04 ms | 3.37 ms, 3.52 ms | 1.78 ms, 1.79 ms |

One call draws the ground, one the boxes with the four walls of the pit, and one the spheres. The pictures are the same except for rounding at some edges: at most 841 of 7.8 million color values outside the panel differ.

Whole frames of the app with boxes, measured as in M3b:

| Boxes | Frame before | Frame now | Step |
|---|---|---|---|
| 2,000 | 12.4 ms | 10.7 ms | 10.3 ms |
| 2,500 | 16.7 ms | 14.4 ms | 14.0 ms |

The limit of 2,000 bodies stays, because shadows will take some of this time.

## 2027-01-01: M4b shadows

Machine, window and method: as for M4a. Time to draw the scene, including the shadow map of 4096 x 4096 points. Two runs each:

| Bodies | Draw calls | CPU | CPU and GPU without shadows (M4a) | with shadows |
|---|---|---|---|---|
| 500 spheres | 5 | 0.06 ms, 0.07 ms | 1.87 ms, 1.91 ms | 3.42 ms, 2.71 ms |
| 2,000 spheres | 5 | 0.05 ms | 4.84 ms, 5.32 ms | 5.54 ms, 5.63 ms |
| 500 boxes | 3 | 0.07 ms, 0.06 ms | 1.29 ms, 1.30 ms | 1.49 ms, 1.50 ms |
| 2,000 boxes | 3 | 0.05 ms, 0.06 ms | 1.78 ms, 1.79 ms | 2.63 ms, 2.57 ms |

A whole frame with 2,000 moving boxes takes 10.6 ms, as in M4a (10.7 ms), because the GPU draws while the CPU calculates the next step.

A map of 2048 x 2048 points saves at most 0.3 ms and makes the edges twice as blurred:

| Bodies | 2048 | 4096 |
|---|---|---|
| 80 spheres | 1.44 ms, 1.47 ms | 1.68 ms, 1.70 ms |
| 2,000 spheres | 5.65 ms, 5.64 ms | 5.48 ms, 5.57 ms |
| 80 boxes | 1.36 ms | 1.55 ms |
| 2,000 boxes | 2.21 ms, 2.25 ms | 2.50 ms, 2.52 ms |

The distance that lookups move away from the surface was chosen from close-up pictures with both sizes of the map. With 0 (2048 only) and 1 point there are stripes on spheres and boxes. With 3 points there are none, and no gap is visible between a body and its shadow.
