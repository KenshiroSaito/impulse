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
