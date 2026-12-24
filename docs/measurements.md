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
