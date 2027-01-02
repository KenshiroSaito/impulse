# Contributing

## How work is organised

- The specification is [docs/spec/impulse.md](docs/spec/impulse.md). Read it before you start.
- **One milestone at a time.**
  - M1 is split into four parts: M1a math, M1b loop and rendering, M1c physics, M1d UI and README.
  - M2 is split into three parts: M2a box contacts, M2b stacking, M2c sleeping.
  - M3 is split into two parts: M3a profiling and benchmarks, M3b broad phase.
  - M4 is split into two parts: M4a instancing and debug drawing, M4b shadows.
  - One change covers only one milestone or one part.
  - Stop when its "Done when" list is met, and do not start the next one.
  - The current milestone is shown in the [README](README.md#status).
- **Where the spec leaves a choice open** (for example Baumgarte or split impulse), state the choice and the reason before implementing it, and record it in the README's design notes.
- **Branches**: M0 is committed to `main`. From M1 on, each part is developed on its own branch (for example `m1a-math`) and merged into `main` through a pull request once CI is green.
- **When the spec and the measurements disagree, the measurements win.**
  - Correct the spec to match, say so in the commit message, and add an entry under "Decisions changed by measurement" below.
  - Measurements go in `docs/measurements.md` with the date, the machine and the build type.
- **A milestone or part is done when**:
  1. its "Done when" criteria are met;
  2. the tests pass with both the `debug` and `asan` presets;
  3. CI is green on macOS and Linux;
  4. measurements are recorded;
  5. the README's Status section is updated;
  6. the work is committed and pushed.

## Development environment

Check these at the start of M0, and again whenever the toolchain changes:

- **Native arm64 toolchain on macOS.**
  - Homebrew must be the Apple Silicon installation in `/opt/homebrew`. An Intel Homebrew in `/usr/local` runs under Rosetta, and the CMake it installs builds x86_64 binaries.
  - `file "$(which cmake)"` must report `arm64`.
  - CMake, Ninja, clang-format and clang-tidy come from `tools/requirements.txt`, not from Homebrew. For the README GIFs, the PyPI package `imageio-ffmpeg` contains a native `ffmpeg`.
  - Installing Homebrew asks for the owner's password, so the owner runs the installer in a separate terminal.
- **Commit author address.** Commits use the owner's GitHub noreply address (GitHub Settings → Emails → "Keep my email addresses private"), so no personal address appears in the public history. Check `git config user.email` before the first commit.
- **GitHub.** The repository is public on GitHub, where standard Actions runners are free and unlimited, and it is created with `gh repo create` during M0.

## Implementation rules

- `impulse_math` and `impulse_physics` never include OpenGL, GLFW or ImGui headers, do no file I/O and keep no global state. Everything they do can be tested headless.
- Follow the determinism rules in the spec: nothing that affects results may depend on the iteration order of an unordered container, and randomness comes only from a seeded PRNG.
- Third-party code is never edited. It is fetched at pinned release tags; glad is generated once and committed.
- Warnings are errors in the project's own targets.
- Code, comments, commit messages and documentation are written in English.
- Keep commits small and focused.

## Decisions changed by measurement

- **2026-12-23, M0: build tools come from PyPI, not Homebrew.** The spec asked for clang-tidy from Homebrew's `llvm`. The Homebrew on the development Mac turned out to be the x86_64 version, and its CMake, running under Rosetta, made clang target x86_64. CMake, Ninja, clang-format and clang-tidy are now pinned in `tools/requirements.txt` and installed into `.venv`; the PyPI builds run natively on arm64.
- **2026-12-24, M1c: the tunnelling envelope does not cover grazing contacts.** The spec guaranteed every sphere–sphere contact while the displacement per step is smaller than the smaller radius. A sphere that only grazes another one can still pass between two steps: with equal radii r, overlaps of up to 0.062 r were missed (the geometric limit is 0.064 r). Spheres that meet more directly never pass through each other. The spec now says this.
- **2026-12-28, M2b: feature IDs alone do not keep a tower standing.** The spec matched contacts across steps only by feature ID and solved every contact point on its own. In a tower of equal boxes, the IDs change where corners meet, and only 180 of 200 towers of ten boxes stayed within 1 cm. With points solved one by one it was 3 of 200. Contacts are now matched by position too, and the points of a manifold are solved together: 200 of 200. The spec now says this.
