# Impulse

Read [CONTRIBUTING.md](CONTRIBUTING.md) for the workflow and implementation rules, and
[docs/spec/impulse.md](docs/spec/impulse.md) for the specification. The current milestone is in the
[README](README.md#status). Work on one milestone or part at a time and stop when it is done.

## Commands

```sh
source .venv/bin/activate              # pinned cmake, ninja, clang-format, clang-tidy
cmake --workflow --preset debug        # configure, build and test
cmake --workflow --preset asan         # the same with ASan and UBSan
cmake --workflow --preset tidy         # build with clang-tidy
clang-format -i $(git ls-files '*.cpp' '*.hpp' ':!third_party')
./build/debug/src/app/impulse          # run the app
```

Always use the tools in `.venv`. An x86_64 CMake (for example from an Intel Homebrew in `/usr/local`)
makes clang target x86_64 on Apple Silicon; the architecture check then stops the configuration.

## Style

- Types are `PascalCase`; functions and variables are `snake_case`; private members end in `_`.
- Namespaces are `impulse::math`, `impulse::physics`, `impulse::render`, `impulse::app`.
- Wrap OpenGL calls in `IMPULSE_GL_CHECK` (`src/render/gl_check.hpp`).
- Never edit `third_party/`.
