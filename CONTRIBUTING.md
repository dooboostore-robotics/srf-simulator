# Contributing to srf-simulator

Thank you for helping out! srf-simulator is the srf simulator: worlds, robots and MuJoCo physics that run the same robot stack as the real robot. It is part of the srf family of repositories
(a ROS 2–style C++20 robotics framework that needs no ROS) published by the
[dooboostore-robotics](https://github.com/dooboostore-robotics) organization.

The srf repositories are developed together in
[srf-examples](https://github.com/dooboostore-robotics/srf-examples), where each one is a git submodule under `libs/`.
You can work in this repository on its own, or inside that workspace:

```bash
git clone --recurse-submodules https://github.com/dooboostore-robotics/srf-examples.git
cd srf-examples/libs/srf-simulator
```

Please read and follow our [Code of Conduct](CODE_OF_CONDUCT.md).

## Getting the code

This repository needs [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine::srf_engine`).
CMake looks for it next to this checkout (`../srf-engine`); pass `-DSRF_ENGINE_DIR=/path/to/srf-engine`
to use another location.

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-simulator.git
cd srf-simulator
```

It also needs [srf-localization](https://github.com/dooboostore-robotics/srf-localization) (`../srf-localization`,
`-DSRF_LOCALIZATION_DIR=`), which brings [srf-tf](https://github.com/dooboostore-robotics/srf-tf). What is not next to this
checkout is fetched from GitHub on the first configure.

The demo app (`srf_simulator`) also needs [srf-viz](https://github.com/dooboostore-robotics/srf-viz) next to this
checkout (`../srf-viz`, override with `-DSRF_VIZ_DIR=`) and Qt 6.

## Building and running the tests

Requirements: CMake ≥ 3.25, a C++20 compiler (GCC 12+ / Clang 15+), Ninja (optional), zlib and zstd (for srf-engine), libjpeg (for srf-localization), git (MuJoCo 3.3 is downloaded and built with FetchContent if it is not installed). Qt 6.4+ Widgets for the tests (they need the renderer), the simulator window and the demo app (all skipped when Qt is not found).

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build
ctest --test-dir build --output-on-failure
```

The tests are `srf_simulator_tests`. Without Qt only the simulator libraries are built, no tests;
`-DSRF_SIMULATOR_BUILD_DEMO=OFF` leaves out the demo app. The first configure takes a while because MuJoCo is built from source; install
MuJoCo 3.3+ (`find_package(mujoco)`) to skip that.

Tests use srf-engine's small test framework (`tests/test_framework.hpp` in srf-engine): write a test with
`SRF_TEST(name) { ... }` and check with `CHECK(...)`, `CHECK_EQ(...)`, `CHECK_NEAR(...)` and friends. Tests are
registered with CTest, so `ctest --test-dir build` runs them all.

## Coding style

- C++20. Builds must stay free of warnings with `-Wall -Wextra -Wpedantic`.
- Formatting follows [`.clang-format`](.clang-format) (Google-based, 2-space indent, 120 columns). Format only the
  lines you change — for example with `git clang-format` — and do not reformat whole files in a feature PR.
- [`.editorconfig`](.editorconfig) sets UTF-8, LF line endings and indentation for editors that support it.
- Write comments, documentation, commit messages and PR descriptions in English.
- Keep it simple: prefer the C++ standard library, and do not add a new dependency without discussing it in an
  issue first.

## Commits and pull requests

- Keep pull requests small and focused: one change per PR. Open an issue first for larger changes, so the design
  can be agreed before the code is written.
- Add or update tests for every logic change, and make sure the build and all tests pass locally.
- Update the documentation ([`README.md`](README.md), its Korean twin [`README_KO.md`](README_KO.md), [`docs/`](docs/)) and [`CHANGELOG.md`](CHANGELOG.md) (under `[Unreleased]`) in the
  same PR when behavior, options or public API change.
- Write commit subjects in the imperative mood, about 72 characters at most. A `type(scope):` prefix such as
  `feat(net):` or `fix(tf):` is common in this project's history.
- If a change also needs changes in other srf repositories, link the related PRs to each other.
- Fill in the pull request template: what changed, how you tested it, and the checklist.

## Reporting bugs and requesting features

Use [GitHub issues](https://github.com/dooboostore-robotics/srf-simulator/issues/new/choose). For a bug, include the steps to
reproduce, what you expected and what happened, your OS, compiler and CMake versions, the commit you built, and the
relevant log output. Search the existing issues first.

Please do **not** report security vulnerabilities in public issues — see [SECURITY.md](SECURITY.md).

## Documentation

[`README.md`](README.md) ([Korean](README_KO.md)) — simulation loop, worlds, robots and the demo app.
[`docs/architecture.md`](docs/architecture.md) — parts, threads and one step of the simulation.

## License

By contributing, you agree that your contributions are licensed under the [MIT License](LICENSE) of this repository.
