# Control System Algorithms

[![Linux CI](https://github.com/Control-Edge/cs-algorithms/actions/workflows/Linux%20CI.yml/badge.svg)](https://github.com/Control-Edge/cs-algorithms/actions/workflows/Linux%20CI.yml)
[![macOS CI](https://github.com/Control-Edge/cs-algorithms/actions/workflows/macOS%20CI.yml/badge.svg)](https://github.com/Control-Edge/cs-algorithms/actions/workflows/macOS%20CI.yml)
[![Windows CI](https://github.com/Control-Edge/cs-algorithms/actions/workflows/Windows%20CI.yml/badge.svg)](https://github.com/Control-Edge/cs-algorithms/actions/workflows/Windows%20CI.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)](https://en.cppreference.com/w/cpp/17)
[![Discord](https://img.shields.io/badge/Discord-Join-5865F2?logo=discord&logoColor=white)](https://discord.gg/p8X7EJdW)

Collection of C and C++ algorithms for control system and embedded software development. Includes reusable implementations for signal processing, filtering, numerical methods, control logic, diagnostics, and simulation utilities designed for real-time, resource-constrained, and industrial applications.

This project uses CppModel framework for simulation and testing of the algorithms. CppModel provides a structured environment for defining inputs, outputs, and simulation parameters, allowing for comprehensive testing and validation of control system algorithms in a simulated environment. Check out more on [CppModel](https://cppmodel.com).

## How to use

1. Download the CppModel SDK archive for your platform from the [latest cppmodel-sdk release](https://github.com/Control-Edge/cppmodel-sdk/releases/latest) (`Linux-x86_64`, `Linux-aarch64`, `macOS-universal`, `Windows-x64` or `Windows-ARM64`) and extract its contents into the `dependencies/` directory, e.g. on Linux:
   ```bash
   mkdir -p dependencies
   tar -xzf CppModel-<version>-Linux-x86_64.tar.gz -C dependencies --strip-components=1
   ```
2. Configure and build the project with CMake (3.25+) and a C++17 compiler:
   ```bash
   cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
   cmake --build build --config RelWithDebInfo
   ```
3. Run the simulations. They submit their results to your CppModel workspace, so set your credentials first:
   ```bash
   export CPPMODEL_USERNAME=your-username
   export CPPMODEL_PASSWORD=your-password
   ctest --test-dir build -C RelWithDebInfo --output-on-failure
   ```
   Or run a single simulation directly, e.g. `./build/simulations/CPidSystemSim` (`CppPidSystemSim`, `CLineCruiseSim`). With Visual Studio the executables are under `build/simulations/RelWithDebInfo/`.
4. Adjust parameters and setpoints in the simulation code or through the CppModel workspace to test different scenarios.

## Repository Structure

- `algorithms/`: Core algorithm implementations for control systems, signal processing, and numerical methods.
- `simulations/`: Example simulations demonstrating the use of algorithms in control system scenarios.

The repository is hosted on github.com and pipelines are set to use any test enabled in simulations as a CI test. So any failure in the simulations will cause the pipeline to fail, ensuring that all algorithms are tested and validated.

## Continuous Integration

The following platform and compiler combinations are built and tested on every push to `main`:

| Platform | Compiler | Environment |
| --- | --- | --- |
| Linux   | GCC 12     | `gcc:12` container |
| Linux   | GCC 16     | `gcc:16` container |
| Linux   | Clang 21   | `silkeh/clang:21` container |
| macOS   | Apple Clang | `macos-14` (arm64) |
| Windows | GCC (UCRT64) | MSYS2 UCRT64 |
| Windows | Clang (CLANG64) | MSYS2 CLANG64 |
| Windows | MSVC       | `windows-latest` |

## Contributing

Contributions are welcome — see [CONTRIBUTING.md](CONTRIBUTING.md) for guidelines, conventions, and the sign-off requirement.

## Community and Support

For questions, discussions, or support, please open an issue on the GitHub repository or join our community channel on Discord (https://discord.gg/p8X7EJdW). We encourage collaboration and are happy to help with any issues you may encounter while using or contributing to the project.


