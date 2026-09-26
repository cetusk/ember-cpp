# EMBER++

**English** | [日本語](README.ja.md)

A work-in-progress C++17 implementation based on the papers behind **EMBER**, an exact mesh Boolean method.

This is an independent implementation of **our interpretation of the papers**, not the authors' implementation. Reproduction of the published performance results has not yet been established.

> **Development status:** This repository contains the exact arithmetic and geometric core and a small experimental command-line tool, `ember_bool`, that computes the union, intersection, or difference of two triangle meshes with **at most 32 triangles in total**. It is not a general mesh Boolean library. Processing of larger inputs through the paper's spatial subdivision exists only as an internal, experimental code path: it cannot be selected from the command line, and in our tests it still fails when a subdivision plane cuts through faces. The API is experimental and may change.

## Current scope

- Header-only bounded-integer arithmetic and checked geometric input types.
- Plane construction, plane evaluation, and three-plane intersection primitives.
- Supporting and edge plane construction for bounded integer triangles, with nonpositive interior half-spaces.
- Non-owning plane-based polygon boundary views and vertex enumeration, assuming valid convex input.
- Convex polygon classification and splitting by a supporting plane, with explicit touching and coplanar handling.
- Local arrangement and classification of a small polygon soup (per-face BSP and winding-number tracing), combined into a Boolean result for a single cell.
- An experimental CLI, `ember_bool`, limited to 32 triangles in total (see below).
- Smoke tests, GMP differential tests, compile-failure tests, and CLI unit and end-to-end tests.
- Experimental benchmark tooling; benchmark validation and performance reproduction remain incomplete.

These primitives operate under bounded-input contracts; they are not a general-purpose arbitrary-precision arithmetic API. Windows/MSVC validation is not complete.

## Use the experimental core

Requirements: a C++17 compiler and CMake 3.16 or later. The core itself does not depend on GMP.

Place this repository at `third_party/ember-cpp` in your project, then add:

```cmake
set(EMBER_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(EMBER_BUILD_BENCH OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/ember-cpp)
target_link_libraries(your_target PRIVATE ember_core)
```

Replace `your_target` with an existing CMake target. Include the geometric primitives with:

```cpp
#include <ember/geometry.hpp>
```

The C++ namespace is `ember`. Input construction can fail: check a `Fallible` result before accessing its value. Accessing the value of a failed result terminates the process, including in release builds.

There is currently no installed CMake package or stable mesh-level usage example.

## Experimental CLI (`ember_bool`)

Build it with `-DEMBER_BUILD_TOOL=ON` (off by default). The tool uses POSIX file operations and is not configured with MSVC. Configuring it also builds its tests, which require GMP; the tool itself does not link GMP. The executable is `ember_bool` in the build directory (its usage message calls it `ember-bool`):

```sh
ember_bool --op <unite|intersect|subtract> --a <a.obj> --b <b.obj> --out <result>
           [--quantize-scale <int> --quantize-origin <x> <y> <z>]
           [--budget-preset fixed-v1] [--report <file>] [--export-obj <file>] [--dry-run]
```

- Inputs are a restricted triangle-only OBJ subset; other statements are rejected. The two inputs together may contain at most 32 triangles.
- Coordinates are quantized to integers with one shared transform. Degenerate or out-of-range triangles are rejected.
- The main output is an exact plane-based text format (`ember-soup 3`). `--export-obj` additionally writes an approximate OBJ (rounded, with no error bound); it does not replace the exact output.
- A failed computation returns a nonzero exit status and does not write the main output. The main output is replaced atomically; if a side output (`--export-obj` or `--report`) fails after the main output was published, the exit status is nonzero and the main output remains. `--dry-run` cannot be combined with `--export-obj`.
- Known limitations: only this small input size is supported; several failure branches are not yet covered by tests; performance has not been measured.

## Build and test

For the full currently configured test suite, use a POSIX environment with GCC or Clang, GMP development files, and Bash:

```sh
cmake -S . -B build/dev -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TESTS=ON -DEMBER_BUILD_TOOL=ON -DEMBER_BUILD_BENCH=OFF
cmake --build build/dev --config Release --parallel 1
ctest --test-dir build/dev -C Release --output-on-failure
```

With an MSVC generator, CMake configures only the GMP-independent smoke test. Passing that test does not establish that the differential suite passes on MSVC.

Tests are enabled by default. Set `EMBER_BUILD_TESTS=OFF` when consuming only the headers. Benchmarks are disabled by default and are not registered with CTest. Their Linux-specific PMU requirements and incomplete validation make them unsuitable for performance claims at this stage.

## Repository layout

Benchmark validation remains incomplete. Development of the experimental process supervisor is frozen; it is not part of the supported tooling. This does not prevent work on the core algorithms, but benchmark results must not be treated as validated performance evidence.

| Path | Contents |
| --- | --- |
| [`src/ember/`](src/ember/) | Arithmetic and geometry headers |
| [`tests/`](tests/) | Correctness tests and validation scripts |
| [`bench/`](bench/) | Experimental benchmark implementation |
| [`src/ember_tool/`](src/ember_tool/) | Experimental CLI support (input, quantization, output, and internal cell subdivision driver wiring) |
| [`tools/`](tools/) | The `ember_bool` CLI, and development and generated-code inspection tools |

## References

- Trettner, Nehring-Wirxel, and Kobbelt. *EMBER: Exact Mesh Booleans via Efficient & Robust Local Arrangements.* ACM Transactions on Graphics 41(4), 2022.
- Nehring-Wirxel, Trettner, and Kobbelt. *Fast Exact Booleans for Iterated CSG using Octree-Embedded BSPs.* Computer-Aided Design 135, 2021. [Paper](https://arxiv.org/abs/2103.02486).

## License status

An MIT-licensed release is planned. The license file has not yet been added; release licensing is not finalized. The papers and third-party dependencies retain their respective licenses.
