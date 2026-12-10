# EMBER++

**English** | [日本語](README.ja.md)

A work-in-progress C++17 implementation based on the papers behind **EMBER**, an exact mesh Boolean method.

This is an independent implementation of **our interpretation of the papers**, not the authors' implementation. Reproduction of the published performance results has not yet been established.

> **Development status:** This repository contains the fixed-width exact arithmetic and geometric core (`ember_core`) and an experimental command-line tool, `ember_bool`, that computes the union, intersection, or difference of two piecewise-constant winding number (PWN) triangle meshes. Inputs with total face count at most `--leaf-threshold` (default `25`) use the single-cell path; larger inputs automatically switch to the recursive cell-tree subdivision path with 1-pass leaf execution and optional CPU leaf multithreading (`--threads`). The core algorithms and CLI are experimental and may change. Several performance optimizations described in EMBER Section 4.5 (such as subdivision early-out, NSI/NNC fast paths, conservative AABB culling, reduced-width axis-aligned arithmetic, and parallel subdivision) are not yet implemented, and published runtime figures are not yet reproduced.

## Current scope

- Header-only bounded-integer arithmetic and checked geometric input types (`src/ember/`, no dynamic allocation, no exceptions, no threads, no GMP dependency).
- Plane construction, plane evaluation, and three-plane intersection primitives.
- Supporting and edge plane construction for bounded integer triangles, with nonpositive interior half-spaces.
- Non-owning plane-based polygon boundary views and vertex enumeration, assuming valid convex input.
- Convex polygon classification and splitting by a supporting plane, with explicit touching and coplanar handling.
- Local arrangement and classification of a polygon soup (per-face BSP and winding-number tracing with defining-basis fallback), combined into a Boolean result per cell.
- Recursive axis-aligned cell-tree subdivision (`cells.hpp`) with reference-point propagation and leaf-job extraction (`whole_build_leaves` / `execute_leaf_job`).
- Experimental CLI `ember_bool` with automatic single-cell / cell-tree switching, deferred leaf BSP allocation, adaptive per-worker scratch growth, and deterministic multi-threaded leaf execution (`--threads`).
- Smoke tests, GMP differential tests, compile-failure tests, and CLI unit and end-to-end tests.
- Experimental benchmark tooling; benchmark validation and performance reproduction remain incomplete.

These primitives operate under bounded-input contracts; they are not a general-purpose arbitrary-precision arithmetic API. Windows/MSVC validation is not complete.

## Use the experimental core

Requirements: a C++17 compiler and CMake 3.16 or later. The core itself does not depend on GMP or threads.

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
           [--budget-preset fixed-v1] [--max-faces <int>] [--leaf-threshold <int>]
           [--max-depth <int>] [--threads <int>] [--assume-nsi] [--assume-nnc]
           [--report <file>] [--export-obj <file>] [--dry-run]
```

- Inputs are a restricted triangle-only OBJ subset; other statements are rejected. Total input faces are bounded by `--max-faces` (default `100000`, capped by the fixed-width arithmetic limit).
- Inputs with total face count `<= --leaf-threshold` (default `25`) run on the single-cell path; larger inputs automatically run the recursive cell-tree subdivision path (`--max-depth`, default `12`).
- `--threads <int>` (default `1`, range `1..256`) parallelizes leaf execution across CPU worker threads while assembling output polygons in deterministic leaf-index order (byte-for-byte identical to `--threads 1`).
- Coordinates are quantized to integers with one shared transform. Degenerate or out-of-range triangles are rejected.
- The main output is an exact plane-based text format (`ember-soup 3`). `--export-obj` additionally writes an approximate OBJ (rounded, with no error bound); it does not replace the exact output.
- A failed computation returns a nonzero exit status and does not write the main output. The main output is replaced atomically; if a side output (`--export-obj` or `--report`) fails after the main output was published, the exit status is nonzero and the main output remains. `--dry-run` cannot be combined with `--export-obj`.
- Known limitations: binary operations only (`kBoolDim = 2`, no variadic CSG yet); CLI does not yet accept exact `ember-soup 3` inputs for iterated CSG; vertices with valence exceeding `--leaf-threshold` can hit `limit_depth` unless `--leaf-threshold` is increased; paper performance optimizations (EMBER §4.5) and Thingi10K / published performance reproduction are not yet complete; some failure branches remain uncovered by tests.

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
| [`src/ember/`](src/ember/) | Arithmetic, geometry, local BSP, and cell-tree headers (`ember_core`) |
| [`tests/`](tests/) | Correctness tests and validation scripts |
| [`bench/`](bench/) | Experimental benchmark implementation |
| [`src/ember_tool/`](src/ember_tool/) | Experimental CLI support (input, quantization, adaptive arena, parallel 1-pass leaf driver, exact output) |
| [`tools/`](tools/) | The `ember_bool` CLI, and development and generated-code inspection tools |

## References

- Trettner, Nehring-Wirxel, and Kobbelt. *EMBER: Exact Mesh Booleans via Efficient & Robust Local Arrangements.* ACM Transactions on Graphics 41(4), 2022.
- Nehring-Wirxel, Trettner, and Kobbelt. *Fast Exact Booleans for Iterated CSG using Octree-Embedded BSPs.* Computer-Aided Design 135, 2021. [Paper](https://arxiv.org/abs/2103.02486).

## License

This software is licensed under the MIT License; see [LICENSE](LICENSE). The referenced papers and third-party dependencies (such as GMP, used only for tests) retain their respective licenses.

### Performance Optimizations (Track H — EMBER §4.5)

- **Always-exact (enabled by default, general PWN contract preserved)**:
  - Single-pass `BoundedInt::mul` with zero short-circuit.
  - Pure-integer conservative `FaceAabb` culling (no floating-point, zero false-disjoints) for pairwise BSP insertion and ray-segment tracing.
  - Exact same-side segment-plane pruning in `trace_path` and multi-order axis-path search in `classify_leaf`.
  - Subdivision early-out (`cells.hpp`, EMBER §4.5.2) discarding single-mesh cells whose Boolean indicator is constant.
- **Opt-in input assumptions (EMBER §4.5.1, disabled by default)**:
  - `--assume-nsi`: skip pairwise BSP inside single-mesh leaves when inputs have no self-intersections or coplanar duplicates.
  - `--assume-nnc` (requires `--assume-nsi`): aggregate single-mesh leaf winding classification when inputs are consistently oriented solids with no nested components.
