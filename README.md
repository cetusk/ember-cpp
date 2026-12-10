# ember-cpp

[English](README.md) | [日本語](README.ja.md)

A clean-room C++17 implementation of **EMBER** (*Exact Mesh Booleans via Efficient & Robust Local Arrangements*, Trettner et al., ACM Trans. Graph. 41(4), 2022).

> **Interactive WebAssembly Demo**: Run exact mesh Booleans directly in your browser (drag/rotate random convex polyhedra & coplanar stress presets, zero server) — **[Live Demo](https://cetusk.github.io/ember-cpp/)** (auto-built from `src/` via [`demo/`](demo/) & GitHub Pages).

---

## Key Properties

- **Exact fixed-width integer core (`src/ember/*.hpp`)**: 26-bit quantized coordinates and fixed-width homogeneous arithmetic (`BoundedInt<26..225>`). Zero dynamic allocation, zero exceptions, zero threads, zero CUDA dependency, and **zero GMP dependency** in production code.
- **EMBER §4.5 optimizations (Tracks H & I)**: Always-exact subdivision early-out (§4.5.2), pure-integer conservative `FaceAabb` culling + straddler AABB tightening (§4.5.5), 2-stage IEEE-754 binary64 FP filters (`-ffp-contract=off`) with exact integer fallback, single-pass BSP leaf splitting & pre-enumerated vertices, §4.5.4 parallel frontier tree-split (`whole_build_frontier` / `subtree_build_leaves`, bit-identical to serial DFS), relaxed deferred arena sizing for high-valence poles (up to 128+ triangles/vertex), plus opt-in `--assume-nsi` / `--assume-nnc` (§4.5.1).
- **Optional CUDA GPU backend (`src/ember_cuda/`, `-DEMBER_ENABLE_CUDA=ON`)**: Non-recursive exact GPU leaf engine consuming POD `GpuLeafBatchView` (`src/ember/gpu_buffers.hpp`) with `nvcc --fmad=false` FP filters + exact `__umul64hi` multi-limb `DevInt<N>` and atomic per-leaf CPU fallback — achieving up to **98.98% GPU leaf hit rate** on 200K-triangle meshes with **zero accuracy loss** (`vol6_diff=0`).
- **Deterministic parallel CLI (`ember_bool`)**: 1-pass cell-tree execution with `--threads N` (bit-for-bit identical `ember-soup 3` outputs across thread counts), optional `--gpu` acceleration with telemetry, atomic file publishing, and optional `--export-obj`.

---

## Paper Reproducibility Evidence

All exactness checks below were verified against an **independent GMP rational oracle** (`geom=1`, `vol(A ∪ B) + vol(A ∩ B) == vol(A) + vol(B)`, `vol(A \ B) + vol(A ∩ B) == vol(A)`):

| Verification Scope | Measured Result |
| --- | --- |
| **EMBER §5.4 Stress Cases** (`Fig. 23a–e`, `Fig. 24` 10×10 & 20×20 beams, `Fig. 25a/25b` 20 coplanar cubes) | **27 / 27 ops GMP PASS**, `t1 == t2` SHA-256 deterministic |
| **Large-Scale Curved Meshes** (`L1`–`L6`, 1,024–5,120 tris, geodesic spheres & genus-1 tori) | **18 / 18 ops GMP PASS**, up to **13.2×** (1t) / **16.3×** (2t) speedup vs Track G |
| **EMBER Fig. 17 Ablation** (1t, Early-Out / Pure-Int AABB / Multi-Axis / NSI+NNC) | Confirmed qualitative contribution of each §4.5 optimization |
| **Thingi10K `benchmark-cases.json` Sample** (10 real CAD pairs, 3K–19K tris, externally fetched) | **5 pairs (15/15 ops) GMP PASS**; 0 wrong outputs (high-valence >55-fan poles fail-closed with `exit=capacity`) |
| **EMBER §6 Iterated CSG** (core `cell_execute`, 5 overlapping slanted cuts, zero re-quantization) | **Exact rational volume diff `0/1`** (`46.0 ms`) |
| **Track I Large-Scale CPU & High-Valence Poles** (50K–200K tris + `UV_pole_128`, 12 vCPU) | **100K tris in 2.14–2.78 s (12t)**, `UV_pole_128` U/I/S PASS (`t1==t2`, GMP `closed=1`) |
| **Optional CUDA GPU Backend (`--gpu`, NVIDIA L4 `sm_89`)** (5K–200K tris, `n=0/1`, `--fmad=false`) | **16 / 16 GPU-vs-CPU GMP PASS** (up to 100K tris / 180,502 polys, `vol6_diff=0`), **98.98% GPU hit** on 200K tris (kernel `394.7 ms` `n=0` / `76.0 ms` `n=1`) |
| **Unit, CLI, CUDA & Mutation Tests** | **CTest 5/5 (CPU)** & **6/6 (CUDA)** PASS (0 warnings, 44 unit + 37 CLI + 16 CUDA tests), **24 / 24** mutations detected |

Full tables, timings, and explicit **known limitations** (single-core SMT vs paper 8c/16t throughput, high-valence pole arena cap, CLI soup re-input): **[docs/REPRODUCIBILITY.md](docs/REPRODUCIBILITY.md)**.

Reproduce Fig. 23–25 locally in one command:

```bash
python3 scripts/repro_paper_cases.py --bin ./build/ember_bool
```

---

## Quick Start

Requires CMake ≥ 3.16, a C++17 compiler (GCC/Clang), and `libgmp-dev` (used **only** by verification tests).

```bash
# CPU-only build (default, zero CUDA dependency)
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON
cmake --build build -j
ctest --test-dir build --output-on-failure

# Optional CUDA GPU build (requires CUDA toolkit / nvcc; enforces --fmad=false)
cmake -S . -B build-cuda -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON -DEMBER_ENABLE_CUDA=ON
cmake --build build-cuda -j
ctest --test-dir build-cuda --output-on-failure
```

Run an exact Boolean operation (add `--gpu` on CUDA builds):

```bash
./build/ember_bool --op unite --a mesh_a.obj --b mesh_b.obj --out result.soup \
                   --export-obj result.obj --threads 4 --assume-nsi --assume-nnc
```

---

## Roadmap

- **Completed (CPU Exact Core & §4.5 Optimizations, Tracks A–I)**: Fixed-width integer exact core (`BoundedInt<26..225>`, zero GMP/alloc/exception), general-size cell-tree CLI with §4.5.4 parallel tree-split & deterministic leaf parallelism, 2-stage binary64 FP filters (`-ffp-contract=off`), relaxed arena sizing for high-valence poles (`UV_pole_128`), GPU-ready POD buffer interface (`src/ember/gpu_buffers.hpp`), paper stress / Thingi10K / §6 core Iterated CSG verification, and client-side WebAssembly demo (`demo/`).
- **Completed (Optional CUDA GPU Backend & Exact Verification, Stages 2–3)**: Independent `src/ember_cuda/` backend (`-DEMBER_ENABLE_CUDA=ON`, `--fmad=false`) with exact multi-limb `DevInt<N>`, iterative GPU BSP + Manhattan tracing, atomic per-leaf CPU fallback, CLI `--gpu`, CTest `cuda_unit` (6/6 PASS), and 100% exact GMP rational verification against CPU up to 100K–200K triangles on NVIDIA L4 (`sm_89`).
- **Next (End-to-End Throughput & Iterated CSG CLI)**: Expose exact `ember-soup 3` CLI re-input (`--a-soup` / `--b-soup`), add persistent/library GPU context mode & parallel binary I/O to eliminate per-process CUDA init (~220 ms) and OBJ/soup text bottlenecks, and explore multi-input general WNV (`dim > 2`) / attribute transfer.

---

## Documentation

- [Paper Reproducibility Evidence & Limitations](docs/REPRODUCIBILITY.md)
- [CLI Options, Exit Codes & Exact Soup Format](docs/CLI.md)
- [Local Paper Stress Reproduction Script](scripts/repro_paper_cases.py)
- [Interactive WebAssembly Demo (`demo/`)](demo/index.html) — build locally with `bash demo/build_wasm.sh`
- [License (MIT)](LICENSE)
