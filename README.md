# EMBER++

[English](README.md) | [日本語](README.ja.md)

A clean-room C++17 implementation of **EMBER** (*Exact Mesh Booleans via Efficient & Robust Local Arrangements*, Trettner et al., ACM Trans. Graph. 41(4), 2022).

> **Interactive WebAssembly Demo**: Run exact mesh Booleans directly in your browser (drag/rotate random convex polyhedra, `A ⊕ B` XOR, lossless Iterated CSG **"Bake Result → A"**, and **3-Mesh Multi-Input WNV**, zero server) — **[Live Demo](https://cetusk.github.io/ember-cpp/)** (auto-built from `src/` via [`demo/`](demo/) & GitHub Pages).

---

## Key Properties

- **Exact fixed-width integer core (`src/ember/*.hpp`)**: 26-bit quantized coordinates and fixed-width homogeneous arithmetic (`BoundedInt<26..225>`). Zero dynamic allocation, zero exceptions, zero threads, zero CUDA dependency, and **zero GMP dependency** in production code.
- **EMBER §4.5 optimizations & host-side acceleration (Tracks H–I & Stage 4)**: Always-exact subdivision early-out (§4.5.2), pure-integer conservative `FaceAabb` culling + straddler AABB tightening (§4.5.5), 2-stage IEEE-754 binary64 FP filters (`-ffp-contract=off`) with exact integer fallback, single-pass BSP leaf splitting, §4.5.4 parallel frontier tree-split (`frontier_depth=5`, bit-identical to serial DFS), parallel triangle plane-build, parallel GPU leaf-batch packing, parallel mesh extraction, persistent `EmberSession` arena reuse, opt-in `--auto-leaf-threshold` (`EMBER_AUTO_LEAF_THRESHOLD`) high-valence pole handling (up to 256+ tris/vertex while keeping strict fail-closed default) with Stage-2 / `PlaneStore` watermark telemetry, plus opt-in `--assume-nsi` / `--assume-nnc` (§4.5.1).
- **Optional CUDA GPU backend (`src/ember_cuda/`, `-DEMBER_ENABLE_CUDA=ON`)**: Non-recursive exact GPU leaf engine consuming POD `GpuLeafBatchView` (`src/ember/gpu_buffers.hpp`) with `nvcc --fmad=false` FP filters, exact `__umul64hi` multi-limb `DevInt<N>`, exact coplanar-disjoint / containment handling, **multi-input general WNV (`dim = 2..8`, `--mesh`, `--op xor`, `custom_mask`)**, and atomic per-leaf CPU fallback — achieving **2.04×–2.27× faster warm-session wall-clock** on 200K-tri meshes (**1.56× faster than 12-thread CPU** in general PWN `n=0`), up to **99.78% GPU hit rate**, and **zero accuracy loss** (`vol6_diff=0`).
- **Multi-input general WNV (`dim = 2..8`) & Iterated CSG**: `src/ember/multi_boolean.hpp` and `cuda_run_multi_leaf_batch` support up to 8 simultaneous input meshes on both CPU and CUDA GPU (`--mesh` ×2..8, `--op unite|intersect|subtract|xor`, `custom_mask`) with exact face-attribute provenance (`orig_face_id`, `mesh_id`, `flipped`). CLI `--a-soup` / `--b-soup` chains lossless exact soups (`ember-soup 3` text or compact `ESUP v1` binary via `--binary-out`) with zero re-quantization.
- **Persistent C/C++ shared library & Python bindings (Linux & Windows)**: `-DEMBER_BUILD_API=ON` builds `libember_api.so` (Linux) / `ember_api.dll` (Windows MSVC, verified in CI) from `include/ember_c_api.h` with warm CUDA context & arena reuse (`cuda_warmup()`), paired with zero-dependency NumPy+`ctypes` bindings (`python/ember_py/`) and optional `--export-obj` (`--triangulate`) / `--export-stl` exporters.
- **Deterministic parallel CLI (`ember_bool`) & CI**: 1-pass cell-tree execution with `--threads N` (bit-for-bit identical outputs across thread counts), optional `--gpu` acceleration with telemetry, atomic file publishing, and GitHub Actions CI (`.github/workflows/ci.yml`).

---

## Paper Reproducibility Evidence

All exactness checks below were verified against an **independent GMP rational oracle** (`geom=1`, `vol(A ∪ B) + vol(A ∩ B) == vol(A) + vol(B)`, `vol(A \ B) + vol(A ∩ B) == vol(A)`):

| Verification Scope | Measured Result |
| --- | --- |
| **EMBER §5.4 Stress Cases** (`Fig. 23a–e`, `Fig. 24` 10×10 & 20×20 beams, `Fig. 25a/25b` 20 coplanar cubes) | **27 / 27 ops GMP PASS**, `t1 == t2` SHA-256 deterministic |
| **Large-Scale Curved Meshes** (`L1`–`L6`, 1,024–5,120 tris, geodesic spheres & genus-1 tori) | **18 / 18 ops GMP PASS**, up to **13.2×** (1t) / **16.3×** (2t) speedup vs Track G |
| **EMBER Fig. 17 Ablation** (1t, Early-Out / Pure-Int AABB / Multi-Axis / NSI+NNC) | Confirmed qualitative contribution of each §4.5 optimization |
| **Thingi10K `benchmark-cases.json` + Real-CAD Sweep** (10 sampled `benchmark-cases.json` pairs + 25 closed-orientable pairs, externally fetched) | **`benchmark-cases.json` 10 / 10 pairs (30 / 30 ops) GMP PASS** (Pair `#5` at `L=320, D=20`, 0 wrong outputs) + **25 / 25 pairs (75 / 75 general-PWN ops) PASS**, **0 CPU-vs-GPU volume mismatches** (`0.00e+00` on 23/25), **GPU+12T beats 12T CPU on 24/25 pairs** (`auto_leaf_threshold=True`, 64.92% GPU hit) |
| **EMBER §6 Iterated CSG & Multi-Input WNV GPU (`dim = 2..8`)** (5-step `--a-soup` GPU vs 6-mesh `--mesh` GPU; 4-Tori & 6-Tori `unite`/`subtract`/`xor`) | **Exact GMP `vol6_diff=0`**; multi-input GPU **86.3%–91.1% leaf hit**, 6-Tori 6K GPU **790 ms vs 854 ms CPU12** (`|vol_diff| <= 1.4e-14`) |
| **Strong Scaling (EMBER Fig. 18) & 200K Warm-Session Optimization** (`Fig24_20x20` & `Torus_50K`–`200K`, NVIDIA L4 + 12 vCPU / 6 physical cores) | **200K `NNC(n=1)` 2,590 → 1,143 ms (2.27×)**; **200K `PWN(n=0)` 3,030 → 1,483 ms (2.04×, 1.56× faster than 12T CPU)**; CPU strong scaling **`Fig24_20x20` 5.44× (6c) / 5.85× (12t)**, `Torus_100K/200K` **4.39× / 4.38×**; `t1 == t12` SHA-256 bit-identical |
| **Adaptive High-Valence Pole Handling (`--auto-leaf-threshold`)** (256-valence cone × box, `unite`/`intersect`/`subtract`/`xor`) | Strict default fails closed (`exit=5`); `--auto-leaf-threshold` **4/4 ops PASS** on CPU & GPU (`|diff| = 0.00e+00`, IE `1.3e-9` / `3.6e-15`) + Stage-2 / `PlaneStore` watermark report |
| **Unit, CLI, CUDA, API, Windows DLL & Mutation Tests** | **CTest 6/6 (CPU+API)** & **7/7 (CUDA+API)** PASS (0 warnings, Linux GCC + **Windows MSVC `ember_api.dll` + `api_unit`** CI), **24 / 24** mutations detected |

Full tables, timings, and explicit **known limitations** (CPU-side cell-tree build latency, full 200-pair Thingi10K sweep): **[docs/REPRODUCIBILITY.md](docs/REPRODUCIBILITY.md)**.

Reproduce Fig. 23–25 locally in one command:

```bash
python3 scripts/repro_paper_cases.py --bin ./build/ember_bool
```

---

## Quick Start

Requires CMake ≥ 3.16, a C++17 compiler (GCC/Clang), and `libgmp-dev` (used **only** by verification tests).

```bash
# CPU-only build + shared C/Python API (default, zero CUDA dependency)
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON -DEMBER_BUILD_API=ON
cmake --build build -j
ctest --test-dir build --output-on-failure

# Optional CUDA GPU + shared API build (requires CUDA toolkit / nvcc; enforces --fmad=false)
cmake -S . -B build-cuda -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON -DEMBER_BUILD_API=ON -DEMBER_ENABLE_CUDA=ON
cmake --build build-cuda -j
ctest --test-dir build-cuda --output-on-failure
```

Run exact Boolean, Iterated CSG, multi-input WNV, or Python warm-session calls:

```bash
# Pairwise Boolean with triangulated OBJ + binary STL + lossless ESUP v1 binary soup
./build/ember_bool --op unite --a mesh_a.obj --b mesh_b.obj --out step1.esoup --binary-out \
                   --export-obj step1.obj --triangulate --export-stl step1.stl \
                   --threads 4 --assume-nsi --assume-nnc

# Lossless Iterated CSG re-input (zero re-quantization; auto-detects text or ESUP v1 binary)
./build/ember_bool --op subtract --a-soup step1.esoup --b cutter.obj --out step2.esoup --binary-out --threads 4

# Multi-input general WNV (2..8 meshes; supports unite / intersect / subtract / xor; optional --gpu & --auto-leaf-threshold)
./build/ember_bool --op subtract --mesh base.obj --mesh hole1.obj --mesh hole2.obj --out multi.esoup --binary-out --threads 4 --auto-leaf-threshold
```

```python
import ember_py  # PYTHONPATH=python, EMBER_API_LIB=./build-cuda/libember_api.so

with ember_py.Session(use_gpu=True, threads=8) as sess:
    r1 = sess.boolean(verts_a, tris_a, verts_b, tris_b, op="unite", want_esoup=True)
    r2 = sess.boolean_esoup(r1.esoup, verts_c, tris_c, op="subtract", want_esoup=True)
    # r2.verts (N,3) float64, r2.tris (M,3) int32, r2.orig_ids / r2.mesh_ids / r2.attr_ids / r2.flipped
```

---

## Roadmap

- **Completed (CPU Exact Core & §4.5 Optimizations, Tracks A–I)**: Fixed-width integer exact core (`BoundedInt<26..225>`, zero GMP/alloc/exception), general-size cell-tree CLI with §4.5.4 parallel tree-split & deterministic leaf parallelism, 2-stage binary64 FP filters (`-ffp-contract=off`), relaxed deferred arena sizing for high-valence poles (verified up to **256 tris/vertex**), GPU-ready POD buffer interface (`src/ember/gpu_buffers.hpp`), paper stress / Thingi10K / §6 Iterated CSG verification, and client-side WebAssembly demo (`demo/`).
- **Completed (Optional CUDA GPU Backend & Exact Verification, Stages 2–3)**: Independent `src/ember_cuda/` backend (`-DEMBER_ENABLE_CUDA=ON`, `--fmad=false`) with exact multi-limb `DevInt<N>`, iterative GPU BSP + Manhattan tracing, exact coplanar-disjoint / containment handling (**99.5%–100% GPU leaf hit rate**), atomic per-leaf CPU fallback, CLI `--gpu`, CTest `cuda_unit`, and 100% exact GMP rational verification up to 200K triangles on NVIDIA L4 (`sm_89`).
- **Completed (Iterated CSG CLI, Binary I/O, Multi-Input WNV, Persistent C/Python API & CI)**: Exact soup CLI re-input (`--a-soup` / `--b-soup`), compact lossless `ESUP v1` binary soup (`--binary-out`), `--triangulate` OBJ & binary `--export-stl`, general multi-input WNV (`dim = 2..8`, `--mesh`, `--op xor`) with exact face-attribute provenance, persistent `libember_api.so` (`include/ember_c_api.h`) + `python/ember_py` warm CUDA sessions, and GitHub Actions CI (`.github/workflows/ci.yml`).
- **Completed (Stage 4 — Multi-Input GPU WNV, Host-Side Acceleration, Expanded Thingi10K Sweep, Adaptive Pole Escalation & Demo/CI Upgrade)**: Multi-input WNV (`dim = 2..8`) CUDA backend (`cuda_run_multi_leaf_batch`), parallel triangle plane-build / GPU batch packing / mesh extraction & `EmberSession` arena reuse (**200K warm-session 2.27× faster**, **1.56× faster than 12T CPU** in general PWN), 1T–12T Fig. 18 strong scaling (**4.38×**), **25/25 closed-orientable Thingi10K real-CAD pairs (75/75 ops, 0 mismatches)**, opt-in `--auto-leaf-threshold` + Stage-2 / `PlaneStore` watermark telemetry, interactive WASM demo upgrade (`A ⊕ B` XOR, lossless "Bake Result → A" Iterated CSG, 3-Mesh WNV), and Windows MSVC `ember_api.dll` + `api_unit` CI.
- **Future Exploration**: Moving cell-tree spatial subdivision itself onto GPU/SIMD to further shrink the remaining ~560 ms CPU tree-build stage on 200K meshes, and a full 200-pair Thingi10K sweep.

---

## Documentation

- [Paper Reproducibility Evidence & Limitations](docs/REPRODUCIBILITY.md)
- [CLI Options, Exit Codes & Exact Soup Format](docs/CLI.md)
- [Local Paper Stress Reproduction Script](scripts/repro_paper_cases.py)
- [Interactive WebAssembly Demo (`demo/`)](demo/index.html) — build locally with `bash demo/build_wasm.sh`
- [License (MIT)](LICENSE)
