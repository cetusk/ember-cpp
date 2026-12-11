# ember-cpp

[English](README.md) | [日本語](README.ja.md)

A clean-room C++17 implementation of **EMBER** (*Exact Mesh Booleans via Efficient & Robust Local Arrangements*, Trettner et al., ACM Trans. Graph. 41(4), 2022).

> **Interactive WebAssembly Demo**: Run exact mesh Booleans directly in your browser (drag/rotate random convex polyhedra & coplanar stress presets, zero server) — **[Live Demo](https://cetusk.github.io/ember-cpp/)** (auto-built from `src/` via [`demo/`](demo/) & GitHub Pages).

---

## Key Properties

- **Exact fixed-width integer core (`src/ember/*.hpp`)**: 26-bit quantized coordinates and fixed-width homogeneous arithmetic (`BoundedInt<26..225>`). Zero dynamic allocation, zero exceptions, zero threads, zero CUDA dependency, and **zero GMP dependency** in production code.
- **EMBER §4.5 optimizations (Tracks H & I)**: Always-exact subdivision early-out (§4.5.2), pure-integer conservative `FaceAabb` culling + straddler AABB tightening (§4.5.5), 2-stage IEEE-754 binary64 FP filters (`-ffp-contract=off`) with exact integer fallback, single-pass BSP leaf splitting & pre-enumerated vertices, §4.5.4 parallel frontier tree-split (`whole_build_frontier` / `subtree_build_leaves`, bit-identical to serial DFS), relaxed deferred arena sizing for high-valence poles (up to 128+ triangles/vertex), plus opt-in `--assume-nsi` / `--assume-nnc` (§4.5.1).
- **Optional CUDA GPU backend (`src/ember_cuda/`, `-DEMBER_ENABLE_CUDA=ON`)**: Non-recursive exact GPU leaf engine consuming POD `GpuLeafBatchView` (`src/ember/gpu_buffers.hpp`) with `nvcc --fmad=false` FP filters, exact `__umul64hi` multi-limb `DevInt<N>`, exact coplanar-disjoint / containment handling, and atomic per-leaf CPU fallback — achieving up to **99.78% GPU leaf hit rate** on 200K-triangle meshes and **100% GPU hit rate** on identical coplanar stress meshes with **zero accuracy loss** (`vol6_diff=0`).
- **Multi-input general WNV (`dim = 2..8`) & Iterated CSG**: `src/ember/multi_boolean.hpp` supports up to 8 simultaneous input meshes (`--mesh` ×2..8, `--op unite|intersect|subtract|xor`, `custom_mask`) with exact face-attribute provenance (`orig_face_id`, `mesh_id`, `flipped`). CLI `--a-soup` / `--b-soup` chains lossless exact soups (`ember-soup 3` text or compact `ESUP v1` binary via `--binary-out`) with zero re-quantization.
- **Persistent C/C++ shared library & Python bindings**: `-DEMBER_BUILD_API=ON` builds `libember_api.so` (`include/ember_c_api.h`) with warm CUDA context reuse (`cuda_warmup()`), paired with zero-dependency NumPy+`ctypes` bindings (`python/ember_py/`) and optional `--export-obj` (`--triangulate`) / `--export-stl` exporters.
- **Deterministic parallel CLI (`ember_bool`) & CI**: 1-pass cell-tree execution with `--threads N` (bit-for-bit identical outputs across thread counts), optional `--gpu` acceleration with telemetry, atomic file publishing, and GitHub Actions CI (`.github/workflows/ci.yml`).

---

## Paper Reproducibility Evidence

All exactness checks below were verified against an **independent GMP rational oracle** (`geom=1`, `vol(A ∪ B) + vol(A ∩ B) == vol(A) + vol(B)`, `vol(A \ B) + vol(A ∩ B) == vol(A)`):

| Verification Scope | Measured Result |
| --- | --- |
| **EMBER §5.4 Stress Cases** (`Fig. 23a–e`, `Fig. 24` 10×10 & 20×20 beams, `Fig. 25a/25b` 20 coplanar cubes) | **27 / 27 ops GMP PASS**, `t1 == t2` SHA-256 deterministic |
| **Large-Scale Curved Meshes** (`L1`–`L6`, 1,024–5,120 tris, geodesic spheres & genus-1 tori) | **18 / 18 ops GMP PASS**, up to **13.2×** (1t) / **16.3×** (2t) speedup vs Track G |
| **EMBER Fig. 17 Ablation** (1t, Early-Out / Pure-Int AABB / Multi-Axis / NSI+NNC) | Confirmed qualitative contribution of each §4.5 optimization |
| **Thingi10K `benchmark-cases.json` Sample** (10 real CAD pairs, 3K–19K tris, externally fetched) | **5 pairs (15/15 ops) GMP PASS**; 0 wrong outputs (high-valence >55-fan poles fail-closed with `exit=capacity`) |
| **EMBER §6 Iterated CSG (Core & CLI GPU)** (5-step `--a-soup` + `--binary-out` + `--gpu` vs 6-mesh `--mesh subtract`) | **Exact GMP `vol6_diff=0`** (core `46.0 ms`; CLI 5-step GPU vs 6-mesh multi-input identical volume; Python 4-step `boolean_esoup` exact) |
| **Track I Large-Scale CPU & High-Valence Poles** (50K–200K tris + poles up to **256 tris/vertex**, 12 vCPU) | **100K tris in 0.49 s (warm API, 12t)** / 2.14–2.78 s (cold CLI); `V64` / `V128` / **`V256`** poles PASS on CPU & GPU (`vol6_diff=0`) |
| **Optional CUDA GPU Backend (`--gpu` & Warm `ember_py`, NVIDIA L4 `sm_89`)** (coplanar + 10K–200K tris, `--fmad=false`) | **100% GPU hit** on identical coplanar & V64/V128 apex; **99.52%–99.78% GPU hit** on 50K–200K tori (**kernel 19–30 ms**, `vol6_diff=0`); warm API **2.93×–3.89×** vs 1t CPU (matching/beating 12t CPU at 50K) |
| **Unit, CLI, CUDA, API & Mutation Tests** | **CTest 6/6 (CPU+API)** & **7/7 (CUDA+API)** PASS (0 warnings, 46 unit + 39 CLI + 16 CUDA + C API tests), **24 / 24** mutations detected |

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

# Multi-input general WNV (2..8 meshes; supports unite / intersect / subtract / xor)
./build/ember_bool --op subtract --mesh base.obj --mesh hole1.obj --mesh hole2.obj --out multi.esoup --binary-out --threads 4
```

```python
import ember_py  # PYTHONPATH=python, EMBER_API_LIB=./build-cuda/libember_api.so

with ember_py.Session(threads=8, use_gpu=True) as sess:
    r1 = sess.boolean_mesh("unite", verts_a, tris_a, verts_b, tris_b, want_esoup=True, want_mesh=True)
    r2 = sess.boolean_esoup("subtract", r1.esoup, verts_c, tris_c, want_mesh=True)
    # r2.vertices (N,3) float64, r2.triangles (M,3) int32, r2.orig_face_id / r2.mesh_id / r2.flipped
```

---

## Roadmap

- **Completed (CPU Exact Core & §4.5 Optimizations, Tracks A–I)**: Fixed-width integer exact core (`BoundedInt<26..225>`, zero GMP/alloc/exception), general-size cell-tree CLI with §4.5.4 parallel tree-split & deterministic leaf parallelism, 2-stage binary64 FP filters (`-ffp-contract=off`), relaxed deferred arena sizing for high-valence poles (verified up to **256 tris/vertex**), GPU-ready POD buffer interface (`src/ember/gpu_buffers.hpp`), paper stress / Thingi10K / §6 Iterated CSG verification, and client-side WebAssembly demo (`demo/`).
- **Completed (Optional CUDA GPU Backend & Exact Verification, Stages 2–3)**: Independent `src/ember_cuda/` backend (`-DEMBER_ENABLE_CUDA=ON`, `--fmad=false`) with exact multi-limb `DevInt<N>`, iterative GPU BSP + Manhattan tracing, exact coplanar-disjoint / containment handling (**99.5%–100% GPU leaf hit rate**), atomic per-leaf CPU fallback, CLI `--gpu`, CTest `cuda_unit`, and 100% exact GMP rational verification up to 200K triangles on NVIDIA L4 (`sm_89`).
- **Completed (Iterated CSG CLI, Binary I/O, Multi-Input WNV, Persistent C/Python API & CI)**: Exact soup CLI re-input (`--a-soup` / `--b-soup`), compact lossless `ESUP v1` binary soup (`--binary-out`), `--triangulate` OBJ & binary `--export-stl`, general multi-input WNV (`dim = 2..8`, `--mesh`, `--op xor`) with exact face-attribute provenance, persistent `libember_api.so` (`include/ember_c_api.h`) + `python/ember_py` warm CUDA sessions, and GitHub Actions CI (`.github/workflows/ci.yml`).
- **Future Exploration**: Moving cell-tree spatial subdivision itself onto GPU/SIMD to further shrink the remaining ~400 ms CPU tree-build stage on 100K–200K meshes, and a full 200-pair Thingi10K sweep.

---

## Documentation

- [Paper Reproducibility Evidence & Limitations](docs/REPRODUCIBILITY.md)
- [CLI Options, Exit Codes & Exact Soup Format](docs/CLI.md)
- [Local Paper Stress Reproduction Script](scripts/repro_paper_cases.py)
- [Interactive WebAssembly Demo (`demo/`)](demo/index.html) — build locally with `bash demo/build_wasm.sh`
- [License (MIT)](LICENSE)
