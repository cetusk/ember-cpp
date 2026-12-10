# ember-cpp

[English](README.md) | [日本語](README.ja.md)

A clean-room C++17 implementation of **EMBER** (*Exact Mesh Booleans via Efficient & Robust Local Arrangements*, Trettner et al., ACM Trans. Graph. 41(4), 2022).

> **Interactive WebAssembly Demo**: Run exact mesh Booleans directly in your browser (drag/rotate random convex polyhedra & coplanar stress presets, zero server) — **[Live Demo](https://cetusk.github.io/ember-cpp/)** (auto-built from `src/` via [`demo/`](demo/) & GitHub Pages).

---

## Key Properties

- **Exact fixed-width integer core (`src/ember/*.hpp`)**: 26-bit quantized coordinates and fixed-width homogeneous arithmetic (`BoundedInt<26..225>`). Zero dynamic allocation, zero exceptions, zero threads, and **zero GMP dependency** in production code.
- **EMBER §4.5 optimizations (Track H)**: Always-exact subdivision early-out (§4.5.2), pure-integer conservative `FaceAabb` culling (§4.5.5, zero floating-point), exact same-side trace pruning, multi-order axis-path search, single-pass `BoundedInt::mul`, plus opt-in `--assume-nsi` / `--assume-nnc` (§4.5.1).
- **Deterministic leaf-parallel CLI (`ember_bool`)**: 1-pass cell-tree execution with `--threads N` producing bit-for-bit identical `ember-soup 3` outputs across thread counts, atomic file publishing, and optional `--export-obj`.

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
| **Unit, CLI & Mutation Tests** | **CTest 5/5 PASS** (0 warnings, 43 unit + 37 CLI sentinels), **24 / 24** mutations detected |

Full tables, timings, and explicit **known limitations** (single-core SMT vs paper 8c/16t throughput, high-valence pole arena cap, CLI soup re-input): **[docs/REPRODUCIBILITY.md](docs/REPRODUCIBILITY.md)**.

Reproduce Fig. 23–25 locally in one command:

```bash
python3 scripts/repro_paper_cases.py --bin ./build/ember_bool
```

---

## Quick Start

Requires CMake ≥ 3.16, a C++17 compiler (GCC/Clang), and `libgmp-dev` (used **only** by verification tests).

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Run an exact Boolean operation:

```bash
./build/ember_bool --op unite --a mesh_a.obj --b mesh_b.obj --out result.soup \
                   --export-obj result.obj --threads 4 --assume-nsi --assume-nnc
```

---

## Roadmap

- **Completed (CPU Exact Core & CLI, Tracks A–H)**: Fixed-width integer exact core (`BoundedInt<26..225>`, zero GMP/alloc/exception), general-size cell-tree CLI with deterministic leaf parallelism, EMBER §4.5 optimizations, paper stress / Thingi10K / §6 core Iterated CSG verification, and client-side WebAssembly demo (`demo/`).
- **Next (CPU Completeness, Track I)**: Relax worst-case arena sizing for high-valence CAD poles (`>55` triangles/vertex), expose exact `ember-soup 3` CLI re-input (`--a-soup` / `--b-soup`) for iterated CSG, add §4.5.4 parallel tree-split & §4.5.5 axis-aligned reduced-width paths, and measure multi-core scaling (4–16 physical cores, EMBER Fig. 18).
- **Future (GPU Exploration)**: Evaluate GPU acceleration only after CPU parity is complete, verifying exact equivalence against the CPU engine as the reference oracle.

---

## Documentation

- [Paper Reproducibility Evidence & Limitations](docs/REPRODUCIBILITY.md)
- [CLI Options, Exit Codes & Exact Soup Format](docs/CLI.md)
- [Local Paper Stress Reproduction Script](scripts/repro_paper_cases.py)
- [Interactive WebAssembly Demo (`demo/`)](demo/index.html) — build locally with `bash demo/build_wasm.sh`
- [License (MIT)](LICENSE)
