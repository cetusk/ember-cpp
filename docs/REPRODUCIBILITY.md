# Paper Reproducibility Evidence

This document records the empirical verification of `ember-cpp` against the reference papers:

- P. Trettner, J. Nehring-Wirxel, and L. Kobbelt, *"EMBER: Exact Mesh Booleans via Efficient & Robust Local Arrangements"*, ACM Trans. Graph. 41(4), Article 39, July 2022.
- J. Nehring-Wirxel, P. Trettner, and L. Kobbelt, *"Fast Exact Booleans for Iterated CSG using Octree-Embedded BSPs"*, CAD 135, 2021.

> **Policy**: Measured facts, mathematical invariants, and unverified/unimplemented gaps are explicitly separated. No external datasets (Thingi10K meshes) or paper PDFs are bundled in this repository.

---

## 1. Independent Exactness Verification Summary

All test outputs below were verified with an **independent GMP rational oracle** (reconstructing exact homogeneous vertices from the `ember-soup 3` plane representation and checking closed-surface geometry `geom=1` and exact rational inclusion–exclusion identities `vol(A ∪ B) + vol(A ∩ B) == vol(A) + vol(B)` and `vol(A \ B) + vol(A ∩ B) == vol(A)`).

| Suite | Cases / Ops | Exactness Result | Determinism |
| --- | --- | --- | --- |
| **Core & Tool CTest Suite** | 5/5 CTest targets (43 unit + 37 CLI sentinels, `a0_gmp_differential`) | **100% PASS** (0 compiler warnings, Release+Ninja) | Deterministic |
| **Mutation Suite** | Track A (`M1`–`M17`) + Track B (`B1`–`B7`) | **24 / 24 mutations detected** | — |
| **EMBER §5.4 Stress Suite** (`Fig. 23a–e`, `Fig. 24` 10×10 & 20×20 beams, `Fig. 25a/25b` 20 coplanar cubes) | 9 cases × 3 ops = **27 / 27 ops** | **27 / 27 GMP PASS** (`geom=1, U+I==A+B:1, S+I==A:1`) | `t1 == t2` SHA-256 identical |
| **Large-Scale Curved Suite** (`L1`–`L6`: 1,024–5,120 tris, geodesic spheres, genus-1 tori, UV pole) | 6 cases × 3 ops = **18 / 18 ops** | **18 / 18 GMP PASS** | `t1 == t2 == NSI+NNC` SHA-256 identical |
| **Thingi10K `benchmark-cases.json`** (10 real pairs, 3,026–18,886 tris, externally fetched for testing only) | 5 pairs all-3-ops (**15 / 15 ops**), 4 larger pairs (`intersect`/`subtract`) | **15 / 15 GMP PASS** (0 silent errors; high-valence >55-fan CAD poles fail-closed with `exit=capacity`) | `default == NSI+NNC` SHA-256 identical |
| **EMBER §6 Iterated CSG** (core `cell_execute`, 5 sequential overlapping slanted prism cuts, zero re-quantization) | 5 chained exact plane-based cuts | **Exact rational volume diff `0/1`** vs direct `M0 \ (C1 ∪ … ∪ C5)` (`46.0 ms`) | Exact |

---

## 2. EMBER §5.4 Stress Benchmarks & Large-Scale Performance

Measured on Linux x86_64 (`AMD EPYC 7B12`, **1 physical core / 2 SMT threads**, `Ubuntu 24.04.1`, `g++ 13.3.0 -O3 -DNDEBUG`).

| Case (Triangles, Config) | Ops | Track G (1t) | Track H Default (1t / 2t) | Track H `--assume-nsi --assume-nnc` (1t / 2t) | Peak RSS | Independent GMP |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `L1` Geodesic 512×512 (1,024) | U / I / S | 830–843 ms | 150–208 / 146–183 ms | 135–147 / **92.5–139.7 ms** | 20.3 MiB | 3/3 PASS |
| `L2` Torus×Sphere (1,536) | U / I / S | 2,410–2,430 ms | 415–522 / 318–418 ms | 411–434 / **307.9–353.1 ms** | 22.1 MiB | 3/3 PASS |
| `L3` Geodesic 2048×512 (2,560) | U / I / S | 2,770–2,860 ms | 586–974 / 551–685 ms | 587–741 / **473.8–681.7 ms** | 27.9 MiB | 3/3 PASS |
| `L4` Geodesic 2048×2048 (4,096) | U / I / S | 3,350–3,920 ms | 502–666 / 437–564 ms | 422–481 / **375.1–437.9 ms** | 42.2 MiB | 3/3 PASS |
| `L5` Intersecting 2 Tori (5,120) | U / I / S | 5,610–6,583 ms | 488–1,312 / 419–1,424 ms | 476–909 / **395.0–885.3 ms** | 50.9 MiB | 3/3 PASS |
| `L6` UV Sphere×Sphere (1,472, `L=32`) | U / I / S | 2,230–3,100 ms | 178–255 / 154–206 ms | 172–180 / **149.6–156.3 ms** | 21.6 MiB | 3/3 PASS |
| **Fig. 23a–e** Coplanar / Edge / Vertex (24) | 15 ops | 17–28 ms | 10.0–16.3 / 9.4–14.3 ms | 9.9–16.0 / **10.4–14.0 ms** | 4.6–4.9 MiB | 15/15 PASS |
| **Fig. 24** 10×10 Beams (240 → 100 cubes) | U / I / S | 2,969–3,790 ms | 1,136–1,309 / 847–1,275 ms | 1,139–1,575 / **844–852 ms** | 18.8 MiB | 3/3 PASS |
| **Fig. 24** 20×20 Beams (480 → 400 cubes) | U / I / S | 12,875–12,886 ms | 4,516–5,314 / 3,292–3,913 ms | 4,498–5,443 / **3,332–4,439 ms** | 20.8 MiB | 3/3 PASS |
| **Fig. 25a** 20 Coplanar AA Cubes (240, `L=48`) | U / I / S | 8,151–9,081 ms | 3,306–4,254 / **2,503–2,531 ms** | *(non-NSI input)* | 19.0 MiB | 3/3 PASS |
| **Fig. 25b** 20 Coplanar Rot Cubes (240, `L=48`) | U / I / S | 29,143–29,654 ms | 9,365–9,768 / **6,560–8,002 ms** | *(non-NSI input)* | 19.5 MiB | 3/3 PASS |

> Note: `Fig. 25a` and `Fig. 25b` contain 10 overlapping cubes inside mesh A and 10 inside mesh B (self-intersecting inputs). They are intentionally tested only in default general-PWN mode (never `--assume-nsi`).

---

## 3. EMBER Fig. 17-Style Ablation Study (1 Thread, ms)

| Case | Track G | **H All (Default)** | No Early-Out | No AABB | No Multi-Axis | No Same-Side | **H + NSI/NNC** | Speedup (H / HN) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `L1_1024` Unite | 843.4 | **142.0** | 159.3 | 230.1 | 298.1 | 149.6 | **103.0** | **5.94× / 8.19×** |
| `L1_1024` Intersect | 856.7 | **104.8** | 157.6 | 157.8 | 162.5 | 108.7 | **93.0** | **8.17× / 9.22×** |
| `L5_5120` Unite | 6,582.7 | **1,318.9** | 1,316.8 | 1,972.6 | 2,100.3 | 1,355.1 | **868.6** | **4.99× / 7.58×** |
| `L5_5120` Intersect | 6,424.9 | **488.1** | 1,313.7 | 646.7 | 698.8 | 505.1 | **484.1** | **13.16× / 13.27×** |
| `F24_10x10` Unite | 3,675.4 | 1,383.0 | 1,148.9 | 1,558.1 | 1,071.9 | 1,167.1 | **1,141.2** | **2.66× / 3.22×** |
| `F25a_20cubes` Unite | 9,080.6 | **3,307.5** | 3,293.8 | 5,151.3 | 3,234.0 | 3,355.7 | *(non-NSI)* | **2.75× / —** |

---

## 4. Thingi10K Real-Mesh Sample (`benchmark-cases.json`)

Using exact `id_a`, `id_b`, `transform_a`, and `transform_b` entries from EMBER's supplemental `benchmark-cases.json` against externally fetched Thingi10K meshes (2 SMT threads):

| Pair # | Thingi10K IDs | Input Tris | Config (`L`, `D`) | Result (U / I / S) | Time (2t, NSI+NNC) | Output Polygons (U / I / S) | Peak RSS | GMP Check |
| ---: | --- | ---: | --- | --- | ---: | --- | ---: | --- |
| `#19` | `132421 × 1075456` | 5,118 | **Default `L=25`**, `D=18` | **3/3 PASS** | 0.65–0.87 s | 15,289 / 2,489 / 11,805 | 51.5 MiB | **PASS** |
| `#11` | `94140 × 70831` | 9,776 | **Default `L=25`**, `D=18` | **3/3 PASS** | 0.88–1.66 s | 37,646 / 1,998 / 25,727 | 93.6 MiB | **PASS** |
| `#15` | `113866 × 462514` | 3,026 | `L=48, D=20` | **3/3 PASS** | 2.34–2.82 s | 12,098 / 4,978 / 9,152 | 34.4 MiB | **PASS** |
| `#12` | `240294 × 1207664` | 5,688 | `L=48, D=20` | **3/3 PASS** | 2.14–2.70 s | 14,022 / 4,386 / 8,421 | 56.6 MiB | **PASS** |
| `#24` | `611676 × 110203` | 6,302 | `L=48, D=20` | **3/3 PASS** | 0.21–0.48 s | 15,979 / 121 / 7,680 | 65.1 MiB | **PASS** |
| `#21`, `#1`, `#22`, `#5`, `#6` | 4.6K–18.9K tris | 4,582–18,886 | `L=48, D=20` | I/S pass on 4 pairs; U hits high-valence pole (`57–67` tris/vtx) → `exit=capacity` | 0.60–9.21 s | up to 37,879 | 121–165 MiB | Fail-closed (0 wrong outputs) |

---

## 5. Reproduce Locally in One Command

After building `ember_bool` in Release mode, run the bundled self-contained reproduction script (Python 3 standard library only; generates Fig. 23a–e, Fig. 24 10×10, and Fig. 25a synthetically on the fly):

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
python3 scripts/repro_paper_cases.py --bin ./build/ember_bool
```

---

## 6. Explicit Scope & Known Limitations (Not Yet Reproduced)

1. **Absolute throughput vs. paper (i9-9900K, 8c/16t, ~1.6 ms geometric mean on Thingi10K)**: `ember-cpp` reproduces the exactness and §4.5 algorithmic mechanisms, but currently runs slower per face due to (a) 1-core/2-SMT measurement hardware, (b) serial subdivision (`whole_build_leaves` is not yet work-stealing parallel per §4.5.4), and (c) absence of compile-time reduced-width axis-aligned arithmetic specializations (§4.5.5).
2. **High-valence CAD vertex poles (> ~55 triangles meeting at one vertex)**: The fixed-capacity `BooleanArena` (`src/ember_tool/arena.hpp`) enforces a worst-case quadratic BSP node bound, causing cells with > ~55 inseparable pole triangles to fail closed (`exit=capacity`).
3. **CLI exact soup re-input (§6 Iterated CSG)**: Lossless plane-based iterated CSG is verified at the C++ core level (`ember::cell_execute`), while `--a-soup` / `--b-soup` CLI flags for reading `ember-soup 3` directly are not yet wired.
4. **Multi-input general WNV (`dim > 2`) and attribute transfer (Fig. 20–21)**: Currently scoped to binary Booleans (`dim = 2`).
5. **Physical multi-core scaling (Fig. 18)**: Not yet measured on a dedicated 8+ physical core Linux host.
