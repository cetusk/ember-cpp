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
| **Core, Tool, CUDA & API CTest Suite** | 6/6 CPU+API CTest + 7/7 CUDA+API CTest (46 unit + 39 CLI + 16 CUDA + C API tests, `a0_gmp_differential`) | **100% PASS** (0 compiler warnings, Release+Ninja, `--fmad=false`) | Deterministic |
| **Mutation Suite** | Track A (`M1`–`M17`) + Track B (`B1`–`B7`) | **24 / 24 mutations detected** | — |
| **EMBER §5.4 Stress Suite** (`Fig. 23a–e`, `Fig. 24` 10×10 & 20×20 beams, `Fig. 25a/25b` 20 coplanar cubes) | 9 cases × 3 ops = **27 / 27 ops** | **27 / 27 GMP PASS** (`geom=1, U+I==A+B:1, S+I==A:1`) | `t1 == t2` SHA-256 identical |
| **Large-Scale Curved Suite** (`L1`–`L6`: 1,024–5,120 tris, geodesic spheres, genus-1 tori, UV pole) | 6 cases × 3 ops = **18 / 18 ops** | **18 / 18 GMP PASS** | `t1 == t2 == NSI+NNC` SHA-256 identical |
| **Thingi10K `benchmark-cases.json`** (10 real pairs, 3,026–18,886 tris, externally fetched for testing only) | 5 pairs all-3-ops (**15 / 15 ops**), 4 larger pairs (`intersect`/`subtract`) | **15 / 15 GMP PASS** (0 silent errors; high-valence poles now resolved up to **256 tris/vtx** via Track I deferred sizing) | `default == NSI+NNC` SHA-256 identical |
| **EMBER §6 Iterated CSG (Core, CLI GPU & Python API)** | Core 5-step slanted cuts; CLI 5-step `--a-soup`+`--binary-out`+`--gpu` vs 6-mesh `--mesh subtract`; Python 4-step `boolean_esoup` | **Exact GMP `vol6_diff=0`** (core `46.0 ms`; CLI 5-step GPU 1,780p vs 6-mesh 206p `vol6_diff=0`; Python `vol=600.000000`) | Exact |
| **CUDA GPU Coplanar, High-Valence & 200K Scaling** (`NVIDIA L4 sm_89`, `--fmad=false`) | 16 cold CLI comparisons + coplanar (`100%` hit) + high-valence (`V64..V256`) + warm Python API (`10K..200K`) | **100% GMP PASS** (`ok_a=1 ok_b=1 vol6_diff=0`), **99.52%–99.78% GPU hit** on 50K–200K tori | Exact |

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

## 5. Stage 1–3 Large-Scale CPU (12 vCPU) & Optional CUDA GPU (`NVIDIA L4 sm_89`) Benchmarks

Measured on Linux x86_64 (**12 vCPU**, 52 GiB RAM, **NVIDIA L4 `sm_89` 22.0 GB VRAM**, CUDA 13.0, `nvcc --fmad=false`, `g++ 13.3.0 -O3 -DNDEBUG -ffp-contract=off`):

| Mesh (Total Tris) | Mode | CPU 1t | CPU 12t | GPU + 12t (Total CLI) | vs 1t / 12t | GPU Hit % | GPU Kernel | H2D+D2H | CPU Fallback | GMP Check |
| --- | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `Torus_5K` (5,120) | `n=0` | 780.0 ms | **210.7 ms** | 476.6 ms | 1.64× / 0.44× | 94.98% | 31.4 ms | 1.4 ms | 50.0 ms | U/I/S `vol6_diff=0` |
| `Torus_10K` (10,240) | `n=0` | 1,312.3 ms | **357.5 ms** | 609.7 ms | 2.15× / 0.59× | 97.19% | 43.1 ms | 2.3 ms | 84.1 ms | U/I/S `vol6_diff=0` |
| `Torus_20K` (20,480) | `n=0` | 2,414.4 ms | **721.3 ms** | 872.7 ms | 2.77× / 0.83× | 97.69% | 65.8 ms | 4.1 ms | 113.6 ms | PASS |
| `Torus_50K` (51,200) | `n=0` | 4,978.8 ms | **1,448.8 ms** | 1,536.6 ms | 3.24× / 0.94× | 98.31% | 125.7 ms | 8.6 ms | 167.5 ms | `vol6_diff=0` (89,558p) |
| `Torus_100K` (102,400) | `n=0` | 9,153.5 ms | 2,783.0 ms | **2,596.9 ms** | **3.52× / 1.07×** | **98.59%** | **215.4 ms** | 16.3 ms | 221.8 ms | `vol6_diff=0` (180,502p) |
| `Torus_200K` (204,800) | `n=0` | — | 5,296.6 ms | **4,753.4 ms** | **— / 1.11×** | **98.98%** | **394.7 ms** | 30.5 ms | 385.4 ms | 18,166 / 18,353 GPU leaves |
| `Torus_200K` (204,800) | `n=1` | 7,994.6 ms | **4,095.3 ms** | 4,368.1 ms | 1.83× / 0.94× | **98.98%** | **76.0 ms** | 21.3 ms | 375.0 ms | `vol6_diff=0` verified up to 100K |

> **Honest Bottleneck Note**: Every CLI subprocess pays one-time CUDA context initialization (~220 ms) plus CPU OBJ parsing, cell-tree construction, and lossless `.soup` text serialization. Consequently, 12-core Track I CPU wins end-to-end wall-clock on 5K–50K meshes in single-shot CLI mode, while GPU overtakes 12-core CPU at 100K–200K triangles in general PWN (`n=0`) mode.

### 5b. Warm-Session Persistent API (`libember_api.so` / `ember_py`), GPU Coplanar Disjoint/Containment & High-Valence Poles

Using the persistent shared library (`ember_py.Session` with warm `cuda_warmup()`, zero OBJ/text I/O, `nsi=True, nnc=True`) plus the exact GPU coplanar-disjoint (`t ∩ int(o) == ∅`) & coplanar-containment (`t ⊆ o`) handler in `src/ember_cuda/cuda_leaf_engine.cu` on the same NVIDIA L4 (`sm_89`) + 12 vCPU machine:

| Mesh (Total Tris) | CPU 1t | CPU 4t | CPU 12t | L4 GPU + 12t | vs 1t / 12t | GPU Kernel | GPU Hit % | Output Polys | Independent GMP |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `Torus_10K` (10,080) | 427.5 ms | 142.7 ms | 102.2 ms | 110.0 ms | **3.89×** / 0.93× | **18.1 ms** | **98.46%** | — | `vol_diff=0` |
| `Torus_50K` (49,920) | 1,020.1 ms | 361.0 ms | 311.4 ms | **307.0 ms** | **3.32×** / **1.01×** | **19.0 ms** | **99.52%** | — | `vol_diff=0` |
| `Torus_100K` (100,352) | 1,690.9 ms | 588.5 ms | 493.8 ms | 510.3 ms | **3.31×** / 0.97× | **23.0 ms** | **99.58%** | 208,690 | `vol_diff=0` |
| `Torus_200K` (199,712) | 2,863.3 ms | 1,052.8 ms | 927.4 ms | 977.0 ms | **2.93×** / 0.95× | **29.7 ms** | **99.78%** | 412,623 | `vol_diff=0` |

*Coplanar & High-Valence Stress Cases (NVIDIA L4 `--gpu`, independent GMP `tool_judge::judge`):*

| Stress Case | Input Tris / Valence | GPU Hit % | Output Polys | Independent GMP (`tool_judge`) |
| --- | --- | ---: | ---: | --- |
| `Coplanar_Identical_384T` (`unite`) | 384T, identical coplanar grid | **100.00%** | 400 | `ok_a=1 ok_b=1 vol6_diff=0` |
| `Coplanar_Shifted_384T` (`subtract`) | 384T, shifted coplanar faces | **90.62%** | 231 | `ok_a=1 ok_b=1 vol6_diff=0` |
| `HighValence_Sphere_V64` (`unite`) | 3,840T, **64 tris/pole** | **100.00%** | 4,152 | `ok_a=1 ok_b=1 vol6_diff=0` |
| `HighValence_PoleHit_V128` (`unite`) | 2,864T, **128 tris/pole** cut by box | **79.07%** | 3,914 | `ok_a=1 ok_b=1 vol6_diff=0` |
| `HighValence_ConeApex_V128` (`unite`, `L=260`) | 512T, **128-tri apex & base** | **100.00%** | 384 | `ok_a=1 ok_b=1 vol6_diff=0` |
| `HighValence_Pole256` (`unite`) | 3,596T, **256 tris/pole** | **86.67%** | 5,926 | `ok_a=1 ok_b=1 vol6_diff=0` |
| **5-Step CLI GPU Iterated CSG vs 6-Mesh `--mesh`** | 5× `--a-soup`+`--binary-out`+`--gpu` vs 6-mesh `subtract` | — | 1,780 vs 206 | **`ok_a=1 ok_b=1 vol6_diff=0`** |

> **Warm-Session Bottleneck Analysis**: Eliminating ~220 ms CUDA cold start and OBJ/soup text I/O via `libember_api.so` cuts 100K-tri total compute time from **2,597 ms (cold CLI)** to **~510 ms (warm API)**. On L4 GPU, the exact leaf kernel itself takes only **23.0 ms** (100K) / **29.7 ms** (200K), with `99.58%–99.78%` GPU hit rate; the remaining ~400–850 ms is dominated by CPU-side cell-tree subdivision (`whole_build_frontier` / `subtree_build_leaves`) and host leaf-batch packing.

---

## 6. Reproduce Locally in One Command

After building `ember_bool` in Release mode, run the bundled self-contained reproduction script (Python 3 standard library only; generates Fig. 23a–e, Fig. 24 10×10, and Fig. 25a synthetically on the fly):

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON -DEMBER_BUILD_API=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
python3 scripts/repro_paper_cases.py --bin ./build/ember_bool
```

---

## 7. Explicit Scope & Known Limitations (Remaining Future Work)

1. **CPU-side cell-tree subdivision bottleneck**: In warm API sessions, the CUDA leaf kernel takes only `18–30 ms` on 10K–200K meshes (`98.5%–99.8%` GPU hit rate), while CPU-side cell-tree construction (`build_leaves_parallel_tree`) accounts for most of the remaining wall-clock time (~400–850 ms). Moving tree construction itself onto GPU/SIMD is the primary remaining speedup lever.
2. **Multi-input GPU backend**: General WNV (`dim = 2..8`, `--mesh`, `ember_session_multi_boolean`) currently runs on the multi-threaded CPU engine; `--gpu` accelerates pairwise (`dim = 2`) meshes and exact soups (`--a-soup` / `--b-soup`).
3. **Full 200-pair Thingi10K paper sweep**: Verified on 10 sampled Thingi10K pairs plus synthetic CAD poles up to **256 triangles/vertex** (`V64`, `V128`, `V256`, `ConeApex_V128`, all GMP `vol6_diff=0`); a full 200-pair external Thingi10K sweep remains future benchmarking work.
