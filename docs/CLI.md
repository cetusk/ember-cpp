# `ember_bool` CLI Reference

## Usage

```bash
# Pairwise OBJ or lossless exact-soup re-input (Iterated CSG)
ember_bool --op <unite|intersect|subtract|xor> \
           { --a <a.obj> | --a-soup <a.soup|a.esoup> } \
           { --b <b.obj> | --b-soup <b.soup|b.esoup> } \
           --out <out.soup|out.esoup> [--binary-out] \
           [--quantize-scale <int> --quantize-origin <x> <y> <z>] \
           [--max-faces <int>] [--leaf-threshold <int>] [--max-depth <int>] \
           [--threads <int>] [--gpu] [--budget-preset fixed-v1] \
           [--assume-nsi] [--assume-nnc] \
           [--report <report.txt>] [--export-obj <mesh.obj>] [--triangulate] \
           [--export-stl <mesh.stl>] [--dry-run]

# Multi-input general WNV (2..8 OBJ meshes)
ember_bool --op <unite|intersect|subtract|xor> \
           --mesh <m0.obj> --mesh <m1.obj> [--mesh <m2.obj> ... up to 8] \
           --out <out.soup|out.esoup> [--binary-out] \
           [--threads <int>] [--export-obj <mesh.obj>] [--triangulate] [--export-stl <mesh.stl>]
```

## Options

| Option | Default | Description |
| --- | --- | --- |
| `--op <op>` | *(required)* | Boolean operation: `unite`, `intersect`, `subtract`, or `xor` (symmetric difference / odd winding parity). |
| `--a <file>`, `--b <file>` | *(pairwise)* | Input triangle meshes in OBJ subset (`v x y z` and `f i j k`). Mutually exclusive with `--a-soup`/`--b-soup` and `--mesh`. |
| `--a-soup <file>`, `--b-soup <file>` | *(pairwise)* | Lossless exact soup re-input (auto-detects text `ember-soup 3` or binary `ESUP v1`) for EMBER §6 Iterated CSG without re-quantization. When both `--a-soup` and `--b-soup` are given, their quantization `(scale, origin)` must match exactly. |
| `--mesh <file>` | *(multi-input)* | Repeatable (`2..8` times) for general multi-input WNV Booleans (`dim = 2..8`, `unite`, `intersect`, `subtract`, `xor`). Cannot be combined with `--a`, `--b`, `--a-soup`, `--b-soup`, or `--gpu`. |
| `--out <file>` | *(required)* | Exact plane-based output (text `ember-soup 3` by default, or compact binary `ESUP v1` with `--binary-out`), published atomically via temp file + `fsync` + `rename`. |
| `--binary-out` | off | Serialize `--out` in compact lossless binary `ESUP v1` format (`ESUP\x01\0\0\0`). |
| `--export-obj <file>` | *(off)* | Optional approximate polygonal OBJ via staged rounding (visualization only; incompatible with `--dry-run`). |
| `--triangulate` | off | Fan-triangulate convex polygons when writing `--export-obj` (requires `--export-obj`). |
| `--export-stl <file>` | *(off)* | Optional approximate binary STL (80-byte header + triangle count + 50-byte little-endian facets; incompatible with `--dry-run`). |
| `--report <file>` | stdout | Execution summary (polygon/bound counts, quantization transform, cell-tree stats including `early_discarded`). |
| `--threads <N>` | `1` | Worker threads (`1..256`) for §4.5.4 parallel tree-split and leaf-level execution. Output is bit-for-bit deterministic across thread counts. |
| `--gpu` | off | Enable optional CUDA GPU leaf execution (requires `-DEMBER_ENABLE_CUDA=ON` and an available CUDA GPU; exits with `1` otherwise). Works on both OBJ and `--a-soup`/`--b-soup` pairwise inputs. Prints GPU hit-rate and stage timing telemetry (`gpu_h2d_ms`, `gpu_kernel_ms`, `gpu_d2h_ms`, `gpu_fallback_ms`). |
| `--leaf-threshold <L>` | `25` | Cell-tree subdivision threshold (paper default $L = 25$). Inputs with $F_A + F_B \le L$ use the lightweight single-cell path. |
| `--max-depth <D>` | `12` | Maximum subdivision depth (`1..60`). |
| `--max-faces <N>` | `100000` | Input face budget guard. |
| `--quantize-scale <S>` & `--quantize-origin <x> <y> <z>` | auto | Explicit 26-bit integer grid quantization (must be given together; cannot override a `--a-soup`/`--b-soup` grid unless matching). |
| `--budget-preset fixed-v1` | `fixed-v1` | Candidate search budget preset (currently only `fixed-v1` is supported). |
| `--assume-nsi` | off | Opt-in EMBER §4.5.1 assumption: inputs have no self-intersections or coplanar duplicates (skips pairwise BSP in single-mesh leaves). |
| `--assume-nnc` | off | Opt-in EMBER §4.5.1 assumption (requires `--assume-nsi`): inputs are consistently oriented solids without nested components (aggregates single-mesh leaf classification). |
| `--dry-run` | off | Compute counts/diagnostics without publishing `--out`. |

## Exit Codes

| Code | Name | Meaning |
| ---: | --- | --- |
| `0` | `ok` | Success (`--out` atomically published unless `--dry-run`). |
| `1` | `bad_args` | Invalid or conflicting CLI flags / colliding paths. |
| `2` | `bad_input` | OBJ parse error or unreadable input. |
| `3` | `too_many_faces` | Input exceeds `--max-faces` or arithmetic face bound. |
| `4` | `bad_quantize` | Non-compliant FP environment, degenerate triangle, or quantization overflow. |
| `5` | `capacity` | Cell-tree or arena capacity limit reached (`limit_depth`, `limit_fragments`, etc.; fail-closed). |
| `6` | `budget` | Candidate classification/reference budget exhausted. |
| `11` | `alloc` | Memory allocation failure. |
| `12` | `save` | Atomic publish or side-output I/O failure. |

## Exact Output Format (`ember-soup 3`)

`--out` writes a deterministic, lossless plane-based polygon soup so downstream consumers or verifiers can reconstruct exact homogeneous vertices without rounding:

- Header lines: `ember-soup 3`, `scale <int64>`, `origin <hex-float x> <hex-float y> <hex-float z>` (`%a` exact binary64), `meshes <faces_a> <faces_b>`, `supports <N>`, `edges <M>`, `polygons <P>`.
- `s <a_hex> <b_hex> <c_hex> <d_hex>`: Support plane coefficients serialized as fixed-width little-endian 64-bit hex limbs (`BoundedInt<55>` normals, `BoundedInt<83>` offset).
- `e <axis> <a_hex> <b_hex> <c_hex> <d_hex>`: Edge plane coefficients (`BoundedInt<27>` normals, `BoundedInt<54>` offset, zero-component axis `0|1|2`).
- `p <support_index> <k> <kind:index> ...`: Convex output polygon on `supports[support_index]` bounded by `k` half-spaces (`s:<idx>` or `e:<idx>`).

### Compact Binary Exact Format (`ESUP v1`, `--binary-out`)

Passing `--binary-out` writes the identical lossless exact representation in little-endian binary starting with the 8-byte magic `ESUP\x01\0\0\0`, followed by `scale` (`int64`), `origin[3]` (`double`), counts (`faces_a`, `faces_b`, `supports`, `edges`, `polygons`, `total_bounds`), packed `SupportPlane` (`a, b, c` 1-limb + `d` 2-limb with sign bytes), packed `EdgePlane` (`axis` + signed limbs), polygon headers, and bound records. Readers (`--a-soup` / `--b-soup` / `ember_session_boolean_esoup`) auto-detect `ESUP v1` vs text `ember-soup 3`.

## Persistent C API & Python Bindings (`-DEMBER_BUILD_API=ON`)

Building with `-DEMBER_BUILD_API=ON` produces `libember_api.so` (`include/ember_c_api.h`), keeping the CUDA context warm across calls (`cuda_warmup()` inside `ember_session_create`) and avoiding OBJ/text serialization overhead:

- `ember_session_create(threads, use_gpu)` / `ember_session_destroy(sess)`
- `ember_session_boolean_mesh(...)` — in-memory triangle arrays → approximate triangles + exact `ESUP v1` bytes + per-triangle `orig_face_id` / `mesh_id` / `flipped`
- `ember_session_boolean_esoup(...)` — lossless in-memory `ESUP v1` + mesh → next `ESUP v1` / mesh (zero re-quantization Iterated CSG)
- `ember_session_multi_boolean(...)` — 2..8 input meshes (`unite` / `intersect` / `subtract` / `xor` / `custom_mask`)
- `python/ember_py/__init__.py` — zero-dependency NumPy + `ctypes` wrapper (`ember_py.Session`, `ember_py.BooleanResult`)

