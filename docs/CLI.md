# `ember_bool` CLI Reference

## Usage

```bash
ember_bool --op <unite|intersect|subtract> --a <a.obj> --b <b.obj> --out <out.soup> \
           [--quantize-scale <int> --quantize-origin <x> <y> <z>] \
           [--max-faces <int>] [--leaf-threshold <int>] [--max-depth <int>] \
           [--threads <int>] [--gpu] [--budget-preset fixed-v1] \
           [--assume-nsi] [--assume-nnc] \
           [--report <report.txt>] [--export-obj <mesh.obj>] [--dry-run]
```

## Options

| Option | Default | Description |
| --- | --- | --- |
| `--op <op>` | *(required)* | Boolean operation: `unite` ($A \cup B$), `intersect` ($A \cap B$), or `subtract` ($A \setminus B$). |
| `--a <file>`, `--b <file>` | *(required)* | Input triangle meshes in OBJ subset (`v x y z` and `f i j k`). |
| `--out <file>` | *(required)* | Exact output in `ember-soup 3` plane-based format (published atomically via temp file + `fsync` + `rename`). |
| `--export-obj <file>` | *(off)* | Optional approximate polygonal OBJ via staged rounding (visualization only; incompatible with `--dry-run`). |
| `--report <file>` | stdout | Execution summary (polygon/bound counts, quantization transform, cell-tree stats including `early_discarded`). |
| `--threads <N>` | `1` | Worker threads (`1..256`) for §4.5.4 parallel tree-split and leaf-level execution. Output is bit-for-bit deterministic across thread counts. |
| `--gpu` | off | Enable optional CUDA GPU leaf execution (requires `-DEMBER_ENABLE_CUDA=ON` and an available CUDA GPU; exits with `1` otherwise). Prints GPU hit-rate and stage timing telemetry (`gpu_h2d_ms`, `gpu_kernel_ms`, `gpu_d2h_ms`, `gpu_fallback_ms`). |
| `--leaf-threshold <L>` | `25` | Cell-tree subdivision threshold (paper default $L = 25$). Inputs with $F_A + F_B \le L$ use the lightweight single-cell path. |
| `--max-depth <D>` | `12` | Maximum subdivision depth (`1..60`). |
| `--max-faces <N>` | `100000` | Input face budget guard. |
| `--quantize-scale <S>` & `--quantize-origin <x> <y> <z>` | auto | Explicit 26-bit integer grid quantization (must be given together). |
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

