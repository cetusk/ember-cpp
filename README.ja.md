# ember-cpp

[English](README.md) | [日本語](README.ja.md)

**EMBER**（*Exact Mesh Booleans via Efficient & Robust Local Arrangements*, Trettner et al., ACM Trans. Graph. 41(4), 2022）のクリーンルーム C++17 再現実装です。

> **ブラウザ実演デモ（WebAssembly）**: ランダムな凸多面体や共平面難例を 3D で自由に動かして厳密ブーリアン演算をリアルタイム体験できます（サーバー不要・完全クライアントサイド）— **[Live Demo](https://cetusk.github.io/ember-cpp/)**（[`demo/`](demo/) から GitHub Pages へ自動ビルド公開）。

---

## 主な特徴

- **固定幅純整数コア（`src/ember/*.hpp`）**: 26-bit 量子化座標と固定幅同次算術（`BoundedInt<26..225>`）。製品コアは動的確保なし・例外なし・スレッドなし・CUDA 非依存・**GMP 非依存**。
- **EMBER §4.5 大規模最適化（Tracks H & I）**: 常時厳密の Subdivision Early-Out（§4.5.2）、純整数保守的 `FaceAabb` 枝刈り＋跨ぎ面片タイト化（§4.5.5）、誤差上界付き 2 段 IEEE-754 binary64 フィルタ（`-ffp-contract=off`）＋厳密整数フォールバック、単一走査 BSP 分割・事前頂点列挙、§4.5.4 並列木分割（直列 DFS 順とビット完全一致）、高次数極頂点向け Arena 上界緩和（128 面/極対応）、およびオプトイン `--assume-nsi` / `--assume-nnc`（§4.5.1）。
- **オプション CUDA GPU バックエンド（`src/ember_cuda/`、`-DEMBER_ENABLE_CUDA=ON`）**: POD ビュー `GpuLeafBatchView`（`src/ember/gpu_buffers.hpp`）を消費する非再帰 GPU 葉エンジン。`nvcc --fmad=false` の厳密フィルタ＋`__umul64hi` 多倍長 `DevInt<N>`＋共平面非交差・包含の GPU 直接処理＋葉単位アトミック CPU フォールバックにより、200K 面メッシュで **最大 99.78% の GPU 葉ヒット率**・同一共平面難例で **100% GPU ヒット** と **精度劣化ゼロ（`vol6_diff=0`）** を両立。
- **多入力一般 WNV（`dim = 2..8`）と Iterated CSG**: `src/ember/multi_boolean.hpp` により最大 8 メッシュ同時入力（`--mesh` ×2..8、`--op unite|intersect|subtract|xor`、`custom_mask`）および厳密面属性引き継ぎ（`orig_face_id` / `mesh_id` / `flipped`）に対応。CLI `--a-soup` / `--b-soup` により厳密スープ（テキスト `ember-soup 3` または `--binary-out` バイナリ `ESUP v1`）を再量子化ゼロで連鎖実行可能。
- **常駐 C/C++ 共有ライブラリ・Python バインディング**: `-DEMBER_BUILD_API=ON` で `libember_api.so`（`include/ember_c_api.h`、CUDA ウォームセッション `cuda_warmup()`）を構築し、NumPy+`ctypes` のゼロ依存ラッパー（`python/ember_py/`）および `--export-obj`（`--triangulate`）・バイナリ `--export-stl` 出力を提供。
- **決定的な並列 CLI（`ember_bool`）と CI**: 1 パスセル木実行＋`--threads N`（スレッド数によらずバイト単位で完全一致）、`--gpu` テレメトリ、原子的保存、GitHub Actions CI（`.github/workflows/ci.yml`）。

---

## 論文再現性の根拠

以下の厳密性はすべて **独立した GMP 有理数検証器**（閉曲面整合 `geom=1` および厳密包除恒等式 `vol(A ∪ B) + vol(A ∩ B) == vol(A) + vol(B)`、`vol(A \ B) + vol(A ∩ B) == vol(A)`）で照合済みです。

| 検証対象 | 実測結果 |
| --- | --- |
| **EMBER §5.4 論文難例**（`Fig. 23a–e`、`Fig. 24` 10×10 / 20×20 梁、`Fig. 25a/25b` 20 重共平面立方体） | **27 / 27 演算 GMP PASS**、`t1 == t2` SHA-256 完全一致 |
| **大規模曲面メッシュ**（`L1`–`L6`、1,024〜5,120 面、測地線球・種数 1 トーラス） | **18 / 18 演算 GMP PASS**、Track G 比で最大 **13.2×**（1t）/ **16.3×**（2t）高速化 |
| **EMBER Fig. 17 相当 Ablation**（1t、Early-Out / 純整数 AABB / 多軸 / NSI+NNC） | 各 §4.5 最適化の定性的寄与を実測確認 |
| **Thingi10K `benchmark-cases.json` 実メッシュ**（10 ペア、3K–19K 面、外部取得評価のみ） | **5 ペア（15/15 演算）GMP PASS**・誤出力 0 件（高次数 >55 面/頂点の極は `exit=capacity` で安全停止） |
| **EMBER §6 Iterated CSG（コア＋CLI GPU）**（5 段 `--a-soup`＋`--binary-out`＋`--gpu` 対 6 メッシュ `--mesh subtract`） | **独立 GMP `vol6_diff=0`**（コア `46.0 ms`、CLI 5 段 GPU と 6 メッシュ一括が完全一致、Python 4 段 `boolean_esoup` 厳密一致） |
| **Track I 大規模 CPU・高次数極**（50K–200K 面＋最大 **256 面/極**、12 vCPU） | **100K 面 0.49 s（常駐 API・12t）** / 2.14–2.78 s（単発 CLI）、`V64` / `V128` / **`V256`** 極 CPU・GPU とも PASS（`vol6_diff=0`） |
| **オプション CUDA GPU バックエンド（`--gpu`＋常駐 `ember_py`、NVIDIA L4 `sm_89`）**（共平面＋10K–200K 面） | 同一共平面・V64/V128 極で **100% GPU ヒット**、50K–200K トーラスで **99.52%–99.78% GPU ヒット**（**カーネル 19–30 ms**、`vol6_diff=0`）、常駐 API で 1t 比 **2.93×–3.89×**（50K で 12t CPU を上回る） |
| **単体・CLI・CUDA・API・変異試験** | **CTest 6/6（CPU+API）**・**7/7（CUDA+API）** PASS（警告 0 件、46 単体＋39 CLI＋16 CUDA＋C API 試験）、**24 / 24** 変異検出 |

詳細な実測表・内訳、および**既知制約**（CPU 側セル木構築の律速、Thingi10K 全 200 ペア網羅ベンチマーク等）は **[docs/REPRODUCIBILITY.md](docs/REPRODUCIBILITY.md)** を参照してください。

Fig. 23–25 を手元で 1 コマンド再現：

```bash
python3 scripts/repro_paper_cases.py --bin ./build/ember_bool
```

---

## クイックスタート

必要環境: CMake ≥ 3.16、C++17 コンパイラ（GCC/Clang）、`libgmp-dev`（検証テスト専用）。

```bash
# CPU 専用＋常駐 C/Python API ビルド（既定・CUDA 非依存）
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON -DEMBER_BUILD_API=ON
cmake --build build -j
ctest --test-dir build --output-on-failure

# オプション CUDA GPU＋常駐 API ビルド（nvcc 必須・--fmad=false を強制）
cmake -S . -B build-cuda -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON -DEMBER_BUILD_API=ON -DEMBER_ENABLE_CUDA=ON
cmake --build build-cuda -j
ctest --test-dir build-cuda --output-on-failure
```

厳密ブーリアン演算・Iterated CSG・多入力 WNV・Python 常駐 API の実行例：

```bash
# 2 入力厳密ブーリアン（三角形分割 OBJ＋バイナリ STL＋コンパクト厳密 ESUP v1 出力）
./build/ember_bool --op unite --a mesh_a.obj --b mesh_b.obj --out step1.esoup --binary-out \
                   --export-obj step1.obj --triangulate --export-stl step1.stl \
                   --threads 4 --assume-nsi --assume-nnc

# 厳密 Iterated CSG 再入力（再量子化ゼロ・テキスト/ESUP v1 自動判別）
./build/ember_bool --op subtract --a-soup step1.esoup --b cutter.obj --out step2.esoup --binary-out --threads 4

# 多入力一般 WNV（2〜8 メッシュ同時入力・unite / intersect / subtract / xor 対応）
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

## ロードマップ

- **完了済（CPU 厳密コア・大規模最適化、Tracks A–I）**: 固定幅純整数コア（`BoundedInt<26..225>`、GMP・動的確保・例外なし）、一般サイズ対応セル木＋§4.5.4 並列木分割＋決定的葉並列 CLI、2 段 binary64 フィルタ（`-ffp-contract=off`）、高次数極頂点向け Arena 緩和（最大 **256 面/極** 実測 PASS）、GPU 互換 POD バッファ（`src/ember/gpu_buffers.hpp`）、論文難例・Thingi10K・§6 Iterated CSG の独立 GMP 検証、およびブラウザ完結 WebAssembly デモ（`demo/`）。
- **完了済（オプション CUDA GPU バックエンド・厳密一致検証、Stages 2–3）**: 独立 `src/ember_cuda/` バックエンド（`-DEMBER_ENABLE_CUDA=ON`, `--fmad=false`）、厳密多倍長 `DevInt<N>`、反復 GPU BSP＋マンハッタン経路追跡、共平面非交差・包含の GPU 直接処理（**GPU ヒット率 99.5%–100%**）、葉単位アトミック CPU フォールバック、CLI `--gpu`、CTest `cuda_unit`、および NVIDIA L4（`sm_89`）での 200K 面ベンチマークと独立 GMP 厳密一致検証。
- **完了済（Iterated CSG CLI・バイナリ/STL・多入力 WNV・常駐 C/Python API・CI）**: 厳密スープ再入力（`--a-soup` / `--b-soup`）、コンパクト厳密バイナリ `ESUP v1`（`--binary-out`）、`--triangulate` OBJ・バイナリ `--export-stl`、多入力一般 WNV（`dim = 2..8`, `--mesh`, `--op xor`）＋厳密面属性保持、常駐 `libember_api.so`（`include/ember_c_api.h`）＋`python/ember_py` ウォーム CUDA セッション、および GitHub Actions CI（`.github/workflows/ci.yml`）。
- **今後の発展テーマ**: 100K–200K 面で残る CPU 側セル木構築（約 400 ms）の GPU/SIMD 化、および Thingi10K 全 200 ペアの網羅ベンチマーク。

---

## ドキュメント

- [論文再現性の根拠・実測表・既知制約（英語）](docs/REPRODUCIBILITY.md)
- [CLI オプション・終了コード・厳密出力仕様（英語）](docs/CLI.md)
- [論文難例のローカル再現スクリプト](scripts/repro_paper_cases.py)
- [WebAssembly インタラクティブ実演デモ（`demo/`）](demo/index.html) — ローカルビルド: `bash demo/build_wasm.sh`
- [ライセンス（MIT）](LICENSE)
