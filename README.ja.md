# EMBER++

[English](README.md) | [日本語](README.ja.md)

**EMBER**（*Exact Mesh Booleans via Efficient & Robust Local Arrangements*, Trettner et al., ACM Trans. Graph. 41(4), 2022）のクリーンルーム C++17 再現実装です。

> **ブラウザ実演デモ（WebAssembly）**: ランダムな凸多面体・共平面難例に加え、**`A ⊕ B` XOR**・再量子化ゼロの **Iterated CSG（「結果を A に焼付け」）**・**3 メッシュ同時多入力 WNV** を 3D ドラッグ操作でリアルタイム体験できます（サーバー不要・完全クライアントサイド）— **[Live Demo](https://cetusk.github.io/ember-cpp/)**（[`demo/`](demo/) から GitHub Pages へ自動ビルド公開）。

---

## 主な特徴

- **固定幅純整数コア（`src/ember/*.hpp`）**: 26-bit 量子化座標と固定幅同次算術（`BoundedInt<26..225>`）。製品コアは動的確保なし・例外なし・スレッドなし・CUDA 非依存・**GMP 非依存**。
- **EMBER §4.5 大規模最適化＆ホスト側高速化（Tracks H–I & Stage 4）**: 常時厳密の Subdivision Early-Out（§4.5.2）、純整数保守的 `FaceAabb` 枝刈り＋跨ぎ面片タイト化（§4.5.5）、誤差上界付き 2 段 IEEE-754 binary64 フィルタ（`-ffp-contract=off`）＋厳密整数フォールバック、単一走査 BSP 分割、§4.5.4 並列木分割（`frontier_depth=5`・直列 DFS 順とビット完全一致）、並列平面構築・並列 GPU バッチパック・並列メッシュ抽出・`EmberSession` Arena 再利用、オプトイン `--auto-leaf-threshold`（`EMBER_AUTO_LEAF_THRESHOLD`、既定の安全停止を維持しつつ最大 256+ 面/極に自動対応）＋ Stage-2 / `PlaneStore` 使用量テレメトリ、およびオプトイン `--assume-nsi` / `--assume-nnc`（§4.5.1）。
- **オプション CUDA GPU バックエンド（`src/ember_cuda/`、`-DEMBER_ENABLE_CUDA=ON`）**: POD ビュー `GpuLeafBatchView`（`src/ember/gpu_buffers.hpp`）を消費する非再帰 GPU 葉エンジン。`nvcc --fmad=false` の厳密フィルタ＋`__umul64hi` 多倍長 `DevInt<N>`＋共平面非交差・包含の GPU 直接処理＋**多入力一般 WNV（`dim = 2..8`、`--mesh`、`--op xor`、`custom_mask`）GPU 実行**＋葉単位アトミック CPU フォールバックにより、200K 面常駐セッションで **2.04×〜2.27× 高速化（一般 PWN `n=0` で 12T CPU 比 1.56× 高速）**・最大 **99.78% GPU ヒット率**・**精度劣化ゼロ（`vol6_diff=0`）** を両立。
- **多入力一般 WNV（`dim = 2..8`）と Iterated CSG**: `src/ember/multi_boolean.hpp` および `cuda_run_multi_leaf_batch` により、CPU・CUDA GPU 双方で最大 8 メッシュ同時入力（`--mesh` ×2..8、`--op unite|intersect|subtract|xor`、`custom_mask`）および厳密面属性引き継ぎ（`orig_face_id` / `mesh_id` / `flipped`）に対応。CLI `--a-soup` / `--b-soup` により厳密スープ（テキスト `ember-soup 3` または `--binary-out` バイナリ `ESUP v1`）を再量子化ゼロで連鎖実行可能。
- **常駐 C/C++ 共有ライブラリ・Python バインディング（Linux & Windows）**: `-DEMBER_BUILD_API=ON` で Linux `libember_api.so` / Windows MSVC `ember_api.dll`（CI で自動ビルド・`api_unit` 検証）を構築（`include/ember_c_api.h`、CUDA コンテキスト＆Arena 再利用）し、NumPy+`ctypes` のゼロ依存ラッパー（`python/ember_py/`）および `--export-obj`（`--triangulate`）・バイナリ `--export-stl` 出力を提供。
- **決定的な並列 CLI（`ember_bool`）と CI**: 1 パスセル木実行＋`--threads N`（スレッド数によらずバイト単位で完全一致）、`--gpu` テレメトリ、原子的保存、GitHub Actions CI（`.github/workflows/ci.yml`）。

---

## 論文再現性の根拠

以下の厳密性はすべて **独立した GMP 有理数検証器**（閉曲面整合 `geom=1` および厳密包除恒等式 `vol(A ∪ B) + vol(A ∩ B) == vol(A) + vol(B)`、`vol(A \ B) + vol(A ∩ B) == vol(A)`）で照合済みです。

| 検証対象 | 実測結果 |
| --- | --- |
| **EMBER §5.4 論文難例**（`Fig. 23a–e`、`Fig. 24` 10×10 / 20×20 梁、`Fig. 25a/25b` 20 重共平面立方体） | **27 / 27 演算 GMP PASS**、`t1 == t2` SHA-256 完全一致 |
| **大規模曲面メッシュ**（`L1`–`L6`、1,024〜5,120 面、測地線球・種数 1 トーラス） | **18 / 18 演算 GMP PASS**、Track G 比で最大 **13.2×**（1t）/ **16.3×**（2t）高速化 |
| **EMBER Fig. 17 相当 Ablation**（1t、Early-Out / 純整数 AABB / 多軸 / NSI+NNC） | 各 §4.5 最適化の定性的寄与を実測確認 |
| **Thingi10K `benchmark-cases.json` ＋実 CAD 閉曲面スイープ**（論文 10 ペア＋閉多様体 25 ペア、外部取得評価のみ） | **`benchmark-cases.json` 全 10 / 10 ペア（30 / 30 演算）GMP PASS**（Pair `#5` は `L=320, D=20`・誤出力 0 件）＋**25 / 25 ペア（75 / 75 一般 PWN 演算）PASS**・**CPU 対 GPU 体積差 0 件**（23/25 で `0.00e+00`）、**24/25 ペアで GPU+12T が 12T CPU より高速**（`auto_leaf_threshold=True`、GPU ヒット 64.92%） |
| **EMBER §6 Iterated CSG & 多入力 WNV GPU（`dim = 2..8`）**（5 段 `--a-soup` GPU 対 6 メッシュ `--mesh` GPU・4/6 トーラス `unite`/`subtract`/`xor`） | **独立 GMP `vol6_diff=0`**；多入力 GPU **86.3%–91.1% 葉ヒット**、6 トーラス 6K で GPU **790 ms 対 CPU12 854 ms**（`|vol_diff| <= 1.4e-14`） |
| **強スケーリング（EMBER Fig. 18）＆ 200K 常駐セッション高速化**（`Fig24_20x20`・`Torus_50K`–`200K`、NVIDIA L4 + 12 vCPU / 6 物理コア） | **200K `NNC(n=1)` 2,590 → 1,143 ms（2.27×）**・**200K `PWN(n=0)` 3,030 → 1,483 ms（2.04×、12T CPU 比 1.56× 高速）**；CPU 強スケーリング **`Fig24_20x20` 5.44×（6c）/ 5.85×（12t）**・`Torus_100K/200K` **4.39× / 4.38×**；`t1 == t12` SHA-256 完全一致 |
| **適応的高次数極対応（`--auto-leaf-threshold`）**（256 面/極コーン × 箱、`unite`/`intersect`/`subtract`/`xor`） | 既定は安全停止（`exit=5`）、`--auto-leaf-threshold` で CPU/GPU とも **4/4 演算 PASS**（`|diff| = 0.00e+00`、包除誤差 `1.3e-9` / `3.6e-15`）＋ Stage-2 / `PlaneStore` 使用量レポート出力 |
| **単体・CLI・CUDA・API・Windows DLL・変異試験** | **CTest 6/6（CPU+API）**・**7/7（CUDA+API）** PASS（警告 0 件、Linux GCC ＋ **Windows MSVC `ember_api.dll` + `api_unit`** CI）、**24 / 24** 変異検出 |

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

# 多入力一般 WNV（2〜8 メッシュ同時入力・unite / intersect / subtract / xor・--gpu / --auto-leaf-threshold 対応）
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

## ロードマップ

- **完了済（CPU 厳密コア・大規模最適化、Tracks A–I）**: 固定幅純整数コア（`BoundedInt<26..225>`、GMP・動的確保・例外なし）、一般サイズ対応セル木＋§4.5.4 並列木分割＋決定的葉並列 CLI、2 段 binary64 フィルタ（`-ffp-contract=off`）、高次数極頂点向け Arena 緩和（最大 **256 面/極** 実測 PASS）、GPU 互換 POD バッファ（`src/ember/gpu_buffers.hpp`）、論文難例・Thingi10K・§6 Iterated CSG の独立 GMP 検証、およびブラウザ完結 WebAssembly デモ（`demo/`）。
- **完了済（オプション CUDA GPU バックエンド・厳密一致検証、Stages 2–3）**: 独立 `src/ember_cuda/` バックエンド（`-DEMBER_ENABLE_CUDA=ON`, `--fmad=false`）、厳密多倍長 `DevInt<N>`、反復 GPU BSP＋マンハッタン経路追跡、共平面非交差・包含の GPU 直接処理（**GPU ヒット率 99.5%–100%**）、葉単位アトミック CPU フォールバック、CLI `--gpu`、CTest `cuda_unit`、および NVIDIA L4（`sm_89`）での 200K 面ベンチマークと独立 GMP 厳密一致検証。
- **完了済（Iterated CSG CLI・バイナリ/STL・多入力 WNV・常駐 C/Python API・CI）**: 厳密スープ再入力（`--a-soup` / `--b-soup`）、コンパクト厳密バイナリ `ESUP v1`（`--binary-out`）、`--triangulate` OBJ・バイナリ `--export-stl`、多入力一般 WNV（`dim = 2..8`, `--mesh`, `--op xor`）＋厳密面属性保持、常駐 `libember_api.so`（`include/ember_c_api.h`）＋`python/ember_py` ウォーム CUDA セッション、および GitHub Actions CI（`.github/workflows/ci.yml`）。
- **完了済（Stage 4 — 多入力 GPU WNV・ホスト側並列高速化・Thingi10K 25 ペア検証・適応極対応・WASM デモ／Windows DLL CI 強化）**: 多入力一般 WNV（`dim = 2..8`）の CUDA 実行（`cuda_run_multi_leaf_batch`）、並列平面構築・並列 GPU バッチパック・並列メッシュ抽出・`EmberSession` Arena 再利用（**200K 常駐セッション 2.27× 高速化**、一般 PWN で 12T CPU 比 **1.56× 高速**）、1T〜12T Fig. 18 強スケーリング（**4.38×**）、**Thingi10K 閉曲面 25/25 ペア（75/75 演算・誤一致 0 件）**、オプトイン `--auto-leaf-threshold`＋Stage-2/`PlaneStore` テレメトリ、WASM デモ強化（XOR・焼付け Iterated CSG・3 メッシュ WNV）、および Windows MSVC `ember_api.dll`＋`api_unit` CI。
- **今後の発展テーマ**: 200K 面で残る CPU 側セル木構築（約 560 ms）の GPU/SIMD 化、および Thingi10K 全 200 ペアの網羅ベンチマーク。

---

## ドキュメント

- [論文再現性の根拠・実測表・既知制約（英語）](docs/REPRODUCIBILITY.md)
- [CLI オプション・終了コード・厳密出力仕様（英語）](docs/CLI.md)
- [論文難例のローカル再現スクリプト](scripts/repro_paper_cases.py)
- [WebAssembly インタラクティブ実演デモ（`demo/`）](demo/index.html) — ローカルビルド: `bash demo/build_wasm.sh`
- [ライセンス（MIT）](LICENSE)
