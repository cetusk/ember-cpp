# ember-cpp

[English](README.md) | [日本語](README.ja.md)

**EMBER**（*Exact Mesh Booleans via Efficient & Robust Local Arrangements*, Trettner et al., ACM Trans. Graph. 41(4), 2022）のクリーンルーム C++17 再現実装です。

> **ブラウザ実演デモ（WebAssembly）**: ランダムな凸多面体や共平面難例を 3D で自由に動かして厳密ブーリアン演算をリアルタイム体験できます（サーバー不要・完全クライアントサイド）— **[Live Demo](https://cetusk.github.io/ember-cpp/)**（[`demo/`](demo/) から GitHub Pages へ自動ビルド公開）。

---

## 主な特徴

- **固定幅純整数コア（`src/ember/*.hpp`）**: 26-bit 量子化座標と固定幅同次算術（`BoundedInt<26..225>`）。製品コアは動的確保なし・例外なし・スレッドなし・CUDA 非依存・**GMP 非依存**。
- **EMBER §4.5 大規模最適化（Tracks H & I）**: 常時厳密の Subdivision Early-Out（§4.5.2）、純整数保守的 `FaceAabb` 枝刈り＋跨ぎ面片タイト化（§4.5.5）、誤差上界付き 2 段 IEEE-754 binary64 フィルタ（`-ffp-contract=off`）＋厳密整数フォールバック、単一走査 BSP 分割・事前頂点列挙、§4.5.4 並列木分割（直列 DFS 順とビット完全一致）、高次数極頂点向け Arena 上界緩和（128 面/極対応）、およびオプトイン `--assume-nsi` / `--assume-nnc`（§4.5.1）。
- **オプション CUDA GPU バックエンド（`src/ember_cuda/`、`-DEMBER_ENABLE_CUDA=ON`）**: POD ビュー `GpuLeafBatchView`（`src/ember/gpu_buffers.hpp`）を消費する非再帰 GPU 葉エンジン。`nvcc --fmad=false` の厳密フィルタ＋`__umul64hi` 多倍長 `DevInt<N>`＋葉単位アトミック CPU フォールバックにより、200K 面メッシュで **最大 98.98% の GPU 葉ヒット率** と **精度劣化ゼロ（`vol6_diff=0`）** を両立。
- **決定的な並列 CLI（`ember_bool`）**: 1 パスセル木実行＋`--threads N`（スレッド数によらず `ember-soup 3` 出力がバイト単位で完全一致）、`--gpu` 実行＋テレメトリ報告、原子的保存、`--export-obj` 近似出力。

---

## 論文再現性の根拠

以下の厳密性はすべて **独立した GMP 有理数検証器**（閉曲面整合 `geom=1` および厳密包除恒等式 `vol(A ∪ B) + vol(A ∩ B) == vol(A) + vol(B)`、`vol(A \ B) + vol(A ∩ B) == vol(A)`）で照合済みです。

| 検証対象 | 実測結果 |
| --- | --- |
| **EMBER §5.4 論文難例**（`Fig. 23a–e`、`Fig. 24` 10×10 / 20×20 梁、`Fig. 25a/25b` 20 重共平面立方体） | **27 / 27 演算 GMP PASS**、`t1 == t2` SHA-256 完全一致 |
| **大規模曲面メッシュ**（`L1`–`L6`、1,024〜5,120 面、測地線球・種数 1 トーラス） | **18 / 18 演算 GMP PASS**、Track G 比で最大 **13.2×**（1t）/ **16.3×**（2t）高速化 |
| **EMBER Fig. 17 相当 Ablation**（1t、Early-Out / 純整数 AABB / 多軸 / NSI+NNC） | 各 §4.5 最適化の定性的寄与を実測確認 |
| **Thingi10K `benchmark-cases.json` 実メッシュ**（10 ペア、3K–19K 面、外部取得評価のみ） | **5 ペア（15/15 演算）GMP PASS**・誤出力 0 件（高次数 >55 面/頂点の極は `exit=capacity` で安全停止） |
| **EMBER §6 Iterated CSG**（コア `cell_execute`、5 段斜交切削・再量子化ゼロ） | **厳密有理数体積差 `0/1`**（`46.0 ms`） |
| **Track I 大規模 CPU・高次数極**（50K–200K 面＋`UV_pole_128`、12 vCPU） | **100K 面 2.14–2.78 s（12t）**、`UV_pole_128` U/I/S PASS（`t1==t2`・GMP `closed=1`） |
| **オプション CUDA GPU バックエンド（`--gpu`、NVIDIA L4 `sm_89`）**（5K–200K 面、`n=0/1`） | **16 / 16 GPU 対 CPU GMP PASS**（最大 100K 面 / 180,502 ポリゴン、`vol6_diff=0`）、200K 面で **98.98% GPU ヒット**（カーネル `394.7 ms` `n=0` / `76.0 ms` `n=1`） |
| **単体・CLI・CUDA・変異試験** | **CTest 5/5（CPU）**・**6/6（CUDA）** PASS（警告 0 件、44 単体＋37 CLI＋16 CUDA 試験）、**24 / 24** 変異検出 |

詳細な実測表・内訳、および**未再現・既知制約**（1 コア SMT と論文 8c/16t の速度差、高次数極頂点の Arena 上限、CLI 厳密再入力未接続等）は **[docs/REPRODUCIBILITY.md](docs/REPRODUCIBILITY.md)** を参照してください。

Fig. 23–25 を手元で 1 コマンド再現：

```bash
python3 scripts/repro_paper_cases.py --bin ./build/ember_bool
```

---

## クイックスタート

必要環境: CMake ≥ 3.16、C++17 コンパイラ（GCC/Clang）、`libgmp-dev`（検証テスト専用）。

```bash
# CPU 専用ビルド（既定・CUDA 非依存）
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON
cmake --build build -j
ctest --test-dir build --output-on-failure

# オプション CUDA GPU ビルド（nvcc 必須・--fmad=false を強制）
cmake -S . -B build-cuda -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON -DEMBER_ENABLE_CUDA=ON
cmake --build build-cuda -j
ctest --test-dir build-cuda --output-on-failure
```

厳密ブーリアン演算の実行例（CUDA ビルド時は `--gpu` を追加可能）：

```bash
./build/ember_bool --op unite --a mesh_a.obj --b mesh_b.obj --out result.soup \
                   --export-obj result.obj --threads 4 --assume-nsi --assume-nnc
```

---

## ロードマップ

- **完了済（CPU 厳密コア・大規模最適化、Tracks A–I）**: 固定幅純整数コア（`BoundedInt<26..225>`、GMP・動的確保・例外なし）、一般サイズ対応セル木＋§4.5.4 並列木分割＋決定的葉並列 CLI、2 段 binary64 フィルタ（`-ffp-contract=off`）、高次数極頂点向け Arena 緩和（`UV_pole_128`）、GPU 互換 POD バッファ（`src/ember/gpu_buffers.hpp`）、論文難例・Thingi10K・§6 コア Iterated CSG の独立 GMP 検証、およびブラウザ完結 WebAssembly デモ（`demo/`）。
- **完了済（オプション CUDA GPU バックエンド・厳密一致検証、Stages 2–3）**: 独立 `src/ember_cuda/` バックエンド（`-DEMBER_ENABLE_CUDA=ON`, `--fmad=false`）、厳密多倍長 `DevInt<N>`、反復 GPU BSP＋マンハッタン経路追跡、葉単位アトミック CPU フォールバック、CLI `--gpu`、CTest `cuda_unit`（6/6 PASS）、および NVIDIA L4（`sm_89`）での 100K–200K 面ベンチマークと独立 GMP 厳密一致検証。
- **次段（全体スループット向上・Iterated CSG CLI 接続）**: `ember-soup 3` の CLI 厳密再入力経路（`--a-soup` / `--b-soup`）、プロセスごとの CUDA 初期化（約 220 ms）や OBJ/soup 文字列 I/O を省く常駐ライブラリ API・バイナリ I/O 化、および多入力一般 WNV（`dim > 2`）・属性引き継ぎの検討。

---

## ドキュメント

- [論文再現性の根拠・実測表・既知制約（英語）](docs/REPRODUCIBILITY.md)
- [CLI オプション・終了コード・厳密出力仕様（英語）](docs/CLI.md)
- [論文難例のローカル再現スクリプト](scripts/repro_paper_cases.py)
- [WebAssembly インタラクティブ実演デモ（`demo/`）](demo/index.html) — ローカルビルド: `bash demo/build_wasm.sh`
- [ライセンス（MIT）](LICENSE)
