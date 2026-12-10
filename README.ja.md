# ember-cpp

[English](README.md) | [日本語](README.ja.md)

**EMBER**（*Exact Mesh Booleans via Efficient & Robust Local Arrangements*, Trettner et al., ACM Trans. Graph. 41(4), 2022）のクリーンルーム C++17 再現実装です。

> **ブラウザ実演デモ（WebAssembly）**: ランダムな凸多面体や共平面難例を 3D で自由に動かして厳密ブーリアン演算をリアルタイム体験できます（サーバー不要・完全クライアントサイド）— **[Live Demo](https://cetusk.github.io/ember-cpp/)**（[`demo/`](demo/) から GitHub Pages へ自動ビルド公開）。

---

## 主な特徴

- **固定幅純整数コア（`src/ember/*.hpp`）**: 26-bit 量子化座標と固定幅同次算術（`BoundedInt<26..225>`）。製品コアは動的確保なし・例外なし・スレッドなし・**GMP 非依存**。
- **EMBER §4.5 最適化（Track H）**: 常時厳密の Subdivision Early-Out（§4.5.2）、浮動小数点不使用の純整数保守的 `FaceAabb` 枝刈り（§4.5.5）、厳密同側トレース枝刈り、多軸経路探索、単一走査 `BoundedInt::mul`、およびオプトイン `--assume-nsi` / `--assume-nnc`（§4.5.1）。
- **決定的な葉並列 CLI（`ember_bool`）**: 1 パスセル木実行＋`--threads N`（スレッド数によらず `ember-soup 3` 出力がバイト単位で完全一致）、原子的保存、`--export-obj` 近似出力。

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
| **単体・CLI・変異試験** | **CTest 5/5 PASS**（警告 0 件、43 単体＋37 CLI 番人）、**24 / 24** 変異検出 |

詳細な実測表・内訳、および**未再現・既知制約**（1 コア SMT と論文 8c/16t の速度差、高次数極頂点の Arena 上限、CLI 厳密再入力未接続等）は **[docs/REPRODUCIBILITY.md](docs/REPRODUCIBILITY.md)** を参照してください。

Fig. 23–25 を手元で 1 コマンド再現：

```bash
python3 scripts/repro_paper_cases.py --bin ./build/ember_bool
```

---

## クイックスタート

必要環境: CMake ≥ 3.16、C++17 コンパイラ（GCC/Clang）、`libgmp-dev`（検証テスト専用）。

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TOOL=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

厳密ブーリアン演算の実行例：

```bash
./build/ember_bool --op unite --a mesh_a.obj --b mesh_b.obj --out result.soup \
                   --export-obj result.obj --threads 4 --assume-nsi --assume-nnc
```

---

## ロードマップ

- **完了済（CPU 厳密コア・CLI、Tracks A–H）**: 固定幅純整数コア（`BoundedInt<26..225>`、GMP・動的確保・例外なし）、一般サイズ対応セル木＋決定的葉並列 CLI、EMBER §4.5 最適化、論文難例・Thingi10K・§6 コア Iterated CSG の独立 GMP 検証、およびブラウザ完結 WebAssembly デモ（`demo/`）。
- **次段（CPU 完成度向上、Track I）**: 高次数 CAD 極頂点（`>55` 面/頂点）に対する Arena 最悪上界の緩和、`ember-soup 3` の CLI 厳密再入力経路（`--a-soup` / `--b-soup`）、§4.5.4 分割段並列化・§4.5.5 軸平行縮約幅算術、および物理多コア環境（4–16 コア）での Fig. 18 スケーリング実測。
- **将来検討（GPU 対応）**: CPU での原論文再現を確立した上で GPU 高速化を検討し、CPU 厳密エンジンを正解器とした一致検証を行う方針。

---

## ドキュメント

- [論文再現性の根拠・実測表・既知制約（英語）](docs/REPRODUCIBILITY.md)
- [CLI オプション・終了コード・厳密出力仕様（英語）](docs/CLI.md)
- [論文難例のローカル再現スクリプト](scripts/repro_paper_cases.py)
- [WebAssembly インタラクティブ実演デモ（`demo/`）](demo/index.html) — ローカルビルド: `bash demo/build_wasm.sh`
- [ライセンス（MIT）](LICENSE)
