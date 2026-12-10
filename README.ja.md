# EMBER++

[English](README.md) | **日本語**

厳密なメッシュ Boolean 手法 **EMBER** とその前身の論文に基づく、開発中の C++17 実装です。

これは**私たちの論文解釈に基づく独立した実装**であり、著者による実装ではありません。論文に掲載された性能の再現は、まだ確認できていません。

> **開発状況:** 固定幅の厳密算術・幾何コア（`ember_core`）と、2 つの区分的一定巻き数（PWN）三角形メッシュの和・共通部分・差を求める実験的コマンドラインツール `ember_bool` を含みます。総面数が `--leaf-threshold`（既定 `25`）以下の入力は単一セル経路で処理し、それを超える入力は再帰的なセル木空間分割経路（1 パス葉実行および任意の CPU 葉マルチスレッド `--threads`）へ自動で切り替わります。コアおよび CLI は実験段階であり、変更される可能性があります。EMBER 論文 §4.5 に記載された複数の高速化手法（分割早期終了・NSI/NNC 経路・保守的 AABB 枝刈り・軸平行平面の縮約幅算術・分割段の並列化など）は未実装であり、論文掲載の実行速度はまだ再現できていません。

## 現在の範囲

- ヘッダーのみで構成される、幅に上界を持つ整数演算と検査付き幾何入力型（`src/ember/`。動的確保なし・例外なし・スレッドなし・GMP 非依存）。
- 平面の構築、平面式の評価、3 平面の交点を求めるプリミティブ。
- 範囲内の整数三角形からの支持平面・辺平面生成（内部非正の半空間）。
- 有効な凸多角形を入力前提とする、平面ベースの境界列参照と頂点列挙。
- 支持平面による凸多角形の分類・切断（接触と共平面の扱いを含む）。
- 局所的な交差構成と分類（面ごとの BSP、巻き数トレース、同一点定義基底によるフォールバック）と、1 セルの Boolean 結果の組立て。
- 再帰的な軸平行セル木空間分割（`cells.hpp`）、参照点伝播、および葉ジョブ切出し（`whole_build_leaves` / `execute_leaf_job`）。
- 単一セル／セル木自動切替、葉 BSP 遅延確保、ワーカー適応作業域拡張、決定的並列葉実行（`--threads`）を備えた実験的 CLI `ember_bool`。
- スモーク試験、GMP 差分試験、コンパイル失敗試験、CLI の単体試験・端から端までの試験。
- 実験的なベンチマーク用ツール。測定系の検証と性能再現は未完了です。

これらのプリミティブには入力の上界に関する契約があり、汎用の任意精度整数 API ではありません。Windows/MSVC での検証も完了していません。

## 実験的なコアの組み込み

C++17 コンパイラーと CMake 3.16 以降が必要です。コア自体は GMP やスレッドに依存しません。

利用側のプロジェクトの `third_party/ember-cpp` にこのリポジトリーを配置し、次を追加します。

```cmake
set(EMBER_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(EMBER_BUILD_BENCH OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/ember-cpp)
target_link_libraries(your_target PRIVATE ember_core)
```

`your_target` は既存の CMake ターゲット名に置き換えてください。幾何プリミティブは次のヘッダーから利用します。

```cpp
#include <ember/geometry.hpp>
```

C++ の名前空間は `ember` です。入力の構築は失敗することがあります。`Fallible` の結果が成功か確認してから値を取得してください。失敗した結果から値を取得すると、リリースビルドでもプロセスを停止します。

インストール可能な CMake パッケージや、安定したメッシュ単位の使用例はまだありません。

## 実験的な CLI（`ember_bool`）

`-DEMBER_BUILD_TOOL=ON` でビルドします（既定は OFF）。ツールは POSIX のファイル操作を使い、MSVC では構成されません。構成するとツールの試験も一緒にビルドされ、その試験は GMP を要します（ツール本体は GMP をリンクしません）。実行ファイルはビルドディレクトリーの `ember_bool` です（使い方の表示では `ember-bool` と書かれます）。

```sh
ember_bool --op <unite|intersect|subtract> --a <a.obj> --b <b.obj> --out <result>
           [--quantize-scale <int> --quantize-origin <x> <y> <z>]
           [--budget-preset fixed-v1] [--max-faces <int>] [--leaf-threshold <int>]
           [--max-depth <int>] [--threads <int>] [--assume-nsi] [--assume-nnc]
           [--report <file>] [--export-obj <file>] [--dry-run]
```

- 入力は三角形だけの限定的な OBJ サブセットです。それ以外の記述は拒否します。総面数は `--max-faces`（既定 `100000`、固定幅算術上限で制限）までに制限されます。
- 総面数が `--leaf-threshold`（既定 `25`）以下なら単一セル経路、超過時は自動で再帰的セル木空間分割経路（`--max-depth` 既定 `12`）を実行します。
- `--threads <int>`（既定 `1`、範囲 `1..256`）は葉処理を複数 CPU スレッドで並列実行し、出力多角形を葉番号昇順で決定的に連結します（`--threads 1` とバイト単位で同一）。
- 座標は共通の 1 つの変換で整数へ量子化します。退化した三角形・範囲外の三角形は拒否します。
- 主出力は平面ベースの厳密なテキスト形式（`ember-soup 3`）です。`--export-obj` は近似の OBJ（丸めあり・誤差上界なし）を追加で書きます。厳密出力の代わりにはなりません。
- 演算が失敗すると 0 以外の終了値を返し、主出力は書きません。主出力は不可分に置き換えます。主出力を公開した後で副出力（`--export-obj` / `--report`）が失敗すると、終了値は 0 以外で、主出力は残ります。`--dry-run` と `--export-obj` は同時に指定できません。
- 既知の制限: 2 入力の二項演算に限定（`kBoolDim = 2`、多項 CSG は未対応）。CLI は反復 CSG 用の厳密 `ember-soup 3` 入力に未対応。頂点次数が `--leaf-threshold` を超える形状では `--leaf-threshold` を引き上げない限り `limit_depth` に達する場合がある。EMBER 論文 §4.5 の性能最適化と Thingi10K・論文掲載性能の再現は未完了。失敗分岐の一部は未検証。

## ビルドと試験

現在構成される試験一式には、GCC または Clang、GMP の開発用ファイル、Bash を備えた POSIX 環境を使用してください。

```sh
cmake -S . -B build/dev -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TESTS=ON -DEMBER_BUILD_TOOL=ON -DEMBER_BUILD_BENCH=OFF
cmake --build build/dev --config Release --parallel 1
ctest --test-dir build/dev -C Release --output-on-failure
```

MSVC ジェネレーターでは、GMP に依存しないスモーク試験だけが構成されます。その成功は、MSVC で差分試験一式が成功したことを意味しません。

試験は既定で有効です。ヘッダーだけを組み込む場合は `EMBER_BUILD_TESTS=OFF` にしてください。ベンチマークは既定で無効で、CTest にも登録されません。Linux 固有の PMU 要件があり、検証も未完了のため、現段階では性能を主張する根拠に使用できません。

## ディレクトリー構成

測定系の検証は未完了です。実験的なプロセス監督ツールの開発は凍結しており、利用対象のツールには含めません。コアアルゴリズムの開発は進められますが、ベンチマーク結果を検証済みの性能根拠として扱うことはできません。

| パス | 内容 |
| --- | --- |
| [`src/ember/`](src/ember/) | 算術・幾何・局所 BSP・セル木ヘッダー（`ember_core`） |
| [`tests/`](tests/) | 正しさの試験と検証スクリプト |
| [`bench/`](bench/) | 実験的なベンチマーク実装 |
| [`src/ember_tool/`](src/ember_tool/) | 実験的 CLI の支援（入力・量子化・適応確保器・1 パス葉並列駆動・厳密出力） |
| [`tools/`](tools/) | `ember_bool` CLI と、開発・生成コード確認用ツール |

## 参考論文

- Trettner, Nehring-Wirxel, and Kobbelt. *EMBER: Exact Mesh Booleans via Efficient & Robust Local Arrangements.* ACM Transactions on Graphics 41(4), 2022.
- Nehring-Wirxel, Trettner, and Kobbelt. *Fast Exact Booleans for Iterated CSG using Octree-Embedded BSPs.* Computer-Aided Design 135, 2021. [論文](https://arxiv.org/abs/2103.02486)。

## ライセンス

本ソフトウェアは MIT ライセンスの下で公開されます。詳細は [LICENSE](LICENSE) を参照してください。参考論文および第三者の依存物（試験のみで使用する GMP 等）には、それぞれのライセンスが適用されます。

### 性能最適化（Track H — EMBER §4.5）

- **常に厳密（既定有効・一般 PWN 契約を維持）**:
  - `BoundedInt::mul` の零短絡・単一走査 schoolbook 化。
  - 浮動小数点不使用の純整数保守的 `FaceAabb` による対 BSP・経路トレース枝刈り（偽離隔ゼロ）。
  - `trace_path` の厳密同側枝刈りおよび `classify_leaf` の多軸順列探索。
  - Subdivision Early-Out（`cells.hpp`、EMBER §4.5.2）による出力寄与ゼロの単一メッシュセル早期棄却。
- **オプトイン入力仮定（EMBER §4.5.1・既定無効）**:
  - `--assume-nsi`: 自己交差・共面重複のない入力で単一メッシュ葉の対 BSP を省略。
  - `--assume-nnc`（`--assume-nsi` 必須）: 入れ子成分のない一貫した向きの閉多様体入力で単一メッシュ葉の分類を 1 面片へ集約。
