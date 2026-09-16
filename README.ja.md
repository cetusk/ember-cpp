# EMBER++

[English](README.md) | **日本語**

厳密なメッシュ Boolean 手法 **EMBER** とその前身の論文に基づく、開発中の C++17 実装です。

これは**私たちの論文解釈に基づく独立した実装**であり、著者による実装ではありません。論文に掲載された性能の再現は、まだ確認できていません。

> **開発状況:** 現在含まれるのは初期の算術・幾何プリミティブです。完全なメッシュ Boolean ライブラリーではなく、メッシュの和・共通部分・差を求める一連の処理はまだ利用できません。API は実験段階で、変更される可能性があります。

## 現在の範囲

- ヘッダーのみで構成される、幅に上界を持つ整数演算と検査付き幾何入力型。
- 平面の構築、平面式の評価、3平面の交点を求めるプリミティブ。
- 範囲内の整数三角形からの支持平面・辺平面生成（内部非正の半空間）。
- 有効な凸多角形を入力前提とする、平面ベースの境界列参照と頂点列挙。
- 支持平面による凸多角形の分類・切断（接触と共平面の扱いを含む）。
- スモーク試験、GMP 差分試験、コンパイル失敗試験。
- 実験的なベンチマーク用ツール。測定系の検証と性能再現は未完了です。

これらのプリミティブには入力の上界に関する契約があり、汎用の任意精度整数 API ではありません。Windows/MSVC での検証も完了していません。

## 実験的なコアの組み込み

C++17 コンパイラーと CMake 3.16 以降が必要です。コア自体は GMP に依存しません。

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

## ビルドと試験

現在構成される試験一式には、GCC または Clang、GMP の開発用ファイル、Bash を備えた POSIX 環境を使用してください。

```sh
cmake -S . -B build/dev -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_TESTS=ON -DEMBER_BUILD_BENCH=OFF
cmake --build build/dev --config Release --parallel 1
ctest --test-dir build/dev -C Release --output-on-failure
```

MSVC ジェネレーターでは、GMP に依存しないスモーク試験だけが構成されます。その成功は、MSVC で差分試験一式が成功したことを意味しません。

試験は既定で有効です。ヘッダーだけを組み込む場合は `EMBER_BUILD_TESTS=OFF` にしてください。ベンチマークは既定で無効で、CTest にも登録されません。Linux 固有の PMU 要件があり、検証も未完了のため、現段階では性能を主張する根拠に使用できません。

## ディレクトリー構成

測定系の検証は未完了です。実験的なプロセス監督ツールの開発は凍結しており、利用対象のツールには含めません。コアアルゴリズムの開発は進められますが、ベンチマーク結果を検証済みの性能根拠として扱うことはできません。

| パス | 内容 |
| --- | --- |
| [`src/ember/`](src/ember/) | 算術・幾何ヘッダー |
| [`tests/`](tests/) | 正しさの試験と検証スクリプト |
| [`bench/`](bench/) | 実験的なベンチマーク実装 |
| [`tools/`](tools/) | 開発・生成コード確認用ツール |

## 参考論文

- Trettner, Nehring-Wirxel, and Kobbelt. *EMBER: Exact Mesh Booleans via Efficient & Robust Local Arrangements.* ACM Transactions on Graphics 41(4), 2022.
- Nehring-Wirxel, Trettner, and Kobbelt. *Fast Exact Booleans for Iterated CSG using Octree-Embedded BSPs.* Computer-Aided Design 135, 2021. [論文](https://arxiv.org/abs/2103.02486)。

## ライセンスの状況

MIT ライセンスでのリリースを予定しています。ライセンスファイルはまだ追加されておらず、リリース時のライセンス整備は未完了です。論文および第三者の依存物には、それぞれのライセンスが適用されます。
