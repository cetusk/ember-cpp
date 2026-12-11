// ---- ツールの単体試験（TOOL_DESIGN_PLAN 版8 §9）--------------------------------
//
// ★ 番人の名簿はこのファイルが持つ（案 (a)。名簿は 3 か所）。
//   各実行主体が自分の照合成立を計数・印字し、0 なら自分を失敗させる。
//   その失敗は ctest の非零になり、既存の出口門（g01〜g03）がそのまま拾う。
// ★ 名前は既存の 265 件と衝突しないよう tool_ を前置する（連結後に g07 が重複を見る）。
// ★ この実行主体が【受け持つ範囲】（★ まだ 1 度も実行していない。合格実績ではない）:
//   - 期待有理面領域との比較（C1 包含・C2 総量・C3 部分重複・C4 向き・C5 巡回順）を
//     3 演算（和・積・差）と斜面（菱形角柱が箱を貫く配置）へ接続。
//     ★ 判定は【実ファイルへ保存してから読み戻した中身】に対して行う（保存経路も検査に入る）。
//     ★ 斜面では、既約分母が 1 より大きい頂点（有理切断の証拠）が正であることも見る。
//     負の対照は 6 本で、【どの検査で落ちたか】まで見る:
//     (a) ずれ C1 / (b) 期待片の欠落 C1 / (c)【出力側の支持平面と巡回順の同時反転】C4 /
//     (d) 出力の欠落 C2 / (e) はみ出し C1 / (f) 部分重複 C3。
//   - 測定器の較正（既知の体積）、体積と閉じ方による粗い判定、読み手の負の対照。
//   - TP4（丸め境界）、TP5（決定性）、TP7（dry-run）、TP9（再 bind）、
//     TN4（容量・予算・確保の失敗。★ 確保失敗は製品の経路で通す）、
//     TN5 の (1)(2)(3)（(2) の rename 失敗は E2E とも二重に持つ）、
//     TN11（範囲外・s<1）、十進字句と埋込み NUL、明示指定の値域・有限性・量子化結果・FP 環境。
// ★ 未検証（この実行主体）: TN3 / TN5 の (4)(5) / TN13 / R5 / R7 は run_tool_cli.sh 側。
// ★ 終了値は【3 つの層】を分けて数える（混ぜると「検査した」の意味が変わる）:
//   (a) 写像単体（exit_of_result に Fallible<T, BooleanError> を渡す）: 5 capacity / 6 budget。
//       ★ BooleanError を直に受ける exit_of() の方は【呼出し 0 件】で、検査コードも無い。
//   (b) compute の戻り値: 0 ok / 11 alloc を検査。
//   (c) CLI プロセスの終了値（run_tool_cli.sh）: 0 / 1 / 2 / 3 / 4 / 12 を検査。
//   ★ 7 arrangement / 8 classification / 9 scan_mismatch / 10 internal_contract は
//     【どの層にも検査コードが無い】。「未実行」ではなく「検査コードなし」である。
// ★ 実装だけで、発火させる試験が【無い】もの:
//   - R3 の入口の例外捕捉（main の try/catch）。
//   - CLI の引数解析・パスの照合・報告の組み立ての大半（E2E 側が終了値でだけ見る）。
//   ★ 「実装した」と「検証した」を混ぜない。
// ★ 辺の対合検査は【端点完全一致方式で T 頂点に未対応】なので、切断が入らない配置でだけ使う。

#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <algorithm>
// ★ この実行主体は【故障注入の継ぎ目を前提にする】。中途半端な #ifdef を各所に散らさない。
#ifndef EMBER_TOOL_TEST_FAULTS
#error "ember_tool_tests は EMBER_TOOL_TEST_FAULTS を定義してビルドすること（CMakeLists.txt を参照）"
#endif

#include <cerrno>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include <stdlib.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include "ember/gpu_buffers.hpp"
#include "ember_tool/fp_guard.hpp"
#include "ember_tool/multi_run.hpp"
#include "ember_tool/run.hpp"
#include "ember_tool/soup_io.hpp"
#include "tool_judge.hpp"
#include "tool_regions.hpp"

namespace {

std::map<std::string, long> g_count;
long g_failures = 0;

void bump(const char* name) { ++g_count[name]; }

// ★ 番人は「関数が走った」ではなく【照合が成立した】ことを数える。
//   そのため CHECK は真偽を返し、各試験は全 CHECK の連言を bump の条件にする。
bool check_at(bool cond, const char* file, int line, const char* expr) {
  if (!cond) {
    ++g_failures;
    std::printf("CHECK FAIL: %s:%d: %s\n", file, line, expr);
  }
  return cond;
}

#define CHECK(cond) check_at((cond), __FILE__, __LINE__, #cond)

// ★ 固有ラベル付きの検査と評価回数表（番人用の g_count とは別の表。F1〜F3 版6 §4.1）
std::map<std::string, long> g_label_counts;

void label_table_reset() { g_label_counts.clear(); }

bool check_label_at(const char* label, bool cond, const char* file, int line, const char* expr) {
  ++g_label_counts[label];
  if (!cond) {
    ++g_failures;
    std::printf("CHECK FAIL [%s]: %s:%d: %s\n", label, file, line, expr);
  }
  return cond;
}

#define CHECK_L(label, cond) check_label_at((label), (cond), __FILE__, __LINE__, #cond)

bool verify_label_table(const char* test_name, const std::vector<std::string>& expected) {
  bool ok = true;
  std::map<std::string, bool> known;
  for (const std::string& name : expected) {
    known[name] = true;
    const auto it = g_label_counts.find(name);
    const long cnt = (it == g_label_counts.end()) ? 0 : it->second;
    if (cnt != 1) {
      ++g_failures;
      std::printf("LABEL COUNT FAIL %s %ld\n", name.c_str(), cnt);
      ok = false;
    }
  }
  for (const auto& kv : g_label_counts) {
    if (known.find(kv.first) == known.end()) {
      ++g_failures;
      std::printf("LABEL COUNT FAIL %s %ld\n", kv.first.c_str(), kv.second);
      ok = false;
    }
  }
  std::printf("LABELS %s %zu\n", test_name, expected.size());
  return ok;
}

const char* cell_error_name(ember::CellError e) {
  using E = ember::CellError;
  switch (e) {
    case E::invalid_input: return "invalid_input";
    case E::build_failed: return "build_failed";
    case E::insufficient_capacity: return "insufficient_capacity";
    case E::limit_depth: return "limit_depth";
    case E::limit_cells: return "limit_cells";
    case E::limit_fragments: return "limit_fragments";
    case E::limit_bounds: return "limit_bounds";
    case E::limit_planes: return "limit_planes";
    case E::split_failed: return "split_failed";
    case E::reference_exhausted: return "reference_exhausted";
    case E::reference_failed: return "reference_failed";
    case E::leaf_failed: return "leaf_failed";
    case E::vertex_failed: return "vertex_failed";
  }
  return "unknown";
}

using namespace ember_tool;

// ★ 保存形式の見出し行（★ 長さを手で書かないための唯一の出どころ）
const char* const kMagicLine = "ember-soup 3\n";


// ★ 原型（arena.hpp の detail と同じ作り方。内部名前空間には依存しない）
Fallible<SupportPlane, PlaneEntryError> detail_proto() {
  BoundedInt<2> one, zero;
  if (!BoundedInt<2>::try_from_i64(1, one))
    return Fallible<SupportPlane, PlaneEntryError>::failure(PlaneEntryError::out_of_range);
  BoundedInt<28> d;
  if (!BoundedInt<28>::try_from_i64(0, d))
    return Fallible<SupportPlane, PlaneEntryError>::failure(PlaneEntryError::out_of_range);
  return Entry::make_plane(one, zero, zero, d);
}

// ---- TU1: 数値の読み取り規則 --------------------------------------------------
void t_parse_numbers() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  double d = 0.0;
  long long v = 0;
  all = CHECK(parse_double_strict("1.5", &d) && d == 1.5) && all;
  all = CHECK(!parse_double_strict("1.5x", &d)) && all;      // ★ 全消費でない
  all = CHECK(!parse_double_strict("", &d)) && all;
  all = CHECK(!parse_double_strict("1e400", &d)) && all;     // ★ 桁あふれ（ERANGE）
  all = CHECK(!parse_double_strict("1e-400", &d)) && all;    // ★ アンダーフロー（ERANGE）
  all = CHECK(!parse_double_strict("inf", &d)) && all;
  all = CHECK(!parse_double_strict("nan", &d)) && all;
  all = CHECK(parse_i64_strict("12", &v) && v == 12) && all;
  all = CHECK(!parse_i64_strict("12 ", &v)) && all;
  all = CHECK(!parse_i64_strict("99999999999999999999999", &v)) && all;  // ★ ERANGE
  // ★ 十進限定（strtod は 16 進浮動小数点も受けるので、字句で先に縛る）
  all = CHECK(!parse_double_strict("0x1p0", &d)) && all;
  all = CHECK(!parse_double_strict("0X1P0", &d)) && all;
  all = CHECK(!parse_i64_strict("0x10", &v)) && all;
  all = CHECK(!parse_double_strict(".", &d)) && all;
  all = CHECK(!parse_double_strict("1e", &d)) && all;
  all = CHECK(parse_double_strict("-1.5e2", &d) && d == -150.0) && all;
  // ★ 埋込み NUL の先も全消費の検査に入れる（元のトークン長で見る）
  {
    const char emb[] = {'1', '\0', '2', '\0'};
    all = CHECK(!parse_double_len(emb, 3, &d)) && all;
    all = CHECK(!parse_i64_len(emb, 3, &v)) && all;
  }
  if (all) bump("tool_parse_numbers");
}

// ---- TU2: 量子化の 3 経路と上界 ------------------------------------------------
void t_quantize_paths() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  std::vector<RawTri> none;
  Transform t;
  // 経路 (i): 参照頂点 0 個
  all = CHECK(derive_transform(none, none, &t) == QuantizeError::ok) && all;
  all = CHECK(t.scale == 1 && t.origin[0] == 0.0) && all;
  if (all) bump("tool_quantize_empty");

  // 経路 (ii): 全頂点が同一点
  std::vector<RawTri> same(1);
  for (int k = 0; k < 3; ++k)
    for (int c = 0; c < 3; ++c) same[0].v[k][c] = 7.0;
  all = CHECK(derive_transform(same, none, &t) == QuantizeError::ok) && all;
  all = CHECK(t.scale == 1) && all;
  if (all) bump("tool_quantize_same_point");

  // ★ TP8: lo = 2^52, hi = 2^52 + 1。理想の h から決めると範囲外、実測の r からなら範囲内。
  const double lo = 4503599627370496.0;  // 2^52
  std::vector<RawTri> tp8(1);
  tp8[0].v[0][0] = lo;      tp8[0].v[0][1] = 0.0; tp8[0].v[0][2] = 0.0;
  tp8[0].v[1][0] = lo + 1.0; tp8[0].v[1][1] = 1.0; tp8[0].v[1][2] = 0.0;
  tp8[0].v[2][0] = lo;      tp8[0].v[2][1] = 0.0; tp8[0].v[2][2] = 1.0;
  all = CHECK(derive_transform(tp8, none, &t) == QuantizeError::ok) && all;
  all = CHECK(t.origin[0] == lo) && all;   // ★ 偶数丸めで 2^52 に落ちる
  all = CHECK(t.scale == static_cast<std::int64_t>(kCoordLimitV - 1 - kMargin)) && all;  // r = 1
  // ★ 期待値まで見る（終了値だけを見る試験にしない。飽和の向きの取り違えや
  //   クランプでの素通りを検出するため）。x の量子化値は {0, V-3, 0}。
  std::int64_t q0[3], q1[3], q2[3];
  all = CHECK(quantize_point(t, tp8[0].v[0], q0) == QuantizeError::ok) && all;
  all = CHECK(quantize_point(t, tp8[0].v[1], q1) == QuantizeError::ok) && all;
  all = CHECK(quantize_point(t, tp8[0].v[2], q2) == QuantizeError::ok) && all;
  // ★ 期待値の導出（未実行）:
  //   o = (2^52, 0.5, 0.5)。x は偶数丸めで 2^52 = lo、y と z は幅 1 の中点。
  //   r = max(|1|, |0.5|, |0.5|) = 1。s = V-1-margin = 67,108,860。
  //   q = s * (p - o) なので x 列は {0, s, 0}、y と z は ±s/2。
  const std::int64_t expect_s = kCoordLimitV - 1 - kMargin;  // 67,108,860
  const std::int64_t half = expect_s / 2;                    // 33,554,430（割り切れる）
  all = CHECK(expect_s == 67108860 && half * 2 == expect_s) && all;
  all = CHECK(q0[0] == 0) && all;
  all = CHECK(q1[0] == expect_s) && all;   // ★ r = 1 なので hi は上界ちょうどに乗る
  all = CHECK(q2[0] == 0) && all;
  all = CHECK(q0[1] == -half && q0[2] == -half) && all;
  all = CHECK(q1[1] == half && q1[2] == -half) && all;
  all = CHECK(q2[1] == -half && q2[2] == half) && all;
  if (all) bump("tool_quantize_far_small");
}

// ---- TU3: 明示指定の値域 -------------------------------------------------------
void t_explicit_transform() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  Transform t;
  t.origin[0] = 0.0; t.origin[1] = 0.0; t.origin[2] = 0.0;
  t.scale = 1;
  all = CHECK(check_explicit(t) == QuantizeError::ok) && all;
  t.scale = 0;
  all = CHECK(check_explicit(t) == QuantizeError::bad_explicit) && all;   // ★ 0 は拒否
  t.scale = -5;
  all = CHECK(check_explicit(t) == QuantizeError::bad_explicit) && all;   // ★ 負も拒否
  t.scale = 3000000000LL;                                    // > 2^31-1
  all = CHECK(check_explicit(t) == QuantizeError::bad_explicit) && all;
  // ★ 有限性
  t.scale = 1;
  t.origin[0] = std::numeric_limits<double>::infinity();     // +Inf
  all = CHECK(check_explicit(t) == QuantizeError::bad_explicit) && all;
  t.origin[0] = 0.0;
  // ★ 明示指定でも【量子化の結果】に同じ検査が掛かる
  t.scale = 1000000;
  std::vector<RawTri> far(1);
  for (int k = 0; k < 3; ++k)
    for (int c = 0; c < 3; ++c) far[0].v[k][c] = 0.0;
  far[0].v[1][0] = 1000.0;   // 1000 * 1e6 = 1e9 > V-1
  far[0].v[2][1] = 1.0;
  std::vector<ember::TriangleInput> dst;
  int bad = -1;
  all = CHECK(check_explicit(t) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(t, far, &dst, &bad) == QuantizeError::out_of_range) && all;
  all = CHECK(bad == 0 && dst.empty()) && all;
  // ★ FP 環境の確認は、明示指定でも自動導出でも同じ入口で掛かる
  all = CHECK(check_fp_environment() == FpEnvError::ok) && all;
  if (all) bump("tool_explicit_range");
}

// ---- TU4: 退化した三角形は拒否する（黙って捨てない）----------------------------
void t_degenerate() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  Transform t;
  t.origin[0] = 0.0; t.origin[1] = 0.0; t.origin[2] = 0.0;
  t.scale = 1;
  std::vector<RawTri> src(1);
  for (int k = 0; k < 3; ++k) {          // 3 点が同一直線上
    src[0].v[k][0] = static_cast<double>(k);
    src[0].v[k][1] = 0.0;
    src[0].v[k][2] = 0.0;
  }
  std::vector<ember::TriangleInput> dst;
  int bad = -1;
  all = CHECK(quantize_mesh(t, src, &dst, &bad) == QuantizeError::degenerate) && all;
  all = CHECK(bad == 0) && all;
  all = CHECK(dst.empty()) && all;
  if (all) bump("tool_degenerate_rejected");
}

// ---- TU5: アリーナの導出と確保 -------------------------------------------------
void t_arena() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  DerivedSizes sz;
  all = CHECK(derive_sizes(32, &sz)) && all;
  all = CHECK(sz.m == 93 && sz.leaves == 4372 && sz.nodes == 8743) && all;
  all = CHECK(sz.arena_bounds == 437103 && sz.leaf_bounds == 96) && all;
  all = CHECK(sz.poly_ub == 139904 && sz.bound_ub == 13430784) && all;
  all = CHECK(!derive_sizes(0, &sz)) && all;
  // ★ 統一案: 32 面固定の門は撤去済み。33 面は通り、arena_bounds の int 溢れ（f=600 等）で落ちる
  DerivedSizes sz33;
  all = CHECK(derive_sizes(33, &sz33)) && all;
  all = CHECK(!derive_sizes(600, &sz)) && all;
  if (all) bump("tool_arena_sizes");

  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena a;
  ArenaError e = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &a, &e)) && all;
  all = CHECK(a.max_faces() == 32) && all;
  // ★ 導出上界を超える要求は拒否する
  ember::BooleanCounts bad;
  bad.poly_count = 139905;
  bad.bound_count = 3;
  all = CHECK(!a.reserve_output(bad, &e) && e == ArenaError::too_large) && all;
  // ★ 空でも確保でき、器の論理サイズは count+1（非 null 要件）
  ember::BooleanCounts zero;
  zero.poly_count = 0;
  zero.bound_count = 0;
  const std::uint64_t g0 = a.generation();
  all = CHECK(a.reserve_output(zero, &e)) && all;
  all = CHECK(a.generation() == g0 + 1) && all;   // ★ 前の出力は失効した
  ember::PlanePools pools;
  ember::BooleanWork w;
  ember::OutputSoup out;
  a.bind(&pools, &w, &out);
  all = CHECK(out.polys != nullptr && out.bound_kind != nullptr && out.bound_index != nullptr) && all;
  if (all) bump("tool_arena_reserve");

  // ★ 確保失敗の出口: 借用出力を無効化する
  BooleanArena::invalidate(&out);
  all = CHECK(out.polys == nullptr && out.poly_capacity == 0 && out.poly_count == 0) && all;
  if (all) bump("tool_arena_invalidate");
}

// ---- TU5b: ★ 第 2 段 U2。一般の凸多角形（面あたり b 本）の容量導出と所有への接続 ----
//
// ★ 旧来の三角形専用経路（b = 3）は【同じ値】であること（互換の特殊化）。
// ★ ここが見るのは【容量の導出が所有・bind・出力上界へ届いているか】だけである。
//   ★★ 平面プール（sup_ / edg_）は大域の元三角形の数のままなので、
//     **b > 3 の器で一般のセルを実際に流せる、とは言えない**。幾何は流していない。
//   幾何そのものは `ember_a0_tests` の `a6_cell_general_leaf` が見る（役割を分ける）。
// ★ leaf_bounds と face_bounds は恒等的に同じ値（b + (f-1)b = f·b）なので、
//   両方を見ても独立な 2 件にはならない。
void t_arena_general() {
  bool all = true;
  // (1) b = 3 は旧値と一致する（★ 旧 derive_sizes は一般版の特殊化になった）
  DerivedSizes s3, g3;
  all = CHECK(derive_sizes(32, &s3)) && all;
  all = CHECK(derive_sizes_general(32, 3, &g3)) && all;
  all = CHECK(s3.m == g3.m && s3.leaves == g3.leaves && s3.nodes == g3.nodes) && all;
  all = CHECK(s3.arena_bounds == g3.arena_bounds && s3.leaf_bounds == g3.leaf_bounds) && all;
  all = CHECK(s3.poly_ub == g3.poly_ub && s3.bound_ub == g3.bound_ub) && all;
  all = CHECK(g3.face_bounds == 96 && g3.f == 32 && g3.b == 3) && all;

  // (2) b = 4 の導出（★ 設計案 §2.2 の式をそのまま手計算した値）
  //   f = 8, b = 4 → m = (8-1)*4 = 28、葉 = 1 + 28*29/2 = 407、節 = 1 + 2*406 = 813
  //   葉境界 = 4 + 28 = 32、アリーナ境界 = 4 + 406*(28+4+4) = 4 + 406*36 = 14620
  //   出力 <= 8*407 = 3256、境界 <= 3256*32 = 104192、面境界配列 = 8*4 = 32
  DerivedSizes g4;
  all = CHECK(derive_sizes_general(8, 4, &g4)) && all;
  all = CHECK(g4.m == 28 && g4.leaves == 407 && g4.nodes == 813) && all;
  all = CHECK(g4.leaf_bounds == 32 && g4.arena_bounds == 14620) && all;
  all = CHECK(g4.poly_ub == 3256 && g4.bound_ub == 104192 && g4.face_bounds == 32) && all;

  // (3) 入口の拒否（★ b < 3 は多角形にならない。f の上限は int 溢れ検査で統一）
  DerivedSizes bad;
  all = CHECK(!derive_sizes_general(8, 2, &bad)) && all;
  all = CHECK(!derive_sizes_general(0, 4, &bad)) && all;
  all = CHECK(derive_sizes_general(33, 4, &bad)) && all;
  all = CHECK(!derive_sizes_general(500, 4, &bad)) && all;
  if (all) bump("tool_arena_general_sizes");

  // (4) 所有・bind への接続: b = 4 の器が、面ごとの境界配列と前置和に届いていること
  bool all2 = true;
  ArenaLimits lim;
  lim.max_faces = 8;
  lim.max_bounds_per_face = 4;
  BooleanArena a4;
  ArenaError e = ArenaError::bad_limits;
  all2 = CHECK(BooleanArena::create(lim, &a4, &e)) && all2;
  all2 = CHECK(a4.sizes().b == 4 && a4.sizes().face_bounds == 32) && all2;
  ember::PlanePools pools;
  ember::BooleanWork w;
  ember::OutputSoup out;
  a4.bind(&pools, &w, &out);
  all2 = CHECK(w.bound_capacity == 32) && all2;            // ★ f·b
  all2 = CHECK(w.face_capacity == 8) && all2;
  all2 = CHECK(w.leaf_capacity == 32) && all2;             // ★ b + m
  all2 = CHECK(w.arena.bound_capacity == 14620) && all2;   // ★ b + (葉-1)(m+b+4)
  all2 = CHECK(w.arena.max_depth == 28) && all2;           // ★ m
  // ★ 前置和の原型が b 本間隔であること（未初期化を読ませない）
  bool spaced = w.face_bound_begin != nullptr;
  for (int i = 0; spaced && i <= 8; ++i) spaced = (w.face_bound_begin[i] == 4 * i);
  all2 = CHECK(spaced) && all2;
  // ★ 出力上界も b で決まる（reserve_output の門）
  ember::BooleanCounts over;
  over.poly_count = 3257;   // ★ f·葉 = 3256 を 1 つ超える
  over.bound_count = 0;
  all2 = CHECK(!a4.reserve_output(over, &e) && e == ArenaError::too_large) && all2;
  ember::BooleanCounts okc;
  okc.poly_count = 3256;
  okc.bound_count = 104192;
  all2 = CHECK(a4.reserve_output(okc, &e)) && all2;
  // ★ b < 3 の器は作らせない
  ArenaLimits lim2;
  lim2.max_faces = 8;
  lim2.max_bounds_per_face = 2;
  BooleanArena a2;
  all2 = CHECK(!BooleanArena::create(lim2, &a2, &e) && e == ArenaError::bad_limits) && all2;
  // ★ セル木モードで 32 面超（max_faces = 256）の器生成・fbb_ 3 刻み・全葉出力上界を確認
  {
    ArenaLimits lc;
    lc.max_faces = 256;
    lc.max_depth = 8;
    lc.max_cells = 127;          // max_leaves = 64
    lc.leaf_threshold = 4;
    lc.max_leaf_fragments = 4;   // 1 葉の上界: f=4, b=11 -> m=33, leaves=562, poly_ub=2248
    lc.max_fragments_total = 4096;
    lc.max_bounds_total = 32768;
    BooleanArena ac;
    ArenaError ec = ArenaError::bad_limits;
    all2 = CHECK(BooleanArena::create(lc, &ac, &ec)) && all2;
    ember::PlanePools cp; ember::BooleanWork cw2; ember::OutputSoup co;
    ac.bind(&cp, &cw2, &co);
    all2 = CHECK(cw2.face_capacity == 256 && cw2.bound_capacity == 768) && all2;
    bool cspaced = cw2.face_bound_begin != nullptr;
    for (int i = 0; cspaced && i <= 256; ++i) cspaced = (cw2.face_bound_begin[i] == 3 * i);
    all2 = CHECK(cspaced) && all2;
    // 1 葉分の上界（2248）を超える全葉合計（3000）がセル木モードでは受理されること
    ember::BooleanCounts multi;
    multi.poly_count = 3000;
    multi.bound_count = 12000;
    all2 = CHECK(ac.reserve_output(multi, &ec)) && all2;
  }
  if (all2) bump("tool_arena_general_bind");

  // (5) ★ B1: 出力の器は「件数 + 1」を確保して、その大きさを int の容量として公開する。
  //   ★ したがって件数は INT_MAX - 1 以下でなければならない。
  //   ★★ これは【純粋な算術の門】なので、巨大な確保をせずに直接検査する。
  //     小さい器では導出上界（poly_ub / bound_ub）の方が先に落ちるので、
  //     `reserve_output` 越しの拒否を**この門の検出器と取り違えない**。
  bool all3 = true;
  {
    const int kMax = 2147483647;
    ember::BooleanCounts c;
    c.poly_count = kMax; c.bound_count = 0;
    all3 = CHECK(!output_counts_fit_capacity(c)) && all3;   // ★ +1 が int へ戻せない
    c.poly_count = 0; c.bound_count = kMax;
    all3 = CHECK(!output_counts_fit_capacity(c)) && all3;
    c.poly_count = kMax - 1; c.bound_count = kMax - 1;
    all3 = CHECK(output_counts_fit_capacity(c)) && all3;    // ★ 端点は通る
    c.poly_count = -1; c.bound_count = 0;
    all3 = CHECK(!output_counts_fit_capacity(c)) && all3;
    c.poly_count = 0; c.bound_count = -1;
    all3 = CHECK(!output_counts_fit_capacity(c)) && all3;
    c.poly_count = 0; c.bound_count = 0;
    all3 = CHECK(output_counts_fit_capacity(c)) && all3;
  }
  // ★ 門が reserve_output の【確保より前】にあること。
  //   ★ 小さい器なので導出上界でも落ちる。ここで見るのは「確保しないで拒否が返る」ことだけで、
  //     この門【だけ】の検出器ではない（上の直接検査がその役目）。
  {
    ArenaLimits lim3;
    lim3.max_faces = 4;
    BooleanArena a3;
    ArenaError e3 = ArenaError::bad_limits;
    all3 = CHECK(BooleanArena::create(lim3, &a3, &e3)) && all3;
    ember::BooleanCounts huge;
    huge.poly_count = 2147483647; huge.bound_count = 0;
    all3 = CHECK(!a3.reserve_output(huge, &e3) && e3 == ArenaError::too_large) && all3;
    all3 = CHECK(!a3.reserved()) && all3;
  }
  if (all3) bump("tool_arena_output_limit");
}

// ---- TU5c: ★【一般所有器 → 一般葉の演算】の接続対照（仕様担当レビュー §5）------------
//
// ★★ これまで、一般の容量導出（所有器）と一般葉の演算（固定器）は【別々にしか】
//   確かめていなかった。両方の合格は「一般容量による演算」の代用にならない。
//   ここで **BooleanArena の導出・確保・bind・出力確保から `cell_execute` の
//   count / fill まで**を 1 本に通す。
//
// ★ 幾何は `ember_a0_tests` の `a6_cell_general_leaf` と同じ配置にする
//   （A = [0,8]^3 の中に B = [2,6]^3。subtract。★ 期待 12 枚・48 境界は第 3 回で実測済み）。
//   ★ 幾何の正しさ（向き・被覆）はそちらが独立判定で見る。**ここが見るのは接続**である。
//
// ★ 手順は CLI と同じ形にする: bind → 組立て → count → reserve_output → bind → 組立て → fill。
//   ★ reserve_output は出力の器を作り直すので、**bind と組立てをもう一度通す**必要がある。

static void tg_box(std::int64_t x0, std::int64_t y0, std::int64_t z0, std::int64_t x1,
                   std::int64_t y1, std::int64_t z1, std::vector<ember::TriangleInput>* out) {
  const std::int64_t q[6][4][3] = {
      {{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}},
      {{x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}},
      {{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}},
      {{x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}},
      {{x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}},
      {{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}},
  };
  for (int f = 0; f < 6; ++f) {
    const int idx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (int t = 0; t < 2; ++t) {
      ember::TriangleInput tri;
      for (int k = 0; k < 3; ++k)
        for (int c = 0; c < 3; ++c) tri.v[k][c] = q[f][idx[t][k]][c];
      out->push_back(tri);
    }
  }
}

// ★ 立方体の 1 面 = 四角形 1 枚の soup を、所有器が配った作業域の上に組み直す。
//   ★ 並びと向きの規約は `ember_a0_tests` の a6_make_quad_soup と同じ（面順・負側は反転）。
static void tg_make_quad_soup(ember::BooleanWork* w, const ember::PlanePools& p) {
  static const int tbl[3][4] = {{2, 4, 3, 5}, {4, 0, 5, 1}, {0, 2, 1, 3}};
  const int base[2] = {0, 12};
  for (int s2 = 0; s2 < 2; ++s2) {
    for (int k = 0; k < 6; ++k) {
      const int i = 6 * s2 + k;
      const int t0 = base[s2] + 2 * k;
      const int axis = k / 2;
      for (int j = 0; j < 4; ++j) {
        const int jj = ((k % 2) == 0) ? (3 - j) : j;   // ★ 負側の面は巡回順を反転
        const int nb = base[s2] + 2 * tbl[axis][jj];
        const int bpos = 4 * i + j;
        w->face_kind[bpos] = BoundKind::support;
        w->face_index[bpos] = 2 * nb;
        w->face_edge_ref[bpos].kind = BoundKind::support;
        w->face_edge_ref[bpos].index = 2 * nb;
        w->face_edge_ref[bpos].index_neg = 2 * (nb + 1) + 1;   // ★ index + 1 ではない
      }
      w->face_bound_begin[i] = 4 * i;
      w->face_bounds[i].kind = &w->face_kind[4 * i];
      w->face_bounds[i].index = &w->face_index[4 * i];
      w->face_bounds[i].edges = p.edges;
      w->face_bounds[i].supports = p.supports;
      w->face_bounds[i].count = 4;
      w->soup_faces[i].bounds = w->face_bounds[i];
      w->soup_faces[i].support_index = 2 * t0;
      w->soup_faces[i].dw = &w->face_dw[2 * t0];
      w->soup_faces[i].id = (s2 == 0) ? (50 + 2LL * k) : (100 + 2LL * k);
    }
  }
  w->face_bound_begin[12] = 48;
}

void t_arena_general_cell() {
  bool all = true;
  std::vector<ember::TriangleInput> A, B;
  tg_box(0, 0, 0, 8, 8, 8, &A);
  tg_box(2, 2, 2, 6, 6, 6, &B);
  ember::MeshInput MA, MB;
  MA.tris = A.data(); MA.count = static_cast<int>(A.size());
  MB.tris = B.data(); MB.count = static_cast<int>(B.size());
  all = CHECK(MA.count == 12 && MB.count == 12) && all;

  // ★ 所有器は【一般の境界数 b = 4】で作る（三角形専用の既定ではない）
  ArenaLimits lim;
  lim.max_faces = 24;
  lim.max_bounds_per_face = 4;
  BooleanArena arena;
  ArenaError e = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &e)) && all;
  all = CHECK(arena.sizes().b == 4 && arena.sizes().f == 24) && all;
  all = CHECK(arena.sizes().face_bounds == 96) && all;   // ★ f·b

  // ★ 組立て（boolean_build で平面を積んでから、四角形 12 枚へ組み直す）
  const auto assemble = [&](ember::PlanePools* p, ember::BooleanWork* w, ember::Box* bx,
                            ember::DefinedPoint* rf) {
    Fallible<int, ember::BooleanError> built = ember::boolean_build(MA, MB, p, w, bx, rf);
    if (!built.ok() || built.value() != 24) return false;
    tg_make_quad_soup(w, *p);
    w->ws.store.planes = p->supports;
    w->ws.store.prefix_count = p->support_count;
    w->ws.store.used = p->support_count;
    w->ws.store.capacity = p->support_capacity;
    return true;
  };
  const auto make_ctx = [&](const ember::PlanePools& p, ember::BooleanWork* w,
                            const ember::Box& bx, const ember::DefinedPoint& rf,
                            ember::PlaneArrays* pl, ember::Soup* sp, std::int64_t* wr,
                            ember::LocalContext* c) {
    pl->edges = p.edges; pl->supports = p.supports;
    sp->faces = w->soup_faces; sp->count = 12; sp->dim = ember::kBoolDim;
    c->soup = *sp; c->pl = *pl; c->box = bx; c->reference = rf;
    c->w_ref = wr; c->dim = ember::kBoolDim;
  };

  ember::PlanePools pools;
  ember::BooleanWork w;
  ember::OutputSoup out;
  arena.bind(&pools, &w, &out);
  // ★ 所有器が配った作業域が、一般の b で決まっていること
  all = CHECK(w.bound_capacity == 96 && w.face_capacity == 24) && all;
  all = CHECK(w.leaf_capacity == 4 + 23 * 4) && all;     // ★ b + m
  ember::Box bx; ember::DefinedPoint rf;
  const bool built1 = assemble(&pools, &w, &bx, &rf);
  all = CHECK(built1) && all;
  // ★ 組立てに失敗したら先へ進まない（ws.store が未設定のまま cell_execute へ入る）
  if (!built1) return;

  ember::PlaneArrays pl; ember::Soup sp; std::int64_t wr[ember::kBoolDim] = {0, 0};
  ember::LocalContext c;
  make_ctx(pools, &w, bx, rf, &pl, &sp, wr, &c);

  ember::BooleanDiagnostics d;
  ember::BooleanFailure f;
  out.poly_count = 0; out.bound_count = 0;
  ember::boolean_diag_reset(&d);
  ember::boolean_failure_reset(&f);
  Fallible<int, ember::BooleanError> rc = ember::cell_execute(
      c, 100, 200, ember::BoolOp::subtract, ember::BooleanPass::count, budget_fixed_v1(),
      &pools, &w, &out, &d, &f);
  all = CHECK(rc.ok()) && all;
  // ★ 診断は【count 走査】でも見る。★ 第 3 回に等号で裏づけられたのは count 側である
  //   （a6_cell_general_leaf は count 走査の diag を表明している）。
  all = CHECK(d.flipped == 6 && d.kept == 6 && d.dropped == 0) && all;
  all = CHECK(d.flipped_split == 0) && all;
  ember::BooleanCounts counts;
  counts.poly_count = out.poly_count;
  counts.bound_count = out.bound_count;
  // ★ 期待は a6_cell_general_leaf と同じ（第 3 回で実測済みの配置）
  all = CHECK(counts.poly_count == 12 && counts.bound_count == 48) && all;
  if (!(counts.poly_count == 12 && counts.bound_count == 48))
    std::printf("  [arena cell] count: poly=%d bound=%d\n", counts.poly_count, counts.bound_count);

  // ★ 数えた分だけ確保し直し、【束ね直してから】fill を回す（CLI と同じ手順）
  const std::uint64_t g0 = arena.generation();
  all = CHECK(arena.reserve_output(counts, &e)) && all;
  all = CHECK(arena.generation() == g0 + 1) && all;
  arena.bind(&pools, &w, &out);
  // ★ 器の論理サイズは count + 1（空出力でも data() が非 null であるため）
  all = CHECK(out.poly_capacity == counts.poly_count + 1) && all;
  all = CHECK(out.bound_capacity == counts.bound_count + 1) && all;
  // ★★ CLI（run.hpp）と同じく、製品へ渡す容量は【計数値ちょうど】へ絞る。
  //   ★ 絞らないと 1 枚ぶんの余白が残り、「1 枚多く書く」変異を容量側で捕まえられない。
  out.poly_capacity = counts.poly_count;
  out.bound_capacity = counts.bound_count;
  ember::Box bx2; ember::DefinedPoint rf2;
  const bool built2 = assemble(&pools, &w, &bx2, &rf2);
  all = CHECK(built2) && all;
  if (!built2) return;
  ember::PlaneArrays pl2; ember::Soup sp2; std::int64_t wr2[ember::kBoolDim] = {0, 0};
  ember::LocalContext c2;
  make_ctx(pools, &w, bx2, rf2, &pl2, &sp2, wr2, &c2);

  out.poly_count = 0; out.bound_count = 0;
  ember::boolean_diag_reset(&d);
  ember::boolean_failure_reset(&f);
  Fallible<int, ember::BooleanError> rf3 = ember::cell_execute(
      c2, 100, 200, ember::BoolOp::subtract, ember::BooleanPass::fill, budget_fixed_v1(),
      &pools, &w, &out, &d, &f);
  all = CHECK(rf3.ok()) && all;
  // ★ 二走査の件数が一致すること（＝ 所有器の確保が過不足なく効いている）
  all = CHECK(out.poly_count == counts.poly_count) && all;
  all = CHECK(out.bound_count == counts.bound_count) && all;
  // ★ 一般の葉であること（4 本の support 境界）と、向きの内訳
  bool quad = (out.poly_count == 12);
  for (int i = 0; quad && i < out.poly_count; ++i) quad = (out.polys[i].bounds_count == 4);
  for (int i = 0; quad && i < out.bound_count; ++i)
    quad = (out.bound_kind[i] == BoundKind::support);
  all = CHECK(quad) && all;
  // ★ fill 走査の診断も同じ値になること。★ 加算位置が走査で分岐しないことからの［導出］で、
  //   第 3 回に実測されたわけではない（あちらは count 側だけを表明している）。
  all = CHECK(d.flipped == 6 && d.kept == 6 && d.dropped == 0) && all;
  all = CHECK(d.flipped_split == 0) && all;
  if (all) bump("tool_arena_general_cell");
}

// ---- TU6: 端から端まで（箱 2 個の和・積・差）------------------------------------
void box_tris(double x0, double y0, double z0, double x1, double y1, double z1,
              std::vector<RawTri>* out) {
  const double q[6][4][3] = {
      {{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}},
      {{x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}},
      {{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}},
      {{x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}},
      {{x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}},
      {{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}},
  };
  for (int f = 0; f < 6; ++f) {
    const int idx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (int t = 0; t < 2; ++t) {
      RawTri tri;
      for (int k = 0; k < 3; ++k)
        for (int c = 0; c < 3; ++c) tri.v[k][c] = q[f][idx[t][k]][c];
      out->push_back(tri);
    }
  }
}

void t_end_to_end() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 2, 2, 2, &ra);
  box_tris(4, 4, 4, 6, 6, 6, &rb);
  Transform tr;
  all = CHECK(derive_transform(ra, rb, &tr) == QuantizeError::ok) && all;
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;
  all = CHECK(qa.size() == 12 && qb.size() == 12) && all;

  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;

  Failure f;
  RunOutput ro;
  // 和: 互いに素なので 24 枚
  all = CHECK(compute(qa, qb, ember::BoolOp::unite, false, tr, &arena, &f, &ro, false) == Exit::ok) && all;
  all = CHECK(ro.counts.poly_count == 24) && all;
  all = CHECK(!ro.exact_text.empty()) && all;
  // ★ 長さは期待文字列から導出する（数を手で書かない）
  all = CHECK(ro.exact_text.compare(0, std::strlen(kMagicLine), kMagicLine) == 0) && all;
  all = CHECK(ro.exact_text.find("\nmeshes 12 12\n") != std::string::npos) && all;  // ★ A と B の切れ目
  if (all) bump("tool_e2e_union");

  // ★ 決定性: 同じ入力・設定なら本文がバイト単位で同一
  RunOutput ro2;
  all = CHECK(compute(qa, qb, ember::BoolOp::unite, false, tr, &arena, &f, &ro2, false) == Exit::ok) && all;
  all = CHECK(ro.exact_text == ro2.exact_text) && all;
  if (all) bump("tool_deterministic");

  // 積: 正常な空（★ 成功であって失敗ではない）
  RunOutput ri;
  all = CHECK(compute(qa, qb, ember::BoolOp::intersect, false, tr, &arena, &f, &ri, false) == Exit::ok) && all;
  all = CHECK(ri.counts.poly_count == 0) && all;
  all = CHECK(ri.exact_text.find("\npolygons 0\n") != std::string::npos) && all;
  if (all) bump("tool_e2e_empty_is_success");

  // 差: A だけ
  RunOutput rs;
  all = CHECK(compute(qa, qb, ember::BoolOp::subtract, false, tr, &arena, &f, &rs, false) == Exit::ok) && all;
  all = CHECK(rs.counts.poly_count == 12) && all;
  if (all) bump("tool_e2e_subtract");

  // --dry-run: 計数だけで本文を作らない
  RunOutput rd;
  all = CHECK(compute(qa, qb, ember::BoolOp::unite, true, tr, &arena, &f, &rd, false) == Exit::ok) && all;
  all = CHECK(rd.counts.poly_count == 24 && rd.exact_text.empty() && rd.obj_text.empty()) && all;
  if (all) bump("tool_dry_run_writes_nothing");

  // 近似 export（★ 正しく丸めたとは主張しない）
  RunOutput rx;
  all = CHECK(compute(qa, qb, ember::BoolOp::unite, false, tr, &arena, &f, &rx, true) == Exit::ok) && all;
  all = CHECK(!rx.obj_text.empty()) && all;
  all = CHECK(rx.obj_text.find("staged rounding") != std::string::npos) && all;
  if (all) bump("tool_export_obj");
}

// ---- TU7: 斜めの面（★ 軸平行の箱だけを一般メッシュ対応の根拠にしない）----------
void t_slanted() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 4, 4, 4, &ra);
  // 斜めの四面体
  RawTri t0, t1, t2, t3;
  const double p[4][3] = {{1, 1, 1}, {3, 1, 1}, {1, 3, 1}, {1, 1, 3}};
  const int fidx[4][3] = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
  RawTri* tp[4] = {&t0, &t1, &t2, &t3};
  for (int i = 0; i < 4; ++i)
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 3; ++c) tp[i]->v[k][c] = p[fidx[i][k]][c];
  for (int i = 0; i < 4; ++i) rb.push_back(*tp[i]);

  Transform tr;
  all = CHECK(derive_transform(ra, rb, &tr) == QuantizeError::ok) && all;
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;

  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;
  Failure f;
  RunOutput ro;
  const Exit e = compute(qa, qb, ember::BoolOp::subtract, false, tr, &arena, &f, &ro, false);
  // ★ 期待値は「成功して、空でない出力になる」ことまでにする。
  //   面の被覆・向き・重複の独立判定は tool_judge（第 1 段の残り）で行う。
  all = CHECK(e == Exit::ok) && all;
  all = CHECK(ro.counts.poly_count > 0) && all;
  if (all) bump("tool_slanted_runs");
}

// ---- TU8: FP 実行環境の確認が入口で効く ----------------------------------------
void t_fp_guard() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  // ★ この試験が動いている時点で、環境は適合しているはずである。
  all = CHECK(check_fp_environment() == FpEnvError::ok) && all;
  all = CHECK(rounding_is_nearest()) && all;
  all = CHECK(subnormals_preserved()) && all;
  if (all) bump("tool_fp_environment");
}

// ★ 一時ディレクトリーの置き場。★ /tmp を決め打ちしない（TMPDIR に従う）。
//   ★ 3 か所（TU9・保存往復・TN5）を 1 本の道具へ寄せる。片方だけ TMPDIR 対応、を作らない。
std::string temp_dir_base() {
  const char* base = getenv("TMPDIR");
  std::string d((base != nullptr && base[0] != '\0') ? base : "/tmp");
  while (d.size() > 1 && d[d.size() - 1] == '/') d.erase(d.size() - 1);
  return d;
}

// 専用の一時ディレクトリーを作る。失敗したら false（理由も出す）。
bool make_temp_dir(const char* tag, std::string* out) {
  if (out == nullptr) return false;
  const std::string tmpl = temp_dir_base() + "/ember-tool-" + tag + "-XXXXXX";
  std::vector<char> buf(tmpl.begin(), tmpl.end());
  buf.push_back('\0');
  const char* dir = ::mkdtemp(buf.data());
  if (dir == nullptr) {
    std::printf("make_temp_dir(%s): mkdtemp failed (errno=%d)\n", tag, errno);
    return false;
  }
  out->assign(dir);
  return true;
}

// ---- TU9: パスの同一性 ---------------------------------------------------------
void t_path_identity() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  const std::string base = temp_dir_base();
  const PathId a = probe_path(base);
  all = CHECK(a.probe == PathProbe::exists) && all;
  const PathId b = probe_path(base);
  all = CHECK(same_entity(a, b)) && all;
  // ★ 専用ディレクトリーを作ってから見る（前回の残骸や他の利用者に依存させない）
  std::string dirs;
  all = CHECK(make_temp_dir("test", &dirs)) && all;
  if (dirs.empty()) return;
  const char* dir = dirs.c_str();
  const std::string p1 = dirs + "/no-such-1";
  const std::string p2 = dirs + "/no-such-2";
  const PathId m1 = probe_path(p1);
  const PathId m2 = probe_path(p1);
  const PathId m3 = probe_path(p2);
  all = CHECK(m1.probe == PathProbe::missing) && all;
  all = CHECK(same_entity(m1, m2)) && all;      // ★ 親 + ベース名で同じ
  all = CHECK(!same_entity(m1, m3)) && all;
  all = CHECK(!same_entity(a, m1)) && all;      // ★ 存在と未存在は同一とは言えない
  all = CHECK(::rmdir(dir) == 0) && all;
  if (all) bump("tool_path_identity");
}

// ---- TU13: ★ 測定器の較正（既知の答えが出るかを先に確かめる）------------------
//
// ★ judge の体積式と soup_volume6 は同じ定型を 2 度書いたものなので、
//   【定型そのものの系統誤り（符号反転など）は両辺で相殺して見えない】。
//   既知の値で soup_volume6 を先に較正する。
void t_volume_calibration() {
  bool all = true;
  // 一辺 L の軸平行な箱（外向き）。6V = 6 L^3。
  const long L = 3;
  std::vector<RawTri> rb;
  box_tris(0, 0, 0, static_cast<double>(L), static_cast<double>(L), static_cast<double>(L), &rb);
  Transform id;
  id.origin[0] = 0.0; id.origin[1] = 0.0; id.origin[2] = 0.0;
  id.scale = 1;
  std::vector<ember::TriangleInput> q;
  int bad = -1;
  all = CHECK(quantize_mesh(id, rb, &q, &bad) == QuantizeError::ok) && all;
  all = CHECK(q.size() == 12) && all;
  const oracle::Q v6 = tool_judge::soup_volume6(q);
  oracle::Q want;
  mpq_set_si(want.v, 6 * L * L * L, 1);
  all = CHECK(mpq_cmp(v6.v, want.v) == 0) && all;   // ★ 6 * 27 = 162
  // ★ 向きを反転した箱では符号が逆になること（符号の規約が効いている証拠）
  std::vector<ember::TriangleInput> qflip = q;
  for (std::size_t i = 0; i < qflip.size(); ++i)
    for (int c = 0; c < 3; ++c) {
      const std::int64_t t = qflip[i].v[1][c];
      qflip[i].v[1][c] = qflip[i].v[2][c];
      qflip[i].v[2][c] = t;
    }
  const oracle::Q vneg = tool_judge::soup_volume6(qflip);
  oracle::Q negwant;
  mpq_neg(negwant.v, want.v);
  all = CHECK(mpq_cmp(vneg.v, negwant.v) == 0) && all;
  if (all) bump("tool_volume_calibration");
}

// ---- 期待領域を組む道具（★ 恒等変換で回すので、量子化座標＝元の整数座標）----------
// ファイルの全文を読む（★ 部分比較にしない。★ 読取りエラーを「空」と混ぜない）
bool read_all_checked(const std::string& path, std::string* out) {
  if (out == nullptr) return false;
  out->clear();
  std::FILE* fp = std::fopen(path.c_str(), "rb");
  if (fp == nullptr) return false;
  char buf[4096];
  for (;;) {
    const std::size_t n = std::fread(buf, 1, sizeof(buf), fp);
    out->append(buf, n);
    if (n < sizeof(buf)) break;
  }
  const bool bad = (std::ferror(fp) != 0);   // ★ 短い読みが「終わり」とは限らない
  std::fclose(fp);
  return !bad;
}

std::string read_all(const std::string& path) {
  std::string out;
  if (!read_all_checked(path, &out)) return std::string("<read failed>");
  return out;
}

// ★ 保存経路を通してから読み戻す。★ 製品の ro.exact_text を直に判定へ渡さない。
//   ★ 一時ディレクトリーは TMPDIR に従う（/tmp を決め打ちしない）。
bool save_round_trip(const std::string& text, std::string* out) {
  if (out == nullptr) return false;
  out->clear();
  std::string dirs;
  if (!make_temp_dir("soup", &dirs)) return false;
  const char* dir = dirs.c_str();
  const std::string path = dirs + "/out.soup";
  const SaveOutcome so = publish_atomically(path, text);
  bool ok = so.ok && so.published;                 // ★ 保存の成功を確かめる
  if (!ok) std::printf("save_round_trip: save failed (stage=%d errno=%d)\n",
                       static_cast<int>(so.stage), so.err);
  if (ok) {
    ok = read_all_checked(path, out);              // ★ 読込みの成功も確かめる
    if (!ok) std::printf("save_round_trip: read failed\n");
  }
  if (ok) {
    ok = (*out == text);                           // ★ 往復で全文一致
    if (!ok) std::printf("save_round_trip: round-trip mismatch\n");
  }
  ::unlink(path.c_str());
  // ★ 後始末が効いていること（一時ファイルが残れば ENOTEMPTY で失敗する）
  if (::rmdir(dir) != 0) { std::printf("save_round_trip: rmdir failed\n"); ok = false; }
  return ok;
}

namespace reg {
using tool_regions::Region;
using V = std::array<long, 3>;

Transform identity() {
  Transform t;
  t.origin[0] = 0.0; t.origin[1] = 0.0; t.origin[2] = 0.0;
  t.scale = 1;
  return t;
}

// 軸平行な箱の 6 面（外向き）
void box_regions(long x0, long y0, long z0, long x1, long y1, long z1,
                 std::vector<Region>* out) {
  out->push_back(tool_regions::make_region(-1, 0, 0,
      {V{x0,y0,z0}, V{x0,y0,z1}, V{x0,y1,z1}, V{x0,y1,z0}}));
  out->push_back(tool_regions::make_region(1, 0, 0,
      {V{x1,y0,z0}, V{x1,y1,z0}, V{x1,y1,z1}, V{x1,y0,z1}}));
  out->push_back(tool_regions::make_region(0, -1, 0,
      {V{x0,y0,z0}, V{x1,y0,z0}, V{x1,y0,z1}, V{x0,y0,z1}}));
  out->push_back(tool_regions::make_region(0, 1, 0,
      {V{x0,y1,z0}, V{x0,y1,z1}, V{x1,y1,z1}, V{x1,y1,z0}}));
  out->push_back(tool_regions::make_region(0, 0, -1,
      {V{x0,y0,z0}, V{x0,y1,z0}, V{x1,y1,z0}, V{x1,y0,z0}}));
  out->push_back(tool_regions::make_region(0, 0, 1,
      {V{x0,y0,z1}, V{x1,y0,z1}, V{x1,y1,z1}, V{x0,y1,z1}}));
}

// ★ 恒等変換で回し、【実ファイルへ保存してから読み戻して】判定に渡す。
//   ★ ro->exact_text を直に解析しない（保存経路まで含めて検査するため）。
bool run_identity(const std::vector<RawTri>& ra, const std::vector<RawTri>& rb,
                  ember::BoolOp op, tool_judge::Soup* soup, RunOutput* ro) {
  // ★ 失敗の理由を握り潰さない（どの段で落ちたかを出す）
  const Transform tr = identity();
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  if (quantize_mesh(tr, ra, &qa, &bad) != QuantizeError::ok) {
    std::printf("run_identity: quantize(A) failed at tri %d\n", bad);
    return false;
  }
  if (quantize_mesh(tr, rb, &qb, &bad) != QuantizeError::ok) {
    std::printf("run_identity: quantize(B) failed at tri %d\n", bad);
    return false;
  }
  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  if (!BooleanArena::create(lim, &arena, &ae)) {
    std::printf("run_identity: arena create failed (ae=%d)\n", static_cast<int>(ae));
    return false;
  }
  Failure f;
  const Exit ce = compute(qa, qb, op, false, tr, &arena, &f, ro, false);
  if (ce != Exit::ok) {
    std::printf("run_identity: compute failed (exit=%d)\n", static_cast<int>(ce));
    return false;
  }

  std::string text;
  if (!save_round_trip(ro->exact_text, &text)) return false;
  *soup = tool_judge::read_soup(text);             // ★ 【ファイルの中身】を判定する
  return soup->ok;
}


// ★★ 第 2 段（セル木）で同じ入力を回す。★ 器の上限で【必ず分割が起きる】ようにする。
bool run_identity_cells(const std::vector<RawTri>& ra, const std::vector<RawTri>& rb,
                        ember::BoolOp op, int leaf_fragments, int depth,
                        tool_judge::Soup* soup, RunOutput* ro) {
  const Transform tr = identity();
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  if (quantize_mesh(tr, ra, &qa, &bad) != QuantizeError::ok) {
    std::printf("run_identity_cells: quantize(A) failed at tri %d\n", bad);
    return false;
  }
  if (quantize_mesh(tr, rb, &qb, &bad) != QuantizeError::ok) {
    std::printf("run_identity_cells: quantize(B) failed at tri %d\n", bad);
    return false;
  }
  ArenaLimits lim;
  lim.max_faces = 32;
  lim.max_depth = depth;
  lim.max_cells = 2 * (1 << depth);              // ★ 緩い上界（S_max = N − 1 を使う）
  lim.leaf_threshold = leaf_fragments;          // ★ 葉閾値 L と葉の資源上限を同じ値にする
  lim.max_leaf_fragments = leaf_fragments;
  lim.max_fragments_total = 64LL * lim.max_cells;
  lim.max_bounds_total = lim.max_fragments_total * (3 + depth);
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  if (!BooleanArena::create(lim, &arena, &ae)) {
    std::printf("run_identity_cells: arena create failed (ae=%d)\n", static_cast<int>(ae));
    return false;
  }
  Failure f;
  const Exit ce = compute(qa, qb, op, false, tr, &arena, &f, ro, false);
  if (ce != Exit::ok) {
    std::printf("run_identity_cells: compute failed (exit=%d stage=%d)\n",
                static_cast<int>(ce), f.has_stage ? static_cast<int>(f.stage) : -1);
    return false;
  }
  std::string text;
  if (!save_round_trip(ro->exact_text, &text)) return false;
  *soup = tool_judge::read_soup(text);
  return soup->ok;
}

}  // namespace reg

// ---- TP6: ★ 両方が空の入力を、変換導出から読戻しまで【通しで】接続する ------------
//
// ★ 量子化の分岐だけを見ても TP6 にはならない。空入力は
//   「成功の空出力」（src/ember/boolean.hpp の boolean_execute: total == 0 で success(0)）
//   なので、正常終了・両件数 0・【変換情報を含む空の保存本文】まで見る。
void t_empty_both_inputs() {
  bool all = true;
  const std::vector<RawTri> ra, rb;        // ★ 両方とも空

  // 1. 変換の導出（参照頂点 0 個の経路）
  Transform tr;
  all = CHECK(derive_transform(ra, rb, &tr) == QuantizeError::ok) && all;
  all = CHECK(tr.scale == 1) && all;
  all = CHECK(tr.origin[0] == 0.0 && tr.origin[1] == 0.0 && tr.origin[2] == 0.0) && all;

  // 2. 量子化（空のまま通る）
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;
  all = CHECK(qa.empty() && qb.empty()) && all;

  // 3. compute（★ 失敗ではなく【成功の空出力】であること）
  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;
  Failure f;
  RunOutput ro;
  const Exit e = compute(qa, qb, ember::BoolOp::unite, false, tr, &arena, &f, &ro, false);
  all = CHECK(e == Exit::ok) && all;
  all = CHECK(f.code == Exit::ok) && all;
  all = CHECK(ro.counts.poly_count == 0 && ro.counts.bound_count == 0) && all;
  // ★ --dry-run ではないので、本文は【空ではなく】「空の soup」が組まれていること
  all = CHECK(!ro.exact_text.empty()) && all;
  if (!all) return;

  // 4. 保存 → 読戻し（★ 空出力でも保存経路が通ること）
  std::string text;
  all = CHECK(save_round_trip(ro.exact_text, &text)) && all;

  // 5. 本文の形（★ 変換情報が入っていること。件数だけの確認にしない）
  all = CHECK(text.compare(0, std::strlen(kMagicLine), kMagicLine) == 0) && all;
  all = CHECK(text.find("\nmeshes 0 0\n") != std::string::npos) && all;
  all = CHECK(text.find("\nsupports 0\n") != std::string::npos) && all;
  all = CHECK(text.find("\nedges 0\n") != std::string::npos) && all;
  all = CHECK(text.find("\npolygons 0\n") != std::string::npos) && all;
  all = CHECK(text.find(" rounding half_even\n") != std::string::npos) && all;

  // 6. 別実装の読み手で読み戻す（★ 変換情報が往復すること）
  const tool_judge::Soup soup = tool_judge::read_soup(text);
  all = CHECK(soup.ok) && all;
  if (soup.ok) {
    all = CHECK(soup.scale == tr.scale) && all;
    for (int c = 0; c < 3; ++c) all = CHECK(soup.origin[c] == tr.origin[c]) && all;
    all = CHECK(soup.faces_a == 0 && soup.faces_b == 0) && all;
    all = CHECK(soup.supports.empty() && soup.edges.empty()) && all;
    all = CHECK(soup.polys.empty()) && all;
  }
  if (all) bump("tool_empty_both_inputs");
}

// ---- TP1: 3 演算を、保存済みファイルと期待有理面領域で照合する -------------------
void t_regions_three_ops() {
  bool all = true;
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 2, 2, 2, &ra);
  box_tris(4, 4, 4, 6, 6, 6, &rb);

  // 和: 2 箱の 12 面すべて
  {
    tool_judge::Soup soup;
    RunOutput ro;
    if (!CHECK(reg::run_identity(ra, rb, ember::BoolOp::unite, &soup, &ro))) return;
    std::vector<tool_regions::Region> want;
    reg::box_regions(0, 0, 0, 2, 2, 2, &want);
    reg::box_regions(4, 4, 4, 6, 6, 6, &want);
    const tool_regions::RegionReport rr = tool_regions::judge_regions(soup, want);
    if (!rr.ok) std::printf("regions(unite): %s\n", rr.err.c_str());
    all = CHECK(rr.ok) && all;
    all = CHECK(rr.checked == 24) && all;
    // ★ 計数器の較正: 整数座標の箱 2 個では切断が起きないので、有理頂点は 0 でなければならない。
    all = CHECK(rr.rational_vertices == 0) && all;
  }
  // 積: 正常な空
  {
    tool_judge::Soup soup;
    RunOutput ro;
    if (!CHECK(reg::run_identity(ra, rb, ember::BoolOp::intersect, &soup, &ro))) return;
    all = CHECK(soup.polys.empty()) && all;
    const std::vector<tool_regions::Region> none;
    const tool_regions::RegionReport rr = tool_regions::judge_regions(soup, none);
    all = CHECK(rr.ok) && all;
  }
  // 差: A の 6 面だけ
  {
    tool_judge::Soup soup;
    RunOutput ro;
    if (!CHECK(reg::run_identity(ra, rb, ember::BoolOp::subtract, &soup, &ro))) return;
    std::vector<tool_regions::Region> want;
    reg::box_regions(0, 0, 0, 2, 2, 2, &want);
    const tool_regions::RegionReport rr = tool_regions::judge_regions(soup, want);
    if (!rr.ok) std::printf("regions(subtract): %s\n", rr.err.c_str());
    all = CHECK(rr.ok) && all;
    all = CHECK(rr.checked == 12) && all;
  }
  if (all) bump("tool_regions_three_ops");
}

// ---- ⑦ 第 2 段の通し検証: セル木で分割しても【同じ立体】が出る -----------------------
//
// ★★ 「分割あり／なしの一致」は、大きさや見た目ではなく **独立判定**で見る（設計案 §3.2）。
//   期待有理面領域（`tool_regions`）に対して、被覆・向き・重なり・平面所属を照合する。
// ★ 器の上限で【必ず分割が起きる】ようにする（葉 12 面片 ＜ 根 24 面片）。
// ★★ 番人: 分割が実際に起きたことを【診断】で確かめる。起きていなければ、
//   この試験は第 1 段と同じ経路を通っただけで、セル木について何も言っていない。
// ★★ この配置の分割は【面片を 1 枚も切らない】（2 箱は互いに素で、分離平面が間を通る）。
//   ★ **切断を伴う分割はまだ通らない**（下の既知残件）。ここで確かめているのは
//     「セル木を通しても同じ立体が出る」ことと「引継ぎが壊れていない」ことである。
// ★★ **いまの限界**: 葉をさらに小さくして木を深くすると、葉の分類が
//   `exhausted_leaf` になる配置がある（`docs/IMPL.md` の「セル木の既知残件」）。
//   ★ ここは **実際に通る範囲**だけを固定試験にする。深い木は残件として別に記録する。
void t_cells_regions() {
  bool all = true;
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 2, 2, 2, &ra);
  box_tris(4, 4, 4, 6, 6, 6, &rb);

  // (1) 和: 2 箱の 12 面すべて。★ 葉を 12 面片に絞るので、24 面片の根は必ず分割される。
  {
    tool_judge::Soup soup;
    RunOutput ro;
    if (!CHECK(reg::run_identity_cells(ra, rb, ember::BoolOp::unite, 12, 4, &soup, &ro))) return;
    std::vector<tool_regions::Region> want;
    reg::box_regions(0, 0, 0, 2, 2, 2, &want);
    reg::box_regions(4, 4, 4, 6, 6, 6, &want);
    const tool_regions::RegionReport rr = tool_regions::judge_regions(soup, want);
    if (!rr.ok) std::printf("cells(unite): %s\n", rr.err.c_str());
    all = CHECK(rr.ok) && all;
    // ★ 面領域は同じでも、分割で【片数は増える】。24 枚ちょうどとは限らない。
    all = CHECK(rr.checked >= 24) && all;
    all = CHECK(ro.counts.poly_count == rr.checked) && all;
    // ★ 番人（セル木を実際に通り、実際に分割した）
    all = CHECK(ro.used_cells) && all;
    all = CHECK(ro.cells.splits >= 1) && all;
    all = CHECK(ro.cells.cells >= 3) && all;
    all = CHECK(ro.cells.leaves >= 2) && all;
    all = CHECK(ro.cells.depth_seen >= 1) && all;
    // ★ 分離戦略（論文の候補）が発火したこと。★ フォールバックだけなら別の道を通っている
    all = CHECK(ro.cells.split_separating >= 1) && all;
    // ★ この配置は【面片を 1 枚も切らない】。切れば累積の面片・境界が増える。
    //   ★ 将来ここで切断が起きるようになったら、この検査が教える。
    all = CHECK(ro.cells.fragments_made == 24 + 24) && all;   // 根 24 ＋ 子 12+12
    all = CHECK(ro.cells.bounds_made == 3 * 48) && all;       // ★ 境界は 3 本のまま
  }
  // (2) 積: 互いに素なので空。★ 分割しても空のままであること。
  {
    tool_judge::Soup soup;
    RunOutput ro;
    if (!CHECK(reg::run_identity_cells(ra, rb, ember::BoolOp::intersect, 12, 4, &soup, &ro)))
      return;
    all = CHECK(soup.polys.empty()) && all;
    all = CHECK(ro.used_cells && ro.cells.splits >= 1) && all;   // ★ 番人
    const std::vector<tool_regions::Region> none;
    all = CHECK(tool_regions::judge_regions(soup, none).ok) && all;
  }
  // (3) 差: A の 6 面だけ
  {
    tool_judge::Soup soup;
    RunOutput ro;
    if (!CHECK(reg::run_identity_cells(ra, rb, ember::BoolOp::subtract, 12, 4, &soup, &ro)))
      return;
    std::vector<tool_regions::Region> want;
    reg::box_regions(0, 0, 0, 2, 2, 2, &want);
    const tool_regions::RegionReport rr = tool_regions::judge_regions(soup, want);
    if (!rr.ok) std::printf("cells(subtract): %s\n", rr.err.c_str());
    all = CHECK(rr.ok) && all;
    all = CHECK(rr.checked >= 12) && all;
    all = CHECK(ro.used_cells && ro.cells.splits >= 1) && all;   // ★ 番人
  }
  if (all) bump("tool_cells_regions");
}

// ---- ⑤ 資源上限の負の対照（★ `whole_execute` を直接呼ぶ）-----------------------
//
// ★★ 上限は「演算の前」に効かなければ意味がない。★ それぞれ【別の理由】で落ちること、
//   および **診断ポインタが無くても累積上限が効くこと**（R5 の検出器）を見る。
void t_cells_limits() {
  label_table_reset();
  bool all = true;
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 2, 2, 2, &ra);
  box_tris(4, 4, 4, 6, 6, 6, &rb);
  const Transform tr = reg::identity();
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK_L("L_pre_q1", quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK_L("L_pre_q2", quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;
  ember::MeshInput A, B;
  A.tris = qa.data(); A.count = static_cast<int>(qa.size());
  B.tris = qb.data(); B.count = static_cast<int>(qb.size());

  // ★ 器は 2 つ: 葉の作業域 12（base）と 24（big）。★ 上限の判定は【器の大きさと独立】に見る。
  const auto make = [&](int leaf_cap, BooleanArena* arena) {
    ArenaLimits lim;
    lim.max_faces = 32;
    lim.max_depth = 4;
    lim.max_cells = 32;
    lim.leaf_threshold = 12;
    lim.max_leaf_fragments = leaf_cap;
    lim.max_fragments_total = 4096;
    lim.max_bounds_total = 16384;
    ArenaError ae = ArenaError::bad_limits;
    return BooleanArena::create(lim, arena, &ae);
  };
  BooleanArena arena, big;
  const bool mk12 = CHECK_L("L_pre_mk12", make(12, &arena));
  const bool mk24 = CHECK_L("L_pre_mk24", make(24, &big));
  all = mk12 && mk24 && all;

  if (mk12 && mk24) {
    // ★ 上限だけを絞って呼ぶ（★ 器の不足と上限の発火を分ける）。
    //   各 *_cap >= 0 なら、対応する器の容量を【わざと小さく】見せる（順序の検出器）。
    const auto call = [&](BooleanArena& ar, const ember::CellLimits& cl, bool with_diag,
                          ember::CellFailure* cf, ember::CellDiagnostics* cd_out = nullptr,
                          int frag_cap = -1, int sup_cap = -1, int frame_cap = -1,
                          int face_cap = -1, int bound_cap = -1, int cw_bound_cap = -1,
                          const ember::MeshInput* custom_a = nullptr,
                          const ember::MeshInput* custom_b = nullptr) {
      ember::PlanePools pools;
      ember::BooleanWork work;
      ember::OutputSoup out;
      ember::CellWork cw;
      ar.bind(&pools, &work, &out);
      ar.bind_cells(&cw);
      if (frag_cap >= 0) cw.frag_capacity = frag_cap;
      if (sup_cap >= 0) pools.support_capacity = sup_cap;     // ★ 予約域／プールが足りない平面プール
      if (frame_cap >= 0) cw.frame_capacity = frame_cap;      // ★ 枠が足りない明示スタック
      if (face_cap >= 0) work.face_capacity = face_cap;       // ★ 第 1 段の面容量（C1）
      if (bound_cap >= 0) work.bound_capacity = bound_cap;    // ★ 第 1 段の境界容量（C2）
      if (cw_bound_cap >= 0) cw.bound_capacity = cw_bound_cap;  // ★ セル木の境界容量（C4）
      ember::BooleanDiagnostics bd;
      ember::CellDiagnostics cd;
      ember::cell_failure_reset(cf);
      const ember::MeshInput& ma = (custom_a != nullptr) ? *custom_a : A;
      const ember::MeshInput& mb = (custom_b != nullptr) ? *custom_b : B;
      const auto r = ember::whole_execute(ma, mb, ember::BoolOp::unite, ember::BooleanPass::count,
                                          cl, budget_fixed_v1(), &pools, &work, &cw, &out, &bd,
                                          with_diag ? &cd : nullptr, cf);
      if (cd_out != nullptr) *cd_out = cd;
      return r;
    };
    const ember::CellLimits base = arena.cell_limits();
    const ember::CellLimits base24 = big.cell_limits();
    all = CHECK_L("L_pre_base", base.leaf_threshold == 12 && base.max_leaf_fragments == 12) && all;
    all = CHECK_L("L_pre_big", base24.leaf_threshold == 12 && base24.max_leaf_fragments == 24) && all;

    // (a) 正の基準: この上限なら通る（24 面片の根を 12 面片以下へ分ける）
    {
      ember::CellFailure cf;
      ember::CellDiagnostics cd;
      all = CHECK_L("L_a_ok", call(arena, base, true, &cf, &cd).ok()) && all;
      all = CHECK_L("L_a_split", cd.splits >= 1) && all;
    }
    // (b) ★★ S1 の検出器: 葉閾値 L と葉の資源上限は【別の制御】である。
    {
      ember::CellFailure cf;
      ember::CellDiagnostics cd;
      all = CHECK_L("L_b_ok12", call(big, base24, true, &cf, &cd).ok()) && all;
      all = CHECK_L("L_b_split12", cd.splits >= 1 && cd.leaves >= 2) && all;
      ember::CellLimits cl = base24;
      cl.leaf_threshold = 24;
      ember::CellFailure cf2;
      ember::CellDiagnostics cd2;
      all = CHECK_L("L_b_ok24", call(big, cl, true, &cf2, &cd2).ok()) && all;
      all = CHECK_L("L_b_leaf24", cd2.splits == 0 && cd2.leaves == 1 && cd2.cells == 1) && all;
    }
    // (c) 葉の資源上限（★ L = 24 で根を葉にすると決めた後、上限 6 を超えるので失敗）
    {
      ember::CellLimits cl = base;
      cl.leaf_threshold = 24;
      cl.max_leaf_fragments = 6;
      ember::CellFailure cf;
      const auto r = call(arena, cl, true, &cf);
      all = CHECK_L("L_c_err", r.has_error(ember::CellError::limit_fragments)) && all;
      all = CHECK_L("L_c_pos", cf.has_cell && cf.fragments == 24 && cf.depth == 0) && all;
    }
    // (d) ★★ S3 の検出器: 深さの上限は【分割すると決めた後】に検査し、葉へ戻らず失敗する。
    {
      ember::CellLimits cl = base;
      cl.max_depth = 0;
      ember::CellFailure cf;
      const auto r = call(arena, cl, true, &cf);
      all = CHECK_L("L_d_err", r.has_error(ember::CellError::limit_depth)) && all;
      all = CHECK_L("L_d_pos", cf.has_cell && cf.depth == 0 && cf.fragments == 24) && all;
      ember::CellLimits cl2 = base24;
      cl2.max_depth = 0;
      ember::CellFailure cf2;
      all = CHECK_L("L_d_big", call(big, cl2, true, &cf2).has_error(ember::CellError::limit_depth)) && all;
    }
    // (e) セル数の上限（★ 分割しようとした時点で落ちる）
    {
      ember::CellLimits cl = base;
      cl.max_cells = 1;
      ember::CellFailure cf;
      all = CHECK_L("L_e_err", call(arena, cl, true, &cf).has_error(ember::CellError::limit_cells)) && all;
      all = CHECK_L("L_e_pos", cf.has_cell && cf.depth == 0) && all;
    }
    // (f) 累積の面片数（★ 根 24 ＋ 子 24 = 48 なので 30 では足りない。分割の時点で落ちる）
    {
      ember::CellLimits cl = base;
      cl.max_fragments_total = 30;
      ember::CellFailure cf;
      all = CHECK_L("L_f_err", call(arena, cl, true, &cf).has_error(ember::CellError::limit_fragments)) && all;
      all = CHECK_L("L_f_pos", cf.has_cell && cf.depth == 0 && cf.fragments == 24) && all;
      ember::CellFailure cf2;
      all = CHECK_L("L_f_nodiag", call(arena, cl, false, &cf2).has_error(ember::CellError::limit_fragments)) && all;
    }
    // (g) 累積の境界数（★ 根だけで 72、子で +72）
    {
      ember::CellLimits cl = base;
      cl.max_bounds_total = 100;
      ember::CellFailure cf;
      all = CHECK_L("L_g_err", call(arena, cl, true, &cf).has_error(ember::CellError::limit_bounds)) && all;
      all = CHECK_L("L_g_pos", cf.has_cell && cf.depth == 0 && cf.fragments == 24) && all;
      ember::CellFailure cf2;
      all = CHECK_L("L_g_nodiag", call(arena, cl, false, &cf2).has_error(ember::CellError::limit_bounds)) && all;
    }
    // (h) ★★ S4 / F1 の検出器: 根の累積量も【生成の前（boolean_build より前）】に上限と照合する。
    {
      ember::CellLimits cl = base24;
      cl.leaf_threshold = 24;
      cl.max_fragments_total = 23;
      ember::CellFailure cf;
      all = CHECK_L("L_h_cf_err", call(big, cl, true, &cf).has_error(ember::CellError::limit_fragments)) && all;
      all = CHECK_L("L_h_cf_pos", cf.has_cell && cf.depth == 0 && cf.fragments == 24) && all;
      ember::CellFailure cf2;
      all = CHECK_L("L_h_cf2", call(big, cl, false, &cf2).has_error(ember::CellError::limit_fragments)) && all;
      // ★ 上限ちょうど（24 / 72）は通す
      cl.max_fragments_total = 24;
      cl.max_bounds_total = 72;
      ember::CellFailure cf3;
      all = CHECK_L("L_h_cf3", call(big, cl, true, &cf3).ok()) && all;
      // 境界
      ember::CellLimits cb = base24;
      cb.leaf_threshold = 24;
      cb.max_bounds_total = 71;
      ember::CellFailure cf4;
      all = CHECK_L("L_h_cf4", call(big, cb, true, &cf4).has_error(ember::CellError::limit_bounds)) && all;
      ember::CellFailure cf5;
      all = CHECK_L("L_h_cf5", call(big, cb, false, &cf5).has_error(ember::CellError::limit_bounds)) && all;
      // ★ 器の容量と独立であること: 面片アリーナ 10
      ember::CellLimits c23 = cl;
      c23.max_fragments_total = 23;
      ember::CellFailure cf6;
      all = CHECK_L("L_h_cf6", call(big, c23, true, &cf6, nullptr, 10)
                                   .has_error(ember::CellError::limit_fragments)) && all;
      ember::CellFailure cf7;
      all = CHECK_L("L_h_cf7_err", call(big, cl, true, &cf7, nullptr, 10)
                                       .has_error(ember::CellError::insufficient_capacity)) && all;
      all = CHECK_L("L_h_cf7_pos", cf7.has_cell && cf7.depth == 0 && cf7.fragments == 24) && all;
      // ★ 平面プール（予約域の充填 59）と枠（0）
      ember::CellFailure cf8, cf9, cf10, cf11;
      all = CHECK_L("L_h_cf8", call(big, c23, true, &cf8, nullptr, -1, 59)
                                   .has_error(ember::CellError::limit_fragments)) && all;
      all = CHECK_L("L_h_cf9", call(big, cl, true, &cf9, nullptr, -1, 59)
                                   .has_error(ember::CellError::insufficient_capacity)) && all;
      all = CHECK_L("L_h_cf10", call(big, c23, true, &cf10, nullptr, -1, -1, 0)
                                    .has_error(ember::CellError::limit_fragments)) && all;
      all = CHECK_L("L_h_cf11", call(big, cl, true, &cf11, nullptr, -1, -1, 0)
                                    .has_error(ember::CellError::insufficient_capacity)) && all;

      // ★ F1 新規対照 C1〜C4（第 1 段の器 3 経路 ＋ セル木境界）
      ember::CellLimits c71 = cl;
      c71.max_bounds_total = 71;
      {
        // C1 / C1': work.face_capacity = 20
        ember::CellFailure c1f, c1pf;
        const auto r1 = call(big, c23, true, &c1f, nullptr, -1, -1, -1, 20);
        all = CHECK_L("L_h_C1_err", r1.has_error(ember::CellError::limit_fragments)) && all;
        all = CHECK_L("L_h_C1_pos", c1f.has_cell && c1f.depth == 0 && c1f.fragments == 24) && all;
        const auto r1p = call(big, cl, true, &c1pf, nullptr, -1, -1, -1, 20);
        all = CHECK_L("L_h_C1p", r1p.has_error(ember::CellError::build_failed) && c1pf.has_bool &&
                                     c1pf.boolean_error == ember::BooleanError::insufficient_capacity) && all;
      }
      {
        // C2 / C2': work.bound_capacity = 71
        ember::CellFailure c2f, c2pf;
        const auto r2 = call(big, c71, true, &c2f, nullptr, -1, -1, -1, -1, 71);
        all = CHECK_L("L_h_C2_err", r2.has_error(ember::CellError::limit_bounds)) && all;
        all = CHECK_L("L_h_C2_pos", c2f.has_cell && c2f.depth == 0 && c2f.fragments == 24) && all;
        const auto r2p = call(big, cl, true, &c2pf, nullptr, -1, -1, -1, -1, 71);
        all = CHECK_L("L_h_C2p", r2p.has_error(ember::CellError::build_failed) && c2pf.has_bool &&
                                     c2pf.boolean_error == ember::BooleanError::insufficient_capacity) && all;
      }
      {
        // C3 / C3': pools.support_capacity = 10
        ember::CellFailure c3f, c3pf;
        const auto r3 = call(big, c23, true, &c3f, nullptr, -1, 10);
        all = CHECK_L("L_h_C3_err", r3.has_error(ember::CellError::limit_fragments)) && all;
        all = CHECK_L("L_h_C3_pos", c3f.has_cell && c3f.depth == 0 && c3f.fragments == 24) && all;
        const auto r3p = call(big, cl, true, &c3pf, nullptr, -1, 10);
        all = CHECK_L("L_h_C3p", r3p.has_error(ember::CellError::build_failed) && c3pf.has_bool &&
                                     c3pf.boolean_error == ember::BooleanError::insufficient_capacity) && all;
      }
      {
        // C4 / C4': cw.bound_capacity = 71
        ember::CellFailure c4f, c4pf;
        const auto r4 = call(big, c71, true, &c4f, nullptr, -1, -1, -1, -1, -1, 71);
        all = CHECK_L("L_h_C4_err", r4.has_error(ember::CellError::limit_bounds)) && all;
        all = CHECK_L("L_h_C4_pos", c4f.has_cell && c4f.depth == 0 && c4f.fragments == 24) && all;
        const auto r4p = call(big, cl, true, &c4pf, nullptr, -1, -1, -1, -1, -1, 71);
        all = CHECK_L("L_h_C4p_err", r4p.has_error(ember::CellError::insufficient_capacity)) && all;
        all = CHECK_L("L_h_C4p_pos", c4pf.has_cell && c4pf.depth == 0 && c4pf.fragments == 24) && all;
      }
      // ★ F1 新規対照 O1〜O3（TriangleInput を直接組んで whole_execute を呼ぶ）
      {
        // O1: 基本入口違反（算術上限超過 > kBoolArithMaxFaces）＋ 低上限 23 → build_failed(invalid_input), !has_cell, exit 10
        ember::MeshInput Aover;
        Aover.tris = qa.data();
        Aover.count = ember::kBoolArithMaxFaces;  // + 12 > kBoolArithMaxFaces（読取り前に弾く）
        ember::CellFailure o1f;
        const auto ro1 = call(big, c23, true, &o1f, nullptr, -1, -1, -1, -1, -1, -1, &Aover, &B);
        const Exit eo1 = exit_of_cell(ro1, o1f);
        const bool l1 = CHECK_L("L_h_O1_err", ro1.has_error(ember::CellError::build_failed));
        const bool l2 = CHECK_L("L_h_O1_bool",
                                o1f.has_bool && o1f.boolean_error == ember::BooleanError::invalid_input);
        const bool l3 = CHECK_L("L_h_O1_nocell", !o1f.has_cell);
        const bool l4 = CHECK_L("L_h_O1_exit", eo1 == Exit::internal_contract);
        all = l1 && l2 && l3 && l4 && all;
        if (!(l1 && l2 && l3 && l4)) {
          const ember::CellError ce = cell_error_of(ro1);
          std::printf("O1 STATE error=%s has_cell=%d depth=%d frags=%d has_bool=%d exit=%d\n",
                      cell_error_name(ce), o1f.has_cell ? 1 : 0, o1f.depth, o1f.fragments,
                      o1f.has_bool ? 1 : 0, static_cast<int>(eo1));
        }
      }
      {
        // O2 / O2': 基本入口を満たす退化（24 面のうち 1 枚が一直線）＋ 低上限 23 → limit_fragments (5)
        std::vector<ember::TriangleInput> qdeg = qa;
        qdeg[0].v[0][0] = 0; qdeg[0].v[0][1] = 0; qdeg[0].v[0][2] = 0;
        qdeg[0].v[1][0] = 1; qdeg[0].v[1][1] = 0; qdeg[0].v[1][2] = 0;
        qdeg[0].v[2][0] = 2; qdeg[0].v[2][1] = 0; qdeg[0].v[2][2] = 0;
        ember::MeshInput Adeg;
        Adeg.tris = qdeg.data();
        Adeg.count = static_cast<int>(qdeg.size());
        ember::CellFailure o2f, o2pf;
        const auto ro2 = call(big, c23, true, &o2f, nullptr, -1, -1, -1, -1, -1, -1, &Adeg, &B);
        all = CHECK_L("L_h_O2_err", ro2.has_error(ember::CellError::limit_fragments)) && all;
        all = CHECK_L("L_h_O2_pos", o2f.has_cell && o2f.depth == 0 && o2f.fragments == 24) && all;
        all = CHECK_L("L_h_O2_exit", exit_of_cell(ro2, o2f) == Exit::capacity) && all;
        const auto ro2p = call(big, cl, true, &o2pf, nullptr, -1, -1, -1, -1, -1, -1, &Adeg, &B);
        all = CHECK_L("L_h_O2p", ro2p.has_error(ember::CellError::build_failed) && o2pf.has_bool &&
                                     o2pf.boolean_error == ember::BooleanError::invalid_input) && all;
      }
      {
        // O3 / O3': 基本入口を満たす座標範囲外（V = 2^26 - 1）＋ 低上限 23 → limit_fragments (5)
        std::vector<ember::TriangleInput> qoor = qa;
        qoor[0].v[0][0] = (1LL << 26) - 1;
        ember::MeshInput Aoor;
        Aoor.tris = qoor.data();
        Aoor.count = static_cast<int>(qoor.size());
        ember::CellFailure o3f, o3pf;
        const auto ro3 = call(big, c23, true, &o3f, nullptr, -1, -1, -1, -1, -1, -1, &Aoor, &B);
        all = CHECK_L("L_h_O3_err", ro3.has_error(ember::CellError::limit_fragments)) && all;
        all = CHECK_L("L_h_O3_pos", o3f.has_cell && o3f.depth == 0 && o3f.fragments == 24) && all;
        all = CHECK_L("L_h_O3_exit", exit_of_cell(ro3, o3f) == Exit::capacity) && all;
        const auto ro3p = call(big, cl, true, &o3pf, nullptr, -1, -1, -1, -1, -1, -1, &Aoor, &B);
        all = CHECK_L("L_h_O3p", ro3p.has_error(ember::CellError::build_failed) && o3pf.has_bool &&
                                     o3pf.boolean_error == ember::BooleanError::invalid_input) && all;
      }
    }
    // (j) ★★ S2 の検出器: 分割位置が入力面の平面と一致しても【避けない】。
    {
      std::vector<RawTri> sa, sb;
      box_tris(-1, -1, -1, 1, 1, 1, &sa);
      box_tris(0, 0, 0, 2, 2, 2, &sb);
      std::vector<ember::TriangleInput> pa, pb;
      int bad2 = -1;
      all = CHECK_L("L_j_q1", quantize_mesh(tr, sa, &pa, &bad2) == QuantizeError::ok) && all;
      all = CHECK_L("L_j_q2", quantize_mesh(tr, sb, &pb, &bad2) == QuantizeError::ok) && all;
      ember::MeshInput SA, SB;
      SA.tris = pa.data(); SA.count = static_cast<int>(pa.size());
      SB.tris = pb.data(); SB.count = static_cast<int>(pb.size());
      ember::PlanePools pools;
      ember::BooleanWork work;
      ember::OutputSoup out;
      ember::CellWork cw;
      big.bind(&pools, &work, &out);
      big.bind_cells(&cw);
      ember::BooleanDiagnostics bd;
      ember::CellDiagnostics cd;
      ember::CellFailure cf;
      const auto r = ember::whole_execute(SA, SB, ember::BoolOp::unite, ember::BooleanPass::count,
                                          base24, budget_fixed_v1(), &pools, &work, &cw, &out, &bd,
                                          &cd, &cf);
      all = CHECK_L("L_j_split", cd.splits >= 1 && cd.split_fallback >= 1) && all;
      std::printf("cells_limits(j): overlapping boxes ok=%d splits=%lld fallback=%lld\n",
                  r.ok() ? 1 : 0, cd.splits, cd.split_fallback);
    }
    // (i) 契約違反（★ 上限そのものが不正）と F3 二状態対照
    {
      const auto bad_cl = [&](ember::CellLimits cl) {
        ember::CellFailure cf;
        return call(arena, cl, true, &cf).has_error(ember::CellError::invalid_input);
      };
      ember::CellLimits c1 = base; c1.max_leaf_fragments = 0;   all = CHECK_L("L_i_c1", bad_cl(c1)) && all;
      ember::CellLimits c2 = base; c2.leaf_threshold = -1;      all = CHECK_L("L_i_c2", bad_cl(c2)) && all;
      ember::CellLimits c3 = base; c3.max_fragments_total = 0;  all = CHECK_L("L_i_c3", bad_cl(c3)) && all;
      ember::CellLimits c4 = base; c4.max_bounds_total = -5;    all = CHECK_L("L_i_c4", bad_cl(c4)) && all;
      ember::CellLimits c5 = base; c5.max_depth = ember::kCellMaxDepth + 1;
      all = CHECK_L("L_i_c5", bad_cl(c5)) && all;
      ember::CellLimits c6 = base; c6.max_cells = 0;            all = CHECK_L("L_i_c6", bad_cl(c6)) && all;
      // ★ 器の側も同じ値を拒む（L = -1）
      ArenaLimits lim;
      lim.max_faces = 32; lim.max_depth = 4; lim.max_cells = 32;
      lim.leaf_threshold = -1; lim.max_leaf_fragments = 12;
      lim.max_fragments_total = 4096; lim.max_bounds_total = 16384;
      BooleanArena bad_arena;
      ArenaError ae = ArenaError::proto_failed;
      all = CHECK_L("L_i_arenaL", !BooleanArena::create(lim, &bad_arena, &ae) &&
                                      ae == ArenaError::bad_limits) && all;
      // ★ 負の値 6 項目それぞれ（k = 0..5）
      const char* const neg_labels[6] = {"L_i_neg_0", "L_i_neg_1", "L_i_neg_2",
                                         "L_i_neg_3", "L_i_neg_4", "L_i_neg_5"};
      for (int k = 0; k < 6; ++k) {
        ArenaLimits neg;
        neg.max_faces = 32;
        if (k == 0) neg.max_depth = -1;
        if (k == 1) neg.max_cells = -1;
        if (k == 2) neg.leaf_threshold = -1;
        if (k == 3) neg.max_leaf_fragments = -1;
        if (k == 4) neg.max_fragments_total = -1;
        if (k == 5) neg.max_bounds_total = -5;
        BooleanArena neg_arena;
        ArenaError ae2 = ArenaError::proto_failed;
        all = CHECK_L(neg_labels[k], !BooleanArena::create(neg, &neg_arena, &ae2) &&
                                         ae2 == ArenaError::bad_limits) && all;
      }
      // ★ F3 新規負対照: 6 項目のうち 1 つだけ 1、他は 0（L_i_part_0..5）
      const char* const part_labels[6] = {"L_i_part_0", "L_i_part_1", "L_i_part_2",
                                          "L_i_part_3", "L_i_part_4", "L_i_part_5"};
      for (int k = 0; k < 6; ++k) {
        ArenaLimits part;
        part.max_faces = 32;
        if (k == 0) part.max_depth = 1;
        if (k == 1) part.max_cells = 1;
        if (k == 2) part.leaf_threshold = 1;
        if (k == 3) part.max_leaf_fragments = 1;
        if (k == 4) part.max_fragments_total = 1;
        if (k == 5) part.max_bounds_total = 1;
        BooleanArena part_arena;
        ArenaError ae_p = ArenaError::proto_failed;
        all = CHECK_L(part_labels[k], !BooleanArena::create(part, &part_arena, &ae_p) &&
                                          ae_p == ArenaError::bad_limits) && all;
      }
      // ★ F3 新規負対照: 有効な値から必須 4 上限の 1 つだけ 0（L_i_zero_0..3）
      const char* const zero_labels[4] = {"L_i_zero_0", "L_i_zero_1", "L_i_zero_2", "L_i_zero_3"};
      for (int k = 0; k < 4; ++k) {
        ArenaLimits zl;
        zl.max_faces = 32; zl.max_depth = 4; zl.max_cells = 32;
        zl.leaf_threshold = 12; zl.max_leaf_fragments = 12;
        zl.max_fragments_total = 4096; zl.max_bounds_total = 16384;
        if (k == 0) zl.max_cells = 0;
        if (k == 1) zl.max_leaf_fragments = 0;
        if (k == 2) zl.max_fragments_total = 0;
        if (k == 3) zl.max_bounds_total = 0;
        BooleanArena z_arena;
        ArenaError ae_z = ArenaError::proto_failed;
        all = CHECK_L(zero_labels[k], !BooleanArena::create(zl, &z_arena, &ae_z) &&
                                          ae_z == ArenaError::bad_limits) && all;
      }
      // ★ F3 新規正対照: 全部 0 / 有効 6 項目 / D=0・L=0 / D=61 / D=60
      {
        ArenaLimits zall;
        zall.max_faces = 32;
        BooleanArena a0;
        ArenaError ae0 = ArenaError::proto_failed;
        all = CHECK_L("L_i_zero_all", BooleanArena::create(zall, &a0, &ae0) && !a0.cells()) && all;
      }
      {
        ArenaLimits pall;
        pall.max_faces = 32; pall.max_depth = 4; pall.max_cells = 32;
        pall.leaf_threshold = 12; pall.max_leaf_fragments = 12;
        pall.max_fragments_total = 4096; pall.max_bounds_total = 16384;
        BooleanArena ap;
        ArenaError aep = ArenaError::proto_failed;
        all = CHECK_L("L_i_pos_all", BooleanArena::create(pall, &ap, &aep) && ap.cells()) && all;
      }
      {
        ArenaLimits d0l0;
        d0l0.max_faces = 32; d0l0.max_depth = 0; d0l0.max_cells = 32;
        d0l0.leaf_threshold = 0; d0l0.max_leaf_fragments = 12;
        d0l0.max_fragments_total = 4096; d0l0.max_bounds_total = 16384;
        BooleanArena ad0;
        ArenaError aed0 = ArenaError::proto_failed;
        all = CHECK_L("L_i_pos_D0L0", BooleanArena::create(d0l0, &ad0, &aed0) && ad0.cells()) && all;
      }
      {
        ArenaLimits d61;
        d61.max_faces = 32; d61.max_depth = ember::kCellMaxDepth + 1; d61.max_cells = 1;
        d61.leaf_threshold = 0; d61.max_leaf_fragments = 1;
        d61.max_fragments_total = 1; d61.max_bounds_total = 3;
        BooleanArena ad61;
        ArenaError aed61 = ArenaError::proto_failed;
        all = CHECK_L("L_i_arena_D61", !BooleanArena::create(d61, &ad61, &aed61) &&
                                           aed61 == ArenaError::bad_limits) && all;
      }
      {
        ArenaLimits d60;
        d60.max_faces = 32; d60.max_depth = ember::kCellMaxDepth; d60.max_cells = 1;
        d60.leaf_threshold = 0; d60.max_leaf_fragments = 1;
        d60.max_fragments_total = 1; d60.max_bounds_total = 3;
        BooleanArena ad60;
        ArenaError aed60 = ArenaError::proto_failed;
        all = CHECK_L("L_i_arena_D60", BooleanArena::create(d60, &ad60, &aed60) && ad60.cells()) && all;
      }
    }
  }

  const std::vector<std::string> expected_L = {
      "L_pre_q1", "L_pre_q2", "L_pre_mk12", "L_pre_mk24", "L_pre_base", "L_pre_big",
      "L_a_ok", "L_a_split",
      "L_b_ok12", "L_b_split12", "L_b_ok24", "L_b_leaf24",
      "L_c_err", "L_c_pos",
      "L_d_err", "L_d_pos", "L_d_big",
      "L_e_err", "L_e_pos",
      "L_f_err", "L_f_pos", "L_f_nodiag",
      "L_g_err", "L_g_pos", "L_g_nodiag",
      "L_h_cf_err", "L_h_cf_pos", "L_h_cf2", "L_h_cf3", "L_h_cf4", "L_h_cf5",
      "L_h_cf6", "L_h_cf7_err", "L_h_cf7_pos", "L_h_cf8", "L_h_cf9", "L_h_cf10", "L_h_cf11",
      "L_h_C1_err", "L_h_C1_pos", "L_h_C1p",
      "L_h_C2_err", "L_h_C2_pos", "L_h_C2p",
      "L_h_C3_err", "L_h_C3_pos", "L_h_C3p",
      "L_h_C4_err", "L_h_C4_pos", "L_h_C4p_err", "L_h_C4p_pos",
      "L_h_O1_err", "L_h_O1_bool", "L_h_O1_nocell", "L_h_O1_exit",
      "L_h_O2_err", "L_h_O2_pos", "L_h_O2_exit", "L_h_O2p",
      "L_h_O3_err", "L_h_O3_pos", "L_h_O3_exit", "L_h_O3p",
      "L_i_c1", "L_i_c2", "L_i_c3", "L_i_c4", "L_i_c5", "L_i_c6",
      "L_i_arenaL",
      "L_i_neg_0", "L_i_neg_1", "L_i_neg_2", "L_i_neg_3", "L_i_neg_4", "L_i_neg_5",
      "L_i_part_0", "L_i_part_1", "L_i_part_2", "L_i_part_3", "L_i_part_4", "L_i_part_5",
      "L_i_zero_0", "L_i_zero_1", "L_i_zero_2", "L_i_zero_3",
      "L_i_zero_all", "L_i_pos_all", "L_i_pos_D0L0", "L_i_arena_D61", "L_i_arena_D60",
      "L_j_q1", "L_j_q2", "L_j_split"};
  all = verify_label_table("t_cells_limits", expected_L) && all;
  if (all) bump("tool_cells_limits");
}

// ---- ⑤⑥ セル木の失敗 → 終了値の写しと、元原因の引継ぎ ----------------------------
//
// ★★ `exit_of_cell`（`exit_of_cell_error`）の全分岐を【直接】照合する。
// ★★ F2: 参照更新の枯渇（budget 6）と生成層エラーの原因別写像（5 / 8 / 3 / 10）を直接表明する。
// ★ 後半は `compute` を通し、セル側の元原因（理由・深さ・面片数・段）が Failure まで届くことを見る。
//   ★ 保存へ進まないことは見ていない（compute は保存しない。CLI 側の試験の受け持ち）。
void t_cells_exit_map() {
  label_table_reset();
  bool all = true;
  using E = ember::CellError;
  using F = Fallible<int, E>;
  ember::CellFailure cf;
  ember::cell_failure_reset(&cf);
  const auto ex = [&](E e) { return exit_of_cell(F::failure(e), cf); };
  all = CHECK_L("X_ok", exit_of_cell(F::success(0), cf) == Exit::ok) && all;
  all = CHECK_L("X_invalid", ex(E::invalid_input) == Exit::internal_contract) && all;
  all = CHECK_L("X_build_nocause", ex(E::build_failed) == Exit::internal_contract) && all;
  all = CHECK_L("X_cap", ex(E::insufficient_capacity) == Exit::capacity) && all;
  all = CHECK_L("X_ldepth", ex(E::limit_depth) == Exit::capacity) && all;
  all = CHECK_L("X_lcells", ex(E::limit_cells) == Exit::capacity) && all;
  all = CHECK_L("X_lfrag", ex(E::limit_fragments) == Exit::capacity) && all;
  all = CHECK_L("X_lbounds", ex(E::limit_bounds) == Exit::capacity) && all;
  all = CHECK_L("X_lplanes", ex(E::limit_planes) == Exit::capacity) && all;
  all = CHECK_L("X_split", ex(E::split_failed) == Exit::arrangement) && all;
  all = CHECK_L("X_vertex", ex(E::vertex_failed) == Exit::arrangement) && all;
  all = CHECK_L("X_ref_exh", ex(E::reference_exhausted) == Exit::budget) && all;
  all = CHECK_L("X_ref_nocause", ex(E::reference_failed) == Exit::internal_contract) && all;
  all = CHECK_L("X_leaf_nocause", ex(E::leaf_failed) == Exit::classification) && all;
  // ★ F2: 参照更新の生成層エラーは元原因ごとに写す（5 / 8 / 3 / 10）
  {
    const auto ex_gen = [](GenerationError ge) {
      ember::CellFailure g;
      ember::cell_failure_reset(&g);
      g.has_gen = true;
      g.gen = ge;
      return exit_of_cell(F::failure(E::reference_failed), g);
    };
    all = CHECK_L("X_gen_cap", ex_gen(GenerationError::insufficient_capacity) == Exit::capacity) && all;
    all = CHECK_L("X_gen_wind", ex_gen(GenerationError::winding_overflow) == Exit::classification) && all;
    all = CHECK_L("X_gen_fp", ex_gen(GenerationError::unsupported_fp_environment) == Exit::bad_quantize) && all;
    all = CHECK_L("X_gen_invalid", ex_gen(GenerationError::invalid_input) == Exit::internal_contract) && all;
    all = CHECK_L("X_gen_internal", ex_gen(GenerationError::internal_inconsistency) == Exit::internal_contract) && all;
    // ★ 枯渇は原因の有無によらず budget
    ember::CellFailure g;
    ember::cell_failure_reset(&g);
    g.has_gen = true;
    g.gen = GenerationError::insufficient_capacity;
    all = CHECK_L("X_ref_exh_withgen", exit_of_cell(F::failure(E::reference_exhausted), g) == Exit::budget) && all;
  }
  // ★ 葉・根の失敗は、保持した BooleanError の意味をそのまま使う（6 値すべて）
  {
    const ember::BooleanError be[6] = {
        ember::BooleanError::invalid_input,        ember::BooleanError::insufficient_capacity,
        ember::BooleanError::arrangement_failed,   ember::BooleanError::classification_failed,
        ember::BooleanError::exhausted_leaf,       ember::BooleanError::scan_mismatch};
    const char* const leaf_labels[6] = {"X_bool_leaf_0", "X_bool_leaf_1", "X_bool_leaf_2",
                                        "X_bool_leaf_3", "X_bool_leaf_4", "X_bool_leaf_5"};
    const char* const build_labels[6] = {"X_bool_build_0", "X_bool_build_1", "X_bool_build_2",
                                         "X_bool_build_3", "X_bool_build_4", "X_bool_build_5"};
    for (int i = 0; i < 6; ++i) {
      ember::CellFailure g;
      ember::cell_failure_reset(&g);
      g.has_bool = true;
      g.boolean_error = be[i];
      all = CHECK_L(leaf_labels[i], exit_of_cell(F::failure(E::leaf_failed), g) == exit_of(be[i])) && all;
      all = CHECK_L(build_labels[i], exit_of_cell(F::failure(E::build_failed), g) == exit_of(be[i])) && all;
    }
  }
  // ★ 理由の取り出しが全値で往復すること
  {
    const E es[13] = {E::invalid_input,   E::build_failed,        E::insufficient_capacity,
                      E::limit_depth,     E::limit_cells,         E::limit_fragments,
                      E::limit_bounds,    E::limit_planes,        E::split_failed,
                      E::reference_exhausted, E::reference_failed, E::leaf_failed,
                      E::vertex_failed};
    const char* const rt_labels[13] = {
        "X_roundtrip_0", "X_roundtrip_1", "X_roundtrip_2", "X_roundtrip_3",
        "X_roundtrip_4", "X_roundtrip_5", "X_roundtrip_6", "X_roundtrip_7",
        "X_roundtrip_8", "X_roundtrip_9", "X_roundtrip_10", "X_roundtrip_11",
        "X_roundtrip_12"};
    for (int i = 0; i < 13; ++i)
      all = CHECK_L(rt_labels[i], cell_error_of(F::failure(es[i])) == es[i]) && all;
  }
  // ★ adopt_cell: セル側の元原因が Failure へ写ること
  {
    ember::CellFailure g;
    ember::cell_failure_reset(&g);
    g.has_cell = true; g.depth = 3; g.fragments = 17;
    g.has_gen = true; g.gen = GenerationError::winding_overflow;
    g.has_vertex = true; g.vertex = VertexEnumError::no_unique_intersection;
    Failure f;
    failure_reset(&f);
    adopt_cell(&f, E::reference_failed, g);
    all = CHECK_L("X_adopt_cell", f.has_cell && f.cell == E::reference_failed &&
                                      f.cell_depth == 3 && f.cell_fragments == 17) && all;
    all = CHECK_L("X_adopt_gen", f.has_gen && f.gen == GenerationError::winding_overflow) && all;
    all = CHECK_L("X_adopt_vertex",
                  f.has_vertex && f.vertex == VertexEnumError::no_unique_intersection) && all;
  }
  // ★ adopt_cell: 葉・根の失敗では、保持した BooleanFailure（段・BSP・生成層）を写す
  {
    ember::CellFailure g;
    ember::cell_failure_reset(&g);
    g.has_cell = true; g.depth = 1; g.fragments = 5;
    g.has_bool = true; g.boolean_error = ember::BooleanError::exhausted_leaf;
    g.boolean_failure.has_stage = true;
    g.boolean_failure.stage = ember::BooleanStage::classification;
    g.boolean_failure.has_gen = true;
    g.boolean_failure.gen = GenerationError::internal_inconsistency;
    Failure f;
    failure_reset(&f);
    adopt_cell(&f, E::leaf_failed, g);
    all = CHECK_L("X_adoptb_stage",
                  f.has_stage && f.stage == ember::BooleanStage::classification) && all;
    all = CHECK_L("X_adoptb_gen",
                  f.has_gen && f.gen == GenerationError::internal_inconsistency) && all;
    all = CHECK_L("X_adoptb_cell",
                  f.cell == E::leaf_failed && f.cell_depth == 1 && f.cell_fragments == 5) && all;
  }
  // ★ compute を通す: 深さの上限で落ちる設定（24 面片・L = 12・D = 0）と 36 面の build_failed
  {
    std::vector<RawTri> ra, rb;
    box_tris(0, 0, 0, 2, 2, 2, &ra);
    box_tris(4, 4, 4, 6, 6, 6, &rb);
    const Transform tr = reg::identity();
    std::vector<ember::TriangleInput> qa, qb;
    int bad = -1;
    all = CHECK_L("X_cmp_q1", quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
    all = CHECK_L("X_cmp_q2", quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;
    ArenaLimits lim;
    lim.max_faces = 32; lim.max_depth = 0; lim.max_cells = 32;
    lim.leaf_threshold = 12; lim.max_leaf_fragments = 12;
    lim.max_fragments_total = 4096; lim.max_bounds_total = 16384;
    BooleanArena arena;
    ArenaError ae = ArenaError::bad_limits;
    const bool ok_a1 = CHECK_L("X_cmp_arena", BooleanArena::create(lim, &arena, &ae));
    all = ok_a1 && all;
    if (ok_a1) {
      Failure f;
      RunOutput ro;
      const Exit e = compute(qa, qb, ember::BoolOp::unite, false, tr, &arena, &f, &ro, false);
      all = CHECK_L("X_cmp_exit", e == Exit::capacity && f.code == Exit::capacity) && all;
      all = CHECK_L("X_cmp_cell", f.has_cell && f.cell == E::limit_depth && f.cell_depth == 0 &&
                                      f.cell_fragments == 24) && all;
      all = CHECK_L("X_cmp_nostage", !f.has_stage) && all;

      std::vector<RawTri> rc;
      box_tris(10, 10, 10, 12, 12, 12, &rc);
      std::vector<ember::TriangleInput> qc;
      all = CHECK_L("X_bld_q", quantize_mesh(tr, rc, &qc, &bad) == QuantizeError::ok) && all;
      // ★ 32 面制限解除後、boolean_build の invalid_input（build_failed → Exit::internal_contract）を
      //   compute 経由で踏むため、退化三角形（3 点一直線）を 1 枚入れて呼ぶ。
      std::vector<ember::TriangleInput> qa2 = qa;
      qa2[0].v[0][0] = 0; qa2[0].v[0][1] = 0; qa2[0].v[0][2] = 0;
      qa2[0].v[1][0] = 1; qa2[0].v[1][1] = 0; qa2[0].v[1][2] = 0;
      qa2[0].v[2][0] = 2; qa2[0].v[2][1] = 0; qa2[0].v[2][2] = 0;
      ArenaLimits lim2 = lim;
      lim2.max_depth = 4;
      BooleanArena arena2;
      const bool ok_a2 = CHECK_L("X_bld_arena", BooleanArena::create(lim2, &arena2, &ae));
      all = ok_a2 && all;
      if (ok_a2) {
        Failure f2;
        RunOutput ro2;
        const Exit e2 = compute(qa2, qb, ember::BoolOp::unite, false, tr, &arena2, &f2, &ro2, false);
        all = CHECK_L("X_bld_exit", e2 == Exit::internal_contract && f2.code == e2) && all;
        all = CHECK_L("X_bld_cell", f2.has_cell && f2.cell == E::build_failed &&
                                        f2.cell_depth == -1 && f2.cell_fragments == -1) && all;
        all = CHECK_L("X_bld_stage", f2.has_stage && f2.stage == ember::BooleanStage::build) && all;
        if (e2 != Exit::internal_contract || !f2.has_stage)
          std::printf("cells_exit_map: build failure exit=%d has_stage=%d\n", static_cast<int>(e2),
                      f2.has_stage ? 1 : 0);
      }
    }
  }

  const std::vector<std::string> expected_X = {
      "X_ok", "X_invalid", "X_build_nocause", "X_cap", "X_ldepth", "X_lcells",
      "X_lfrag", "X_lbounds", "X_lplanes", "X_split", "X_vertex", "X_ref_exh",
      "X_ref_nocause", "X_leaf_nocause",
      "X_gen_cap", "X_gen_wind", "X_gen_fp", "X_gen_invalid", "X_gen_internal",
      "X_ref_exh_withgen",
      "X_bool_leaf_0", "X_bool_leaf_1", "X_bool_leaf_2", "X_bool_leaf_3", "X_bool_leaf_4", "X_bool_leaf_5",
      "X_bool_build_0", "X_bool_build_1", "X_bool_build_2", "X_bool_build_3", "X_bool_build_4", "X_bool_build_5",
      "X_roundtrip_0", "X_roundtrip_1", "X_roundtrip_2", "X_roundtrip_3",
      "X_roundtrip_4", "X_roundtrip_5", "X_roundtrip_6", "X_roundtrip_7",
      "X_roundtrip_8", "X_roundtrip_9", "X_roundtrip_10", "X_roundtrip_11",
      "X_roundtrip_12",
      "X_adopt_cell", "X_adopt_gen", "X_adopt_vertex",
      "X_adoptb_stage", "X_adoptb_gen", "X_adoptb_cell",
      "X_cmp_q1", "X_cmp_q2", "X_cmp_arena", "X_cmp_exit", "X_cmp_cell", "X_cmp_nostage",
      "X_bld_q", "X_bld_arena", "X_bld_exit", "X_bld_cell", "X_bld_stage"};
  all = verify_label_table("t_cells_exit_map", expected_X) && all;
  if (all) bump("tool_cells_exit_map");
}

// ---- Track B: 同一点定義 3 平面の選び直し案（限定検証・TOOL_STAGE2_REF_DEFINING_BASIS_DESIGN §11-12）----
void t_defining_basis_limited() {
  bool all = true;
  namespace d = ember::detail_a5g;

  // --- 1. 固定失敗葉（A=[-1,1]^3, B=[0,2]^3、深さ 3、箱 [0,1]x[-2,0]x[-2,3]、8 面片）を再現 ---
  std::vector<RawTri> ra, rb;
  box_tris(-1, -1, -1, 1, 1, 1, &ra);
  box_tris(0, 0, 0, 2, 2, 2, &rb);
  const Transform tr = reg::identity();
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;
  ember::MeshInput A, B;
  A.tris = qa.data(); A.count = static_cast<int>(qa.size());
  B.tris = qb.data(); B.count = static_cast<int>(qb.size());

  ArenaLimits lim;
  lim.max_faces = 32; lim.max_depth = 4; lim.max_cells = 32;
  lim.leaf_threshold = 12; lim.max_leaf_fragments = 24;
  lim.max_fragments_total = 4096; lim.max_bounds_total = 16384;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;
  if (!all) return;

  ember::PlanePools pools;
  ember::BooleanWork work;
  ember::OutputSoup out;
  ember::CellWork cw;
  arena.bind(&pools, &work, &out);
  arena.bind_cells(&cw);

  ember::Box box;
  ember::DefinedPoint root_ref;
  Fallible<int, ember::BooleanError> built = ember::boolean_build(A, B, &pools, &work, &box, &root_ref);
  all = CHECK(built.ok() && built.value() == 24) && all;
  if (!built.ok()) return;

  // 根面片を cw へ写す
  work.ws.store.planes = pools.supports;
  work.ws.store.prefix_count = pools.support_count;
  work.ws.store.used = pools.support_count;
  work.ws.store.capacity = pools.support_capacity;
  int frag_used = 0, bound_used = 0;
  for (int i = 0; i < built.value(); ++i) {
    const SoupFace& src = work.soup_faces[i];
    const int b0 = bound_used;
    for (int j = 0; j < src.bounds.count; ++j) {
      cw.bkind[bound_used] = src.bounds.kind[j];
      cw.bindex[bound_used] = src.bounds.index[j];
      cw.bref[bound_used] = work.face_edge_ref[work.face_bound_begin[i] + j];
      ++bound_used;
    }
    SoupFace f = src;
    f.bounds.kind = &cw.bkind[b0];
    f.bounds.index = &cw.bindex[b0];
    f.bounds.edges = pools.edges;
    f.bounds.supports = pools.supports;
    f.bounds.count = src.bounds.count;
    cw.frag[frag_used++] = f;
  }

  // 3 回の分割を順に適用: (x=0, +側), (x=1, -側), (y=0, -側)
  int cur_begin = 0, cur_count = frag_used;
  const int split_axes[3] = {0, 0, 1};
  const std::int64_t split_qs[3] = {0, 1, 0};
  const int keep_sides[3] = {1, 0, 0};  // 1=+側, 0=-側
  for (int step = 0; step < 3; ++step) {
    const int ax = split_axes[step];
    const std::int64_t q = split_qs[step];
    const int qneg = d::push_axis_plane(&work.ws, ax, q, 1);
    const int qpos = d::push_axis_plane(&work.ws, ax, q, -1);
    all = CHECK(qneg >= 0 && qpos >= 0) && all;
    work.ws.store.prefix_count = work.ws.store.used;
    pools.support_count = work.ws.store.used;
    if (keep_sides[step] == 0) { box.hi[ax] = q; box.face[2 * ax] = qneg; }
    else { box.lo[ax] = q; box.face[2 * ax + 1] = qpos; }

    ember::SplitWork sw;
    sw.vertices = cw.split_vertices;
    sw.signs = cw.split_signs;
    sw.capacity = cw.split_capacity;
    const int next_begin = frag_used;
    std::vector<BoundKind> dummy_k(64, BoundKind::support);
    std::vector<int> dummy_i(64, 0);
    for (int i = 0; i < cur_count; ++i) {
      const SoupFace& sf = cw.frag[cur_begin + i];
      ember::SplitInfo info;
      info.valid = false;
      ember::BoundOut on, opv;
      if (keep_sides[step] == 0) {
        on.kind = &cw.bkind[bound_used]; on.index = &cw.bindex[bound_used];
        on.capacity = cw.bound_capacity - bound_used;
        opv.kind = dummy_k.data(); opv.index = dummy_i.data(); opv.capacity = 64;
      } else {
        on.kind = dummy_k.data(); on.index = dummy_i.data(); on.capacity = 64;
        opv.kind = &cw.bkind[bound_used]; opv.index = &cw.bindex[bound_used];
        opv.capacity = cw.bound_capacity - bound_used;
      }
      Fallible<int, ember::SplitError> sr =
          ember::split_polygon(pools.supports[sf.support_index], sf.bounds, pools.supports[qneg],
                               qneg, qpos, sw, on, opv, &info);
      all = CHECK(sr.ok() && info.valid) && all;
      const int cnt = (keep_sides[step] == 0) ? info.negative_bounds : info.positive_bounds;
      if (cnt > 0) {
        SoupFace nf = sf;
        nf.bounds.kind = &cw.bkind[bound_used];
        nf.bounds.index = &cw.bindex[bound_used];
        nf.bounds.count = cnt;
        cw.frag[frag_used++] = nf;
        bound_used += cnt;
      }
    }
    cur_begin = next_begin;
    cur_count = frag_used - next_begin;
  }
  all = CHECK(cur_count == 8) && all;
  all = CHECK(box.lo[0] == 0 && box.hi[0] == 1 && box.lo[1] == -2 && box.hi[1] == 0 &&
              box.lo[2] == -2 && box.hi[2] == 3) && all;

  // 参照点 R = (0,-2,-2): r0=[1,0,0,0], r1=[0,-1,0,-2], r2=[0,0,-1,-2]
  const int r0_idx = d::push_axis_plane(&work.ws, 0, 0, 1);
  const int r1_idx = d::push_axis_plane(&work.ws, 1, -2, -1);
  const int r2_idx = d::push_axis_plane(&work.ws, 2, -2, -1);
  all = CHECK(r0_idx >= 0 && r1_idx >= 0 && r2_idx >= 0) && all;
  work.ws.store.prefix_count = work.ws.store.used;
  pools.support_count = work.ws.store.used;

  ember::DefinedPoint ref;
  ref.def[0] = r0_idx; ref.def[1] = r1_idx; ref.def[2] = r2_idx;
  all = CHECK(d::make_point(&work.ws, r0_idx, r1_idx, r2_idx, &ref.slot)) && all;

  ember::PlaneArrays pl;
  pl.edges = pools.edges;
  pl.supports = pools.supports;
  ember::Soup soup;
  soup.faces = &cw.frag[cur_begin];
  soup.count = cur_count;
  soup.dim = ember::kBoolDim;
  std::int64_t wref[ember::kBoolDim] = {0, 0};
  ember::LocalContext ctx;
  ctx.soup = soup;
  ctx.pl = pl;
  ctx.box = box;
  ctx.reference = ref;
  ctx.w_ref = wref;
  ctx.dim = ember::kBoolDim;

  const SoupFace& tgt_face = soup.faces[0];
  all = CHECK(tgt_face.bounds.count == 3) && all;

  const auto same_rejections = [](const ember::GenerationDiagnostics& a,
                                  const ember::GenerationDiagnostics& b) {
    for (int i = 0; i < ember::kRejectReasonCount; ++i)
      if (a.rejections[i] != b.rejections[i]) return false;
    return true;
  };

  const auto run_leaf = [&](const CandidateBudget& bud, ember::LeafOutcome* oc,
                            std::int64_t wf[2], std::int64_t wb[2],
                            ember::BudgetState* bs, VertexSlot* ip_out,
                            ember::GenerationDiagnostics* dg) {
    return ember::classify_leaf(ctx, bud, tgt_face.support_index, tgt_face.bounds, true,
                                &work.ws, oc, wf, wb, bs, ip_out, dg);
  };

  // --- 対照 1: 段 2 無効（0/0・FP 無効・段 1 経路予算 64 固定）→ exhausted, path_candidates == 64 ---
  CandidateBudget b00 = budget_fixed_v1();
  b00.reference_candidates = 64;
  b00.path_candidates = 64;
  b00.use_fp_heuristic = false;
  b00.trap_assurance = FpTrapAssurance::not_assured;
  b00.basis_interior_candidates = 0;
  b00.basis_path_candidates = 0;
  ember::LeafOutcome oc0; std::int64_t wf0[2] = {0, 0}, wb0[2] = {0, 0};
  ember::BudgetState bs0; VertexSlot ip0; ember::GenerationDiagnostics dg0;
  const auto r0 = run_leaf(b00, &oc0, wf0, wb0, &bs0, &ip0, &dg0);
  all = CHECK(r0.ok() && r0.value() == ember::Completion::exhausted && !oc0.published) && all;
  all = CHECK(dg0.path_candidates == 64) && all;

  // --- 対照 2: 片方だけ 0（1/0, 0/324）→ 0/0 と全計数・BudgetState が同一 ---
  for (int mode = 0; mode < 2; ++mode) {
    CandidateBudget b1 = b00;
    if (mode == 0) { b1.basis_interior_candidates = 1; b1.basis_path_candidates = 0; }
    else { b1.basis_interior_candidates = 0; b1.basis_path_candidates = 324; }
    ember::LeafOutcome oc; std::int64_t wf[2] = {0, 0}, wb[2] = {0, 0};
    ember::BudgetState bs; VertexSlot ip; ember::GenerationDiagnostics dg;
    const auto rr = run_leaf(b1, &oc, wf, wb, &bs, &ip, &dg);
    all = CHECK(rr.ok() && rr.value() == ember::Completion::exhausted && !oc.published) && all;
    all = CHECK(dg.path_candidates == dg0.path_candidates &&
                dg.fp_env_checks == dg0.fp_env_checks &&
                dg.heuristic_candidates == dg0.heuristic_candidates &&
                dg.interior_accepted == dg0.interior_accepted &&
                dg.alternative_tries == dg0.alternative_tries &&
                dg.trace_calls == dg0.trace_calls &&
                same_rejections(dg, dg0) &&
                dg.published == dg0.published &&
                bs.interior_left == bs0.interior_left &&
                bs.path_left == bs0.path_left) && all;
  }

  // --- 対照 3: 端点 1/39 → exhausted, path_candidates == 103 ---
  {
    CandidateBudget b39 = b00;
    b39.basis_interior_candidates = 1;
    b39.basis_path_candidates = 39;
    ember::LeafOutcome oc; std::int64_t wf[2] = {0, 0}, wb[2] = {0, 0};
    ember::BudgetState bs; VertexSlot ip; ember::GenerationDiagnostics dg;
    const auto rr = run_leaf(b39, &oc, wf, wb, &bs, &ip, &dg);
    std::printf("defining_basis(1/39): ok=%d comp=%d pub=%d path_candidates=%llu s1_left=(%d,%d)\n",
                rr.ok() ? 1 : 0, rr.ok() ? static_cast<int>(rr.value()) : -1,
                oc.published ? 1 : 0, static_cast<unsigned long long>(dg.path_candidates),
                bs.interior_left, bs.path_left);
    all = CHECK(rr.ok() && rr.value() == ember::Completion::exhausted && !oc.published) && all;
    all = CHECK(dg.path_candidates == 103) && all;
    all = CHECK(bs.interior_left == bs0.interior_left && bs.path_left == bs0.path_left) && all;
  }

  // --- 対照 4: 正対照 1/40 ＋ 番人 ＋ 独立 GMP 同一点・独立 WNV 判定 ---
  {
    CandidateBudget b40 = b00;
    b40.basis_interior_candidates = 1;
    b40.basis_path_candidates = 40;
    ember::LeafOutcome oc; std::int64_t wf[2] = {-9, -9}, wb[2] = {-9, -9};
    ember::BudgetState bs; VertexSlot ip; ember::GenerationDiagnostics dg;
    const auto rr = run_leaf(b40, &oc, wf, wb, &bs, &ip, &dg);
    std::printf("defining_basis(1/40): ok=%d comp=%d pub=%d path_candidates=%llu wf=(%lld,%lld) wb=(%lld,%lld) s1_left=(%d,%d)\n",
                rr.ok() ? 1 : 0, rr.ok() ? static_cast<int>(rr.value()) : -1,
                oc.published ? 1 : 0, static_cast<unsigned long long>(dg.path_candidates),
                static_cast<long long>(wf[0]), static_cast<long long>(wf[1]),
                static_cast<long long>(wb[0]), static_cast<long long>(wb[1]),
                bs.interior_left, bs.path_left);
    // 番人: 段 2 到達（path_candidates > 64）かつ公開（published == 1）
    all = CHECK(rr.ok() && rr.value() == ember::Completion::classified && oc.published && dg.published == 1) && all;
    all = CHECK(dg.path_candidates > 64 && dg.path_candidates == 104) && all;
    all = CHECK(wf[0] == 0 && wf[1] == 0 && wb[0] == 1 && wb[1] == 0) && all;
    all = CHECK(bs.interior_left == bs0.interior_left && bs.path_left == bs0.path_left) && all;
    all = CHECK(ip.written()) && all;

    // 独立 GMP 同一点照合（§11: 元の 3 平面を GMP へ写し、18 枚すべてを GMP で構成してガウス消去）
    auto to_pref = [](const SupportPlane& sp) {
      oracle::PlaneRef pr;
      pr.a = oracle::to_mpz(sp.a());
      pr.b = oracle::to_mpz(sp.b());
      pr.c = oracle::to_mpz(sp.c());
      pr.d = oracle::to_mpz(sp.d());
      return pr;
    };
    const oracle::PlaneRef gr[3] = {
        to_pref(pools.supports[r0_idx]),
        to_pref(pools.supports[r1_idx]),
        to_pref(pools.supports[r2_idx])};
    const auto ref_q = oracle::solve_intersection(gr[0], gr[1], gr[2]);
    all = CHECK(ref_q.has_value()) && all;
    if (ref_q.has_value()) {
      const int pairs[3][3] = {{0, 1, 2}, {0, 2, 1}, {1, 2, 0}};
      const int coeffs[6][2] = {{1, 1}, {1, -1}, {2, 1}, {2, -1}, {1, 2}, {1, -2}};
      int verified_18 = 0;
      for (int pi = 0; pi < 3; ++pi) {
        for (int ci = 0; ci < 6; ++ci) {
          const oracle::PlaneRef& pi_ref = gr[pairs[pi][0]];
          const oracle::PlaneRef& pj_ref = gr[pairs[pi][1]];
          const oracle::PlaneRef& pk_ref = gr[pairs[pi][2]];
          oracle::PlaneRef alt;
          auto lin = [&](const oracle::Z& u, const oracle::Z& v, oracle::Z* dst) {
            oracle::Z t1, t2;
            mpz_mul_si(t1.v, u.v, coeffs[ci][0]);
            mpz_mul_si(t2.v, v.v, coeffs[ci][1]);
            mpz_add(dst->v, t1.v, t2.v);
          };
          lin(pi_ref.a, pj_ref.a, &alt.a);
          lin(pi_ref.b, pj_ref.b, &alt.b);
          lin(pi_ref.c, pj_ref.c, &alt.c);
          lin(pi_ref.d, pj_ref.d, &alt.d);
          const auto q_alt = oracle::solve_intersection(pi_ref, pk_ref, alt);
          bool eq = q_alt.has_value();
          if (eq) {
            for (int ax = 0; ax < 3; ++ax)
              if (mpq_cmp((*q_alt)[ax].v, (*ref_q)[ax].v) != 0) eq = false;
          }
          all = CHECK(eq) && all;
          if (eq) ++verified_18;
        }
      }
      all = CHECK(verified_18 == 18) && all;
    }

    // 独立 WNV 照合（§11: 公開した内点から支持法線 ±1/1000 ずらした点の元の箱 A/B への包含）
    if (ip.written()) {
      const HomogeneousPoint& hp = ip.point();
      const oracle::Z hx[3] = {oracle::to_mpz(hp.x1()), oracle::to_mpz(hp.x2()), oracle::to_mpz(hp.x3())};
      const oracle::Z hw = oracle::to_mpz(hp.x4());
      oracle::Q pt[3];
      for (int ax = 0; ax < 3; ++ax) {
        mpq_set_num(pt[ax].v, hx[ax].v);
        mpq_set_den(pt[ax].v, hw.v);
        mpq_canonicalize(pt[ax].v);
      }
      // 対象面の支持平面法線は +x 方向（x=1）であることを独立確認
      const oracle::PlaneRef tsp = to_pref(pools.supports[tgt_face.support_index]);
      all = CHECK(mpz_sgn(tsp.a.v) > 0 && mpz_sgn(tsp.b.v) == 0 && mpz_sgn(tsp.c.v) == 0) && all;
      auto in_box = [](const oracle::Q q[3], int x0, int y0, int z0, int x1, int y1, int z1) {
        const int lo[3] = {x0, y0, z0}, hi[3] = {x1, y1, z1};
        for (int ax = 0; ax < 3; ++ax) {
          oracle::Q ql, qh;
          mpq_set_si(ql.v, lo[ax], 1);
          mpq_set_si(qh.v, hi[ax], 1);
          if (!(mpq_cmp(q[ax].v, ql.v) > 0 && mpq_cmp(q[ax].v, qh.v) < 0)) return 0;
        }
        return 1;
      };
      oracle::Q eps;
      mpq_set_si(eps.v, 1, 1000);
      oracle::Q pf[3] = {pt[0], pt[1], pt[2]}, pb[3] = {pt[0], pt[1], pt[2]};
      mpq_add(pf[0].v, pf[0].v, eps.v);
      mpq_sub(pb[0].v, pb[0].v, eps.v);
      const int exp_wf0 = in_box(pf, -1, -1, -1, 1, 1, 1);
      const int exp_wf1 = in_box(pf, 0, 0, 0, 2, 2, 2);
      const int exp_wb0 = in_box(pb, -1, -1, -1, 1, 1, 1);
      const int exp_wb1 = in_box(pb, 0, 0, 0, 2, 2, 2);
      all = CHECK(wf[0] == exp_wf0 && wf[1] == exp_wf1 && wb[0] == exp_wb0 && wb[1] == exp_wb1) && all;
    }
  }

  // --- 対照 5: 既存成功葉の非回帰（0/0 と 1/324 で WNV・BudgetState・全診断が完全一致）---
  {
    std::vector<RawTri> da, db;
    box_tris(0, 0, 0, 2, 2, 2, &da);
    box_tris(4, 4, 4, 6, 6, 6, &db);
    std::vector<ember::TriangleInput> qda, qdb;
    int bad_d = -1;
    all = CHECK(quantize_mesh(tr, da, &qda, &bad_d) == QuantizeError::ok) && all;
    all = CHECK(quantize_mesh(tr, db, &qdb, &bad_d) == QuantizeError::ok) && all;
    ember::MeshInput DA{qda.data(), static_cast<int>(qda.size())};
    ember::MeshInput DB{qdb.data(), static_cast<int>(qdb.size())};
    BooleanArena d_arena;
    ArenaError dae = ArenaError::bad_limits;
    all = CHECK(BooleanArena::create(lim, &d_arena, &dae)) && all;
    ember::PlanePools dp; ember::BooleanWork dw; ember::OutputSoup dout;
    d_arena.bind(&dp, &dw, &dout);
    ember::Box dbox; ember::DefinedPoint dref;
    auto db_r = ember::boolean_build(DA, DB, &dp, &dw, &dbox, &dref);
    all = CHECK(db_r.ok()) && all;
    if (db_r.ok()) {
      dw.ws.store.planes = dp.supports;
      dw.ws.store.prefix_count = dp.support_count;
      dw.ws.store.used = dp.support_count;
      dw.ws.store.capacity = dp.support_capacity;
      ember::PlaneArrays dpl{dp.edges, dp.supports};
      ember::Soup dsoup{dw.soup_faces, db_r.value(), ember::kBoolDim};
      std::int64_t dwref[2] = {0, 0};
      ember::LocalContext dctx{dsoup, dpl, dbox, dref, dwref, ember::kBoolDim};
      CandidateBudget b_off = b00, b_on = b00;
      b_on.basis_interior_candidates = 1; b_on.basis_path_candidates = 324;
      ember::LeafOutcome o1, o2; std::int64_t wf1[2], wb1[2], wf2[2], wb2[2];
      ember::BudgetState bs1, bs2; ember::GenerationDiagnostics dg1, dg2;
      const auto r1 = ember::classify_leaf(dctx, b_off, dsoup.faces[0].support_index,
                                           dsoup.faces[0].bounds, true, &dw.ws, &o1, wf1, wb1, &bs1, nullptr, &dg1);
      const auto r2 = ember::classify_leaf(dctx, b_on, dsoup.faces[0].support_index,
                                           dsoup.faces[0].bounds, true, &dw.ws, &o2, wf2, wb2, &bs2, nullptr, &dg2);
      all = CHECK(r1.ok() && r2.ok() && o1.published && o2.published) && all;
      all = CHECK(wf1[0] == wf2[0] && wf1[1] == wf2[1] && wb1[0] == wb2[0] && wb1[1] == wb2[1]) && all;
      all = CHECK(bs1.interior_left == bs2.interior_left && bs1.path_left == bs2.path_left &&
                  dg1.path_candidates == dg2.path_candidates &&
                  dg1.interior_accepted == dg2.interior_accepted &&
                  dg1.alternative_tries == dg2.alternative_tries &&
                  dg1.trace_calls == dg2.trace_calls &&
                  same_rejections(dg1, dg2) &&
                  dg1.published == dg2.published) && all;
    }
  }

  // --- 対照 6: 表現不能な代替平面（法線 N 付近）は誤りにせず予算も消費しない ---
  {
    const int saved_prefix = work.ws.store.prefix_count;
    const int saved_used = work.ws.store.used;
    ember::NormalComp nmax;
    ember::BoundedInt<2> c2;
    all = CHECK(ember::NormalComp::try_from_i64(ember::kNormalLimitN, nmax)) && all;
    all = CHECK(ember::BoundedInt<2>::try_from_i64(2, c2)) && all;
    const ember::NormalComp nneg = ember::neg(nmax);
    const ember::NormalComp zero;
    const ember::PlaneOffset d0;
    const ember::BoundedInt<57> d2n = ember::mul(nneg, c2);
    auto p_nr0 = ember::Entry::make_plane(nmax, zero, zero, d0);
    auto p_nr1 = ember::Entry::make_plane(zero, nneg, zero, d2n);
    all = CHECK(p_nr0.ok() && p_nr1.ok()) && all;
    if (p_nr0.ok() && p_nr1.ok()) {
      const int nr0 = d::store_push(&work.ws, p_nr0.value());
      const int nr1 = d::store_push(&work.ws, p_nr1.value());
      work.ws.store.prefix_count = work.ws.store.used;
      ember::DefinedPoint big_ref;
      big_ref.def[0] = nr0; big_ref.def[1] = nr1; big_ref.def[2] = r2_idx;
      all = CHECK(d::make_point(&work.ws, nr0, nr1, r2_idx, &big_ref.slot)) && all;
      ember::LocalContext nr_ctx = ctx;
      nr_ctx.reference = big_ref;
      // 組 (0,1) の係数 (2,1),(2,-1),(1,2),(1,-2) は 2*N > N で out_of_range → 棄却かつ非消費。
      // 予算 37 は (1,1) の 18 + (1,-1) の 18 + 組 (0,2) の (1,1) の 1 件 = 37 でちょうど尽きる。
      CandidateBudget b_nr = b00;
      b_nr.basis_interior_candidates = 1;
      b_nr.basis_path_candidates = 37;
      ember::LeafOutcome oc; std::int64_t wf[2] = {0, 0}, wb[2] = {0, 0};
      ember::BudgetState bs; ember::GenerationDiagnostics dg;
      const auto rr = ember::classify_leaf(nr_ctx, b_nr, tgt_face.support_index, tgt_face.bounds, true,
                                           &work.ws, &oc, wf, wb, &bs, nullptr, &dg);
      const int kNR = static_cast<int>(ember::RejectReason::not_representable);
      all = CHECK(rr.ok() && rr.value() == ember::Completion::exhausted && !oc.published) && all;
      all = CHECK(dg.path_candidates == 64 + 37) && all;
      all = CHECK(dg.rejections[kNR] == dg0.rejections[kNR] + 4) && all;
    }
    work.ws.store.prefix_count = saved_prefix;
    work.ws.store.used = saved_used;
  }

  // --- 対照 7: 負の段 2 予算は budget_sane が invalid_input で拒否 ---
  {
    CandidateBudget bn1 = b00; bn1.basis_interior_candidates = -1;
    CandidateBudget bn2 = b00; bn2.basis_path_candidates = -1;
    ember::LeafOutcome oc; std::int64_t wf[2], wb[2]; ember::BudgetState bs; ember::GenerationDiagnostics dg;
    all = CHECK(run_leaf(bn1, &oc, wf, wb, &bs, nullptr, &dg).has_error(GenerationError::invalid_input)) && all;
    all = CHECK(run_leaf(bn2, &oc, wf, wb, &bs, nullptr, &dg).has_error(GenerationError::invalid_input)) && all;
  }

  // --- 形 1 全体（A=[-1,1]^3 ∪ B=[0,2]^3, L=12, D=4）: 0/0 は exhausted、fixed-v1 は通過 ---
  {
    // 段 2 無効（0/0）で既存 exhausted_leaf が維持されることをゲートで確認
    ember::PlanePools wp; ember::BooleanWork ww; ember::OutputSoup wo; ember::CellWork wcw;
    arena.bind(&wp, &ww, &wo); arena.bind_cells(&wcw);
    ember::BooleanDiagnostics wbd; ember::CellDiagnostics wcd; ember::CellFailure wcf;
    const auto r_off = ember::whole_execute(A, B, ember::BoolOp::unite, ember::BooleanPass::count,
                                            arena.cell_limits(), b00, &wp, &ww, &wcw, &wo, &wbd, &wcd, &wcf);
    all = CHECK(!r_off.ok() && r_off.has_error(ember::CellError::leaf_failed) &&
                wcf.has_bool && wcf.boolean_error == ember::BooleanError::exhausted_leaf) && all;

    // 既定 fixed-v1（段 2 有効）で形 1 全体（L=12, D=4）が完走することをゲートで確認
    arena.bind(&wp, &ww, &wo); arena.bind_cells(&wcw);
    ember::BooleanDiagnostics fbd; ember::CellDiagnostics fcd; ember::CellFailure fcf;
    const auto r_def = ember::whole_execute(A, B, ember::BoolOp::unite, ember::BooleanPass::count,
                                            arena.cell_limits(), budget_fixed_v1(), &wp, &ww, &wcw, &wo, &fbd, &fcd, &fcf);
    all = CHECK(r_def.ok() && wo.poly_count == 39 && wo.bound_count == 137) && all;

    // 明示予算 1/324 および 4/324 での形 1 全体の観測（通ることは事前期待にしない）
    for (int bi : {1, 4}) {
      CandidateBudget b_obs = b00;
      b_obs.basis_interior_candidates = bi;
      b_obs.basis_path_candidates = 324;
      arena.bind(&wp, &ww, &wo); arena.bind_cells(&wcw);
      ember::BooleanDiagnostics obd; ember::CellDiagnostics ocd; ember::CellFailure ocf;
      const auto r_obs = ember::whole_execute(A, B, ember::BoolOp::unite, ember::BooleanPass::count,
                                              arena.cell_limits(), b_obs, &wp, &ww, &wcw, &wo, &obd, &ocd, &ocf);
      std::printf("defining_basis_whole(%d/324): ok=%d polys=%d bounds=%d cells=%lld leaves=%lld splits=%lld fail_err=%s depth=%d frags=%d\n",
                  bi, r_obs.ok() ? 1 : 0, wo.poly_count, wo.bound_count,
                  ocd.cells, ocd.leaves, ocd.splits,
                  r_obs.ok() ? "none" : cell_error_name(cell_error_of(r_obs)),
                  ocf.depth, ocf.fragments);
    }
  }

  if (all) bump("tool_defining_basis_limited");
}

// ---- TP3: 斜面の有理切断を、期待有理面領域で照合する ---------------------------
//
// ★ A = 箱 [0,8]^3、B = 断面が菱形 (4,1),(7,4),(4,7),(1,4) の角柱（z は -2..10）。
//   角柱の側面は斜面で、A の z=0 / z=8 に切られる。A の上下面には菱形の穴があく。
void t_regions_slanted() {
  bool all = true;
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 8, 8, 8, &ra);
  // 菱形の角柱（外向き）。底面 z=-2、上面 z=10。
  {
    const long d[4][2] = {{4,1},{7,4},{4,7},{1,4}};
    const long zl = -2, zh = 10;
    for (int i = 0; i < 4; ++i) {
      const long* a = d[i];
      const long* b = d[(i + 1) % 4];
      // 側面（外向き）: a(zl) -> b(zl) -> b(zh) -> a(zh)
      const double q[4][3] = {{(double)a[0],(double)a[1],(double)zl},
                              {(double)b[0],(double)b[1],(double)zl},
                              {(double)b[0],(double)b[1],(double)zh},
                              {(double)a[0],(double)a[1],(double)zh}};
      const int idx[2][3] = {{0,1,2},{0,2,3}};
      for (int t = 0; t < 2; ++t) {
        RawTri tri;
        for (int k = 0; k < 3; ++k)
          for (int c = 0; c < 3; ++c) tri.v[k][c] = q[idx[t][k]][c];
        rb.push_back(tri);
      }
    }
    // 底面（-z 向き）と上面（+z 向き）
    const int bot[2][3] = {{0,3,2},{0,2,1}};
    const int top[2][3] = {{0,1,2},{0,2,3}};
    for (int t = 0; t < 2; ++t) {
      RawTri tb, tt;
      for (int k = 0; k < 3; ++k) {
        tb.v[k][0] = (double)d[bot[t][k]][0]; tb.v[k][1] = (double)d[bot[t][k]][1]; tb.v[k][2] = (double)zl;
        tt.v[k][0] = (double)d[top[t][k]][0]; tt.v[k][1] = (double)d[top[t][k]][1]; tt.v[k][2] = (double)zh;
      }
      rb.push_back(tb);
      rb.push_back(tt);
    }
  }
  all = CHECK(rb.size() == 12) && all;

  tool_judge::Soup soup;
  RunOutput ro;
  if (!CHECK(reg::run_identity(ra, rb, ember::BoolOp::subtract, &soup, &ro))) return;

  std::vector<tool_regions::Region> want;
  using V = reg::V;
  // A の 4 側面（菱形は x,y とも 1..7 なので触れない）
  want.push_back(tool_regions::make_region(-1,0,0, {V{0,0,0},V{0,0,8},V{0,8,8},V{0,8,0}}));
  want.push_back(tool_regions::make_region(1,0,0,  {V{8,0,0},V{8,8,0},V{8,8,8},V{8,0,8}}));
  want.push_back(tool_regions::make_region(0,-1,0, {V{0,0,0},V{8,0,0},V{8,0,8},V{0,0,8}}));
  want.push_back(tool_regions::make_region(0,1,0,  {V{0,8,0},V{0,8,8},V{8,8,8},V{8,8,0}}));
  // A の z=0 / z=8 面: 正方形から菱形を抜いた輪を 8 枚の三角形に分ける
  const long C[4][2] = {{0,0},{8,0},{8,8},{0,8}};
  const long D[4][2] = {{4,1},{7,4},{4,7},{1,4}};
  for (int i = 0; i < 4; ++i) {
    const long* c0 = C[i];
    const long* c1 = C[(i + 1) % 4];
    const long* di = D[i];
    const long* dn = D[(i + 3) % 4];
    // z=8（外向き +z。+z から見て反時計回り）
    want.push_back(tool_regions::make_region(0,0,1, {V{c0[0],c0[1],8}, V{c1[0],c1[1],8}, V{di[0],di[1],8}}));
    want.push_back(tool_regions::make_region(0,0,1, {V{c0[0],c0[1],8}, V{di[0],di[1],8}, V{dn[0],dn[1],8}}));
    // z=0（外向き -z。順序を逆にする）
    want.push_back(tool_regions::make_region(0,0,-1, {V{di[0],di[1],0}, V{c1[0],c1[1],0}, V{c0[0],c0[1],0}}));
    want.push_back(tool_regions::make_region(0,0,-1, {V{dn[0],dn[1],0}, V{di[0],di[1],0}, V{c0[0],c0[1],0}}));
  }
  // B の 4 側面（z を 0..8 に切った長方形）。差なので【反転】＝法線は菱形の内側を向く
  for (int i = 0; i < 4; ++i) {
    const long* a = D[i];
    const long* b = D[(i + 1) % 4];
    const long dx = b[0] - a[0], dy = b[1] - a[1];
    want.push_back(tool_regions::make_region(-dy, dx, 0,
        {V{a[0],a[1],0}, V{a[0],a[1],8}, V{b[0],b[1],8}, V{b[0],b[1],0}}));
  }
  all = CHECK(want.size() == 24) && all;

  const tool_regions::RegionReport rr = tool_regions::judge_regions(soup, want);
  if (!rr.ok) std::printf("regions(slanted): %s\n", rr.err.c_str());
  all = CHECK(rr.ok) && all;
  // ★★ 枚数の位置づけ（★ 版を 2 度書き違えたので、正確に書く）:
  //   入力は A 12 ＋ B 12 = 24 三角形。期待領域は【四角形 8 ＋ 三角形 16 = 24 片】。
  //   checked は出力多角形ごとに 1 増える（tool_regions.hpp）。
  //   いまの「1 葉 1 出力」の正常経路では、非分割なら出力は【最大 24 片】である。
  //   ★ したがって > 24 は【切断の十分条件になり得る】。
  //   ★ ただし【必要条件ではない】（切断があっても 24 以下になり得る）。
  //     この配置でこの固定値を残すのは「期待領域数より多い出力片を C1〜C5 が全部拾えている」
  //     という固定回帰条件としてであって、切断の一般的な検査としてではない。
  //   ★ t_judge_split から撤去した閾値は【必要条件として使っていた】ので誤りだった。復活させない。
  all = CHECK(rr.checked > 24) && all;
  // ★★ 有理切断が実際に起きたことは、こちらでも別に確かめる。
  //   ★ 枚数だけでは「整数点でしか切れていない」配置と区別できない。
  all = CHECK(rr.rational_vertices > 0) && all;
  if (all) bump("tool_regions_slanted");
}

// ---- 判定器そのものの負の対照（ずれ・欠面・反転・部分重複）----------------------
void t_regions_negative() {
  bool all = true;
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 2, 2, 2, &ra);
  box_tris(4, 4, 4, 6, 6, 6, &rb);
  tool_judge::Soup soup;
  RunOutput ro;
  if (!CHECK(reg::run_identity(ra, rb, ember::BoolOp::unite, &soup, &ro))) return;
  std::vector<tool_regions::Region> good;
  reg::box_regions(0, 0, 0, 2, 2, 2, &good);
  reg::box_regions(4, 4, 4, 6, 6, 6, &good);
  all = CHECK(tool_regions::judge_regions(soup, good).ok) && all;   // ★ 正の基準
  // ★ 以降の対照は polys[0] などを添字する。正の基準が落ちた状態で添字しない。
  if (!CHECK(!soup.polys.empty())) return;
  if (!CHECK(soup.polys[0].support_index >= 0 &&
             static_cast<std::size_t>(soup.polys[0].support_index) < soup.supports.size()))
    return;

  const auto err_is = [](const tool_regions::RegionReport& rr, const char* pre) {
    return !rr.ok && rr.err.compare(0, std::strlen(pre), pre) == 0;
  };

  // (a) ずれ: 期待域を 1 だけずらす → その平面に期待片が無くなる（C1）
  {
    std::vector<tool_regions::Region> bad;
    reg::box_regions(1, 0, 0, 3, 2, 2, &bad);
    reg::box_regions(4, 4, 4, 6, 6, 6, &bad);
    all = CHECK(err_is(tool_regions::judge_regions(soup, bad), "C1:")) && all;
  }
  // (b) 欠面: 期待片を 1 枚落とす → C1
  {
    std::vector<tool_regions::Region> bad = good;
    bad.erase(bad.begin());
    all = CHECK(err_is(tool_regions::judge_regions(soup, bad), "C1:")) && all;
  }
  // (c) ★ 反転: 【出力側】の支持平面の係数と巡回順を同時に反転する。
  //   ★ 期待法線だけを裏返すのではなく、製品が出し得る「向きの誤り」に近い形にする。
  //   巡回順も反転するので C5 は通り、C4（期待外向きとの正の比例）だけが落ちる。
  {
    tool_judge::Soup s2 = soup;
    tool_judge::PlaneCoef neg = s2.supports[static_cast<std::size_t>(s2.polys[0].support_index)];
    mpz_neg(neg.a.v, neg.a.v);
    mpz_neg(neg.b.v, neg.b.v);
    mpz_neg(neg.c.v, neg.c.v);
    mpz_neg(neg.d.v, neg.d.v);
    s2.supports.push_back(neg);
    s2.polys[0].support_index = static_cast<int>(s2.supports.size()) - 1;
    std::reverse(s2.polys[0].kind.begin(), s2.polys[0].kind.end());
    std::reverse(s2.polys[0].index.begin(), s2.polys[0].index.end());
    all = CHECK(err_is(tool_regions::judge_regions(s2, good), "C4:")) && all;
  }
  // (d) 出力から 1 枚落とす → C2（期待片が覆われていない）
  {
    tool_judge::Soup s2 = soup;
    s2.polys.erase(s2.polys.begin());
    all = CHECK(err_is(tool_regions::judge_regions(s2, good), "C2:")) && all;
  }
  // (e) ★ はみ出し: 期待片を同じ平面のまま【小さく】する → C1 の被覆一致で落ちる
  {
    std::vector<tool_regions::Region> bad = good;
    // 箱 A の x=0 面（法線 (-1,0,0)）を半分にする
    bad[0] = tool_regions::make_region(-1, 0, 0,
        {reg::V{0,0,0}, reg::V{0,0,1}, reg::V{0,2,1}, reg::V{0,2,0}});
    all = CHECK(err_is(tool_regions::judge_regions(soup, bad), "C1:")) && all;
  }
  // (f) ★ 部分重複: 同じ面の 2 枚（三角形）に加えて、その【正方形全体】を 1 枚足す。
  //   ★ 面積は増えるが、C3 が C2 より先に走るので「重なり」で落ちる。
  //   ★ 正方形の 4 辺の辺平面は、2 つの三角形の辺としてプールに既にある。
  {
    tool_judge::Soup s2 = soup;
    int ia = -1, ib = -1;
    for (std::size_t i = 0; i < s2.polys.size(); ++i) {
      if (s2.polys[i].support_index == 0) ia = static_cast<int>(i);
      if (s2.polys[i].support_index == 2) ib = static_cast<int>(i);
    }
    all = CHECK(ia >= 0 && ib >= 0) && all;
    if (ia >= 0 && ib >= 0) {
      // 面 0 の辺 e0(v0v1)・e1(v1v2)、面 1 の辺 e1(v2v3)・e2(v3v0)
      tool_judge::Poly sq;
      sq.support_index = 0;
      const int idx[4] = {6 * 0 + 0, 6 * 0 + 2, 6 * 1 + 2, 6 * 1 + 4};
      for (int k = 0; k < 4; ++k) { sq.kind.push_back('e'); sq.index.push_back(idx[k]); }
      s2.polys.push_back(sq);
      const tool_regions::RegionReport rr = tool_regions::judge_regions(s2, good);
      if (rr.ok) std::printf("regions(partial overlap): unexpectedly ok\n");
      else if (rr.err.compare(0, 3, "C3:") != 0)
        std::printf("regions(partial overlap): %s\n", rr.err.c_str());
      all = CHECK(err_is(rr, "C3:")) && all;
    }
  }
  if (all) bump("tool_regions_negative");
}


// ★ 判定の診断を 1 か所にまとめる。★ 新しい切断条件・前提検査・ゼロ対照の失敗でも必ず出す。
//   ★ 計数を省略した場合は「未実施」と分かる形にし、未初期化の値を印字しない。
void dump_judge(const char* tag, const RunOutput& ro, const tool_judge::JudgeReport& rep,
                const tool_judge::Soup& soup, const tool_judge::CutPre& pre,
                const tool_judge::CutEvidence& ev, const std::string& text) {
  std::printf("---- judge diag [%s] ----\n", tag);
  std::printf("  compute: poly_count=%d bound_count=%d\n", ro.counts.poly_count,
              ro.counts.bound_count);
  std::printf("  judge  : ok=%d err=%s checked_polys=%d checked_vertices=%d\n",
              rep.ok ? 1 : 0, rep.err.c_str(), rep.checked_polys, rep.checked_vertices);
  std::printf("  soup   : ok=%d err=%s meshes=%d %d supports=%zu edges=%zu polygons=%zu\n",
              soup.ok ? 1 : 0, soup.err.c_str(), soup.faces_a, soup.faces_b,
              soup.supports.size(), soup.edges.size(), soup.polys.size());
  tool_judge::dump_cuts(pre, ev, tag);
  tool_judge::dump_soup(soup, tag);
  std::printf("---- 読み戻した保存本文 [%s] ----\n%s---- end [%s] ----\n", tag, text.c_str(), tag);
}

// ---- TP1（旧）: 体積と閉じ方による粗い判定（★ 面領域の比較を置き換えない）------
//
// ★ 製品の出力を写さない。保存されたテキストを【別実装の読み手】で読み戻し、
//   頂点を GMP で解き直して、被覆（体積）・向き・重複・境界索引を見る。
void t_judge_union() {
  bool all = true;
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 2, 2, 2, &ra);
  box_tris(4, 4, 4, 6, 6, 6, &rb);
  Transform tr;
  all = CHECK(derive_transform(ra, rb, &tr) == QuantizeError::ok) && all;
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;

  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;
  Failure f;
  RunOutput ro;
  all = CHECK(compute(qa, qb, ember::BoolOp::unite, false, tr, &arena, &f, &ro, false) == Exit::ok) && all;

  // ★ 保存形式を【実ファイルへ書いてから】別実装で読み戻す
  std::string text;
  all = CHECK(save_round_trip(ro.exact_text, &text)) && all;
  const tool_judge::Soup soup = tool_judge::read_soup(text);
  all = CHECK(soup.ok) && all;
  all = CHECK(soup.faces_a == 12 && soup.faces_b == 12) && all;
  if (!soup.ok) {  // ★ 解析できなければ判定へ進まない（番人も立たない）。★ 本文は残す。
    std::printf("judge_union: read_soup failed: %s\n---- 本文 ----\n%s---- end ----\n",
                soup.err.c_str(), text.c_str());
    return;
  }

  // ★ 期待体積は【入力から独立に】求める。互いに素なので和は 2 つの体積の和。
  oracle::Q want = tool_judge::soup_volume6(qa);
  oracle::Q wb = tool_judge::soup_volume6(qb);
  mpq_add(want.v, want.v, wb.v);
  // ★ 変換情報が往復していること（%a は binary64 を厳密に往復する）
  all = CHECK(soup.scale == tr.scale) && all;
  for (int c = 0; c < 3; ++c) all = CHECK(soup.origin[c] == tr.origin[c]) && all;
  // ★ 互いに素な 2 箱では切断が 1 本も入らないので、辺の対合検査を掛けられる
  const tool_judge::JudgeReport rep = tool_judge::judge(soup, want, /*require_edge_pairing=*/true);
  // ★ 前提を【計数の前に】確かめる。★ 崩れていたら数えない（誤った索引の結果を報告しない）。
  const tool_judge::CutPre pre = tool_judge::check_cut_pre(soup, 12, 12);
  tool_judge::CutEvidence ev;                 // ★ counted=false のまま（未実施）
  if (pre.ok) ev = tool_judge::count_cuts(soup);
  bool good = CHECK(rep.ok);
  good = CHECK(rep.checked_polys == 24) && good;
  good = CHECK(rep.checked_vertices == 72) && good;
  good = CHECK(pre.ok) && good;
  good = CHECK(ev.counted) && good;
  // ★ ゼロ対照: 互いに素な 2 箱では切断が 1 つも起きない（計数器の較正）
  good = CHECK(ev.polys_with_foreign == 0) && good;
  good = CHECK(ev.cross_on_a == 0 && ev.cross_on_b == 0) && good;
  good = CHECK(ev.bad_bound == 0) && good;
  all = good && all;
  if (!good) dump_judge("judge_union", ro, rep, soup, pre, ev, text);
  if (all) bump("tool_judge_union");
}

// ---- TP3: 斜面を含む入力を、同じ判定器で見る -----------------------------------
//
// ★ 「成功して多角形数が正」では代替しない。体積・向き・重複・境界索引まで見る。
void t_judge_slanted() {
  bool all = true;
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 8, 8, 8, &ra);
  // ★ 箱の内部に完全に入る四面体（斜面 1 枚を含む）。向きは外向き。
  const double p[4][3] = {{2, 2, 2}, {6, 2, 2}, {2, 6, 2}, {2, 2, 6}};
  const int fidx[4][3] = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
  for (int i = 0; i < 4; ++i) {
    RawTri t;
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 3; ++c) t.v[k][c] = p[fidx[i][k]][c];
    rb.push_back(t);
  }
  Transform tr;
  all = CHECK(derive_transform(ra, rb, &tr) == QuantizeError::ok) && all;
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;

  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;
  Failure f;
  RunOutput ro;
  all = CHECK(compute(qa, qb, ember::BoolOp::subtract, false, tr, &arena, &f, &ro, false) == Exit::ok) && all;

  std::string text;
  all = CHECK(save_round_trip(ro.exact_text, &text)) && all;
  const tool_judge::Soup soup = tool_judge::read_soup(text);
  all = CHECK(soup.ok) && all;
  if (!soup.ok) {  // ★ 同上。★ 本文は残す。
    std::printf("judge_slanted: read_soup failed: %s\n---- 本文 ----\n%s---- end ----\n",
                soup.err.c_str(), text.c_str());
    return;
  }

  // ★ 四面体は箱の内部に完全に入るので、A - B の体積は vol(A) - vol(B)。
  oracle::Q want = tool_judge::soup_volume6(qa);
  oracle::Q wb = tool_judge::soup_volume6(qb);
  mpq_sub(want.v, want.v, wb.v);
  all = CHECK(soup.scale == tr.scale) && all;
  // ★ 四面体は箱の内部に完全に入るので、切断は 1 本も起きない（導出）。
  //   出力は箱 12 枚 ＋ 四面体 4 枚（反転）＝ 16 枚、頂点は 48 になるはずである。
  //   ★ これを「> 12」で緩めない。緩めると、分割が起きていないという事実が隠れる。
  const tool_judge::JudgeReport rep = tool_judge::judge(soup, want, /*require_edge_pairing=*/true);
  const tool_judge::CutPre pre = tool_judge::check_cut_pre(soup, 12, 4);   // ★ 箱 12 ＋ 四面体 4
  tool_judge::CutEvidence ev;
  if (pre.ok) ev = tool_judge::count_cuts(soup);
  bool good = CHECK(rep.ok);
  good = CHECK(rep.checked_polys == 16) && good;
  good = CHECK(rep.checked_vertices == 48) && good;
  good = CHECK(pre.ok) && good;
  good = CHECK(ev.counted) && good;
  // ★ ゼロ対照: 四面体は箱の内部に完全に入るので切断が 1 つも起きない
  good = CHECK(ev.polys_with_foreign == 0) && good;
  good = CHECK(ev.cross_on_a == 0 && ev.cross_on_b == 0) && good;
  good = CHECK(ev.bad_bound == 0) && good;
  all = good && all;
  if (!good) dump_judge("judge_slanted", ro, rep, soup, pre, ev, text);
  if (all) bump("tool_judge_slanted");
}

// ---- TP3b: ★ 切断が実際に起きる配置（T 頂点が出るので対合検査は掛けない）-------
//
// ★ 箱 [0,8]^3 を貫く角柱 [2,2,-2]..[6,6,10] を引く。角柱の側面が箱の z=0 / z=8 で切られる。
//   ★ ここで初めて「分割された葉」「4 辺以上の多角形」「反転して出る面」を判定器が見る。
//   ★ 期待体積は vol(A) - vol(A ∩ B)。A ∩ B は [2,2,0]..[6,6,8] の箱で、こちらも入力から作る。
void t_judge_split() {
  bool all = true;
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 8, 8, 8, &ra);
  box_tris(2, 2, -2, 6, 6, 10, &rb);
  Transform tr;
  all = CHECK(derive_transform(ra, rb, &tr) == QuantizeError::ok) && all;
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;

  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;
  Failure f;
  RunOutput ro;
  all = CHECK(compute(qa, qb, ember::BoolOp::subtract, false, tr, &arena, &f, &ro, false) == Exit::ok) && all;

  std::string text;
  all = CHECK(save_round_trip(ro.exact_text, &text)) && all;
  const tool_judge::Soup soup = tool_judge::read_soup(text);
  all = CHECK(soup.ok) && all;
  if (!soup.ok) {  // ★ 同上。★ 本文は残す。
    std::printf("judge_split: read_soup failed: %s\n---- 本文 ----\n%s---- end ----\n",
                soup.err.c_str(), text.c_str());
    return;
  }

  // ★ 交わりの箱を【入力と同じ道具で】作って体積を出す（出力からは作らない）
  std::vector<RawTri> rx;
  box_tris(2, 2, 0, 6, 6, 8, &rx);
  std::vector<ember::TriangleInput> qx;
  all = CHECK(quantize_mesh(tr, rx, &qx, &bad) == QuantizeError::ok) && all;
  oracle::Q want = tool_judge::soup_volume6(qa);
  oracle::Q wx = tool_judge::soup_volume6(qx);
  mpq_sub(want.v, want.v, wx.v);

  // ★ 切断が入るので T 頂点があり得る。辺の対合検査は掛けない（判定器の限界）。
  const tool_judge::JudgeReport rep = tool_judge::judge(soup, want, /*require_edge_pairing=*/false);
  const tool_judge::CutPre pre = tool_judge::check_cut_pre(soup, 12, 12);
  tool_judge::CutEvidence ev;
  if (pre.ok) ev = tool_judge::count_cuts(soup);
  bool good = CHECK(rep.ok);
  good = CHECK(pre.ok) && good;
  good = CHECK(ev.counted) && good;
  good = CHECK(ev.bad_bound == 0) && good;
  // ★★ 切断の証拠に【枚数を使わない】。「自分の辺でない境界を持つ出力片」を数える。
  //   ★ この配置で枚数閾値を使っていたのが誤りだったのは、それを【必要条件】として
  //     置いていたからである。★ 十分条件としての枚数の使用まで否定するものではない
  //     （t_regions_slanted の rr.checked > 24 は固定回帰条件として残してある）。
  //   ★ さらに【方向別】に見る。cross は片方向だけでも真になるので、
  //     「A は B に切られ、B は B 内の別面に切られた」でも通ってしまう。
  //     A 側・B 側の【両方】が正であることを要求する。
  good = CHECK(ev.cross_on_a > 0) && good;   // ★ A の面が B の平面で切られた
  good = CHECK(ev.cross_on_b > 0) && good;   // ★ B の面が A の平面で切られた
  all = good && all;
  // ★ 枚数は【印字するだけ】。合否の条件にはしない。
  //   ★ 理由は「枚数が証拠にならない」ではなく、【必要条件として使えない】から。
  //     切断があっても 24 以下になり得るので、この配置では合否に使えない。
  std::printf("judge(split): checked_polys=%d checked_vertices=%d polygons=%zu\n",
              rep.checked_polys, rep.checked_vertices, soup.polys.size());
  if (!good) dump_judge("judge_split", ro, rep, soup, pre, ev, text);
  if (all) bump("tool_judge_split");
}

// ---- TN: 読み手が壊れを検出できること（★ 判定器の半分にも番人を付ける）---------
void t_reader_rejects() {
  bool all = true;
  const std::string good =
      "ember-soup 3\n"
      "transform scale 1 origin 0x0p+0 0x0p+0 0x0p+0 rounding half_even\n"
      "meshes 0 0\n"
      "supports 0\n"
      "edges 0\n"
      "polygons 0\n";
  all = CHECK(tool_judge::read_soup(good).ok) && all;   // ★ 正の基準
  // 版が違う（★ 正常な全文の【版だけ】を変える。ほかの不備で落ちたのと混ぜない）
  {
    std::string bad = good;
    const std::size_t p = bad.find(kMagicLine);
    if (!CHECK(p != std::string::npos)) return;     // ★ npos に足して巻き戻さない
    // ★ 版の【1 文字だけ】を変える。長さも改行も動かさない。
    const std::size_t vpos = p + std::strlen("ember-soup ");
    all = CHECK(bad[vpos] == '3') && all;
    bad[vpos] = '2';
    // ★ 「その 1 文字以外は good と完全に同じ」ことを見る。
    //   ★ 長さの比較だけでは恒真（operator[] は長さを変えない）で、検出器にならない。
    all = CHECK(bad.compare(0, vpos, good, 0, vpos) == 0) && all;
    all = CHECK(bad.compare(vpos + 1, std::string::npos,
                            good, vpos + 1, std::string::npos) == 0) && all;
    const tool_judge::Soup r = tool_judge::read_soup(bad);
    all = CHECK(!r.ok) && all;
    all = CHECK(r.err == "magic") && all;            // ★ 狙った理由で落ちていること
  }
  // transform の語数が足りない
  {
    std::string bad = good;
    const std::size_t p = bad.find("rounding half_even");
    bad.erase(p, std::strlen("rounding half_even"));
    all = CHECK(!tool_judge::read_soup(bad).ok) && all;
  }
  // scale が 0（1 未満）
  {
    std::string bad = good;
    const std::size_t p = bad.find("scale 1");
    bad.replace(p, 7, "scale 0");
    all = CHECK(!tool_judge::read_soup(bad).ok) && all;
  }
  // origin が非有限
  {
    std::string bad = good;
    const std::size_t p = bad.find("0x0p+0");
    bad.replace(p, 6, "nan   ");
    all = CHECK(!tool_judge::read_soup(bad).ok) && all;
  }
  // 末尾に余分な行
  all = CHECK(!tool_judge::read_soup(good + "extra\n").ok) && all;
  // 多角形の語数が合わない
  {
    std::string bad = good;
    const std::size_t p = bad.find("polygons 0");
    bad.replace(p, 10, "polygons 1");
    bad += "  0 3 s 0 s 0\n";   // ★ 3 対そろっていない（2 対しかない）
    all = CHECK(!tool_judge::read_soup(bad).ok) && all;
  }
  if (all) bump("tool_reader_rejects");
}

// ---- TU10: 丸め境界（★ 最近接・偶数。丸めモードに依存しない自前実装）-----------
void t_round_half_even() {
  bool all = true;
  all = CHECK(round_half_even(2.5) == 2.0) && all;    // 偶数側
  all = CHECK(round_half_even(1.5) == 2.0) && all;
  all = CHECK(round_half_even(0.5) == 0.0) && all;
  all = CHECK(round_half_even(-0.5) == 0.0) && all;
  all = CHECK(round_half_even(-1.5) == -2.0) && all;
  all = CHECK(round_half_even(-2.5) == -2.0) && all;
  all = CHECK(round_half_even(2.4) == 2.0) && all;
  all = CHECK(round_half_even(2.6) == 3.0) && all;
  all = CHECK(round_half_even(-2.4) == -2.0) && all;
  all = CHECK(round_half_even(-2.6) == -3.0) && all;
  // ★ 2^52 以上は整数しか表現できないので素通りする
  all = CHECK(round_half_even(4503599627370496.0) == 4503599627370496.0) && all;
  if (all) bump("tool_round_half_even");
}

// ---- TU11: 範囲外と s < 1（TN11）-----------------------------------------------
void t_range_rejects() {
  bool all = true;
  Transform t;
  t.origin[0] = 0.0; t.origin[1] = 0.0; t.origin[2] = 0.0;
  t.scale = 1;
  // ★ 整数変換の前に範囲外を捕まえる
  double p[3] = {static_cast<double>(kCoordLimitV), 0.0, 0.0};
  std::int64_t q[3];
  all = CHECK(quantize_point(t, p, q) == QuantizeError::out_of_range) && all;
  p[0] = static_cast<double>(kCoordLimitV - 1);
  all = CHECK(quantize_point(t, p, q) == QuantizeError::ok) && all;  // ★ 上界ちょうどは通る
  all = CHECK(q[0] == kCoordLimitV - 1) && all;
  // ★ r が大きすぎて sd < 1 になる入力は拒否する
  std::vector<RawTri> huge(1), none;
  for (int k = 0; k < 3; ++k)
    for (int c = 0; c < 3; ++c) huge[0].v[k][c] = 0.0;
  huge[0].v[1][0] = 1.0e300;
  huge[0].v[2][1] = 1.0;
  Transform t2;
  all = CHECK(derive_transform(huge, none, &t2) == QuantizeError::scale_too_small) && all;
  if (all) bump("tool_range_rejects");
}

// ---- TU12: 16 進肢と多倍長→binary64（★ §8.3 が名指しした作業単位）--------------
void t_limb_roundtrip() {
  bool all = true;
  // 支持平面 x = 0 の係数を書き出して、肢の形と値を照合する
  Fallible<SupportPlane, PlaneEntryError> sp = detail_proto();
  all = CHECK(sp.ok()) && all;
  if (!sp.ok()) return;
  std::string s16;
  ember_tool::detail::append_limbs_hex(sp.value().a(), &s16);
  // ★ NormalComp は BoundedInt<55> なので 1 肢（16 桁）
  all = CHECK(s16.size() == 16) && all;
  all = CHECK(s16 == "0000000000000001") && all;  // a = 1
  std::string d16;
  ember_tool::detail::append_limbs_hex(sp.value().d(), &d16);
  // ★ PlaneOffset は BoundedInt<83> なので 2 肢（16 桁 + ':' + 16 桁）
  all = CHECK(d16.size() == 33) && all;
  all = CHECK(d16 == "0000000000000000:0000000000000000") && all;  // d = 0
  // 値の往復（段階的近似）
  all = CHECK(ember_tool::detail::limbs_to_double(sp.value().a()) == 1.0) && all;
  all = CHECK(ember_tool::detail::limbs_to_double(sp.value().d()) == 0.0) && all;
  // ★ 負の値も見る（2 の補数 → 絶対値）
  BoundedInt<20> neg;
  all = CHECK(BoundedInt<20>::try_from_i64(-12345, neg)) && all;
  all = CHECK(ember_tool::detail::limbs_to_double(neg) == -12345.0) && all;
  if (all) bump("tool_limb_roundtrip");
}

// ---- TP9: 確保し直すとポインタが変わる。再 bind が要ることを検査する -----------
void t_rebind_required() {
  bool all = true;
  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;

  ember::PlanePools pools;
  ember::BooleanWork w;
  ember::OutputSoup out;
  arena.bind(&pools, &w, &out);
  const std::uintptr_t before = reinterpret_cast<std::uintptr_t>(out.polys);
  const int cap_before = out.poly_capacity;
  all = CHECK(before != 0 && cap_before == 1) && all;  // ★ 初期の器は 1 要素

  ember::BooleanCounts c;
  c.poly_count = 1000;   // ★ 確保し直せばポインタも容量も変わる大きさ
  c.bound_count = 3000;
  all = CHECK(arena.reserve_output(c, &ae)) && all;
  // ★ 再 bind しなければ、out は【古いポインタと古い容量】のままである
  all = CHECK(reinterpret_cast<std::uintptr_t>(out.polys) == before) && all;
  all = CHECK(out.poly_capacity == cap_before) && all;
  arena.bind(&pools, &w, &out);
  // ★ ここが肝心: 確保し直すと【ポインタそのものが変わる】。
  //   容量だけを見る検査では、再 bind を落とす変異を取り逃がす。
  all = CHECK(reinterpret_cast<std::uintptr_t>(out.polys) != before) && all;
  all = CHECK(out.poly_capacity == 1001) && all;   // ★ 器は count+1
  all = CHECK(out.bound_capacity == 3001) && all;
  out.poly_capacity = c.poly_count;                // ★ 製品へ渡す容量は計数値そのもの
  out.bound_capacity = c.bound_count;
  all = CHECK(out.poly_capacity == 1000 && out.bound_capacity == 3000) && all;
  if (all) bump("tool_rebind_required");
}

// ---- TN4: 容量・予算・確保の失敗と、失敗後の未公開 -----------------------------
void t_failure_paths() {
  bool all = true;
  std::vector<RawTri> ra, rb;
  box_tris(0, 0, 0, 2, 2, 2, &ra);
  box_tris(4, 4, 4, 6, 6, 6, &rb);
  Transform tr;
  all = CHECK(derive_transform(ra, rb, &tr) == QuantizeError::ok) && all;
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;

  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;

  ember::MeshInput A, B;
  A.tris = qa.data(); A.count = static_cast<int>(qa.size());
  B.tris = qb.data(); B.count = static_cast<int>(qb.size());

  // ★ 容量不足: 1 枚（境界 3 枚）は書けて 2 枚目で落ちる形に固定する
  {
    ember::PlanePools pools;
    ember::BooleanWork w;
    ember::OutputSoup out;
    ember::BooleanDiagnostics d;
    ember::BooleanFailure bf;
    // ★ 先に【実体を確保し直して】から束ねる。容量だけを手で上げると器を溢れる。
    ember::BooleanCounts want;
    want.poly_count = 1;
    want.bound_count = 3;
    all = CHECK(arena.reserve_output(want, &ae)) && all;
    arena.bind(&pools, &w, &out);
    out.poly_capacity = want.poly_count;    // ★ 器は +1、製品へ渡す容量は計数値そのもの
    out.bound_capacity = want.bound_count;
    Fallible<ember::BooleanCounts, ember::BooleanError> r = ember::boolean_publish(
        A, B, ember::BoolOp::unite, budget_fixed_v1(), want, &pools, &w, &out, &d, &bf);
    all = CHECK(!r.ok()) && all;
    all = CHECK(r.has_error(ember::BooleanError::insufficient_capacity)) && all;
    all = CHECK(exit_of_result(r) == Exit::capacity) && all;
    all = CHECK(bf.has_stage && bf.stage == ember::BooleanStage::output) && all;
    // ★ 未公開（両件数が 0 へ戻る）
    all = CHECK(out.poly_count == 0 && out.bound_count == 0) && all;
  }

  // ★ 予算切れ: 半分重なる 2 箱を、内点 1・経路 1・試行 1 で回す。
  //   ★ 座標は tests/test_main.cpp:5281-5311 の同型の対照と【同じ生の整数 0..6】にする。
  //   量子化して約 2.2e7 倍にすると、「軸経路の分母が大きすぎて not_representable になる」
  //   という導出がそのまま成り立つ保証が無いためである。
  {
    std::vector<RawTri> oa, ob;
    box_tris(0, 0, 0, 4, 4, 4, &oa);
    box_tris(2, 0, 0, 6, 4, 4, &ob);
    Transform t2;                      // ★ 恒等変換（scale = 1、原点 0）
    t2.origin[0] = 0.0; t2.origin[1] = 0.0; t2.origin[2] = 0.0;
    t2.scale = 1;
    std::vector<ember::TriangleInput> ea, eb;
    all = CHECK(quantize_mesh(t2, oa, &ea, &bad) == QuantizeError::ok) && all;
    all = CHECK(quantize_mesh(t2, ob, &eb, &bad) == QuantizeError::ok) && all;
    all = CHECK(ea[0].v[0][0] == 0 && ea[0].v[0][1] == 0) && all;  // ★ 生の座標のまま
    ember::MeshInput MA, MB;
    MA.tris = ea.data(); MA.count = static_cast<int>(ea.size());
    MB.tris = eb.data(); MB.count = static_cast<int>(eb.size());
    CandidateBudget tight = budget_fixed_v1();
    tight.interior_candidates = 1;
    tight.attempts_per_vertex = 1;
    tight.path_candidates = 1;
    tight.use_fp_heuristic = false;
    tight.trap_assurance = FpTrapAssurance::not_assured;
    tight.basis_interior_candidates = 0;
    tight.basis_path_candidates = 0;
    ember::PlanePools pools;
    ember::BooleanWork w;
    ember::OutputSoup out;
    ember::BooleanDiagnostics d;
    ember::BooleanFailure bf;
    // ★ 直前のケースの器の残りサイズに依存させない（両方の容量を明示で置く）。
    //   ★ ここは exhausted で落ちる想定だが、容量不足に化けて別の失敗になるのを防ぐ。
    ember::BooleanCounts room;
    room.poly_count = 4096;
    room.bound_count = 16384;
    all = CHECK(arena.reserve_output(room, &ae)) && all;
    arena.bind(&pools, &w, &out);
    Fallible<int, ember::BooleanError> r =
        ember::boolean_execute(MA, MB, ember::BoolOp::unite, ember::BooleanPass::fill, tight,
                               &pools, &w, &out, &d, &bf);
    all = CHECK(!r.ok()) && all;
    all = CHECK(r.has_error(ember::BooleanError::exhausted_leaf)) && all;
    all = CHECK(exit_of_result(r) == Exit::budget) && all;
    all = CHECK(bf.has_stage && bf.stage == ember::BooleanStage::classification) && all;
  }

  // ★ 確保の失敗を【製品の経路（compute）】で通す。★ 試験自身が無効化しない。
  {
    Failure f;
    RunOutput ro;
    // ★ 観測窓の初期値が期待値と同じだと、「窓へ書く」処理を消しても検出できない。
    //   先に【毒】を入れ、呼出後にそれが消えていることまで見る。
    ember::OutputSoup poison;
    poison.polys = reinterpret_cast<ember::OutputPolygon*>(static_cast<std::uintptr_t>(1));
    poison.poly_capacity = -1;
    poison.poly_count = -1;
    poison.bound_kind = reinterpret_cast<BoundKind*>(static_cast<std::uintptr_t>(1));
    poison.bound_index = reinterpret_cast<int*>(static_cast<std::uintptr_t>(1));
    poison.bound_capacity = -1;
    poison.bound_count = -1;

    // (i) ★ 較正: 【故障なし】で同じ入力を通すと、窓は【書かれない】。
    //   これを見ないと、窓の 0 / nullptr が「失敗経路で無効化された結果」なのか
    //   「そもそも誰も書いていない初期値」なのかを区別できない。
    observed_output() = poison;
    RunOutput rok;
    const Exit eok = compute(qa, qb, ember::BoolOp::unite, false, tr, &arena, &f, &rok, false);
    all = CHECK(eok == Exit::ok) && all;
    all = CHECK(!rok.exact_text.empty()) && all;     // ★ 公開まで進んだ側の較正
    {
      // ★ 本番 (ii) と【同じ 7 欄】を見る。粒度を変えると「書かれていない」の意味が変わる。
      const ember::OutputSoup& oc = observed_output();
      all = CHECK(oc.polys == poison.polys) && all;
      all = CHECK(oc.bound_kind == poison.bound_kind) && all;
      all = CHECK(oc.bound_index == poison.bound_index) && all;
      all = CHECK(oc.poly_capacity == -1 && oc.bound_capacity == -1) && all;
      all = CHECK(oc.poly_count == -1 && oc.bound_count == -1) && all;
    }

    // (ii) 故障ありの本番
    observed_output() = poison;
    force_reserve_failure() = true;
    const Exit e = compute(qa, qb, ember::BoolOp::unite, false, tr, &arena, &f, &ro, false);
    force_reserve_failure() = false;
    all = CHECK(e == Exit::alloc) && all;
    all = CHECK(f.code == Exit::alloc) && all;
    // ★ 本文が組まれていない。★ ただし compute は冒頭で両方 clear するので、
    //   【これ単独は「公開・保存へ進んでいない」証拠にはならない】。
    all = CHECK(ro.exact_text.empty()) && all;
    all = CHECK(ro.obj_text.empty()) && all;
    // ★ 製品の失敗分岐が【実際に扱った借用出力】を見る。
    //   ★ これが無いと、製品側の invalidate を消しても試験が通ってしまう。
    //
    // ★★ ここで【直接観測しているもの】と【静的に言えるだけのもの】を分ける。
    //   直接観測している: (1) 確保失敗の分岐に【到達した】こと（毒が上書きされている）、
    //                     (2) その分岐が借用出力を【無効化した結果】。
    //   直接観測していない: 公開（boolean_publish）・保存（publish_atomically）へ
    //                     【進んでいない】こと。これは run.hpp の確保失敗分岐が
    //                     その場で return しており、以降の呼出しが無い、という
    //                     【ソースの静的な確認】から言っているだけである。
    //                     ★ 呼出し回数を数える観測機構は無い。
    //   ★ (i) の較正が示すのも「成功経路では窓が書かれない」までで、
    //     計数の失敗・充填の失敗の経路は較正していない。
    //   ★ この読みは observed_output() への書込みが run.hpp の確保失敗分岐 1 か所だけ、
    //     という前提に依存する。書込み箇所が増えたら崩れる。
    const ember::OutputSoup& ov = observed_output();
    all = CHECK(ov.polys == nullptr) && all;
    all = CHECK(ov.bound_kind == nullptr && ov.bound_index == nullptr) && all;
    all = CHECK(ov.poly_capacity == 0 && ov.bound_capacity == 0) && all;
    all = CHECK(ov.poly_count == 0 && ov.bound_count == 0) && all;
  }

  // ★ 導出上界の超過は、確保へ進む前に拒否する
  {
    ember::PlanePools pools;
    ember::BooleanWork w;
    ember::OutputSoup out;
    arena.bind(&pools, &w, &out);
    ember::BooleanCounts huge;
    huge.poly_count = 139905;   // ★ 導出上界 139904 を 1 だけ超える
    huge.bound_count = 3;
    all = CHECK(!arena.reserve_output(huge, &ae)) && all;
    all = CHECK(ae == ArenaError::too_large) && all;
    // ★ 無効化そのものの検査（製品が呼ぶのと同じ関数）
    BooleanArena::invalidate(&out);
    all = CHECK(out.polys == nullptr && out.bound_kind == nullptr) && all;
    all = CHECK(out.poly_capacity == 0 && out.bound_capacity == 0) && all;
    all = CHECK(out.poly_count == 0 && out.bound_count == 0) && all;
  }
  if (all) bump("tool_failure_paths");
}

// ---- TN5: 途中書込みの失敗と、公開後の同期の失敗 -------------------------------
void t_save_failures() {
  bool all = true;
  std::string dirs;
  all = CHECK(make_temp_dir("save", &dirs)) && all;
  if (dirs.empty()) return;
  const char* dir = dirs.c_str();
  const std::string out = dirs + "/out.soup";
  const std::string body = "ember-soup 3\nbody\n";

  // (0) まず正常に公開して、旧出力を作る
  SaveOutcome ok0 = publish_atomically(out, "OLD\n");
  all = CHECK(ok0.ok && ok0.published) && all;
  all = CHECK(diagnose_save(ok0.ok, ok0.published) == Diagnosis::none) && all;  // ★ 成功側の枝

  // ★ (1) 途中書込みの失敗 → 公開前。旧出力は無傷でなければならない。
  fault_hooks().fail_write_after = 4;
  SaveOutcome s1 = publish_atomically(out, body);
  fault_hooks().fail_write_after = -1;
  all = CHECK(!s1.ok) && all;
  all = CHECK(!s1.published) && all;                       // ★ 公開していない
  all = CHECK(s1.stage == SaveStage::write) && all;
  all = CHECK(read_all(out) == std::string("OLD\n")) && all;  // ★ 旧出力が全文で無傷
  // ★ 注入が効いた証跡: 4 バイトだけ書けていたこと、errno、段
  all = CHECK(s1.written == 4) && all;
  all = CHECK(s1.err == EIO) && all;
  // ★ 製品の診断への写像（CLI と同じ関数）
  all = CHECK(diagnose_save(s1.ok, s1.published) == Diagnosis::not_published) && all;

  // ★ (3) 公開後の同期の失敗 → 旧出力は戻せない。新しい出力が見えている。
  fault_hooks().fail_fsync_dir = true;
  SaveOutcome s3 = publish_atomically(out, body);
  fault_hooks().fail_fsync_dir = false;
  all = CHECK(!s3.ok) && all;
  all = CHECK(s3.published) && all;                        // ★ 公開済み
  all = CHECK(s3.stage == SaveStage::fsync_dir) && all;
  all = CHECK(read_all(out) == body) && all;   // ★ 新しい方に【全文で】置き換わっている
  all = CHECK(s3.err == EIO) && all;
  all = CHECK(s3.written == body.size()) && all;   // ★ 本体は全部書けていた
  all = CHECK(diagnose_save(s3.ok, s3.published) == Diagnosis::published_but_unsynced) && all;

  // ★ rename の失敗が【rename の段】で起きること（一時作成の失敗で代替合格しない）
  {
    const std::string asdir = std::string(dir) + "/asdir";
    all = CHECK(::mkdir(asdir.c_str(), 0755) == 0) && all;
    const std::string keep = asdir + "/keep";
    std::FILE* kf = std::fopen(keep.c_str(), "wb");
    all = CHECK(kf != nullptr) && all;
    if (kf != nullptr) { std::fputs("K\n", kf); std::fclose(kf); }
    const SaveOutcome sr = publish_atomically(asdir, body);
    all = CHECK(!sr.ok) && all;
    all = CHECK(!sr.published) && all;
    all = CHECK(sr.stage == SaveStage::rename) && all;   // ★ create_temp ではない
    all = CHECK(diagnose_save(sr.ok, sr.published) == Diagnosis::not_published) && all;
    all = CHECK(sr.written == body.size()) && all;       // ★ 本体は全部書けていた
    all = CHECK(read_all(keep) == std::string("K\n")) && all;  // ★ 中身は無傷
    all = CHECK(::unlink(keep.c_str()) == 0) && all;
    all = CHECK(::rmdir(asdir.c_str()) == 0) && all;
  }

  // ★ 一時ファイルが残っていないこと（(1) の後始末が効いた証拠）。
  //   残っていれば rmdir が ENOTEMPTY で失敗する。
  all = CHECK(::unlink(out.c_str()) == 0) && all;
  all = CHECK(::rmdir(dir) == 0) && all;
  if (all) bump("tool_save_failures");
}

// ---- Track G: セル木 1 パス並列実行・適応作業域・決定的失敗の単体試験 -----------
void subdiv_box_tris(double x0, double y0, double z0, double x1, double y1, double z1,
                     std::vector<RawTri>* out) {
  const double xs[3] = {x0, 0.5 * (x0 + x1), x1};
  const double ys[3] = {y0, 0.5 * (y0 + y1), y1};
  const double zs[3] = {z0, 0.5 * (z0 + z1), z1};
  const auto emit_quad = [&](const double p0[3], const double p1[3], const double p2[3],
                             const double p3[3]) {
    const double* q[4] = {p0, p1, p2, p3};
    const int idx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (int t = 0; t < 2; ++t) {
      RawTri tri;
      for (int k = 0; k < 3; ++k)
        for (int c = 0; c < 3; ++c) tri.v[k][c] = q[idx[t][k]][c];
      out->push_back(tri);
    }
  };
  for (int iy = 0; iy < 2; ++iy) {
    for (int iz = 0; iz < 2; ++iz) {
      const double a0[3] = {xs[0], ys[iy], zs[iz]};
      const double a1[3] = {xs[0], ys[iy], zs[iz + 1]};
      const double a2[3] = {xs[0], ys[iy + 1], zs[iz + 1]};
      const double a3[3] = {xs[0], ys[iy + 1], zs[iz]};
      emit_quad(a0, a1, a2, a3);
      const double b0[3] = {xs[2], ys[iy], zs[iz]};
      const double b1[3] = {xs[2], ys[iy + 1], zs[iz]};
      const double b2[3] = {xs[2], ys[iy + 1], zs[iz + 1]};
      const double b3[3] = {xs[2], ys[iy], zs[iz + 1]};
      emit_quad(b0, b1, b2, b3);
    }
  }
  for (int ix = 0; ix < 2; ++ix) {
    for (int iz = 0; iz < 2; ++iz) {
      const double a0[3] = {xs[ix], ys[0], zs[iz]};
      const double a1[3] = {xs[ix + 1], ys[0], zs[iz]};
      const double a2[3] = {xs[ix + 1], ys[0], zs[iz + 1]};
      const double a3[3] = {xs[ix], ys[0], zs[iz + 1]};
      emit_quad(a0, a1, a2, a3);
      const double b0[3] = {xs[ix], ys[2], zs[iz]};
      const double b1[3] = {xs[ix], ys[2], zs[iz + 1]};
      const double b2[3] = {xs[ix + 1], ys[2], zs[iz + 1]};
      const double b3[3] = {xs[ix + 1], ys[2], zs[iz]};
      emit_quad(b0, b1, b2, b3);
    }
  }
  for (int ix = 0; ix < 2; ++ix) {
    for (int iy = 0; iy < 2; ++iy) {
      const double a0[3] = {xs[ix], ys[iy], zs[0]};
      const double a1[3] = {xs[ix], ys[iy + 1], zs[0]};
      const double a2[3] = {xs[ix + 1], ys[iy + 1], zs[0]};
      const double a3[3] = {xs[ix + 1], ys[iy], zs[0]};
      emit_quad(a0, a1, a2, a3);
      const double b0[3] = {xs[ix], ys[iy], zs[2]};
      const double b1[3] = {xs[ix + 1], ys[iy], zs[2]};
      const double b2[3] = {xs[ix + 1], ys[iy + 1], zs[2]};
      const double b3[3] = {xs[ix], ys[iy + 1], zs[2]};
      emit_quad(b0, b1, b2, b3);
    }
  }
}

void t_cells_parallel_one_pass() {
  bool all = true;

  // (1) ArenaLimits 既定値と make_cli_arena_limits の defer_leaf_bsp 設定
  {
    ArenaLimits def_lim;
    all = CHECK(!def_lim.defer_leaf_bsp) && all;
    Options opts;
    ArenaLimits cli_lim;
    all = CHECK(make_cli_arena_limits(60, opts, &cli_lim)) && all;
    all = CHECK(cli_lim.defer_leaf_bsp) && all;
    BooleanArena cli_arena;
    ArenaError ae = ArenaError::bad_limits;
    all = CHECK(BooleanArena::create(cli_lim, &cli_arena, &ae)) && all;
    all = CHECK(cli_arena.cells() && cli_arena.defer_leaf_bsp()) && all;

    // 範囲外 num_threads の拒否
    std::vector<ember::TriangleInput> empty_a, empty_b;
    const Transform tr = reg::identity();
    Failure f;
    RunOutput ro;
    all = CHECK(compute(empty_a, empty_b, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 0,
                        &cli_arena, &f, &ro, false) == Exit::internal_contract) && all;
    all = CHECK(f.code == Exit::internal_contract) && all;
    all = CHECK(compute(empty_a, empty_b, ember::BoolOp::unite, false, tr, budget_fixed_v1(),
                        kMaxCliThreads + 1, &cli_arena, &f, &ro, false) ==
                Exit::internal_contract) && all;
    all = CHECK(f.code == Exit::internal_contract) && all;
  }

  // 60 面（48 面細分箱 [0,8]^3 ＋ 12 面箱 [4,12]^3）
  std::vector<RawTri> ra, rb;
  subdiv_box_tris(0, 0, 0, 8, 8, 8, &ra);
  box_tris(4, 4, 4, 12, 12, 12, &rb);
  all = CHECK(ra.size() == 48 && rb.size() == 12) && all;

  const Transform tr = reg::identity();
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;

  ArenaLimits lim_ref;
  lim_ref.max_faces = 64;
  lim_ref.max_depth = 8;
  lim_ref.max_cells = 256;
  lim_ref.leaf_threshold = 12;
  lim_ref.max_leaf_fragments = 24;
  lim_ref.max_fragments_total = 4096;
  lim_ref.max_bounds_total = 32768;
  lim_ref.defer_leaf_bsp = false;

  ArenaLimits lim_def = lim_ref;
  lim_def.defer_leaf_bsp = true;

  BooleanArena arena_ref, arena_def;
  ArenaError ae = ArenaError::bad_limits;
  all = CHECK(BooleanArena::create(lim_ref, &arena_ref, &ae)) && all;
  all = CHECK(BooleanArena::create(lim_def, &arena_def, &ae)) && all;
  all = CHECK(arena_ref.cells() && !arena_ref.defer_leaf_bsp()) && all;
  all = CHECK(arena_def.cells() && arena_def.defer_leaf_bsp()) && all;
  // defer_leaf_bsp=true がメイン側 BspArena を実際に省略していることを bind() で直接確認
  {
    ember::PlanePools pr, pd;
    ember::BooleanWork wr, wd;
    ember::OutputSoup or_, od;
    arena_ref.bind(&pr, &wr, &or_);
    arena_def.bind(&pd, &wd, &od);
    all = CHECK(wr.arena.nodes != nullptr && wr.arena.node_capacity > 0) && all;
    all = CHECK(wr.arena.bound_kind != nullptr && wr.arena.bound_index != nullptr &&
                wr.arena.bound_capacity > 0) && all;
    all = CHECK(wd.arena.nodes == nullptr && wd.arena.node_capacity == 0) && all;
    all = CHECK(wd.arena.bound_kind == nullptr && wd.arena.bound_index == nullptr &&
                wd.arena.bound_capacity == 0) && all;
  }

  // (2) 空入力での不正 BoolOp 拒否と正当 op の成功
  {
    std::vector<ember::TriangleInput> empty_a, empty_b;
    Failure f;
    RunOutput ro;
    const ember::BoolOp bad_op = static_cast<ember::BoolOp>(99);
    const Exit e_bad = compute(empty_a, empty_b, bad_op, false, tr, budget_fixed_v1(), 2,
                               &arena_def, &f, &ro, false);
    all = CHECK(e_bad == Exit::internal_contract) && all;
    all = CHECK(f.has_cell && f.cell == ember::CellError::invalid_input) && all;
    all = CHECK(!ro.used_cells && ro.exact_text.empty()) && all;

    const Exit e_ok = compute(empty_a, empty_b, ember::BoolOp::unite, false, tr, budget_fixed_v1(),
                              4, &arena_def, &f, &ro, false);
    all = CHECK(e_ok == Exit::ok) && all;
    all = CHECK(ro.used_cells) && all;
    all = CHECK(ro.counts.poly_count == 0 && ro.counts.bound_count == 0) && all;
    all = CHECK(!ro.exact_text.empty()) && all;
  }

  // (3) 2 パス直列 whole_execute と 1 パス compute(1/2/4 スレッド) の 3 演算バイト完全一致
  ember::MeshInput MA, MB;
  MA.tris = qa.data(); MA.count = static_cast<int>(qa.size());
  MB.tris = qb.data(); MB.count = static_cast<int>(qb.size());
  const ember::BoolOp ops[3] = {ember::BoolOp::unite, ember::BoolOp::intersect,
                                ember::BoolOp::subtract};
  std::string ref_unite_text;
  ember::BooleanCounts ref_unite_counts = {0, 0};
  for (int oi = 0; oi < 3; ++oi) {
    const ember::BoolOp op = ops[oi];
    ember::PlanePools pools;
    ember::BooleanWork work;
    ember::OutputSoup out;
    ember::CellWork cw;
    ember::CellDiagnostics cd_ref;
    ember::CellFailure cf_ref;
    arena_ref.bind(&pools, &work, &out);
    arena_ref.bind_cells(&cw);
    const Fallible<int, ember::CellError> c_ref =
        ember::whole_execute(MA, MB, op, ember::BooleanPass::count, arena_ref.cell_limits(),
                             budget_fixed_v1(), &pools, &work, &cw, &out, nullptr, &cd_ref,
                             &cf_ref);
    all = CHECK(c_ref.ok()) && all;
    if (!c_ref.ok()) continue;
    const ember::BooleanCounts c_counts = {out.poly_count, out.bound_count};
    all = CHECK(c_ref.value() == c_counts.poly_count) && all;
    all = CHECK(cd_ref.splits >= 1 && cd_ref.leaves >= 2) && all;

    all = CHECK(arena_ref.reserve_output(c_counts, &ae)) && all;
    arena_ref.bind(&pools, &work, &out);
    arena_ref.bind_cells(&cw);
    out.poly_capacity = c_counts.poly_count;
    out.bound_capacity = c_counts.bound_count;
    const Fallible<int, ember::CellError> r_ref =
        ember::whole_execute(MA, MB, op, ember::BooleanPass::fill, arena_ref.cell_limits(),
                             budget_fixed_v1(), &pools, &work, &cw, &out, nullptr, &cd_ref,
                             &cf_ref);
    all = CHECK(r_ref.ok()) && all;
    if (!r_ref.ok()) continue;
    const ember::BooleanCounts r_counts = {out.poly_count, out.bound_count};
    all = CHECK(r_ref.value() == r_counts.poly_count) && all;
    all = CHECK(r_counts.poly_count == c_counts.poly_count &&
                r_counts.bound_count == c_counts.bound_count) && all;

    std::string ref_text;
    all = CHECK(build_exact_text(out, pools, tr, MA.count, MB.count, &ref_text)) && all;
    all = CHECK(r_counts.poly_count > 0 && r_counts.bound_count > 0) && all;
    if (op == ember::BoolOp::unite) {
      ref_unite_text = ref_text;
      ref_unite_counts = r_counts;
    }

    const int thread_counts[3] = {1, 2, 4};
    for (int ti = 0; ti < 3; ++ti) {
      Failure f;
      RunOutput ro;
      const Exit e = compute(qa, qb, op, false, tr, budget_fixed_v1(), thread_counts[ti],
                             &arena_def, &f, &ro, false);
      all = CHECK(e == Exit::ok) && all;
      all = CHECK(ro.used_cells) && all;
      all = CHECK(ro.counts.poly_count == r_counts.poly_count) && all;
      all = CHECK(ro.counts.bound_count == r_counts.bound_count) && all;
      all = CHECK(ro.cells.splits == cd_ref.splits && ro.cells.leaves == cd_ref.leaves) && all;
      all = CHECK(ro.exact_text == ref_text) && all;
    }
  }
  all = CHECK(!ref_unite_text.empty() && ref_unite_counts.poly_count > 0) && all;

  // (4) ワーカー作業域の 4 バッファすべてに初期値 1 を強制し、4 経路すべての適応リトライを直接観測
  if (!ref_unite_text.empty()) {
    struct InitGuard {
      ~InitGuard() {
        test_worker_init_bsp_nodes() = 0;
        test_worker_init_bsp_bounds() = 0;
        test_worker_init_out_polys() = 0;
        test_worker_init_out_bounds() = 0;
        test_worker_retry_counters().reset();
      }
    } guard;
    test_worker_retry_counters().reset();
    test_worker_init_bsp_nodes() = 1;
    test_worker_init_bsp_bounds() = 1;
    test_worker_init_out_polys() = 1;
    test_worker_init_out_bounds() = 1;
    Failure f;
    RunOutput ro;
    const Exit e = compute(qa, qb, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 4,
                           &arena_def, &f, &ro, false);
    all = CHECK(e == Exit::ok) && all;
    all = CHECK(ro.counts.poly_count == ref_unite_counts.poly_count) && all;
    all = CHECK(ro.counts.bound_count == ref_unite_counts.bound_count) && all;
    all = CHECK(ro.exact_text == ref_unite_text) && all;
    all = CHECK(test_worker_retry_counters().bsp_nodes.load(std::memory_order_relaxed) > 0) && all;
    all = CHECK(test_worker_retry_counters().bsp_bounds.load(std::memory_order_relaxed) > 0) && all;
    all = CHECK(test_worker_retry_counters().out_polys.load(std::memory_order_relaxed) > 0) && all;
    all = CHECK(test_worker_retry_counters().out_bounds.load(std::memory_order_relaxed) > 0) && all;
  }

  // (5) 並列 --dry-run（threads=1 と 4 で件数一致・本文空）
  if (!ref_unite_text.empty()) {
    Failure f1, f4;
    RunOutput r1, r4;
    const Exit e1 = compute(qa, qb, ember::BoolOp::unite, true, tr, budget_fixed_v1(), 1,
                            &arena_def, &f1, &r1, false);
    const Exit e4 = compute(qa, qb, ember::BoolOp::unite, true, tr, budget_fixed_v1(), 4,
                            &arena_def, &f4, &r4, false);
    all = CHECK(e1 == Exit::ok && e4 == Exit::ok) && all;
    all = CHECK(r1.used_cells && r4.used_cells) && all;
    all = CHECK(r1.exact_text.empty() && r4.exact_text.empty()) && all;
    all = CHECK(r1.obj_text.empty() && r4.obj_text.empty()) && all;
    all = CHECK(r1.counts.poly_count == ref_unite_counts.poly_count) && all;
    all = CHECK(r1.counts.bound_count == ref_unite_counts.bound_count) && all;
    all = CHECK(r4.counts.poly_count == r1.counts.poly_count) && all;
    all = CHECK(r4.counts.bound_count == r1.counts.bound_count) && all;
  }

  // (6) 最小葉番号の決定的失敗（threads=1/2/4 で同一の Exit・失敗葉診断・used_cells=false）
  //   ★ 参照更新（path_candidates / basis_path_candidates）は既定のまま保ち、
  //     葉の分類（interior_candidates / attempts_per_vertex / basis_interior_candidates）だけを絞って
  //     確実に leaf_failed（BooleanStage::classification）を並列ワーカー内で発火させる。
  {
    CandidateBudget tight = budget_fixed_v1();
    tight.interior_candidates = 1;
    tight.attempts_per_vertex = 1;
    tight.use_fp_heuristic = false;
    tight.trap_assurance = FpTrapAssurance::not_assured;
    tight.basis_interior_candidates = 0;

    Failure f_ref;
    RunOutput ro_ref;
    const Exit e_ref = compute(qa, qb, ember::BoolOp::unite, false, tr, tight, 1, &arena_def,
                               &f_ref, &ro_ref, false);
    all = CHECK(e_ref == Exit::budget && f_ref.code == Exit::budget) && all;
    all = CHECK(f_ref.has_cell && f_ref.cell == ember::CellError::leaf_failed) && all;
    all = CHECK(f_ref.cell_depth >= 0 && f_ref.cell_fragments > 0) && all;
    all = CHECK(f_ref.has_stage && f_ref.stage == ember::BooleanStage::classification) && all;
    all = CHECK(!ro_ref.used_cells && ro_ref.exact_text.empty()) && all;
    all = CHECK(ro_ref.counts.poly_count == 0 && ro_ref.counts.bound_count == 0) && all;

    const int par_threads[2] = {2, 4};
    for (int ti = 0; ti < 2; ++ti) {
      Failure fp;
      RunOutput rop;
      const Exit ep = compute(qa, qb, ember::BoolOp::unite, false, tr, tight, par_threads[ti],
                              &arena_def, &fp, &rop, false);
      all = CHECK(ep == e_ref && fp.code == f_ref.code && fp.diag == f_ref.diag) && all;
      all = CHECK(fp.has_cell == f_ref.has_cell && fp.cell == f_ref.cell) && all;
      all = CHECK(fp.cell_depth == f_ref.cell_depth && fp.cell_fragments == f_ref.cell_fragments) &&
            all;
      all = CHECK(fp.has_stage == f_ref.has_stage && fp.stage == f_ref.stage) && all;
      all = CHECK(fp.has_bsp == f_ref.has_bsp && (!fp.has_bsp || fp.bsp == f_ref.bsp)) && all;
      all = CHECK(fp.has_gen == f_ref.has_gen && (!fp.has_gen || fp.gen == f_ref.gen)) && all;
      all = CHECK(fp.has_vertex == f_ref.has_vertex &&
                  (!fp.has_vertex || fp.vertex == f_ref.vertex)) && all;
      all = CHECK(!rop.used_cells && rop.exact_text.empty()) && all;
      all = CHECK(rop.counts.poly_count == 0 && rop.counts.bound_count == 0) && all;
    }
  }

  // (7) 1 パスセル木経路での force_reserve_failure と observed_output 無効化（無故障較正つき）
  {
    ember::OutputSoup poison;
    poison.polys = reinterpret_cast<ember::OutputPolygon*>(static_cast<std::uintptr_t>(1));
    poison.poly_capacity = -1;
    poison.poly_count = -1;
    poison.bound_kind = reinterpret_cast<BoundKind*>(static_cast<std::uintptr_t>(1));
    poison.bound_index = reinterpret_cast<int*>(static_cast<std::uintptr_t>(1));
    poison.bound_capacity = -1;
    poison.bound_count = -1;

    // (i) 較正: 故障なしでは observed_output() が書き換えられない
    observed_output() = poison;
    Failure fok;
    RunOutput rok;
    const Exit eok = compute(qa, qb, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 2,
                             &arena_def, &fok, &rok, false);
    all = CHECK(eok == Exit::ok && !rok.exact_text.empty()) && all;
    {
      const ember::OutputSoup& oc = observed_output();
      all = CHECK(oc.polys == poison.polys && oc.bound_kind == poison.bound_kind &&
                  oc.bound_index == poison.bound_index) && all;
      all = CHECK(oc.poly_capacity == -1 && oc.bound_capacity == -1 &&
                  oc.poly_count == -1 && oc.bound_count == -1) && all;
    }

    // (ii) 故障あり: reserve_output 失敗で Exit::alloc となり 7 欄がすべて無効化される
    observed_output() = poison;
    Failure f;
    RunOutput ro;
    struct ReserveGuard {
      ~ReserveGuard() { force_reserve_failure() = false; }
    } rguard;
    force_reserve_failure() = true;
    const Exit e = compute(qa, qb, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 2,
                           &arena_def, &f, &ro, false);
    force_reserve_failure() = false;
    all = CHECK(e == Exit::alloc && f.code == Exit::alloc) && all;
    all = CHECK(ro.exact_text.empty() && ro.obj_text.empty()) && all;
    const ember::OutputSoup& ov = observed_output();
    all = CHECK(ov.polys == nullptr) && all;
    all = CHECK(ov.bound_kind == nullptr && ov.bound_index == nullptr) && all;
    all = CHECK(ov.poly_capacity == 0 && ov.bound_capacity == 0) && all;
    all = CHECK(ov.poly_count == 0 && ov.bound_count == 0) && all;
  }

  if (all) bump("tool_cells_parallel_one_pass");
}

// ---- Track H: EMBER §4.5 最適化（保守的整数 AABB・早期棄却・NSI/NNC）の不変性 ----
void t_paper_opt_invariance() {
  bool all = true;

  // (1) 純整数 FaceAabb の厳密包含性（大域分母 > 2^64 を含む斜交 3 平面交点と境界接触）
  {
    const auto check_point_aabb = [&](const ember::HomogeneousPoint& pt) {
      const ember::FaceAabb ab = ember::point_aabb(pt);
      if (!CHECK(ab.bounded)) return false;
      const int sw = pt.x4().sign();
      if (!CHECK(sw != 0)) return false;
      const ember::HomoDenom aw = (sw < 0) ? ember::neg(pt.x4()) : pt.x4();
      const ember::HomoCoord* xs[3] = {&pt.x1(), &pt.x2(), &pt.x3()};
      bool ok = true;
      for (int axis = 0; axis < 3; ++axis) {
        const ember::HomoCoord sx = (sw < 0) ? ember::neg(*xs[axis]) : *xs[axis];
        ember::BoundedInt<64> lo_b, hi_b;
        ok = CHECK(ember::BoundedInt<64>::try_from_i64(ab.lo[axis], lo_b)) && ok;
        ok = CHECK(ember::BoundedInt<64>::try_from_i64(ab.hi[axis], hi_b)) && ok;
        const ember::BoundedInt<232> lhs = ember::mul(lo_b, aw);
        const ember::BoundedInt<232> rhs = ember::mul(hi_b, aw);
        ok = CHECK(ember::compare(lhs, sx) <= 0) && ok;
        ok = CHECK(ember::compare(sx, rhs) <= 0) && ok;
        // 量子化域内の交点では幅 <= 2 単位のタイトさ
        ok = CHECK(ab.hi[axis] - ab.lo[axis] <= 2) && ok;
      }
      return ok;
    };

    // 斜交 3 平面（法線が 10^10 級 → 分母 w が 2^90 を超える shift > 0 経路）
    ember::BoundedInt<55> a1, b1, c1, a2, b2, c2, a3, b3, c3;
    ember::BoundedInt<83> d1, d2, d3;
    bool mk = true;
    mk = ember::BoundedInt<55>::try_from_i64(1000000007LL, a1) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(-333333331LL, b1) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(777777773LL, c1) && mk;
    mk = ember::BoundedInt<83>::try_from_i64(-123456789012345LL, d1) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(555555557LL, a2) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(1000000009LL, b2) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(-222222227LL, c2) && mk;
    mk = ember::BoundedInt<83>::try_from_i64(987654321098765LL, d2) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(-444444443LL, a3) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(666666667LL, b3) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(1000000033LL, c3) && mk;
    mk = ember::BoundedInt<83>::try_from_i64(-555555555555555LL, d3) && mk;
    all = CHECK(mk) && all;
    if (mk) {
      const auto sp1 = ember::Entry::make_plane(a1, b1, c1, d1);
      const auto sp2 = ember::Entry::make_plane(a2, b2, c2, d2);
      const auto sp3 = ember::Entry::make_plane(a3, b3, c3, d3);
      all = CHECK(sp1.ok() && sp2.ok() && sp3.ok()) && all;
      if (sp1.ok() && sp2.ok() && sp3.ok()) {
        const auto hp = ember::intersect_3_planes(sp1.value(), sp2.value(), sp3.value());
        all = CHECK(hp.ok()) && all;
        if (hp.ok()) {
          all = CHECK(check_point_aabb(hp.value())) && all;
          // 符号反転した平面組（負の分母 w < 0）でも同じ包含性
          const auto hpn =
              ember::intersect_3_planes(ember::negate_plane(sp1.value()), sp2.value(), sp3.value());
          all = CHECK(hpn.ok()) && all;
          if (hpn.ok()) all = CHECK(check_point_aabb(hpn.value())) && all;
        }
      }
    }

    // shift == 0（小分母）と零座標の検証
    ember::Coord c0, c1p, cm3, c7;
    bool mk0 = ember::Coord::try_from_i64(0, c0) && ember::Coord::try_from_i64(1, c1p) &&
               ember::Coord::try_from_i64(-3, cm3) && ember::Coord::try_from_i64(7, c7);
    all = CHECK(mk0) && all;
    if (mk0) {
      const auto px = ember::Entry::make_plane(c1p, c0, c0, cm3);  // x = 3
      const auto py = ember::Entry::make_plane(c0, c1p, c0, c0);   // y = 0
      const auto pz = ember::Entry::make_plane(c0, c0, c1p, c7);   // z = -7
      if (px.ok() && py.ok() && pz.ok()) {
        const auto hp0 = ember::intersect_3_planes(px.value(), py.value(), pz.value());
        all = CHECK(hp0.ok()) && all;
        if (hp0.ok()) {
          all = CHECK(check_point_aabb(hp0.value())) && all;
          const ember::FaceAabb ab0 = ember::point_aabb(hp0.value());
          all = CHECK(ab0.lo[0] == 3 && ab0.hi[0] == 3) && all;
          all = CHECK(ab0.lo[1] == 0 && ab0.hi[1] == 0) && all;
          all = CHECK(ab0.lo[2] == -7 && ab0.hi[2] == -7) && all;
        }
      }
    }

    // 接触（偽離隔なし）・厳密分離・無界伝播
    ember::FaceAabb b1a = {{0, 0, 0}, {5, 5, 5}, true};
    ember::FaceAabb b_touch = {{5, 0, 0}, {10, 5, 5}, true};
    ember::FaceAabb b_sep = {{6, 0, 0}, {10, 5, 5}, true};
    ember::FaceAabb b_unb = ember::aabb_unbounded();
    all = CHECK(!ember::aabb_disjoint(b1a, b_touch)) && all;
    all = CHECK(ember::aabb_disjoint(b1a, b_sep)) && all;
    all = CHECK(!ember::aabb_disjoint(b1a, b_unb)) && all;
    all = CHECK(!ember::aabb_union(b1a, b_unb).bounded) && all;
  }

  // (2) EMBER §4.5.2 早期棄却 + §4.5.1 NSI/NNC の厳密一致検証（60 面・3 演算・1/2 スレッド）
  {
    std::vector<RawTri> ra, rb;
    subdiv_box_tris(0, 0, 0, 8, 8, 8, &ra);
    box_tris(4, 4, 4, 12, 12, 12, &rb);
    const Transform tr = reg::identity();
    std::vector<ember::TriangleInput> qa, qb;
    int bad = -1;
    all = CHECK(quantize_mesh(tr, ra, &qa, &bad) == QuantizeError::ok) && all;
    all = CHECK(quantize_mesh(tr, rb, &qb, &bad) == QuantizeError::ok) && all;

    ArenaLimits lim;
    lim.max_faces = 64;
    lim.max_depth = 8;
    lim.max_cells = 256;
    lim.leaf_threshold = 12;
    lim.max_leaf_fragments = 24;
    lim.max_fragments_total = 4096;
    lim.max_bounds_total = 32768;
    lim.defer_leaf_bsp = true;
    BooleanArena arena;
    ArenaError ae = ArenaError::bad_limits;
    all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;

    const ember::BoolOp ops[3] = {ember::BoolOp::unite, ember::BoolOp::intersect,
                                  ember::BoolOp::subtract};
    ember::InputAssumptions a_none;
    ember::InputAssumptions a_nsi = {true, false, true, false};
    ember::InputAssumptions a_nnc = {true, true, true, true};
    ember::InputAssumptions a_nnc_only = {false, true, false, true};  // nsi=false ゆえ安全に無視

    for (int oi = 0; oi < 3; ++oi) {
      const ember::BoolOp op = ops[oi];
      Failure f0, f1, f2, f3, f4;
      RunOutput r0, r1, r2, r3, r4;
      all = CHECK(compute(qa, qb, op, false, tr, budget_fixed_v1(), 1, &arena, &f0, &r0, false,
                          a_none) == Exit::ok) && all;
      // intersect / subtract では単一メッシュセルの早期棄却が実際に発火することを確認
      if (op != ember::BoolOp::unite) all = CHECK(r0.cells.early_discarded >= 1) && all;

      // NSI / NSI+NNC（1/2 スレッド）/ NNC単独ガード がすべて既定とバイト完全一致
      all = CHECK(compute(qa, qb, op, false, tr, budget_fixed_v1(), 1, &arena, &f1, &r1, false,
                          a_nsi) == Exit::ok) && all;
      all = CHECK(compute(qa, qb, op, false, tr, budget_fixed_v1(), 1, &arena, &f2, &r2, false,
                          a_nnc) == Exit::ok) && all;
      all = CHECK(compute(qa, qb, op, false, tr, budget_fixed_v1(), 2, &arena, &f3, &r3, false,
                          a_nnc) == Exit::ok) && all;
      all = CHECK(compute(qa, qb, op, false, tr, budget_fixed_v1(), 1, &arena, &f4, &r4, false,
                          a_nnc_only) == Exit::ok) && all;
      all = CHECK(r1.exact_text == r0.exact_text) && all;
      all = CHECK(r2.exact_text == r0.exact_text) && all;
      all = CHECK(r3.exact_text == r0.exact_text) && all;
      all = CHECK(r4.exact_text == r0.exact_text) && all;
    }

    // 互いに素な 2 箱の intersect: 早期棄却が両子を捨てて空出力（exact_text 一致）
    std::vector<RawTri> da, db;
    box_tris(0, 0, 0, 2, 2, 2, &da);
    box_tris(4, 4, 4, 6, 6, 6, &db);
    std::vector<ember::TriangleInput> qda, qdb;
    all = CHECK(quantize_mesh(tr, da, &qda, &bad) == QuantizeError::ok) && all;
    all = CHECK(quantize_mesh(tr, db, &qdb, &bad) == QuantizeError::ok) && all;
    Failure fd;
    RunOutput rd;
    all = CHECK(compute(qda, qdb, ember::BoolOp::intersect, false, tr, budget_fixed_v1(), 1,
                        &arena, &fd, &rd, false, a_none) == Exit::ok) && all;
    all = CHECK(rd.used_cells && rd.counts.poly_count == 0 && rd.cells.early_discarded >= 2 &&
                rd.cells.leaves == 0) && all;

    // 単一セル経路（A のみ 12 面・B 空）での NSI+NNC 一致
    ArenaLimits lim_sc;
    lim_sc.max_faces = 16;
    BooleanArena arena_sc;
    all = CHECK(BooleanArena::create(lim_sc, &arena_sc, &ae)) && all;
    std::vector<ember::TriangleInput> qempty;
    Failure fs0, fs1;
    RunOutput rs0, rs1;
    all = CHECK(compute(qda, qempty, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 1,
                        &arena_sc, &fs0, &rs0, false, a_none) == Exit::ok) && all;
    all = CHECK(compute(qda, qempty, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 1,
                        &arena_sc, &fs1, &rs1, false, a_nnc) == Exit::ok) && all;
    all = CHECK(!rs0.used_cells && rs0.counts.poly_count == 12 &&
                rs1.exact_text == rs0.exact_text) && all;
  }

  if (all) bump("tool_paper_opt_invariance");
}

// ---- Track I: 大規模最適化・並列木分割決定性・GPU POD バッファ契約 ----------------
void t_trackI_parallel_tree_and_gpu_buffers() {
  bool all = true;

  // (1) gpu_buffers.hpp: POD pack/unpack 厳密保存と AABB 補助関数
  {
    ember::BoundedInt<55> a, b, c;
    ember::BoundedInt<83> d;
    bool mk = true;
    mk = ember::BoundedInt<55>::try_from_i64(123456789012345LL, a) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(-98765432109876LL, b) && mk;
    mk = ember::BoundedInt<55>::try_from_i64(55555555555555LL, c) && mk;
    const std::uint64_t raw_d[2] = {0xfedcba9876543210ULL, 0xfffffffffffc1234ULL};
    mk = ember::BoundedInt<83>::try_from_limbs(raw_d, 2, d) && mk;
    all = CHECK(mk) && all;
    auto sp = ember::Entry::make_plane(a, b, c, d);
    all = CHECK(sp.ok()) && all;
    if (sp.ok()) {
      const ember::GpuSupportPlane gp = ember::pack_support_plane(sp.value());
      auto up = ember::unpack_support_plane(gp);
      all = CHECK(up.ok()) && all;
      if (up.ok()) {
        all = CHECK(up.value().a().raw_limb(0) == sp.value().a().raw_limb(0)) && all;
        all = CHECK(up.value().b().raw_limb(0) == sp.value().b().raw_limb(0)) && all;
        all = CHECK(up.value().c().raw_limb(0) == sp.value().c().raw_limb(0)) && all;
        all = CHECK(up.value().d().raw_limb(0) == sp.value().d().raw_limb(0)) && all;
        all = CHECK(up.value().d().raw_limb(1) == sp.value().d().raw_limb(1)) && all;
      }
      ember::CellLeafJob job(sp.value());
      job.box.lo[0] = -10; job.box.hi[0] = 20;
      job.box.lo[1] = -30; job.box.hi[1] = 40;
      job.box.lo[2] = -50; job.box.hi[2] = 60;
      for (int k = 0; k < 6; ++k) job.box.face[k] = 100 + k;
      for (int k = 0; k < 3; ++k) job.reference.def[k] = 200 + k;
      job.w_ref[0] = 1; job.w_ref[1] = -2;
      job.frag_begin = 7; job.frag_count = 13; job.depth = 5; job.sibling = 1;
      const ember::GpuLeafTask gt = ember::pack_leaf_task(job);
      all = CHECK(gt.box.lo[0] == -10 && gt.box.hi[2] == 60 && gt.box.bounded == 1) && all;
      all = CHECK(gt.box_face[5] == 105 && gt.ref_def[2] == 202) && all;
      all = CHECK(gt.w_ref[0] == 1 && gt.w_ref[1] == -2) && all;
      all = CHECK(gt.frag_begin == 7 && gt.frag_count == 13 && gt.depth == 5 && gt.sibling == 1) &&
            all;
    }

    ember::FaceAabb fa = ember::aabb_unbounded();
    fa.lo[0] = 0; fa.hi[0] = 10; fa.lo[1] = 0; fa.hi[1] = 10; fa.lo[2] = 0; fa.hi[2] = 10;
    fa.bounded = true;
    const ember::GpuAabb ga = ember::pack_aabb(fa);
    const ember::FaceAabb fa2 = ember::unpack_aabb(ga);
    all = CHECK(fa2.bounded && fa2.lo[0] == 0 && fa2.hi[0] == 10) && all;
    ember::GpuAabb gb = ga;
    gb.lo[0] = 11; gb.hi[0] = 20;
    all = CHECK(ember::gpu_aabb_disjoint(ga, gb)) && all;
    all = CHECK(!ember::gpu_aabb_disjoint(ga, ga)) && all;
    all = CHECK(ember::gpu_aabb_split_side(ga, 0, 10) == -1) && all;
    all = CHECK(ember::gpu_aabb_split_side(gb, 0, 10) == 1) && all;
    all = CHECK(ember::gpu_aabb_split_side(ga, 0, 5) == 0) && all;
    all = CHECK(ember::gpu_aabb_split_side(ga, -1, 5) == 0) && all;
    all = CHECK(ember::gpu_aabb_split_side(ga, 3, 5) == 0) && all;

    // pack_edge_plane + unpack_support_plane の異常系（退化・範囲外）
    auto ep0 = ember::Entry::make_point(0, 0, 0);
    auto ep1 = ember::Entry::make_point(10, 0, 0);
    auto ep2 = ember::Entry::make_point(0, 10, 0);
    if (ep0.ok() && ep1.ok() && ep2.ok()) {
      auto tp = ember::triangle_planes_from_points(ep0.value(), ep1.value(), ep2.value());
      all = CHECK(tp.ok()) && all;
      if (tp.ok()) {
        const ember::EdgePlane& e0 = tp.value().edge(0);
        const ember::GpuEdgePlane ge = ember::pack_edge_plane(e0);
        all = CHECK(static_cast<std::int64_t>(ge.a) ==
                    static_cast<std::int64_t>(e0.a().raw_limb(0))) && all;
        all = CHECK(static_cast<std::int64_t>(ge.b) ==
                    static_cast<std::int64_t>(e0.b().raw_limb(0))) && all;
        all = CHECK(static_cast<std::int64_t>(ge.c) ==
                    static_cast<std::int64_t>(e0.c().raw_limb(0))) && all;
        all = CHECK(ge.axis == static_cast<std::int32_t>(e0.axis())) && all;
        all = CHECK(ge.d == static_cast<std::int64_t>(e0.d().raw_limb(0))) && all;
      }
    }
    {
      ember::GpuSupportPlane deg = {0, 0, 0, 0, 0};
      auto r_deg = ember::unpack_support_plane(deg);
      all = CHECK(!r_deg.ok()) && all;
      ember::GpuSupportPlane oor = {std::numeric_limits<std::int64_t>::max(), 0, 0, 0, 0};
      auto r_oor = ember::unpack_support_plane(oor);
      all = CHECK(!r_oor.ok()) && all;
    }
  }

  // (2) 高価数極メッシュでの defer_leaf_bsp 遅延容量導出（1 頂点に 96 面が集まる双角錐）
  {
    const int N = 96;
    std::vector<ember::TriangleInput> qa, qb;
    qa.reserve(static_cast<std::size_t>(2 * N));
    const std::int64_t R = 10000;
    const std::int64_t H = 10000;
    std::vector<std::int64_t> rx(static_cast<std::size_t>(N)), ry(static_cast<std::size_t>(N));
    const double kPi2 = 6.28318530717958647692;
    for (int i = 0; i < N; ++i) {
      const double ang = kPi2 * static_cast<double>(i) / static_cast<double>(N);
      rx[static_cast<std::size_t>(i)] = static_cast<std::int64_t>(std::llround(R * std::cos(ang)));
      ry[static_cast<std::size_t>(i)] = static_cast<std::int64_t>(std::llround(R * std::sin(ang)));
    }
    for (int i = 0; i < N; ++i) {
      const int j = (i + 1) % N;
      ember::TriangleInput top = {{{0, 0, H},
                                   {rx[static_cast<std::size_t>(i)], ry[static_cast<std::size_t>(i)], 0},
                                   {rx[static_cast<std::size_t>(j)], ry[static_cast<std::size_t>(j)], 0}}};
      ember::TriangleInput bot = {{{0, 0, -H},
                                   {rx[static_cast<std::size_t>(j)], ry[static_cast<std::size_t>(j)], 0},
                                   {rx[static_cast<std::size_t>(i)], ry[static_cast<std::size_t>(i)], 0}}};
      qa.push_back(top);
      qa.push_back(bot);
    }
    // 箱 B（極を貫通しない中央寄りの箱）
    const std::int64_t bx0 = -4000, bx1 = 12000, by0 = -4000, by1 = 4000, bz0 = -4000, bz1 = 4000;
    const std::int64_t bv[8][3] = {
        {bx0, by0, bz0}, {bx1, by0, bz0}, {bx1, by1, bz0}, {bx0, by1, bz0},
        {bx0, by0, bz1}, {bx1, by0, bz1}, {bx1, by1, bz1}, {bx0, by1, bz1},
    };
    const int bf[12][3] = {
        {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4},
        {2, 3, 7}, {2, 7, 6}, {1, 2, 6}, {1, 6, 5}, {3, 0, 4}, {3, 4, 7},
    };
    for (int f = 0; f < 12; ++f) {
      ember::TriangleInput t;
      for (int v = 0; v < 3; ++v)
        for (int a = 0; a < 3; ++a) t.v[v][a] = bv[bf[f][v]][a];
      qb.push_back(t);
    }

    // 通常導出は f=128, b=13 で O(f^3 b^3) 超過し失敗する一方、defer_leaf_bsp=true は成功すること
    {
      DerivedSizes dummy_sz;
      all = CHECK(!derive_sizes_general(128, 13, &dummy_sz)) && all;
    }
    ArenaLimits lim;
    lim.max_faces = static_cast<int>(qa.size() + qb.size());
    lim.max_leaf_fragments = 128;
    lim.leaf_threshold = 96;
    lim.max_depth = 10;
    lim.max_cells = 4095;
    lim.max_fragments_total = 65536;
    lim.max_bounds_total = 65536LL * 13;
    lim.defer_leaf_bsp = true;
    BooleanArena arena;
    ArenaError ae = ArenaError::not_reserved;
    const bool created = BooleanArena::create(lim, &arena, &ae);
    all = CHECK(created) && all;
    if (created) {
      const Transform tr = {{0.0, 0.0, 0.0}, 1};
      Failure f1, f2;
      RunOutput r1, r2;
      const Exit e1 = compute(qa, qb, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 1,
                              &arena, &f1, &r1, false);
      const Exit e2 = compute(qa, qb, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 2,
                              &arena, &f2, &r2, false);
      all = CHECK(e1 == Exit::ok && e2 == Exit::ok && r1.used_cells && r1.counts.poly_count > 0) &&
            all;
      all = CHECK(r1.exact_text == r2.exact_text) && all;
    }
  }

  // (3) 並列木分割（EMBER §4.5.4）の決定性: F >= 512 の交差メッシュで threads=1/2/4 が
  //     セル木診断（cells/splits/leaves/early_discarded/fragments/bounds/depth）と exact_text まで
  //     ビット完全一致することを確認する。
  {
    const auto make_grid_box = [](std::int64_t x0, std::int64_t y0, std::int64_t z0,
                                  std::int64_t len, int n) {
      std::vector<ember::TriangleInput> tris;
      tris.reserve(static_cast<std::size_t>(12 * n * n));
      const auto push_quad = [&](const std::int64_t p00[3], const std::int64_t p10[3],
                                 const std::int64_t p11[3], const std::int64_t p01[3]) {
        ember::TriangleInput t1, t2;
        for (int a = 0; a < 3; ++a) {
          t1.v[0][a] = p00[a]; t1.v[1][a] = p10[a]; t1.v[2][a] = p11[a];
          t2.v[0][a] = p00[a]; t2.v[1][a] = p11[a]; t2.v[2][a] = p01[a];
        }
        tris.push_back(t1);
        tris.push_back(t2);
      };
      const std::int64_t step = len / n;
      for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
          const std::int64_t u0 = i * step, u1 = (i + 1) * step;
          const std::int64_t v0 = j * step, v1 = (j + 1) * step;
          // -Z face (normal -z)
          {
            const std::int64_t a[3] = {x0 + u0, y0 + v0, z0};
            const std::int64_t b[3] = {x0 + u0, y0 + v1, z0};
            const std::int64_t c[3] = {x0 + u1, y0 + v1, z0};
            const std::int64_t d[3] = {x0 + u1, y0 + v0, z0};
            push_quad(a, b, c, d);
          }
          // +Z face (normal +z)
          {
            const std::int64_t a[3] = {x0 + u0, y0 + v0, z0 + len};
            const std::int64_t b[3] = {x0 + u1, y0 + v0, z0 + len};
            const std::int64_t c[3] = {x0 + u1, y0 + v1, z0 + len};
            const std::int64_t d[3] = {x0 + u0, y0 + v1, z0 + len};
            push_quad(a, b, c, d);
          }
          // -Y face (normal -y)
          {
            const std::int64_t a[3] = {x0 + u0, y0, z0 + v0};
            const std::int64_t b[3] = {x0 + u1, y0, z0 + v0};
            const std::int64_t c[3] = {x0 + u1, y0, z0 + v1};
            const std::int64_t d[3] = {x0 + u0, y0, z0 + v1};
            push_quad(a, b, c, d);
          }
          // +Y face (normal +y)
          {
            const std::int64_t a[3] = {x0 + u0, y0 + len, z0 + v0};
            const std::int64_t b[3] = {x0 + u0, y0 + len, z0 + v1};
            const std::int64_t c[3] = {x0 + u1, y0 + len, z0 + v1};
            const std::int64_t d[3] = {x0 + u1, y0 + len, z0 + v0};
            push_quad(a, b, c, d);
          }
          // -X face (normal -x)
          {
            const std::int64_t a[3] = {x0, y0 + u0, z0 + v0};
            const std::int64_t b[3] = {x0, y0 + u0, z0 + v1};
            const std::int64_t c[3] = {x0, y0 + u1, z0 + v1};
            const std::int64_t d[3] = {x0, y0 + u1, z0 + v0};
            push_quad(a, b, c, d);
          }
          // +X face (normal +x)
          {
            const std::int64_t a[3] = {x0 + len, y0 + u0, z0 + v0};
            const std::int64_t b[3] = {x0 + len, y0 + u1, z0 + v0};
            const std::int64_t c[3] = {x0 + len, y0 + u1, z0 + v1};
            const std::int64_t d[3] = {x0 + len, y0 + u0, z0 + v1};
            push_quad(a, b, c, d);
          }
        }
      }
      return tris;
    };

    // 6x6 grid/face -> 432 tris each -> 864 tris total (>= 512 で並列木分割が確実に発火)
    const std::vector<ember::TriangleInput> qa = make_grid_box(0, 0, 0, 6000, 6);
    const std::vector<ember::TriangleInput> qb = make_grid_box(2500, 2500, 2500, 6000, 6);
    all = CHECK(qa.size() + qb.size() == 864) && all;

    ArenaLimits lim;
    lim.max_faces = static_cast<int>(qa.size() + qb.size());
    lim.max_leaf_fragments = 32;
    lim.leaf_threshold = 25;
    lim.max_depth = 10;
    lim.max_cells = 4095;
    lim.max_fragments_total = 131072;
    lim.max_bounds_total = 131072LL * 13;
    lim.defer_leaf_bsp = true;
    BooleanArena arena;
    ArenaError ae = ArenaError::not_reserved;
    const bool created = BooleanArena::create(lim, &arena, &ae);
    all = CHECK(created) && all;
    if (created) {
      const Transform tr = {{0.0, 0.0, 0.0}, 1};
      const ember::BoolOp ops[3] = {ember::BoolOp::unite, ember::BoolOp::intersect,
                                    ember::BoolOp::subtract};
      for (int oi = 0; oi < 3; ++oi) {
        test_parallel_tree_ok_count().store(0, std::memory_order_relaxed);
        Failure f1, f2, f4, f8;
        RunOutput r1, r2, r4, r8;
        const Exit e1 = compute(qa, qb, ops[oi], false, tr, budget_fixed_v1(), 1, &arena, &f1, &r1,
                                false);
        const Exit e2 = compute(qa, qb, ops[oi], false, tr, budget_fixed_v1(), 2, &arena, &f2, &r2,
                                false);
        const Exit e4 = compute(qa, qb, ops[oi], false, tr, budget_fixed_v1(), 4, &arena, &f4, &r4,
                                false);
        const Exit e8 = compute(qa, qb, ops[oi], false, tr, budget_fixed_v1(), 8, &arena, &f8, &r8,
                                false);
        // threads=2/4/8 の 3 回すべてがフォールバックせず並列木分割を完走したことを直接証明
        all = CHECK(test_parallel_tree_ok_count().load(std::memory_order_relaxed) == 3) && all;
        all = CHECK(e1 == Exit::ok && e2 == Exit::ok && e4 == Exit::ok && e8 == Exit::ok) && all;
        all = CHECK(r1.cells.splits >= 10 && r1.cells.depth_seen >= 4) && all;
        all = CHECK(r2.cells.cells == r1.cells.cells && r4.cells.cells == r1.cells.cells &&
                    r8.cells.cells == r1.cells.cells) && all;
        all = CHECK(r2.cells.splits == r1.cells.splits && r4.cells.splits == r1.cells.splits &&
                    r8.cells.splits == r1.cells.splits) && all;
        all = CHECK(r2.cells.leaves == r1.cells.leaves && r4.cells.leaves == r1.cells.leaves &&
                    r8.cells.leaves == r1.cells.leaves) && all;
        all = CHECK(r2.cells.early_discarded == r1.cells.early_discarded &&
                    r4.cells.early_discarded == r1.cells.early_discarded &&
                    r8.cells.early_discarded == r1.cells.early_discarded) && all;
        all = CHECK(r2.cells.fragments_made == r1.cells.fragments_made &&
                    r4.cells.fragments_made == r1.cells.fragments_made &&
                    r8.cells.fragments_made == r1.cells.fragments_made) && all;
        all = CHECK(r2.cells.bounds_made == r1.cells.bounds_made &&
                    r4.cells.bounds_made == r1.cells.bounds_made &&
                    r8.cells.bounds_made == r1.cells.bounds_made) && all;
        all = CHECK(r2.cells.depth_seen == r1.cells.depth_seen &&
                    r4.cells.depth_seen == r1.cells.depth_seen &&
                    r8.cells.depth_seen == r1.cells.depth_seen) && all;
        all = CHECK(r2.counts.poly_count == r1.counts.poly_count &&
                    r4.counts.poly_count == r1.counts.poly_count &&
                    r8.counts.poly_count == r1.counts.poly_count) && all;
        all = CHECK(r2.counts.bound_count == r1.counts.bound_count &&
                    r4.counts.bound_count == r1.counts.bound_count &&
                    r8.counts.bound_count == r1.counts.bound_count) && all;
        all = CHECK(r2.exact_text == r1.exact_text && r4.exact_text == r1.exact_text &&
                    r8.exact_text == r1.exact_text) && all;
      }

      // (4) 斜め回転 F >= 512 メッシュでの並列木分割決定性（非軸平行面を含む）
      {
        std::vector<ember::TriangleInput> qb_rot = qb;
        for (std::size_t i = 0; i < qb_rot.size(); ++i) {
          for (int v = 0; v < 3; ++v) {
            const std::int64_t x = qb_rot[i].v[v][0] - 5500;
            const std::int64_t y = qb_rot[i].v[v][1] - 5500;
            // 厳密整数回転に近い非軸平行せん断変換（x' = (4x - 3y)/5 + 5500, y' = (3x + 4y)/5 + 5500）
            qb_rot[i].v[v][0] = (4 * x - 3 * y) / 5 + 5500;
            qb_rot[i].v[v][1] = (3 * x + 4 * y) / 5 + 5500;
          }
        }
        test_parallel_tree_ok_count().store(0, std::memory_order_relaxed);
        Failure fs1, fs4;
        RunOutput rs1, rs4;
        const Exit es1 = compute(qa, qb_rot, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 1,
                                 &arena, &fs1, &rs1, false);
        const Exit es4 = compute(qa, qb_rot, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 4,
                                 &arena, &fs4, &rs4, false);
        all = CHECK(es1 == Exit::ok && es4 == Exit::ok) && all;
        all = CHECK(test_parallel_tree_ok_count().load(std::memory_order_relaxed) == 1) && all;
        all = CHECK(rs4.exact_text == rs1.exact_text) && all;
      }

      // (5) 並列木分割の上限超過フォールバック時のエラー決定性（max_cells 超過で t=1 と t=4 が一致）
      {
        ArenaLimits tight_lim = lim;
        tight_lim.max_cells = 15;
        BooleanArena tight_arena;
        ArenaError tae = ArenaError::not_reserved;
        const bool tcreated = BooleanArena::create(tight_lim, &tight_arena, &tae);
        all = CHECK(tcreated) && all;
        if (tcreated) {
          Failure ft1, ft4;
          RunOutput rt1, rt4;
          const Exit et1 = compute(qa, qb, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 1,
                                   &tight_arena, &ft1, &rt1, false);
          const Exit et4 = compute(qa, qb, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 4,
                                   &tight_arena, &ft4, &rt4, false);
          all = CHECK(et1 == Exit::capacity && et4 == et1) && all;
          all = CHECK(ft1.has_cell && ft4.has_cell && ft1.cell == ft4.cell &&
                      ft1.cell == ember::CellError::limit_cells) && all;
          all = CHECK(ft1.cell_depth == ft4.cell_depth &&
                      ft1.cell_fragments == ft4.cell_fragments) && all;
        }
      }
    }
  }

  if (all) bump("tool_trackI_parallel_tree_and_gpu_buffers");
}

// ---- Step 2 & 3: 厳密スープ再入力（反復 CSG）・ESUP v1 バイナリ・Binary STL・三角形化 OBJ ----
void t_iterated_soup_and_binary_stl() {
  bool all = true;
  Transform tr = {{0.0, 0.0, 0.0}, 1};
  std::vector<RawTri> rb0, rb1, rb2, rb3;
  box_tris(0, 0, 0, 8, 8, 8, &rb0);     // vol = 512
  box_tris(4, 0, 0, 12, 8, 8, &rb1);    // union with b0 -> [0,12]x[0,8]x[0,8] (vol = 768)
  box_tris(2, 2, -2, 6, 6, 10, &rb2);   // subtract -> cuts 4x4x8 = 128 -> vol = 640
  box_tris(8, 2, -2, 10, 6, 10, &rb3);  // subtract -> cuts 2x4x8 = 64  -> vol = 576
  std::vector<ember::TriangleInput> q0, q1, q2, q3;
  int bad = -1;
  all = CHECK(quantize_mesh(tr, rb0, &q0, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb1, &q1, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb2, &q2, &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, rb3, &q3, &bad) == QuantizeError::ok) && all;

  // Step 1: q0 U q1 -> binary ESUP v1 + STL + triangulated OBJ
  ArenaLimits lim;
  lim.max_faces = 32;
  BooleanArena arena;
  ArenaError ae = ArenaError::not_reserved;
  all = CHECK(BooleanArena::create(lim, &arena, &ae)) && all;
  Failure f1;
  RunOutput ro_bin, ro_txt;
  all = CHECK(compute(q0, q1, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 1, &arena, &f1,
                      &ro_bin, /*want_obj=*/true, ember::InputAssumptions(), false,
                      /*binary_out=*/true, /*triangulate=*/true, /*want_stl=*/true) == Exit::ok) &&
        all;
  all = CHECK(compute(q0, q1, ember::BoolOp::unite, false, tr, budget_fixed_v1(), 1, &arena, &f1,
                      &ro_txt, false, ember::InputAssumptions(), false, false, false, false) ==
              Exit::ok) &&
        all;

  // Verify Binary STL format: 80B header + 4B tri_count + 50B * tri_count
  all = CHECK(ro_bin.stl_bytes.size() >= 84u) && all;
  if (ro_bin.stl_bytes.size() >= 84u) {
    std::uint32_t tri_cnt = 0;
    std::memcpy(&tri_cnt, ro_bin.stl_bytes.data() + 80, 4);
    all = CHECK(tri_cnt >= 12u) && all;
    all = CHECK(ro_bin.stl_bytes.size() == 84u + static_cast<std::size_t>(tri_cnt) * 50u) && all;
  }
  // Verify --triangulate OBJ only has 3-vertex faces
  {
    std::size_t pos = 0;
    int tri_lines = 0;
    while (pos < ro_bin.obj_text.size()) {
      std::size_t end = ro_bin.obj_text.find('\n', pos);
      if (end == std::string::npos) end = ro_bin.obj_text.size();
      if (end > pos + 2 && ro_bin.obj_text[pos] == 'f' && ro_bin.obj_text[pos + 1] == ' ') {
        int spaces = 0;
        for (std::size_t k = pos; k < end; ++k)
          if (ro_bin.obj_text[k] == ' ') ++spaces;
        all = CHECK(spaces == 3) && all;
        ++tri_lines;
      }
      pos = end + 1;
    }
    all = CHECK(tri_lines >= 12) && all;
  }

  // Verify lossless binary vs text exact soup loading
  LoadedExactSoup s_from_bin, s_from_txt;
  std::string perr;
  all = CHECK(read_exact_soup_binary(ro_bin.exact_text, -1, &s_from_bin, &perr)) && all;
  all = CHECK(read_exact_soup_text(ro_txt.exact_text, -1, &s_from_txt, &perr)) && all;
  all = CHECK(s_from_bin.polys.size() == s_from_txt.polys.size() &&
              s_from_bin.supports.size() == s_from_txt.supports.size() &&
              s_from_bin.edges.size() == s_from_txt.edges.size()) &&
        all;

  // Step 2 (Iterated CSG): (q0 U q1) \ q2 using exact soup from binary
  LoadedExactSoup s_q2, s_q3;
  all = CHECK(triangle_mesh_to_exact_soup(q2, tr, &s_q2, &perr)) && all;
  all = CHECK(triangle_mesh_to_exact_soup(q3, tr, &s_q3, &perr)) && all;
  RunOutput ro_step2, ro_step3;
  all = CHECK(compute_exact_soups(s_from_bin, s_q2, ember::BoolOp::subtract, false,
                                  budget_fixed_v1(), 25, 12, 2, &f1, &ro_step2, false,
                                  ember::InputAssumptions(), false, /*binary_out=*/true) ==
              Exit::ok) &&
        all;

  // Step 3 (Iterated CSG): ((q0 U q1) \ q2) \ q3 -> output as text soup & verify with GMP oracle!
  LoadedExactSoup s_step2;
  all = CHECK(read_exact_soup_binary(ro_step2.exact_text, -1, &s_step2, &perr)) && all;
  all = CHECK(compute_exact_soups(s_step2, s_q3, ember::BoolOp::subtract, false, budget_fixed_v1(),
                                  25, 12, 2, &f1, &ro_step3, false, ember::InputAssumptions(),
                                  false, /*binary_out=*/false) == Exit::ok) &&
        all;
  {
    const tool_judge::Soup js = tool_judge::read_soup(ro_step3.exact_text);
    oracle::Q expect6;
    mpq_set_si(expect6.v, 576LL * 6LL, 1);
    const tool_judge::JudgeReport jr = tool_judge::judge(js, expect6, false);
    all = CHECK(jr.ok) && all;
  }

  // Negative check: mismatched transform must be rejected with Exit::bad_quantize
  LoadedExactSoup s_bad_tr = s_q2;
  s_bad_tr.transform.scale = 2;
  RunOutput ro_bad;
  all = CHECK(compute_exact_soups(s_from_bin, s_bad_tr, ember::BoolOp::unite, false,
                                  budget_fixed_v1(), 25, 12, 1, &f1, &ro_bad, false) ==
              Exit::bad_quantize) &&
        all;

  if (all) bump("tool_iterated_soup_and_binary_stl");
}

// ---- Step 4: Multi-Input General WNV (dim = 3, 4) & Face-Attribute Propagation ----
void t_multi_input_wnv() {
  bool all = true;
  Transform tr = {{0.0, 0.0, 0.0}, 1};
  std::vector<RawTri> r0, r1, r2, r3;
  box_tris(0, 0, 0, 4, 4, 4, &r0);  // [0,4]^3 (vol 64)
  box_tris(2, 0, 0, 6, 4, 4, &r1);  // [2,6]x[0,4]x[0,4] (vol 64)
  box_tris(2, 2, 0, 6, 6, 4, &r2);  // [2,6]x[2,6]x[0,4] (vol 64)
  box_tris(0, 2, 0, 4, 6, 4, &r3);  // [0,4]x[2,6]x[0,4] (vol 64)

  std::vector<std::vector<ember::TriangleInput>> q3(3), q4(4);
  int bad = -1;
  all = CHECK(quantize_mesh(tr, r0, &q3[0], &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, r1, &q3[1], &bad) == QuantizeError::ok) && all;
  all = CHECK(quantize_mesh(tr, r2, &q3[2], &bad) == QuantizeError::ok) && all;
  q4[0] = q3[0];
  q4[1] = q3[1];
  q4[2] = q3[2];
  all = CHECK(quantize_mesh(tr, r3, &q4[3], &bad) == QuantizeError::ok) && all;

  std::vector<std::vector<std::int32_t>> attrs3(3);
  for (int m = 0; m < 3; ++m) {
    attrs3[static_cast<std::size_t>(m)].resize(12);
    for (int f = 0; f < 12; ++f)
      attrs3[static_cast<std::size_t>(m)][static_cast<std::size_t>(f)] = (m + 1) * 100 + f;
  }

  auto check_multi = [&](const std::vector<std::vector<ember::TriangleInput>>& qm,
                         const std::vector<std::vector<std::int32_t>>* attr,
                         ember::MultiBoolOp op, std::uint64_t mask, long long expect_vol) {
    Failure f;
    MultiRunOutput mro;
    const Exit e = compute_multi(qm, attr, op, mask, false, tr, budget_fixed_v1(), 25, 12, 2, &f,
                                 &mro, false);
    all = CHECK(e == Exit::ok) && all;
    const tool_judge::Soup js = tool_judge::read_soup(mro.exact_text);
    oracle::Q expect6;
    mpq_set_si(expect6.v, expect_vol * 6LL, 1);
    const tool_judge::JudgeReport jr = tool_judge::judge(js, expect6, false);
    all = CHECK(jr.ok) && all;
    all = CHECK(static_cast<int>(mro.face_meta.size()) == mro.counts.poly_count) && all;
    if (attr != nullptr) {
      for (const ember::OutputFaceMeta& fm : mro.face_meta) {
        all = CHECK(fm.mesh_id >= 0 && fm.mesh_id < static_cast<int>(qm.size())) && all;
        all = CHECK(fm.orig_face_id >= 0 && fm.orig_face_id < 12) && all;
        all = CHECK(fm.attr_id == (fm.mesh_id + 1) * 100 + fm.orig_face_id) && all;
      }
    }
  };

  // 3-mesh: unite = 128, intersect = 16, subtract_all = 32, xor_parity = 96, custom(exactly 2 of 3 = 0x68) = 32
  check_multi(q3, &attrs3, ember::MultiBoolOp::unite, 0ULL, 128);
  check_multi(q3, &attrs3, ember::MultiBoolOp::intersect, 0ULL, 16);
  check_multi(q3, &attrs3, ember::MultiBoolOp::subtract_all, 0ULL, 32);
  check_multi(q3, &attrs3, ember::MultiBoolOp::xor_parity, 0ULL, 96);
  check_multi(q3, &attrs3, ember::MultiBoolOp::custom_mask, 0x68ULL, 32);
  // 4-mesh: [0,6]x[0,6]x[0,4] = 144; intersect of all 4 = [2,4]x[2,4]x[0,4] = 16
  check_multi(q4, nullptr, ember::MultiBoolOp::unite, 0ULL, 144);
  check_multi(q4, nullptr, ember::MultiBoolOp::intersect, 0ULL, 16);

  if (all) bump("tool_multi_input_wnv");
}

// ---- 名簿（★ この実行主体が自分で照合する）-------------------------------------
const char* const required[] = {
    "tool_parse_numbers",         "tool_quantize_empty",
    "tool_quantize_same_point",   "tool_quantize_far_small",
    "tool_explicit_range",        "tool_degenerate_rejected",
    "tool_arena_sizes",           "tool_arena_reserve",
    "tool_arena_invalidate",      "tool_arena_general_sizes",
    "tool_arena_general_bind",    "tool_arena_output_limit",
    "tool_arena_general_cell",   "tool_cells_regions",
    "tool_cells_limits",          "tool_cells_exit_map",
    "tool_defining_basis_limited",
    "tool_e2e_union",
    "tool_deterministic",         "tool_e2e_empty_is_success",
    "tool_e2e_subtract",          "tool_dry_run_writes_nothing",
    "tool_export_obj",            "tool_slanted_runs",
    "tool_fp_environment",        "tool_path_identity",
    "tool_round_half_even",       "tool_range_rejects",
    "tool_limb_roundtrip",        "tool_judge_union",
    "tool_judge_slanted",         "tool_rebind_required",
    "tool_failure_paths",         "tool_save_failures",
    "tool_volume_calibration",    "tool_judge_split",
    "tool_reader_rejects",        "tool_regions_three_ops",
    "tool_empty_both_inputs",
    "tool_regions_slanted",       "tool_regions_negative",
    "tool_cells_parallel_one_pass",
    "tool_paper_opt_invariance",
    "tool_trackI_parallel_tree_and_gpu_buffers",
    "tool_iterated_soup_and_binary_stl",
    "tool_multi_input_wnv",
};

}  // namespace

int main() {
  t_parse_numbers();
  t_quantize_paths();
  t_explicit_transform();
  t_degenerate();
  t_arena();
  t_arena_general();        // ★ 第 2 段 U2: 一般の境界数での容量導出と所有への接続
  t_arena_general_cell();   // ★ 一般所有器 → 一般葉の演算まで 1 本に通す
  t_end_to_end();
  t_slanted();
  t_fp_guard();
  t_path_identity();
  t_round_half_even();
  t_range_rejects();
  t_limb_roundtrip();
  t_volume_calibration();   // ★ 較正を先に通してから判定器を使う
  t_empty_both_inputs();
  t_regions_three_ops();
  t_cells_regions();      // ★ ⑦ セル木の通し検証
  t_cells_limits();              // ★ ⑤ 資源上限の負の対照
  t_cells_exit_map();            // ★ ⑤⑥ 失敗 → 終了値の写しと元原因の引継ぎ
  t_defining_basis_limited();    // ★ Track B: 同一点定義 3 平面の選び直し限定検証
  t_regions_slanted();
  t_regions_negative();
  t_judge_union();
  t_judge_slanted();
  t_judge_split();
  t_reader_rejects();
  t_rebind_required();
  t_failure_paths();
  t_save_failures();
  t_cells_parallel_one_pass();
  t_paper_opt_invariance();
  t_trackI_parallel_tree_and_gpu_buffers();
  t_iterated_soup_and_binary_stl();
  t_multi_input_wnv();

  for (const auto& kv : g_count) std::printf("%-32s %ld\n", kv.first.c_str(), kv.second);
  // ★ 名簿そのものが縮んでいないこと（名簿を空にすれば無検査で緑になる）
  {
    const std::size_t required_n = sizeof(required) / sizeof(required[0]);
    if (required_n < 46) {
      ++g_failures;
      std::printf("ROSTER FAIL: required の件数 %zu < 46\n", required_n);
    }
  }
  for (const char* name : required)
    if (g_count[name] <= 0) {
      ++g_failures;
      std::printf("SENTINEL FAIL: %s == 0\n", name);
    }
  std::printf("failures = %ld\n", g_failures);
  return g_failures == 0 ? 0 : 1;
}
