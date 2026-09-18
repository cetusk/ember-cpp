// ---- ツールの単体試験（TOOL_DESIGN_PLAN 版8 §9）--------------------------------
//
// ★ 番人の名簿はこのファイルが持つ（案 (a)。名簿は 3 か所）。
//   各実行主体が自分の照合成立を計数・印字し、0 なら自分を失敗させる。
//   その失敗は ctest の非零になり、既存の出口門（g01〜g03）がそのまま拾う。
// ★ 名前は既存の 265 件と衝突しないよう tool_ を前置する（連結後に g07 が重複を見る）。
// ★ 検証済み: 測定器の較正（既知の体積）、TP1 / TP3（GMP の独立判定器で
//   体積・向き・重複・境界索引・辺の対合）、切断が入る配置（対合検査は掛けない）、
//   読み手の負の対照、TP4（丸め境界）、TP5（決定性）、TP7（dry-run）、TP9（再 bind）、
//   TN4（容量・予算・確保の失敗）、TN5 の (1)(3)、TN11（範囲外・s<1）、
//   明示指定の値域・有限性・量子化結果・FP 環境。
// ★ 未検証: TN13（path_probe_failed）は未実装。TN3 / TN5 の (2)(4)(5) は run_tool_cli.sh 側。
//   ★ 辺の対合検査は【切断が入らない配置でしか使えない】（T 頂点があると偽陽性になる）。
//   何が検証済みで何が未検証かは docs/IMPL.md と報告に書き分ける。

#include <cstdio>
#include <cstring>
#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include <stdlib.h>
#include <unistd.h>

#include "ember_tool/fp_guard.hpp"
#include "ember_tool/run.hpp"
#include "ember_tool/soup_io.hpp"
#include "tool_judge.hpp"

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

using namespace ember_tool;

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
  all = CHECK(!derive_sizes(33, &sz)) && all;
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
  all = CHECK(ro.exact_text.compare(0, 13, "ember-soup 3\n") == 0) && all;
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

// ---- TU9: パスの同一性 ---------------------------------------------------------
void t_path_identity() {
  bool all = true;  // ★ この試験の全 CHECK の連言。番人はこれを条件にする
  const PathId a = probe_path("/tmp");
  all = CHECK(a.probe == PathProbe::exists) && all;
  const PathId b = probe_path("/tmp");
  all = CHECK(same_entity(a, b)) && all;
  // ★ 専用ディレクトリーを作ってから見る（前回の残骸や他の利用者に依存させない）
  char tmpl[] = "/tmp/ember-tool-test-XXXXXX";
  const char* dir = ::mkdtemp(tmpl);
  all = CHECK(dir != nullptr) && all;
  if (dir == nullptr) return;
  const std::string p1 = std::string(dir) + "/no-such-1";
  const std::string p2 = std::string(dir) + "/no-such-2";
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

// ---- TP1: ファイル出力を GMP で解き直して判定する -----------------------------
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

  // ★ 保存形式を別実装で読み戻す
  const tool_judge::Soup soup = tool_judge::read_soup(ro.exact_text);
  all = CHECK(soup.ok) && all;
  all = CHECK(soup.faces_a == 12 && soup.faces_b == 12) && all;
  if (!soup.ok) return;  // ★ 解析できなければ判定へ進まない（番人も立たない）

  // ★ 期待体積は【入力から独立に】求める。互いに素なので和は 2 つの体積の和。
  oracle::Q want = tool_judge::soup_volume6(qa);
  oracle::Q wb = tool_judge::soup_volume6(qb);
  mpq_add(want.v, want.v, wb.v);
  // ★ 変換情報が往復していること（%a は binary64 を厳密に往復する）
  all = CHECK(soup.scale == tr.scale) && all;
  for (int c = 0; c < 3; ++c) all = CHECK(soup.origin[c] == tr.origin[c]) && all;
  // ★ 互いに素な 2 箱では切断が 1 本も入らないので、辺の対合検査を掛けられる
  const tool_judge::JudgeReport rep = tool_judge::judge(soup, want, /*require_edge_pairing=*/true);
  if (!rep.ok) std::printf("judge(union): %s\n", rep.err.c_str());
  all = CHECK(rep.ok) && all;
  all = CHECK(rep.checked_polys == 24) && all;
  all = CHECK(rep.checked_vertices == 72) && all;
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

  const tool_judge::Soup soup = tool_judge::read_soup(ro.exact_text);
  all = CHECK(soup.ok) && all;
  if (!soup.ok) return;  // ★ 同上

  // ★ 四面体は箱の内部に完全に入るので、A - B の体積は vol(A) - vol(B)。
  oracle::Q want = tool_judge::soup_volume6(qa);
  oracle::Q wb = tool_judge::soup_volume6(qb);
  mpq_sub(want.v, want.v, wb.v);
  all = CHECK(soup.scale == tr.scale) && all;
  // ★ 四面体は箱の内部に完全に入るので、切断は 1 本も起きない（導出）。
  //   出力は箱 12 枚 ＋ 四面体 4 枚（反転）＝ 16 枚、頂点は 48 になるはずである。
  //   ★ これを「> 12」で緩めない。緩めると、分割が起きていないという事実が隠れる。
  const tool_judge::JudgeReport rep = tool_judge::judge(soup, want, /*require_edge_pairing=*/true);
  if (!rep.ok) std::printf("judge(slanted): %s\n", rep.err.c_str());
  all = CHECK(rep.ok) && all;
  all = CHECK(rep.checked_polys == 16) && all;
  all = CHECK(rep.checked_vertices == 48) && all;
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

  const tool_judge::Soup soup = tool_judge::read_soup(ro.exact_text);
  all = CHECK(soup.ok) && all;
  if (!soup.ok) return;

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
  if (!rep.ok) std::printf("judge(split): %s\n", rep.err.c_str());
  all = CHECK(rep.ok) && all;
  // ★ 切断が起きた証拠: 箱 12 枚 ＋ 角柱 12 枚より多い（側面が 2 枚以上に割れる）
  all = CHECK(rep.checked_polys > 24) && all;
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
  // 版が違う
  all = CHECK(!tool_judge::read_soup("ember-soup 2\n").ok) && all;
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

  // ★ 確保の失敗（導出上界の超過）と、失敗後の借用出力の無効化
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
  char tmpl[] = "/tmp/ember-tool-save-XXXXXX";
  const char* dir = ::mkdtemp(tmpl);
  all = CHECK(dir != nullptr) && all;
  if (dir == nullptr) return;
  const std::string out = std::string(dir) + "/out.soup";
  const std::string body = "ember-soup 3\nbody\n";

  // (0) まず正常に公開して、旧出力を作る
  SaveOutcome ok0 = publish_atomically(out, "OLD\n");
  all = CHECK(ok0.ok && ok0.published) && all;

  // ★ (1) 途中書込みの失敗 → 公開前。旧出力は無傷でなければならない。
  fault_hooks().fail_write_after = 4;
  SaveOutcome s1 = publish_atomically(out, body);
  fault_hooks().fail_write_after = -1;
  all = CHECK(!s1.ok) && all;
  all = CHECK(!s1.published) && all;                       // ★ 公開していない
  all = CHECK(s1.stage == SaveStage::write) && all;
  {
    std::FILE* fp = std::fopen(out.c_str(), "rb");
    all = CHECK(fp != nullptr) && all;
    char buf[16] = {0};
    std::size_t n0 = 0;
    if (fp != nullptr) { n0 = std::fread(buf, 1, 8, fp); std::fclose(fp); }
    all = CHECK(n0 >= 4) && all;
    all = CHECK(std::strncmp(buf, "OLD", 3) == 0) && all;  // ★ 旧出力が無傷
  }

  // ★ (3) 公開後の同期の失敗 → 旧出力は戻せない。新しい出力が見えている。
  fault_hooks().fail_fsync_dir = true;
  SaveOutcome s3 = publish_atomically(out, body);
  fault_hooks().fail_fsync_dir = false;
  all = CHECK(!s3.ok) && all;
  all = CHECK(s3.published) && all;                        // ★ 公開済み
  all = CHECK(s3.stage == SaveStage::fsync_dir) && all;
  {
    std::FILE* fp = std::fopen(out.c_str(), "rb");
    all = CHECK(fp != nullptr) && all;
    char buf[16] = {0};
    std::size_t n1 = 0;
    if (fp != nullptr) { n1 = std::fread(buf, 1, 12, fp); std::fclose(fp); }
    all = CHECK(n1 == 12) && all;
    all = CHECK(std::strncmp(buf, "ember-soup 3", 12) == 0) && all;  // ★ 新しい方に置き換わっている
  }

  // ★ 一時ファイルが残っていないこと（(1) の後始末が効いた証拠）。
  //   残っていれば rmdir が ENOTEMPTY で失敗する。
  all = CHECK(::unlink(out.c_str()) == 0) && all;
  all = CHECK(::rmdir(dir) == 0) && all;
  if (all) bump("tool_save_failures");
}

// ---- 名簿（★ この実行主体が自分で照合する）-------------------------------------
const char* const required[] = {
    "tool_parse_numbers",         "tool_quantize_empty",
    "tool_quantize_same_point",   "tool_quantize_far_small",
    "tool_explicit_range",        "tool_degenerate_rejected",
    "tool_arena_sizes",           "tool_arena_reserve",
    "tool_arena_invalidate",      "tool_e2e_union",
    "tool_deterministic",         "tool_e2e_empty_is_success",
    "tool_e2e_subtract",          "tool_dry_run_writes_nothing",
    "tool_export_obj",            "tool_slanted_runs",
    "tool_fp_environment",        "tool_path_identity",
    "tool_round_half_even",       "tool_range_rejects",
    "tool_limb_roundtrip",        "tool_judge_union",
    "tool_judge_slanted",         "tool_rebind_required",
    "tool_failure_paths",         "tool_save_failures",
    "tool_volume_calibration",    "tool_judge_split",
    "tool_reader_rejects",
};

}  // namespace

int main() {
  t_parse_numbers();
  t_quantize_paths();
  t_explicit_transform();
  t_degenerate();
  t_arena();
  t_end_to_end();
  t_slanted();
  t_fp_guard();
  t_path_identity();
  t_round_half_even();
  t_range_rejects();
  t_limb_roundtrip();
  t_volume_calibration();   // ★ 較正を先に通してから判定器を使う
  t_judge_union();
  t_judge_slanted();
  t_judge_split();
  t_reader_rejects();
  t_rebind_required();
  t_failure_paths();
  t_save_failures();

  for (const auto& kv : g_count) std::printf("%-32s %ld\n", kv.first.c_str(), kv.second);
  for (const char* name : required)
    if (g_count[name] <= 0) {
      ++g_failures;
      std::printf("SENTINEL FAIL: %s == 0\n", name);
    }
  std::printf("failures = %ld\n", g_failures);
  return g_failures == 0 ? 0 : 1;
}
