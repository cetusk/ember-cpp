#ifndef EMBER_TOOL_RUN_HPP
#define EMBER_TOOL_RUN_HPP

// ---- CLI の組み立て（TOOL_DESIGN_PLAN 版8 §1・§3.4・§5）-----------------------
//
// ★ 手順（版8 §3.4）: bind → boolean_count → reserve_output → 【bind をもう一度】 → boolean_publish → 保存
//   ★ 手順 4 の再 bind は省けない。reserve_output が器を作り直すのでポインタも容量も変わる。

#include <string>
#include <vector>

#include "ember_tool/core_types.hpp"
#include "ember/boolean.hpp"
#include "ember_tool/arena.hpp"
#include "ember_tool/mesh_io.hpp"
#include "ember_tool/quantize.hpp"
#include "ember_tool/save.hpp"
#include "ember_tool/soup_io.hpp"
#include "ember_tool/status.hpp"

namespace ember_tool {

// CLI の既定上限（一般サイズ対応・セル木自動切替）
constexpr int kDefaultCliMaxFaces = 100000;
constexpr int kDefaultCliLeafThreshold = 25;  // EMBER 原論文既定 L = 25
constexpr int kDefaultCliMaxDepth = 12;       // D = 12（b <= 15）
constexpr int kDefaultCliLeafHeadroom = 7;    // L = 25 時に mlf = 32（停止条件 2/3 の余白）

struct Options {
  ember::BoolOp op = ember::BoolOp::unite;
  std::string a, b, out, report, export_obj;
  bool dry_run = false;
  bool explicit_transform = false;
  Transform transform = {{0.0, 0.0, 0.0}, 1};
  int max_faces = kDefaultCliMaxFaces;
  int leaf_threshold = kDefaultCliLeafThreshold;
  int max_depth = kDefaultCliMaxDepth;
};

// 入力総面数と CLI 設定から ArenaLimits を構成する。
// - total_faces <= o.leaf_threshold: 単一セル（第 1 段の軽量器。総面数 0 でも max_faces = 1）
// - total_faces >  o.leaf_threshold: セル木（第 2 段。mlf = min(F, L + headroom)）
inline bool make_cli_arena_limits(int total_faces, const Options& o, ArenaLimits* out) {
  if (out == nullptr) return false;
  if (total_faces < 0 || total_faces > ember::kBoolArithMaxFaces) return false;
  if (o.leaf_threshold < 1 || o.leaf_threshold > ember::kBoolArithMaxFaces) return false;
  if (o.max_depth < 1 || o.max_depth > ember::kCellMaxDepth) return false;
  ArenaLimits lim;
  lim.max_faces = (total_faces > 0) ? total_faces : 1;
  if (total_faces > o.leaf_threshold) {
    const long long F = total_faces;
    const long long mlf_target = static_cast<long long>(o.leaf_threshold) + kDefaultCliLeafHeadroom;
    const long long mlf = (F < mlf_target) ? F : mlf_target;
    const long long cells_raw = 8LL * F + 1;
    const long long max_cells =
        (cells_raw < 4095LL) ? 4095LL : ((cells_raw > 65535LL) ? 65535LL : cells_raw);
    const long long frag_raw = 32LL * F;
    const long long max_frags = (frag_raw < 65536LL) ? 65536LL : frag_raw;
    const long long bound_raw = 256LL * F;
    const long long max_bounds = (bound_raw < 524288LL) ? 524288LL : bound_raw;
    const long long kIntMax = 0x7fffffffLL;
    if (mlf < 1 || mlf > kIntMax || max_cells > kIntMax ||
        max_frags > kIntMax || max_bounds > kIntMax)
      return false;
    lim.max_depth = o.max_depth;
    lim.max_cells = static_cast<int>(max_cells);
    lim.leaf_threshold = o.leaf_threshold;
    lim.max_leaf_fragments = static_cast<int>(mlf);
    lim.max_fragments_total = max_frags;
    lim.max_bounds_total = max_bounds;
  }
  *out = lim;
  return true;
}

// ★ fixed-v1（単一プリセット。FP 重心優先＋有理フォールバック＋参照更新対角脱出＋段 2 定義基底）
//   CLI は入口で check_fp_environment() を検証し、generate.hpp 側でも 4 種プローブを実行する。
inline CandidateBudget budget_fixed_v1() {
  CandidateBudget b;
  b.interior_candidates = 64;
  b.reference_candidates = 128;
  b.path_candidates = 256;
  b.attempts_per_vertex = 2;
  b.seed = 12345u;
  b.offset_limit = 8;
  b.use_fp_heuristic = true;
  b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;
  b.basis_interior_candidates = 8;
  b.basis_path_candidates = 5760;  // ★ 8 内点 × 最大 648 件/内点（5184）+ 段 2c 中継余裕 576
  return b;
}

#ifdef EMBER_TOOL_TEST_FAULTS
// ★ 試験専用の観測窓。compute が【失敗分岐で扱った借用出力そのもの】をここへ写す。
//   ★ これが無いと「製品側の invalidate を消しても試験が通る」状態になる。
inline ember::OutputSoup& observed_output() {
  static ember::OutputSoup v = {nullptr, 0, 0, nullptr, nullptr, 0, 0};
  return v;
}
#endif

struct RunOutput {
  ember::BooleanCounts counts;  // 公開された件数（--dry-run なら計数だけ）
  std::string exact_text;       // 厳密表現（--dry-run では空）
  std::string obj_text;         // 近似 OBJ（--export-obj を求めたときだけ）
  std::string report_text;
  // ★★ セル木の診断（★ 番人へ接続するために公開する。★ 器がセル木を持たないときは 0 のまま）
  ember::CellDiagnostics cells;
  bool used_cells = false;
};

// 量子化済みの 2 メッシュを回して、厳密表現の文字列まで作る（明示予算版）。
// ★ 保存はしない（呼出側が §5.3 の順序で行う）。
inline Exit compute(const std::vector<ember::TriangleInput>& qa,
                    const std::vector<ember::TriangleInput>& qb, ember::BoolOp op, bool dry_run,
                    const Transform& tr, const CandidateBudget& budget, BooleanArena* arena,
                    Failure* fail, RunOutput* ro, bool want_obj) {
  failure_reset(fail);
  if (arena == nullptr || ro == nullptr) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  ro->counts.poly_count = 0;
  ro->counts.bound_count = 0;
  ember::cell_diag_reset(&ro->cells);
  ro->used_cells = false;
  ro->exact_text.clear();
  ro->obj_text.clear();

  ember::MeshInput A, B;
  A.tris = qa.empty() ? nullptr : qa.data();
  A.count = static_cast<int>(qa.size());
  B.tris = qb.empty() ? nullptr : qb.data();
  B.count = static_cast<int>(qb.size());

  ember::PlanePools pools;
  ember::BooleanWork work;
  ember::OutputSoup out;
  ember::BooleanDiagnostics diag;
  ember::BooleanFailure bf;

  // ★★ セル木を持つ器なら【全体演算】へ回す（⑥）。持たない器は第 1 段のままである。
  ember::CellWork cw;
  ember::CellDiagnostics cd;
  ember::CellFailure cf;
  const bool use_cells = arena->cells();

  // 1. bind（第 1 走査用）
  arena->bind(&pools, &work, &out);
  if (use_cells) arena->bind_cells(&cw);
  // 2. 計数
  if (use_cells) {
    Fallible<int, ember::CellError> c0 = ember::whole_execute(
        A, B, op, ember::BooleanPass::count, arena->cell_limits(), budget, &pools, &work, &cw,
        &out, &diag, &cd, &cf);
    if (!c0.ok()) {
      adopt_cell(fail, cell_error_of(c0), cf);   // ★ セル側の元原因（深さ・面片数・生成層）も運ぶ
      out.poly_count = 0;
      out.bound_count = 0;
      const Exit e = exit_of_cell(c0, cf);
      if (fail != nullptr) fail->code = e;
      return e;
    }
    ro->counts.poly_count = out.poly_count;
    ro->counts.bound_count = out.bound_count;
    ro->cells = cd;              // ★ 計数走査の診断を公開する
    ro->used_cells = true;
  } else {
  Fallible<ember::BooleanCounts, ember::BooleanError> c =
      ember::boolean_count(A, B, op, budget, &pools, &work, &diag, &bf);
  if (!c.ok()) {
    adopt(fail, bf);
    const Exit e = exit_of_result(c);
    if (fail != nullptr) fail->code = e;
    return e;
  }
  ro->counts = c.value();
  }
  if (dry_run) return Exit::ok;  // ★ 何も書かない

  // 3. 数えた分だけ確保し直す
  ArenaError ae = ArenaError::not_reserved;
  if (!arena->reserve_output(ro->counts, &ae)) {
    // ★ 借用出力を無効化してから失敗を返す（公開にも保存にも進まない）
    BooleanArena::invalidate(&out);
#ifdef EMBER_TOOL_TEST_FAULTS
    observed_output() = out;   // ★ 無効化の【結果】を試験から見られるようにする
#endif
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
  // 4. ★ bind をもう一度（新しいポインタと容量を渡し直す）
  arena->bind(&pools, &work, &out);
  if (use_cells) arena->bind_cells(&cw);
  out.poly_capacity = ro->counts.poly_count;   // ★ 器は +1、製品へ渡す容量は計数値そのもの
  out.bound_capacity = ro->counts.bound_count;
  // 5. 充填と公開
  if (use_cells) {
    Fallible<int, ember::CellError> r0 = ember::whole_execute(
        A, B, op, ember::BooleanPass::fill, arena->cell_limits(), budget, &pools, &work, &cw,
        &out, &diag, &cd, &cf);
    if (!r0.ok()) {
      adopt_cell(fail, cell_error_of(r0), cf);
      // ★ 部分出力を正常な結果として読ませない（boolean.hpp の公開規律と同じ）
      out.poly_count = 0;
      out.bound_count = 0;
      const Exit e = exit_of_cell(r0, cf);
      if (fail != nullptr) fail->code = e;
      return e;
    }
    // ★ 二走査の件数が一致しなければ公開しない（第 1 段と【同じ終了値・同じ段】にする）
    // ★★ この比較は【fill が成功した後】に限る。fill が計数を超えると、先に葉の出力容量で
    //   insufficient_capacity（5）が返る。★ 「件数の不一致は必ず 9」とは言えない（第 1 段も同じ）。
    if (out.poly_count != ro->counts.poly_count || out.bound_count != ro->counts.bound_count) {
      out.poly_count = 0;
      out.bound_count = 0;
      BooleanArena::invalidate(&out);
      if (fail != nullptr) {
        fail->code = Exit::scan_mismatch;
        fail->has_stage = true;
        fail->stage = ember::BooleanStage::finalize;   // ★ 第 1 段（boolean.hpp の finalize）に揃える
      }
      return Exit::scan_mismatch;
    }
  } else {
  Fallible<ember::BooleanCounts, ember::BooleanError> r = ember::boolean_publish(
      A, B, op, budget, ro->counts, &pools, &work, &out, &diag, &bf);
  if (!r.ok()) {
    adopt(fail, bf);
    const Exit e = exit_of_result(r);
    if (fail != nullptr) fail->code = e;
    return e;
  }
  }
  // 6. 厳密表現を組む
  if (!build_exact_text(out, pools, tr, A.count, B.count, &ro->exact_text)) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  // 7. 近似 OBJ（求められたときだけ）。★ 厳密保存の代用にはしない。
  if (want_obj) {
    std::vector<VertexSlot> vwork(static_cast<std::size_t>(arena->sizes().leaf_bounds),
                                  VertexSlot());
    if (!build_approx_obj(out, pools, tr, &vwork, &ro->obj_text)) {
      if (fail != nullptr) fail->code = Exit::internal_contract;
      return Exit::internal_contract;
    }
  }
  return Exit::ok;
}

// 既定予算（fixed-v1）で実行する互換入口。
inline Exit compute(const std::vector<ember::TriangleInput>& qa,
                    const std::vector<ember::TriangleInput>& qb, ember::BoolOp op, bool dry_run,
                    const Transform& tr, BooleanArena* arena, Failure* fail, RunOutput* ro,
                    bool want_obj) {
  return compute(qa, qb, op, dry_run, tr, budget_fixed_v1(), arena, fail, ro, want_obj);
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_RUN_HPP
