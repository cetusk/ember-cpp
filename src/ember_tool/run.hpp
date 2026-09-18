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

struct Options {
  ember::BoolOp op = ember::BoolOp::unite;
  std::string a, b, out, report, export_obj;
  bool dry_run = false;
  bool explicit_transform = false;
  Transform transform = {{0.0, 0.0, 0.0}, 1};
};

// ★ fixed-v1（版8 §1.2。SPEC 版0.13 と tests/test_main.cpp の採用値）
inline CandidateBudget budget_fixed_v1() {
  CandidateBudget b;
  b.interior_candidates = 64;
  b.reference_candidates = 1;
  b.path_candidates = 64;
  b.attempts_per_vertex = 2;
  b.seed = 12345u;
  b.offset_limit = 8;
  b.use_fp_heuristic = false;  // ★ 初版は FP 無効
  b.trap_assurance = FpTrapAssurance::not_assured;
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
};

// 量子化済みの 2 メッシュを回して、厳密表現の文字列まで作る。
// ★ 保存はしない（呼出側が §5.3 の順序で行う）。
inline Exit compute(const std::vector<ember::TriangleInput>& qa,
                    const std::vector<ember::TriangleInput>& qb, ember::BoolOp op, bool dry_run,
                    const Transform& tr, BooleanArena* arena, Failure* fail, RunOutput* ro,
                    bool want_obj) {
  failure_reset(fail);
  if (arena == nullptr || ro == nullptr) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  ro->counts.poly_count = 0;
  ro->counts.bound_count = 0;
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
  const CandidateBudget budget = budget_fixed_v1();

  // 1. bind（第 1 走査用）
  arena->bind(&pools, &work, &out);
  // 2. 計数
  Fallible<ember::BooleanCounts, ember::BooleanError> c =
      ember::boolean_count(A, B, op, budget, &pools, &work, &diag, &bf);
  if (!c.ok()) {
    adopt(fail, bf);
    const Exit e = exit_of_result(c);
    if (fail != nullptr) fail->code = e;
    return e;
  }
  ro->counts = c.value();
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
  out.poly_capacity = ro->counts.poly_count;   // ★ 器は +1、製品へ渡す容量は計数値そのもの
  out.bound_capacity = ro->counts.bound_count;
  // 5. 充填と公開
  Fallible<ember::BooleanCounts, ember::BooleanError> r = ember::boolean_publish(
      A, B, op, budget, ro->counts, &pools, &work, &out, &diag, &bf);
  if (!r.ok()) {
    adopt(fail, bf);
    const Exit e = exit_of_result(r);
    if (fail != nullptr) fail->code = e;
    return e;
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

}  // namespace ember_tool

#endif  // EMBER_TOOL_RUN_HPP
