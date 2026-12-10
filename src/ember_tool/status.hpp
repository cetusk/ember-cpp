#ifndef EMBER_TOOL_STATUS_HPP
#define EMBER_TOOL_STATUS_HPP

// ---- ツールの終了値と診断（TOOL_DESIGN_PLAN 版8 §5.1）--------------------------
//
// ★ 製品コア（src/ember/*.hpp）には手を入れない。ここは CLI 側だけの層である。
// ★ 「結果が空」は成功である（Exit::ok）。空と失敗を同じ扱いにしない。
// ★ BooleanError の 6 値すべてに行き先がある（5・6・7・8・9・10）。

#include <cstddef>
#include <cstdint>

#include "ember_tool/core_types.hpp"
#include "ember/boolean.hpp"
#include "ember/bsp.hpp"
#include "ember/cells.hpp"
#include "ember/generate.hpp"

namespace ember_tool {

// 終了値。★ 0 以外は「失敗」だが、原因の段はここでは潰さない（Diagnosis を併せて返す）。
enum class Exit : int {
  ok = 0,                  // 成功（★ 結果が空でも 0。--dry-run の成功も 0）
  bad_args = 1,            // 引数が不正（§1.6 の 1〜3）
  bad_input = 2,           // 読めない・サブセットの外・上限超過（§1.6 の 4〜5）
  bad_quantize = 3,        // 実行環境と量子化の拒否（§1.6 の 6・8、§2.1、§6.3）
  too_many_faces = 4,      // ★ 初版の制限（33 面目で止める。§1.6 の 7）
  capacity = 5,            // BooleanError::insufficient_capacity
  budget = 6,              // BooleanError::exhausted_leaf
  arrangement = 7,         // BooleanError::arrangement_failed
  classification = 8,      // BooleanError::classification_failed
  scan_mismatch = 9,       // BooleanError::scan_mismatch
  internal_contract = 10,  // ★ BooleanError::invalid_input（入口で弾けなかった＝実装か導出が壊れている）
  alloc = 11,              // 確保に失敗（ArenaError）
  save = 12                // 保存に失敗（★ 診断で 4 つに分ける）
};

// 保存とパス照会の診断（★ 終了値だけでは足りないもの）
enum class Diagnosis : unsigned char {
  none = 0,
  not_published,                     // 公開前の失敗。★ 旧出力は無傷
  published_but_unsynced,            // rename の後で同期に失敗。★ 旧出力は戻せない
  published_but_side_output_failed,  // 主出力は公開・同期済み。副次出力で失敗
  dry_run_report_failed,             // --dry-run の報告に失敗。★ 主出力は未公開
  path_probe_failed                  // ★ 照会そのものの失敗（ENOENT と混ぜない）
};

// 失敗の段（★ 原因を潰さないために BooleanFailure の内容をそのまま持ち上げる）
struct Failure {
  Exit code;
  Diagnosis diag;
  bool has_stage;
  ember::BooleanStage stage;
  bool has_bsp;
  BspError bsp;
  bool has_gen;
  GenerationError gen;
  // ★★ セル木（第 2 段）の元原因（★ 呼出側まで落とさずに運ぶ。★ CLI の表示・保存書式には出さない）
  bool has_cell;
  ember::CellError cell;
  int cell_depth;       // 落ちたセルの深さ（不明なら -1）
  int cell_fragments;   // 落ちたセルの面片数（不明なら -1）
  bool has_vertex;
  VertexEnumError vertex;
};

inline void failure_reset(Failure* f) {
  if (f == nullptr) return;
  f->code = Exit::ok;
  f->diag = Diagnosis::none;
  f->has_stage = false;
  f->stage = ember::BooleanStage::build;
  f->has_bsp = false;
  f->bsp = BspError::invalid_input;
  f->has_gen = false;
  f->gen = GenerationError::invalid_input;
  f->has_cell = false;
  f->cell = ember::CellError::invalid_input;
  f->cell_depth = -1;
  f->cell_fragments = -1;
  f->has_vertex = false;
  f->vertex = VertexEnumError::too_few_bounds;
}

// BooleanError → 終了値。★ 6 値を網羅する（既定節を置かず、増えたらコンパイルで気づく形にする）。
inline Exit exit_of(ember::BooleanError e) {
  switch (e) {
    case ember::BooleanError::invalid_input: return Exit::internal_contract;
    case ember::BooleanError::insufficient_capacity: return Exit::capacity;
    case ember::BooleanError::arrangement_failed: return Exit::arrangement;
    case ember::BooleanError::classification_failed: return Exit::classification;
    case ember::BooleanError::exhausted_leaf: return Exit::budget;
    case ember::BooleanError::scan_mismatch: return Exit::scan_mismatch;
  }
  return Exit::internal_contract;  // ★ 到達しない（列挙を網羅している）
}

// ★ Fallible は error() を公開しないので、has_error の網羅で写す。
template <class T>
inline Exit exit_of_result(const Fallible<T, ember::BooleanError>& r) {
  if (r.ok()) return Exit::ok;
  if (r.has_error(ember::BooleanError::invalid_input)) return Exit::internal_contract;
  if (r.has_error(ember::BooleanError::insufficient_capacity)) return Exit::capacity;
  if (r.has_error(ember::BooleanError::arrangement_failed)) return Exit::arrangement;
  if (r.has_error(ember::BooleanError::classification_failed)) return Exit::classification;
  if (r.has_error(ember::BooleanError::exhausted_leaf)) return Exit::budget;
  if (r.has_error(ember::BooleanError::scan_mismatch)) return Exit::scan_mismatch;
  return Exit::internal_contract;  // ★ ここに来たら列挙が増えている
}

// ★★ セル木（第 2 段）の失敗を終了値へ写す（★ 終了値の意味を増やさない）。
//   ★ 葉の失敗は、葉が返した BooleanError の意味をそのまま使う。
//   ★ 資源上限は capacity（5）。
//   ★★ 参照更新は【枯渇と異常を分ける】（F2）。生成層エラーは元原因ごとに既存の終了値へ写す:
//     - 候補の枯渇（Completion::exhausted）→ budget（6）＝ exhausted_leaf と同じ意味
//     - insufficient_capacity → capacity（5）、winding_overflow → classification（8）、
//       unsupported_fp_environment → bad_quantize（3）、
//       invalid_input / internal_inconsistency / 元原因なし → internal_contract（10）

// ★ Fallible<.., CellError> から理由を取り出す（★ Fallible は照合でしか理由を返さない）
template <class T>
inline ember::CellError cell_error_of(const Fallible<T, ember::CellError>& r) {
  using E = ember::CellError;
  const E all[] = {E::invalid_input,   E::build_failed,        E::insufficient_capacity,
                   E::limit_depth,     E::limit_cells,         E::limit_fragments,
                   E::limit_bounds,    E::limit_planes,        E::split_failed,
                   E::reference_exhausted, E::reference_failed, E::leaf_failed,
                   E::vertex_failed};
  // ★ 表の件数が列挙の件数（ember::kCellErrorCount）と一致することをコンパイル時に見る。
  //   ★ 検出できるのは「件数の定数を直したのに表へ入れ忘れた」場合と「途中へ足した」場合。
  //     末尾へ足して kCellErrorCount も直し忘れると、ここでは気づけない
  //     （exit_of_cell_error の -Wswitch が警告で補うが、-Werror ではなく、MSVC の既定では出ない）。
  static_assert(sizeof(all) / sizeof(all[0]) == static_cast<std::size_t>(ember::kCellErrorCount),
                "ember_tool: cell_error_of の表が CellError の列挙と一致しない");
  for (E e : all)
    if (r.has_error(e)) return e;
  return E::invalid_input;
}

// ★ CellError → 終了値（★ switch で網羅する。既定節を置かず、列挙が増えたら -Wswitch で気づく形）。
//   ★ 葉・根の失敗と参照更新は、保持した原因（CellFailure）を見て決める。
inline Exit exit_of_cell_error(ember::CellError e, const ember::CellFailure& cf) {
  using E = ember::CellError;
  switch (e) {
    case E::leaf_failed:
    case E::build_failed:
      // ★ 葉の失敗と根の組立ての失敗は、どちらも保持した BooleanError の意味をそのまま使う
      if (cf.has_bool) return exit_of(cf.boolean_error);
      return (e == E::leaf_failed) ? Exit::classification : Exit::internal_contract;
    case E::invalid_input: return Exit::internal_contract;
    case E::insufficient_capacity: return Exit::capacity;
    case E::limit_depth: return Exit::capacity;
    case E::limit_cells: return Exit::capacity;
    case E::limit_fragments: return Exit::capacity;
    case E::limit_bounds: return Exit::capacity;
    case E::limit_planes: return Exit::capacity;
    case E::split_failed: return Exit::arrangement;
    case E::vertex_failed: return Exit::arrangement;
    case E::reference_exhausted: return Exit::budget;
    case E::reference_failed:
      if (!cf.has_gen) return Exit::internal_contract;
      switch (cf.gen) {   // ★ 既定節を置かない（列挙が増えたら -Wswitch）
        case GenerationError::insufficient_capacity: return Exit::capacity;
        case GenerationError::winding_overflow: return Exit::classification;
        case GenerationError::unsupported_fp_environment: return Exit::bad_quantize;
        case GenerationError::invalid_input: return Exit::internal_contract;
        case GenerationError::internal_inconsistency: return Exit::internal_contract;
      }
      return Exit::internal_contract;
  }
  return Exit::internal_contract;   // ★ 到達しない（列挙を網羅している）
}

template <class T>
inline Exit exit_of_cell(const Fallible<T, ember::CellError>& r, const ember::CellFailure& cf) {
  if (r.ok()) return Exit::ok;
  return exit_of_cell_error(cell_error_of(r), cf);
}

// ★ CellFailure の中身を Failure へ写す（★ セル側の元原因を落とさない）。
//   ★ 葉・根の組立ての失敗なら、保持した BooleanFailure（段・BSP・生成層）も写す。
inline void adopt_cell(Failure* f, ember::CellError e, const ember::CellFailure& cf) {
  if (f == nullptr) return;
  f->has_cell = true;
  f->cell = e;
  f->cell_depth = cf.has_cell ? cf.depth : -1;
  f->cell_fragments = cf.has_cell ? cf.fragments : -1;
  f->has_vertex = cf.has_vertex;
  f->vertex = cf.vertex;
  if (cf.has_bool) {
    f->has_stage = cf.boolean_failure.has_stage;
    f->stage = cf.boolean_failure.stage;
    f->has_bsp = cf.boolean_failure.has_bsp;
    f->bsp = cf.boolean_failure.bsp;
    f->has_gen = cf.boolean_failure.has_gen;
    f->gen = cf.boolean_failure.gen;
  } else if (cf.has_gen) {
    f->has_gen = true;      // ★ 参照更新の生成層エラー
    f->gen = cf.gen;
  }
}

// BooleanFailure の中身を Failure へ写す（★ 段と元の原因を落とさない）
inline void adopt(Failure* f, const ember::BooleanFailure& bf) {
  if (f == nullptr) return;
  f->has_stage = bf.has_stage;
  f->stage = bf.stage;
  f->has_bsp = bf.has_bsp;
  f->bsp = bf.bsp;
  f->has_gen = bf.has_gen;
  f->gen = bf.gen;
}

// 保存の結果 → 診断（★ CLI と試験が【同じ写像】を使う）
//   published が偽なら公開前の失敗、真なら公開後の永続化未確認である。
inline Diagnosis diagnose_save(bool ok, bool published) {
  if (ok) return Diagnosis::none;
  return published ? Diagnosis::published_but_unsynced : Diagnosis::not_published;
}

inline const char* name_of(Exit e) {
  switch (e) {
    case Exit::ok: return "ok";
    case Exit::bad_args: return "bad_args";
    case Exit::bad_input: return "bad_input";
    case Exit::bad_quantize: return "bad_quantize";
    case Exit::too_many_faces: return "too_many_faces";
    case Exit::capacity: return "capacity";
    case Exit::budget: return "budget";
    case Exit::arrangement: return "arrangement";
    case Exit::classification: return "classification";
    case Exit::scan_mismatch: return "scan_mismatch";
    case Exit::internal_contract: return "internal_contract";
    case Exit::alloc: return "alloc";
    case Exit::save: return "save";
  }
  return "unknown";
}

inline const char* name_of(Diagnosis d) {
  switch (d) {
    case Diagnosis::none: return "none";
    case Diagnosis::not_published: return "not_published";
    case Diagnosis::published_but_unsynced: return "published_but_unsynced";
    case Diagnosis::published_but_side_output_failed: return "published_but_side_output_failed";
    case Diagnosis::dry_run_report_failed: return "dry_run_report_failed";
    case Diagnosis::path_probe_failed: return "path_probe_failed";
  }
  return "unknown";
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_STATUS_HPP
