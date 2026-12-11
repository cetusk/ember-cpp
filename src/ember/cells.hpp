#ifndef EMBER_CELLS_HPP
#define EMBER_CELLS_HPP

// ---- 第 2 段 G1/G2: セル木と親子間の引継ぎ（④）・分割判断と資源管理（⑤）--------------
//
// ★ 設計は docs/TOOL_STAGE2_DESIGN_PLAN.md（版 12）の §1.4 / §1.4b / §1.5 / §1.7 /
//   §2.2 / §2.3 / §2.3b / §2.4 / §2.5 に従う。
//
// ★★ この単位の約束（A0〜A6 と同じ）:
//   - **動的確保をしない**。器はすべて呼出側（`ember_tool/arena.hpp`）が持つ。
//   - **例外を投げない**。失敗は `Fallible` で返す。
//   - 浮動小数点は**候補の生成と順位づけだけ**に使う。**採否は厳密**に決める（§2.3b）。
//
// ★★ 平面プールの配置（§1.4b。★ 索引の意味を変えない）:
//
//   0            2F        R0 = 2F+6      P0 = R0+6(D+1)      prefix_count      used
//   ├── 面の支持 ─┼─ 根の箱 ─┼─ 参照定義の予約域 ─┼─ 永久域（分割平面。追記）─┼─ 一時枠 ─┤
//   ★ prefix_count は固定境界ではない。分割のたびに 2 ずつ伸びる。
//
//   - 予約域は **`store_push` の原型で全域を埋めてから** `prefix_count` を `P0` へ置く。
//   - 枠のスロットは `R0 + 3 * (2 * 深さ + 兄弟位置)`（負子 0 / 正子 1）。
//   - 永久域は **追記のみ**（出力の境界が指すので戻せない）。

#include <cstddef>
#include <cstdint>
#include <limits>
#ifdef EMBER_CELLS_TRACE
#include <cstdio>   // ★ 試験・調査のときだけ。製品のビルドには入らない
#endif

#include "ember/boolean.hpp"
#include "ember/split.hpp"

namespace ember {

// ---- 資源の上限（呼出側が決める）----------------------------------------------
struct CellLimits {
  int max_depth;                  // D。★ 予約域の大きさを決めるので【確保の前】に確定する
  int max_cells;                  // N。総セル数（= 2S + 1）の上限
  int leaf_threshold;             // L。**葉の停止閾値**（f <= L なら分割をやめる。§2.4 の条件 1）
  int max_leaf_fragments;         // 葉にしてよい面片数の上限（**資源上限**。作業域はこれで確保）
  long long max_fragments_total;  // 累積生成量（面片の延べ数）
  long long max_bounds_total;     // 累積生成量（境界の延べ数）
};
// ★★ L と max_leaf_fragments は【別の制御】である（設計案 §2.1 / §2.2 / §2.4）。
//   L は「これ以下なら分割しない」、max_leaf_fragments は「葉にすると決めたセルがこれを超えたら失敗」。
//   ★ 版 1 の実装は両者を 1 つの値で兼ねていたので、「L = 12・上限 24」を表せなかった。
//   ★ L > max_leaf_fragments も契約違反にはしない（L 以下でも上限を超える葉は失敗するだけ）。

// ★ D の上限（★ 器の側 `ember_tool/arena.hpp` と同じ値。予約域 6(D+1) の大きさを縛る）
constexpr int kCellMaxDepth = 60;

// ★ 上限値の入口契約（★ 器の作成と `whole_execute` の入口が【同じ判定】を使う）
inline bool cell_limits_valid(const CellLimits& l) {
  return l.max_depth >= 0 && l.max_depth <= kCellMaxDepth && l.max_cells >= 1 &&
         l.leaf_threshold >= 0 && l.max_leaf_fragments >= 1 && l.max_fragments_total >= 1 &&
         l.max_bounds_total >= 1;
}

// ---- 走査の診断（★ 走査別に集計する。呼出側が分ける）---------------------------
struct CellDiagnostics {
  long long cells;            // 処理したセルの数
  long long splits;           // 採用した分割の数
  long long leaves;           // 葉にしたセルの数
  long long early_discarded;  // EMBER §4.5.2 早期棄却したセルの数（出力寄与ゼロが確定）
  long long fragments_made;   // 累積で作った面片
  long long bounds_made;      // 累積で作った境界
  long long depth_seen;       // 到達した最大の深さ
  long long split_separating; // 分離を保てた分割（§2.3b の採用）
  long long split_fallback;   // フォールバックで決めた分割（分離を保証しない）
  long long candidates_tried; // 試した候補（floor/ceil を別に数える）
};
inline void cell_diag_reset(CellDiagnostics* d) {
  if (d == nullptr) return;
  d->cells = 0; d->splits = 0; d->leaves = 0; d->early_discarded = 0;
  d->fragments_made = 0; d->bounds_made = 0; d->depth_seen = 0;
  d->split_separating = 0; d->split_fallback = 0; d->candidates_tried = 0;
}

// ---- セル木の明示スタックの枠 --------------------------------------------------
//
// ★★ 枠は「これから処理するセル」を表す。★ 実装は **pop してから両子を作って push** する
//   （設計案 §1.4 の「親の枠を部分木が終わるまで残す」からの**意図的な逸脱**。裁定待ち）。
//   ★ 親の面片・ctx・WNV は、**その 1 回の処理の中で**（(e)(f)(g) が終わるまで）生きている。
// ★ 予約域のスロットは **(深さ, 兄弟位置) から決まる**ので、枠を残す必要はない。
//   同時に生きる枠の中で (深さ, 兄弟位置) は一意である（経路 1 つ ＋ 待機中の兄弟）。
struct CellFrame {
  Box box;
  DefinedPoint reference;
  std::int64_t w_ref[kBoolDim];
  int frag_begin;   // 面片アリーナの区間
  int frag_count;
  int depth;
  int sibling;      // 0 = 負子 / 1 = 正子（根は 0）
};

// ---- 呼出側が持つ作業域（★ 動的確保はしない）-----------------------------------
struct CellWork {
  // 面片アリーナ（★ 追記だけ。累積生成量で確保する）
  SoupFace* frag;
  int frag_capacity;
  // 任意: 面片ごとの保守的純整数 AABB（frag_capacity 要素。nullptr で旧経路にフォールバック）
  FaceAabb* frag_aabb = nullptr;
  // 面片の境界（kind / index / 反転参照）。★ 3 本は同じ添字で並ぶ
  BoundKind* bkind;
  int* bindex;
  CutPlaneRef* bref;
  int bound_capacity;
  // 葉へ渡す前置和（★ 絶対位置を入れる。要素数は max_leaf_fragments + 1 以上）
  int* leaf_begin;
  int leaf_begin_capacity;
  // 明示スタック（★ D + 2 以上）
  CellFrame* frames;
  int frame_capacity;
  // 分割の作業域
  VertexSlot* split_vertices;   // SplitWork 用（境界数ぶん）
  signed char* split_signs;
  int split_capacity;
  VertexSlot* sel_vertices;     // 選択器の頂点列挙用（境界数ぶん）
  int sel_capacity;
  // 平面プールの配置（§1.4b）
  int reserve_base;             // R0
  int reserve_slots;            // 6(D+1)
  int permanent_base;           // P0
  int permanent_slots;          // 2 * S_max
  // 任意: 予約域スロット群（reserve_slots / 3 要素）の書込印（並列部分木マージ用。nullptr で未使用）
  unsigned char* reserve_dirty = nullptr;
};

namespace detail_cells {

// ★ 近似の代表点と AABB（§2.3b の g(S) / B(T)）。★ 順位づけだけに使う。
struct SubSoup {
  double lo[3];
  double hi[3];
  double sum[3];
  double sumsq[3];
  long long n;
  bool any;
};

inline void subsoup_reset(SubSoup* s) {
  for (int i = 0; i < 3; ++i) {
    s->lo[i] = 0.0; s->hi[i] = 0.0; s->sum[i] = 0.0; s->sumsq[i] = 0.0;
  }
  s->n = 0;
  s->any = false;
}

inline void subsoup_add(SubSoup* s, const double p[3]) {
  if (!s->any) {
    for (int i = 0; i < 3; ++i) {
      s->lo[i] = p[i]; s->hi[i] = p[i]; s->sum[i] = p[i]; s->sumsq[i] = p[i] * p[i];
    }
    s->n = 1;
    s->any = true;
    return;
  }
  for (int i = 0; i < 3; ++i) {
    if (p[i] < s->lo[i]) s->lo[i] = p[i];
    if (p[i] > s->hi[i]) s->hi[i] = p[i];
    s->sum[i] += p[i];
    s->sumsq[i] += p[i] * p[i];
  }
  s->n += 1;
}

// ★ 近似の重心と分散（★ 順位づけだけに使う。判定には使わない）
inline double subsoup_mean(const SubSoup& s, int a) {
  return (s.n > 0) ? (s.sum[a] / static_cast<double>(s.n)) : 0.0;
}
inline double subsoup_var(const SubSoup& s, int a) {
  if (s.n <= 0) return 0.0;
  const double m = subsoup_mean(s, a);
  const double v = s.sumsq[a] / static_cast<double>(s.n) - m * m;
  return (v > 0.0) ? v : 0.0;
}

// ★ 同次点を binary64 へ落とす（§2.3b の段 2）。★ 非有限なら false。
inline bool point_to_double(const HomogeneousPoint& h, double out[3]) {
  const double w = detail_a5g::int_to_double(h.x4());
  if (!(w > 0.0) && !(w < 0.0)) return false;
  const HomoCoord* c[3] = {&h.x1(), &h.x2(), &h.x3()};
  for (int i = 0; i < 3; ++i) {
    const double v = detail_a5g::int_to_double(*c[i]) / w;
    if (!(v == v) || v > 1e300 || v < -1e300) return false;  // ★ 非有限・過大を弾く
    out[i] = v;
  }
  return true;
}

// ★ 頂点列挙の失敗理由を取り出す（★ Fallible は照合でしか理由を返さない）
inline VertexEnumError vertex_error_of(const Fallible<int, VertexEnumError>& r) {
  if (r.has_error(VertexEnumError::too_few_bounds)) return VertexEnumError::too_few_bounds;
  if (r.has_error(VertexEnumError::insufficient_capacity))
    return VertexEnumError::insufficient_capacity;
  return VertexEnumError::no_unique_intersection;
}

// ★ WNTV から群の番号を出す（★ 二入力に限る。K <= 2。§2.3b の費用）。
//   ★ dw = (1,0) を群 0、(0,1) を群 1 とし、どちらでもなければ -1。
inline int group_of(const std::int64_t* dw) {
  if (dw == nullptr) return -1;
  if (dw[0] != 0 && dw[1] == 0) return 0;
  if (dw[0] == 0 && dw[1] != 0) return 1;
  return -1;
}

}  // namespace detail_cells

// ---- 失敗の理由（★ 公開出力型と保存書式は変えない。§5.4 の束 A）-----------------
//
// ★ 既存の `BooleanError` は増やさない。駆動層の失敗はここで identify し、
//   `BooleanError` へは「対応する既存の値」で写す（呼出側が対応表を持つ）。
enum class CellError : unsigned char {
  invalid_input,          // 契約違反
  build_failed,           // ★ 根の組立て（boolean_build）が失敗した（理由は CellFailure に持つ）
  insufficient_capacity,  // 呼出側の器が足りない
  limit_depth,            // 深さの上限
  limit_cells,            // セル数の上限
  limit_fragments,        // 累積の面片数／葉の面片数の上限
  limit_bounds,           // 累積の境界数の上限
  limit_planes,           // 永久域（分割平面）の容量
  split_failed,           // 分割そのものが失敗した
  reference_exhausted,    // ★ 参照点の更新が予算内で候補を使い切った（Completion::exhausted）
  reference_failed,       // ★ 参照点の更新が生成層のエラーを返した（原因は CellFailure::gen）、
                          //   または propagated / exhausted 以外の完了を返した（has_gen = false）
  leaf_failed,            // 葉（cell_execute）が失敗した
  vertex_failed,          // 頂点列挙が失敗した（部分点は使えない）
};
// ★★ 列挙の件数。★ 値を足したら【ここも同時に】直す（`ember_tool/status.hpp` の取り出し表が
//   この件数と一致することを static_assert で見る）。★ 末尾に足して件数を直し忘れると検出できない。
constexpr int kCellErrorCount = 13;
static_assert(kCellErrorCount == static_cast<int>(CellError::vertex_failed) + 1,
              "ember: kCellErrorCount が CellError の末尾の値と合わない");

// ★ 失敗の詳細（★ 「どのセルで」「どの段で」を持ち帰る）
struct CellFailure {
  bool has_cell;          // ★ どのセルで落ちたか（depth / fragments）を持つ
  int depth;
  int fragments;
  bool has_bool;          // 葉の失敗なら BooleanError を保持する
  BooleanError boolean_error;
  BooleanFailure boolean_failure;
  bool has_gen;
  GenerationError gen;
  bool has_vertex;        // ★ 頂点列挙の失敗理由
  VertexEnumError vertex;
};
inline void cell_failure_reset(CellFailure* f) {
  if (f == nullptr) return;
  f->has_cell = false; f->depth = -1; f->fragments = -1;
  f->has_bool = false; f->boolean_error = BooleanError::invalid_input;
  boolean_failure_reset(&f->boolean_failure);
  f->has_gen = false; f->gen = GenerationError::invalid_input;
  f->has_vertex = false; f->vertex = VertexEnumError::too_few_bounds;
}

// ★ `CellError` → 終了値の写しは **1 つだけ**にする（`ember_tool/status.hpp` の
//   `exit_of_cell_error`）。★ 版 2 で `BooleanError` へ写す別の表も作ったが、
//   **どこからも呼ばれず、実働の写しと食い違い得た**ので取り下げた。
//   ★ 写像表を 2 つ持たない（CLI と試験が同じ写像を使う、という既存の方針）。

// ---- 分割の選択（§2.3 / §2.3b）------------------------------------------------
//
// ★ 候補の生成と順位づけは【近似】、採否は【厳密】。境目はここ 1 本だけである。
enum class SplitPick : unsigned char {
  adopted,        // 軸と q が決まった
  no_position,    // ★ 3 軸とも箱の内部に整数位置が無い（→ 葉。§2.4 の停止条件 2）。
                  //   ★ 【それ以外の理由では返さない】（候補の棄却や探索範囲の打切りと混ぜない）
  failed,         // ★ 候補の棄却ではない失敗（頂点列挙など）。全体未公開へ
};

struct SplitChoice {
  int axis;
  std::int64_t q;
  bool separating;   // ★ 分離を保てた候補か（フォールバックなら false）
};

namespace detail_cells {

struct Candidate {
  double dist;
  double v;
  int axis;
  int t;      // 相手の群の番号（同点処理の第 4 鍵）
};

// ★ 4 鍵（分離距離の降順 → 軸の昇順 → v の昇順 → T の昇順）で挿入する。
inline void candidate_insert(Candidate* c, int* n, int cap, const Candidate& x) {
  if (*n >= cap) return;  // ★ 上界（24）を超えることは無いが、越えたら静かに捨てる
  int i = *n;
  while (i > 0) {
    const Candidate& p = c[i - 1];
    bool later = false;
    if (x.dist > p.dist) later = true;
    else if (x.dist == p.dist) {
      if (x.axis < p.axis) later = true;
      else if (x.axis == p.axis) {
        if (x.v < p.v) later = true;
        else if (x.v == p.v) later = (x.t < p.t);
      }
    }
    if (!later) break;
    c[i] = c[i - 1];
    --i;
  }
  c[i] = x;
  *n += 1;
}

// ★ セルの面片から群ごとの近似 AABB・重心・分散を作る（§2.3b の段 1〜3）。
//   ★ 頂点列挙の失敗は【候補棄却と混ぜない】。原因を持ち帰って全体未公開にする。
//   ★ Track I-1: frag_aabb が与えられ bounded なら純整数 AABB の両端点を直接集計し
//      順位づけ目的だけの 225-bit 頂点列挙を省略する（採否は厳密判定を維持）。
inline bool collect_subsoups(const SoupFace* frag, int count, const PlaneArrays& pl,
                             const FaceAabb* frag_aabb, VertexSlot* work, int work_cap, SubSoup* g,
                             int gn, VertexEnumError* out_err) {
  for (int i = 0; i < gn; ++i) subsoup_reset(&g[i]);
  for (int i = 0; i < count; ++i) {
    const SoupFace& f = frag[i];
    const int k = group_of(f.dw);
    if (frag_aabb != nullptr && frag_aabb[i].bounded) {
      if (k >= 0 && k < gn) {
        const double plo[3] = {static_cast<double>(frag_aabb[i].lo[0]),
                               static_cast<double>(frag_aabb[i].lo[1]),
                               static_cast<double>(frag_aabb[i].lo[2])};
        const double phi[3] = {static_cast<double>(frag_aabb[i].hi[0]),
                               static_cast<double>(frag_aabb[i].hi[1]),
                               static_cast<double>(frag_aabb[i].hi[2])};
        subsoup_add(&g[k], plo);
        subsoup_add(&g[k], phi);
      }
      continue;
    }
    Fallible<int, VertexEnumError> r =
        enumerate_vertices(pl.supports[f.support_index], f.bounds, work, work_cap);
    if (!r.ok()) {
      if (out_err != nullptr) *out_err = vertex_error_of(r);
      return false;
    }
    for (int v = 0; v < r.value(); ++v) {
      double p[3];
      if (!point_to_double(work[v].point(), p)) continue;  // ★ 非有限は順位づけから外す
      if (k >= 0 && k < gn) subsoup_add(&g[k], p);
    }
  }
  return true;
}

// ★ 群 t の面片が、軸平行平面 x[axis] == q_val（正規化平面 Q）のどちら側の子へ出るかを集める（§2.3b の S1b）。
//   ★ split_polygon の規則（split.hpp:109-113）と同じ: 負子は has_neg || !has_pos、正子は has_pos。
//   ★ Track I-1: 保守的純整数 AABB により hi[axis] <= q_val は常に負子のみ、
//      lo[axis] > q_val は常に正子のみ（厳密同値）。跨ぐ面片のみ頂点列挙する。
inline bool group_sides(const SoupFace* frag, int count, const PlaneArrays& pl,
                        const FaceAabb* frag_aabb, int t, int axis, std::int64_t q_val,
                        const SupportPlane& q, VertexSlot* work, int work_cap, bool* to_neg,
                        bool* to_pos, VertexEnumError* out_err) {
  *to_neg = false;
  *to_pos = false;
  for (int i = 0; i < count; ++i) {
    const SoupFace& f = frag[i];
    if (group_of(f.dw) != t) continue;
    if (frag_aabb != nullptr && frag_aabb[i].bounded) {
      if (frag_aabb[i].hi[axis] <= q_val) {
        *to_neg = true;
        if (*to_neg && *to_pos) return true;
        continue;
      }
      if (frag_aabb[i].lo[axis] > q_val) {
        *to_pos = true;
        if (*to_neg && *to_pos) return true;
        continue;
      }
    }
    Fallible<int, VertexEnumError> r =
        enumerate_vertices(pl.supports[f.support_index], f.bounds, work, work_cap);
    if (!r.ok()) {
      if (out_err != nullptr) *out_err = vertex_error_of(r);
      return false;
    }
    bool has_neg = false, has_pos = false;
    for (int v = 0; v < r.value(); ++v) {
      const int c = classify(work[v].point(), q);
      if (c < 0) has_neg = true;
      if (c > 0) has_pos = true;
    }
    if (has_neg || !has_pos) *to_neg = true;
    if (has_pos) *to_pos = true;
    if (*to_neg && *to_pos) return true;
  }
  return true;
}

// ★ 箱の内部に整数位置があるか（§2.3-4 の (ii)）
inline bool has_interior_position(const Box& box, int a) {
  return box.lo[a] + 1 <= box.hi[a] - 1;
}

// ★ double を int64 の整数位置へ落とす（★ 非有限・範囲外は false）
inline bool to_position(double x, bool ceil_side, std::int64_t* out) {
  if (!(x == x)) return false;                       // NaN
  if (x > 9.0e15 || x < -9.0e15) return false;       // ★ int64 と座標上限の手前で切る
  double r = ceil_side ? -std::numeric_limits<double>::infinity()
                       : std::numeric_limits<double>::infinity();
  // ★ floor / ceil を自前で作る（<cmath> を持ち込まない。x は |x| <= 9e15 に収めてある）
  const long long t = static_cast<long long>(x);
  double td = static_cast<double>(t);
  if (!ceil_side) r = (td <= x) ? td : td - 1.0;
  else r = (td >= x) ? td : td + 1.0;
  if (r > 9.0e15 || r < -9.0e15) return false;
  const long long q = static_cast<long long>(r);
  if (q > kCoordLimitV || q < -kCoordLimitV) return false;
  *out = q;
  return true;
}

}  // namespace detail_cells

// ★ このセルの分割を選ぶ。★ `ws` の一時枠は必ず元へ戻す。
inline SplitPick select_split(const SoupFace* frag, const FaceAabb* frag_aabb, int count,
                              const PlaneArrays& pl, const Box& box, Workspace* ws, CellWork* cw,
                              SplitChoice* out, VertexEnumError* out_err, long long* tried) {
  namespace d = detail_cells;
  bool any_axis = false;
  for (int a = 0; a < 3; ++a)
    if (d::has_interior_position(box, a)) any_axis = true;
  if (!any_axis) return SplitPick::no_position;   // ★ (ii): 葉にする

  // --- 段 1〜3: 群ごとの近似 AABB・重心（★ 順位づけだけ）---
  d::SubSoup g[2];
  if (!d::collect_subsoups(frag, count, pl, frag_aabb, cw->sel_vertices, cw->sel_capacity, g, 2,
                           out_err))
    return SplitPick::failed;

  // --- 段 4: 候補（★ 上界は 3K(K-1) = 6。floor/ceil で 12。安全側に 24 枠）---
  d::Candidate cand[24];
  int cn = 0;
  for (int si = 0; si < 2; ++si) {
    if (!g[si].any) continue;
    for (int ti = 0; ti < 2; ++ti) {
      if (ti == si || !g[ti].any) continue;
      for (int a = 0; a < 3; ++a) {
        const double gs = d::subsoup_mean(g[si], a);
        if (gs < g[ti].lo[a]) {
          d::Candidate c;
          c.dist = g[ti].lo[a] - gs; c.v = g[ti].lo[a]; c.axis = a; c.t = ti;
          d::candidate_insert(cand, &cn, 24, c);
        } else if (gs > g[ti].hi[a]) {
          d::Candidate c;
          c.dist = gs - g[ti].hi[a]; c.v = g[ti].hi[a]; c.axis = a; c.t = ti;
          d::candidate_insert(cand, &cn, 24, c);
        }
      }
    }
  }

  // --- 段 5〜7: 採否は厳密 ---
  for (int i = 0; i < cn; ++i) {
    for (int pass = 0; pass < 2; ++pass) {
      std::int64_t q = 0;
      if (!d::to_position(cand[i].v, pass == 1, &q)) continue;
      if (!(box.lo[cand[i].axis] < q && q < box.hi[cand[i].axis])) continue;
      if (tried != nullptr) *tried += 1;
      const int mark = detail_a5g::store_mark(*ws);
      const int qi = detail_a5g::push_axis_plane(ws, cand[i].axis, q, 1);
      if (qi < 0) { detail_a5g::store_rewind(ws, mark); continue; }  // ★ 容量不足は候補棄却
      bool to_neg = false, to_pos = false;
      const bool ok = d::group_sides(frag, count, pl, frag_aabb, cand[i].t, cand[i].axis, q,
                                     ws->store.planes[qi], cw->sel_vertices, cw->sel_capacity,
                                     &to_neg, &to_pos, out_err);
      detail_a5g::store_rewind(ws, mark);   // ★ 採否によらず戻す（§2.4 の手順 2）
      if (!ok) return SplitPick::failed;
      if (!to_neg || !to_pos) {
        out->axis = cand[i].axis; out->q = q; out->separating = true;
        return SplitPick::adopted;
      }
    }
  }

  // --- フォールバック（§2.3b の終端）---
  // 1. 分散の降順に軸を並べる（★ 近似）。同点・非有限は軸番号の昇順。
  int order[3] = {0, 1, 2};
  double var[3];
  for (int a = 0; a < 3; ++a) {
    double v = 0.0;
    for (int si = 0; si < 2; ++si)
      if (g[si].any) { const double t = d::subsoup_var(g[si], a); if (t > v) v = t; }
    var[a] = (v == v) ? v : 0.0;
  }
  for (int i = 1; i < 3; ++i)
    for (int j = i; j > 0 && var[order[j]] > var[order[j - 1]]; --j) {
      const int t = order[j]; order[j] = order[j - 1]; order[j - 1] = t;
    }
  // 2. 近似重心の floor / ceil を、分散の降順の軸で試す
  for (int oi = 0; oi < 3; ++oi) {
    const int a = order[oi];
    if (!d::has_interior_position(box, a)) continue;
    double m = 0.0;
    long long n = 0;
    for (int si = 0; si < 2; ++si)
      if (g[si].any) { m += g[si].sum[a]; n += g[si].n; }
    if (n <= 0) continue;
    m /= static_cast<double>(n);
    for (int pass = 0; pass < 2; ++pass) {
      std::int64_t q = 0;
      if (!d::to_position(m, pass == 1, &q)) continue;
      if (!(box.lo[a] < q && q < box.hi[a])) continue;
      out->axis = a; out->q = q; out->separating = false;
#ifdef EMBER_CELLS_TRACE
      std::printf("  [sel] fallback2 axis=%d m=%f q=%lld n=%lld g0=%d g1=%d\n", a, m,
                  (long long)q, n, g[0].any ? 1 : 0, g[1].any ? 1 : 0);
#endif
      return SplitPick::adopted;
    }
  }
  // 3. 内部に整数位置がある軸を分散の降順で採り、箱の中央に最も近い整数で切る
  //    ★ これは「分離を保証しない分割」である（§2.3b の終端 3）。
  for (int oi = 0; oi < 3; ++oi) {
    const int a = order[oi];
    if (!d::has_interior_position(box, a)) continue;
    // ★ 中点が 2 整数のちょうど中間なら小さい方（負へ丸める除算で作る）
    const std::int64_t lo = box.lo[a], hi = box.hi[a];
    const std::int64_t sum = lo + hi;
    std::int64_t mid = (sum >= 0) ? (sum / 2) : ((sum - 1) / 2);
    if (mid <= lo) mid = lo + 1;
    if (mid >= hi) mid = hi - 1;
    // ★★ 入力面の平面と一致しても【避けない】（仕様担当の裁定 S2）。
    //   EMBER §4.2.1 は分割平面上の面の割当てを定めており、一致は正当な配置である。
    //   ★ 分類側の不具合を分割戦略の変更で避けない。
    out->axis = a; out->q = mid; out->separating = false;
#ifdef EMBER_CELLS_TRACE
    std::printf("  [sel] fallback3 axis=%d mid=%lld\n", a, (long long)mid);
#endif
    return SplitPick::adopted;
  }
  // ★ 到達しない（冒頭で「内部に整数位置がある軸」が 1 つ以上あることを確かめており、
  //   上の終端 3 はその軸で必ず採用する）。★ 型の上で戻り値が要るので置く。
  return SplitPick::no_position;
}


// ---- 葉ジョブとセル木計画（Track G: セル木構築と単葉実行の分離入口）--------------
//
// ★ SupportPlane は既定構築できないため、原型から構築する。
// ★ 予約域 [reserve_base, permanent_base) は DFS の別枝で上書き再利用されるため、
//   葉確定時点で参照点の定義 3 平面を値コピーして保持する。
struct CellLeafJob {
  Box box;
  DefinedPoint reference;
  SupportPlane ref_defs[3];
  std::int64_t w_ref[kBoolDim];
  int frag_begin;
  int frag_count;
  int depth;
  int sibling;
  int frontier_support_end;  // 収集時点の pools->support_count（DFS 順平面マージ用）
  bool is_frontier;  // true = フロンティア中間ノード（並列部分木分割の根）、false = 確定葉

  explicit CellLeafJob(const SupportPlane& proto)
      : box(),
        reference(),
        ref_defs{proto, proto, proto},
        w_ref{0, 0},
        frag_begin(0),
        frag_count(0),
        depth(0),
        sibling(0),
        frontier_support_end(0),
        is_frontier(false) {}
};

struct CellTreePlan {
  int total_faces;
  int faces_a;
  int support_count;
  int edge_count;
  int leaf_count;
  int reserve_base;
  int permanent_base;
  int frag_used;
  int bound_used;
};

inline void cell_tree_plan_reset(CellTreePlan* p) {
  if (p == nullptr) return;
  p->total_faces = 0;
  p->faces_a = 0;
  p->support_count = 0;
  p->edge_count = 0;
  p->leaf_count = 0;
  p->reserve_base = 0;
  p->permanent_base = 0;
  p->frag_used = 0;
  p->bound_used = 0;
}

// ---- ⑥ 全体演算（セル木を回して 1 本の出力へ集約する）---------------------------
//
// ★★ 二走査は【同じ初期状態から作り直す】（§1.4b の末尾）。この関数は
//   `boolean_build` からやり直すので、count 走査と fill 走査で同じ木・同じ平面になる。
// ★★ 出力は **追記**しない。走査の開始時に 0 へ戻す（★ CLI の二走査の形に合わせる）。
// ★ 戻り値は出力多角形の数（= out->poly_count）。
namespace detail_cells {

// EMBER §4.5.2 Subdivision Early-Out:
// セル内に片側のメッシュ面片しか存在しないとき、もう一方のメッシュの巻き数はセル全域で
// w_ref の値に固定される（trace_path はセル内 soup の寄与しか足せないため代数的恒等式）。
// 指示関数 indicator(w, op) が残存メッシュ側の巻き数に依存せず定数となるセルは、
// 出力ポリゴンを 1 枚も生まないため分割・葉実行とも完全に省略できる。
inline bool cell_early_discard(BoolOp op, bool has_a, bool has_b,
                               const std::int64_t w_ref[kBoolDim]) {
  if (!has_a && !has_b) return true;
  if (has_a && !has_b) {
    const bool in_b = (w_ref[1] != 0);
    if (op == BoolOp::unite) return in_b;
    if (op == BoolOp::intersect) return !in_b;
    return in_b;  // subtract: A && !B
  }
  if (!has_a && has_b) {
    const bool in_a = (w_ref[0] != 0);
    if (op == BoolOp::unite) return in_a;
    if (op == BoolOp::intersect) return !in_a;
    return !in_a;  // subtract: A && !B
  }
  return false;
}

// 共通 DFS セル分割ループ（全体木・フロンティア木・並列部分木のすべてが同一ロジックを共有する）
inline Fallible<int, CellError> run_cell_loop(
    int faces_a, int total, BoolOp op, BooleanPass pass, bool collect_only, bool enable_early_out,
    int stop_depth, const InputAssumptions& assumptions, const CellLimits& limits,
    const CandidateBudget& budget, const SupportPlane& proto, PlanePools* pools, BooleanWork* work,
    CellWork* cw, int* saved_fbb, CutPlaneRef* saved_fer, int saved_bcap, int* frag_used_io,
    int* bound_used_io, long long* cells_made_io, long long* frags_total_io,
    long long* bounds_total_io, OutputSoup* out, CellLeafJob* leaves, int leaf_capacity,
    int* leaf_count_io, BooleanDiagnostics* bdiag, CellDiagnostics* cdiag, CellFailure* fail) {
  using F = Fallible<int, CellError>;
  const auto at_cell = [fail](int depth, int frags) {
    if (fail != nullptr) { fail->has_cell = true; fail->depth = depth; fail->fragments = frags; }
  };
  int sp = 1;
  int frag_used = *frag_used_io;
  int bound_used = *bound_used_io;
  long long cells_made = *cells_made_io;
  long long frags_total = *frags_total_io;
  long long bounds_total = *bounds_total_io;
  int leaf_count = *leaf_count_io;
  const int kIntMax = std::numeric_limits<int>::max();

  while (sp > 0) {
    const CellFrame frame = cw->frames[--sp];   // ★ 値で持つ（子を作る間、親は生きている）
    // フロンティア停止（並列部分木分割用）: stop_depth に達したセルはそのまま未展開ノードとして記録
    if (collect_only && stop_depth >= 0 && frame.depth >= stop_depth) {
      if (leaf_count >= leaf_capacity) {
        at_cell(frame.depth, frame.frag_count);
        return F::failure(CellError::insufficient_capacity);
      }
      CellLeafJob& job = leaves[leaf_count];
      job.box = frame.box;
      job.reference = frame.reference;
      for (int k = 0; k < 3; ++k) {
        const int idx = frame.reference.def[k];
        if (idx < 0 || idx >= pools->support_count) {
          at_cell(frame.depth, frame.frag_count);
          return F::failure(CellError::invalid_input);
        }
        job.ref_defs[k] = pools->supports[idx];
      }
      for (int k = 0; k < kBoolDim; ++k) job.w_ref[k] = frame.w_ref[k];
      job.frag_begin = frame.frag_begin;
      job.frag_count = frame.frag_count;
      job.depth = frame.depth;
      job.sibling = frame.sibling;
      job.frontier_support_end = pools->support_count;
      job.is_frontier = true;
      ++leaf_count;
      continue;
    }
    if (cdiag != nullptr) {
      cdiag->cells += 1;
      if (frame.depth > cdiag->depth_seen) cdiag->depth_seen = frame.depth;
    }
    const SoupFace* frag = &cw->frag[frame.frag_begin];
    const FaceAabb* fa =
        (cw->frag_aabb != nullptr) ? &cw->frag_aabb[frame.frag_begin] : nullptr;
    const int fcount = frame.frag_count;
    PlaneArrays pl;
    pl.edges = pools->edges;
    pl.supports = pools->supports;

    // --- EMBER §4.5.2 Subdivision Early-Out（常に厳密・追加仮定ゼロ）---
    if (enable_early_out) {
      bool has_a = false;
      bool has_b = false;
      for (int i = 0; i < fcount; ++i) {
        if (frag[i].id < faces_a) has_a = true;
        else has_b = true;
        if (has_a && has_b) break;
      }
      if (cell_early_discard(op, has_a, has_b, frame.w_ref)) {
        if (cdiag != nullptr) cdiag->early_discarded += 1;
        continue;
      }
    }

    // --- 葉にするか分割するか（§2.4 の順序）---
    bool make_leaf = (fcount <= limits.leaf_threshold);   // ★ 停止条件 1（葉閾値 L）
    SplitChoice choice;
    choice.axis = -1; choice.q = 0; choice.separating = false;
    int need_neg_total = 0, need_pos_total = 0, f_neg = 0, f_pos = 0;
    if (!make_leaf) {
      VertexEnumError verr = VertexEnumError::too_few_bounds;
      long long tried = 0;
      const SplitPick pick = select_split(frag, fa, fcount, pl, frame.box, &work->ws, cw, &choice,
                                          &verr, &tried);
      if (cdiag != nullptr) cdiag->candidates_tried += tried;
      if (pick == SplitPick::failed) {
        at_cell(frame.depth, fcount);
        if (fail != nullptr) { fail->has_vertex = true; fail->vertex = verr; }
        return F::failure(CellError::vertex_failed);
      }
      if (pick == SplitPick::no_position) make_leaf = true;
    }

    if (!make_leaf) {
      const int mark = detail_a5g::store_mark(work->ws);
      if (mark != work->ws.store.prefix_count) {
        at_cell(frame.depth, fcount);
        return F::failure(CellError::invalid_input);
      }
      const int qtmp = detail_a5g::push_axis_plane(&work->ws, choice.axis, choice.q, 1);
      if (qtmp < 0) {
        detail_a5g::store_rewind(&work->ws, mark);
        at_cell(frame.depth, fcount);
        return F::failure(CellError::limit_planes);
      }
      SplitWork sw;
      sw.vertices = cw->split_vertices;
      sw.signs = cw->split_signs;
      sw.capacity = cw->split_capacity;
      BoundOut zero;
      zero.kind = nullptr; zero.index = nullptr; zero.capacity = 0;
      bool probe_ok = true;
      for (int i = 0; i < fcount && probe_ok; ++i) {
        if (fa != nullptr && fa[i].bounded) {
          const int bc = frag[i].bounds.count;
          if (fa[i].hi[choice.axis] <= choice.q) {
            if (bc > kIntMax - need_neg_total) { probe_ok = false; break; }
            need_neg_total += bc;
            ++f_neg;
            continue;
          }
          if (fa[i].lo[choice.axis] > choice.q) {
            if (bc > kIntMax - need_pos_total) { probe_ok = false; break; }
            need_pos_total += bc;
            ++f_pos;
            continue;
          }
        }
        SplitInfo info;
        info.valid = false;
        Fallible<int, SplitError> r =
            split_polygon(pools->supports[frag[i].support_index], frag[i].bounds,
                          work->ws.store.planes[qtmp], 0, 0, sw, zero, zero, &info);
        if (!r.ok() && !info.valid) { probe_ok = false; break; }
        if (info.negative_bounds > kIntMax - need_neg_total ||
            info.positive_bounds > kIntMax - need_pos_total) { probe_ok = false; break; }
        need_neg_total += info.negative_bounds;
        need_pos_total += info.positive_bounds;
        if (info.negative_bounds > 0) ++f_neg;
        if (info.positive_bounds > 0) ++f_pos;
      }
      detail_a5g::store_rewind(&work->ws, mark);
      if (!probe_ok) {
        at_cell(frame.depth, fcount);
        return F::failure(CellError::split_failed);
      }
      if (f_neg == fcount && f_pos == fcount) make_leaf = true;
    }

    if (make_leaf) {
      if (fcount > limits.max_leaf_fragments) {
        at_cell(frame.depth, fcount);
        return F::failure(CellError::limit_fragments);
      }
      if (collect_only) {
        if (leaf_count >= leaf_capacity) {
          at_cell(frame.depth, fcount);
          return F::failure(CellError::insufficient_capacity);
        }
        CellLeafJob& job = leaves[leaf_count];
        job.box = frame.box;
        job.reference = frame.reference;
        for (int k = 0; k < 3; ++k) {
          const int idx = frame.reference.def[k];
          if (idx < 0 || idx >= pools->support_count) {
            at_cell(frame.depth, fcount);
            return F::failure(CellError::invalid_input);
          }
          job.ref_defs[k] = pools->supports[idx];
        }
        for (int k = 0; k < kBoolDim; ++k) job.w_ref[k] = frame.w_ref[k];
        job.frag_begin = frame.frag_begin;
        job.frag_count = fcount;
        job.depth = frame.depth;
        job.sibling = frame.sibling;
        job.frontier_support_end = pools->support_count;
        job.is_frontier = false;
        ++leaf_count;
        if (cdiag != nullptr) cdiag->leaves += 1;
        continue;
      }
      if (fcount + 1 > cw->leaf_begin_capacity)
        { at_cell(frame.depth, fcount); return F::failure(CellError::insufficient_capacity); }
      if (fcount > work->face_capacity) { at_cell(frame.depth, fcount); return F::failure(CellError::insufficient_capacity); }
      int at = 0;
      for (int i = 0; i < fcount; ++i) {
        const int off = static_cast<int>(&frag[i].bounds.kind[0] - cw->bkind);
        cw->leaf_begin[i] = off;
        at = off + frag[i].bounds.count;
      }
      cw->leaf_begin[fcount] = at;
      work->face_bound_begin = cw->leaf_begin;
      work->face_edge_ref = cw->bref;
      work->bound_capacity = cw->bound_capacity;
      Soup soup;
      soup.faces = frag;
      soup.count = fcount;
      soup.dim = kBoolDim;
      std::int64_t wref[kBoolDim];
      for (int i = 0; i < kBoolDim; ++i) wref[i] = frame.w_ref[i];
      LocalContext ctx;
      ctx.soup = soup;
      ctx.pl = pl;
      ctx.box = frame.box;
      ctx.reference = frame.reference;
      ctx.w_ref = wref;
      ctx.dim = kBoolDim;
      ctx.face_aabbs = fa;
      BooleanFailure bf;
      boolean_failure_reset(&bf);
      Fallible<int, BooleanError> r =
          cell_execute(ctx, faces_a, static_cast<long long>(total), op, pass, budget, pools, work,
                       out, bdiag, &bf, assumptions);
      work->face_bound_begin = saved_fbb;
      work->face_edge_ref = saved_fer;
      work->bound_capacity = saved_bcap;
      if (!r.ok()) {
        at_cell(frame.depth, fcount);
        if (fail != nullptr) {
          fail->has_bool = true;
          fail->boolean_error = detail_a6::error_of_bool(r);
          fail->boolean_failure = bf;
        }
        return F::failure(CellError::leaf_failed);
      }
      if (cdiag != nullptr) cdiag->leaves += 1;
      continue;
    }

    if (frame.depth + 1 > limits.max_depth) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_depth);
    }
    if (cells_made + 2 > limits.max_cells) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_cells);
    }
    if (sp + 2 > cw->frame_capacity) { at_cell(frame.depth, fcount); return F::failure(CellError::insufficient_capacity); }
    const long long new_frags = static_cast<long long>(f_neg) + f_pos;
    const long long new_bounds = static_cast<long long>(need_neg_total) + need_pos_total;
    if (frags_total + new_frags > limits.max_fragments_total) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_fragments);
    }
    if (bounds_total + new_bounds > limits.max_bounds_total) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_bounds);
    }
    if (frag_used + new_frags > cw->frag_capacity)
      { at_cell(frame.depth, fcount); return F::failure(CellError::insufficient_capacity); }
    if (bound_used + new_bounds > cw->bound_capacity)
      { at_cell(frame.depth, fcount); return F::failure(CellError::insufficient_capacity); }
    if (pools->support_capacity - pools->support_count < 2)
      { at_cell(frame.depth, fcount); return F::failure(CellError::limit_planes); }
    if (cw->permanent_base >= 0 && cw->permanent_slots > 0 &&
        (pools->support_count < cw->permanent_base ||
         cw->permanent_slots - (pools->support_count - cw->permanent_base) < 2))
      { at_cell(frame.depth, fcount); return F::failure(CellError::limit_planes); }

    if (work->ws.store.used != work->ws.store.prefix_count)
      { at_cell(frame.depth, fcount); return F::failure(CellError::invalid_input); }
    const int qneg = detail_a5g::push_axis_plane(&work->ws, choice.axis, choice.q, 1);
    const int qpos = detail_a5g::push_axis_plane(&work->ws, choice.axis, choice.q, -1);
    if (qneg < 0 || qpos < 0) { at_cell(frame.depth, fcount); return F::failure(CellError::limit_planes); }
    work->ws.store.prefix_count = work->ws.store.used;
    pools->support_count = work->ws.store.used;

    const int neg_frag_base = frag_used;
    const int pos_frag_base = frag_used + f_neg;
    const int neg_bound_base = bound_used;
    const int pos_bound_base = bound_used + need_neg_total;
    int nf = 0, pf = 0, nb = neg_bound_base, pb = pos_bound_base;
    SplitWork sw;
    sw.vertices = cw->split_vertices;
    sw.signs = cw->split_signs;
    sw.capacity = cw->split_capacity;
    for (int i = 0; i < fcount; ++i) {
      if (fa != nullptr && fa[i].bounded) {
        const bool only_neg = (fa[i].hi[choice.axis] <= choice.q);
        const bool only_pos = !only_neg && (fa[i].lo[choice.axis] > choice.q);
        if (only_neg || only_pos) {
          const int bc = frag[i].bounds.count;
          const std::ptrdiff_t src_off_d = frag[i].bounds.kind - cw->bkind;
          if (src_off_d < 0 || src_off_d > cw->bound_capacity - bc) {
            at_cell(frame.depth, fcount);
            return F::failure(CellError::split_failed);
          }
          const int src_off = static_cast<int>(src_off_d);
          if (only_neg) {
            if (bc > pos_bound_base - nb || nf >= f_neg) {
              at_cell(frame.depth, fcount);
              return F::failure(CellError::split_failed);
            }
            for (int j = 0; j < bc; ++j) {
              cw->bkind[nb + j] = cw->bkind[src_off + j];
              cw->bindex[nb + j] = cw->bindex[src_off + j];
              cw->bref[nb + j] = cw->bref[src_off + j];
            }
            SoupFace f = frag[i];
            f.bounds.kind = &cw->bkind[nb];
            f.bounds.index = &cw->bindex[nb];
            f.bounds.count = bc;
            cw->frag[neg_frag_base + nf] = f;
            cw->frag_aabb[neg_frag_base + nf] = fa[i];
            ++nf;
            nb += bc;
          } else {
            if (bc > (bound_used + static_cast<int>(new_bounds)) - pb || pf >= f_pos) {
              at_cell(frame.depth, fcount);
              return F::failure(CellError::split_failed);
            }
            for (int j = 0; j < bc; ++j) {
              cw->bkind[pb + j] = cw->bkind[src_off + j];
              cw->bindex[pb + j] = cw->bindex[src_off + j];
              cw->bref[pb + j] = cw->bref[src_off + j];
            }
            SoupFace f = frag[i];
            f.bounds.kind = &cw->bkind[pb];
            f.bounds.index = &cw->bindex[pb];
            f.bounds.count = bc;
            cw->frag[pos_frag_base + pf] = f;
            cw->frag_aabb[pos_frag_base + pf] = fa[i];
            ++pf;
            pb += bc;
          }
          continue;
        }
      }
      SplitInfo info;
      info.valid = false;
      BoundOut on, opv;
      on.kind = &cw->bkind[nb]; on.index = &cw->bindex[nb];
      on.capacity = pos_bound_base - nb;
      opv.kind = &cw->bkind[pb]; opv.index = &cw->bindex[pb];
      opv.capacity = (bound_used + static_cast<int>(new_bounds)) - pb;
      Fallible<int, SplitError> r =
          split_polygon(pools->supports[frag[i].support_index], frag[i].bounds,
                        pools->supports[qneg], qneg, qpos, sw, on, opv, &info);
      if (!r.ok() || !info.valid) {
        at_cell(frame.depth, fcount);
        return F::failure(CellError::split_failed);
      }
      for (int side = 0; side < 2; ++side) {
        const int base = (side == 0) ? nb : pb;
        const int cnt = (side == 0) ? info.negative_bounds : info.positive_bounds;
        const int cut = (side == 0) ? qneg : qpos;
        const int cut_inv = (side == 0) ? qpos : qneg;
        for (int j = 0; j < cnt; ++j) {
          CutPlaneRef ref;
          ref.kind = cw->bkind[base + j];
          ref.index = cw->bindex[base + j];
          ref.index_neg = -1;
          if (ref.kind == BoundKind::support && ref.index == cut) {
            ref.index_neg = cut_inv;
          } else {
            for (int k = 0; k < frag[i].bounds.count; ++k)
              if (frag[i].bounds.kind[k] == ref.kind && frag[i].bounds.index[k] == ref.index) {
                const int off = static_cast<int>(&frag[i].bounds.kind[0] - cw->bkind);
                ref.index_neg = cw->bref[off + k].index_neg;
                break;
              }
          }
          if (ref.index_neg < 0) { at_cell(frame.depth, fcount); return F::failure(CellError::split_failed); }
          cw->bref[base + j] = ref;
        }
      }
      if (info.negative_bounds > 0) {
        SoupFace f = frag[i];
        f.bounds.kind = &cw->bkind[nb];
        f.bounds.index = &cw->bindex[nb];
        f.bounds.count = info.negative_bounds;
        cw->frag[neg_frag_base + nf] = f;
        if (cw->frag_aabb != nullptr) {
          FaceAabb ca = fa[i];
          if (info.positive_bounds > 0) {
            Fallible<int, VertexEnumError> er = enumerate_vertices(
                pools->supports[f.support_index], f.bounds, cw->sel_vertices, cw->sel_capacity);
            if (er.ok() && er.value() > 0) {
              FaceAabb exact_b = point_aabb(cw->sel_vertices[0].point());
              for (int vi = 1; vi < er.value() && exact_b.bounded; ++vi) {
                const FaceAabb pb2 = point_aabb(cw->sel_vertices[vi].point());
                if (!pb2.bounded) exact_b.bounded = false;
                else for (int ax = 0; ax < 3; ++ax) {
                  if (pb2.lo[ax] < exact_b.lo[ax]) exact_b.lo[ax] = pb2.lo[ax];
                  if (pb2.hi[ax] > exact_b.hi[ax]) exact_b.hi[ax] = pb2.hi[ax];
                }
              }
              if (exact_b.bounded) {
                if (ca.bounded) {
                  for (int ax = 0; ax < 3; ++ax) {
                    if (exact_b.lo[ax] > ca.lo[ax]) ca.lo[ax] = exact_b.lo[ax];
                    if (exact_b.hi[ax] < ca.hi[ax]) ca.hi[ax] = exact_b.hi[ax];
                  }
                } else {
                  ca = exact_b;
                }
              }
            }
          }
          if (ca.bounded && choice.q < ca.hi[choice.axis]) ca.hi[choice.axis] = choice.q;
          cw->frag_aabb[neg_frag_base + nf] = ca;
        }
        ++nf;
        nb += info.negative_bounds;
      }
      if (info.positive_bounds > 0) {
        SoupFace f = frag[i];
        f.bounds.kind = &cw->bkind[pb];
        f.bounds.index = &cw->bindex[pb];
        f.bounds.count = info.positive_bounds;
        cw->frag[pos_frag_base + pf] = f;
        if (cw->frag_aabb != nullptr) {
          FaceAabb ca = fa[i];
          if (info.negative_bounds > 0) {
            Fallible<int, VertexEnumError> er = enumerate_vertices(
                pools->supports[f.support_index], f.bounds, cw->sel_vertices, cw->sel_capacity);
            if (er.ok() && er.value() > 0) {
              FaceAabb exact_b = point_aabb(cw->sel_vertices[0].point());
              for (int vi = 1; vi < er.value() && exact_b.bounded; ++vi) {
                const FaceAabb pb2 = point_aabb(cw->sel_vertices[vi].point());
                if (!pb2.bounded) exact_b.bounded = false;
                else for (int ax = 0; ax < 3; ++ax) {
                  if (pb2.lo[ax] < exact_b.lo[ax]) exact_b.lo[ax] = pb2.lo[ax];
                  if (pb2.hi[ax] > exact_b.hi[ax]) exact_b.hi[ax] = pb2.hi[ax];
                }
              }
              if (exact_b.bounded) {
                if (ca.bounded) {
                  for (int ax = 0; ax < 3; ++ax) {
                    if (exact_b.lo[ax] > ca.lo[ax]) ca.lo[ax] = exact_b.lo[ax];
                    if (exact_b.hi[ax] < ca.hi[ax]) ca.hi[ax] = exact_b.hi[ax];
                  }
                } else {
                  ca = exact_b;
                }
              }
            }
          }
          if (ca.bounded && choice.q > ca.lo[choice.axis]) ca.lo[choice.axis] = choice.q;
          cw->frag_aabb[pos_frag_base + pf] = ca;
        }
        ++pf;
        pb += info.positive_bounds;
      }
    }
    if (nf != f_neg || pf != f_pos) { at_cell(frame.depth, fcount); return F::failure(CellError::split_failed); }
    frag_used += static_cast<int>(new_frags);
    bound_used += static_cast<int>(new_bounds);
    frags_total += new_frags;
    bounds_total += new_bounds;
    if (cdiag != nullptr) {
      cdiag->fragments_made += new_frags;
      cdiag->bounds_made += new_bounds;
      cdiag->splits += 1;
      if (choice.separating) cdiag->split_separating += 1;
      else cdiag->split_fallback += 1;
    }
    cells_made += 2;

    CellFrame child[2];
    for (int side = 0; side < 2; ++side) {
      CellFrame& c = child[side];
      c.box = frame.box;
      if (side == 0) { c.box.hi[choice.axis] = choice.q; c.box.face[2 * choice.axis] = qneg; }
      else { c.box.lo[choice.axis] = choice.q; c.box.face[2 * choice.axis + 1] = qpos; }
      c.depth = frame.depth + 1;
      c.sibling = side;
      c.frag_begin = (side == 0) ? neg_frag_base : pos_frag_base;
      c.frag_count = (side == 0) ? nf : pf;
      for (int i = 0; i < kBoolDim; ++i) c.w_ref[i] = 0;
    }
    {
      Soup psoup;
      psoup.faces = frag;
      psoup.count = fcount;
      psoup.dim = kBoolDim;
      std::int64_t pw[kBoolDim];
      for (int i = 0; i < kBoolDim; ++i) pw[i] = frame.w_ref[i];
      LocalContext pctx;
      pctx.soup = psoup;
      pctx.pl = pl;
      pctx.box = frame.box;
      pctx.reference = frame.reference;
      pctx.w_ref = pw;
      pctx.dim = kBoolDim;
      pctx.face_aabbs = fa;
      for (int side = 0; side < 2; ++side) {
        const long long slot_index =
            3LL * (2LL * child[side].depth + child[side].sibling);
        if (slot_index < 0 || slot_index + 3 > cw->reserve_slots) { at_cell(frame.depth, fcount); return F::failure(CellError::invalid_input); }
        const int slot = cw->reserve_base + static_cast<int>(slot_index);
        SupportPlane defs_tmp[3] = {proto, proto, proto};
        ReferenceResult res;
        res.defs = defs_tmp;
        res.w = child[side].w_ref;
        BudgetState bs;
        GenerationDiagnostics gd;
        Fallible<Completion, GenerationError> r =
            update_reference(pctx, child[side].box, budget, &work->ws, &res, &bs, &gd);
        if (!r.ok() || r.value() != Completion::propagated) {
          at_cell(frame.depth, fcount);
          if (fail != nullptr && !r.ok()) {
            fail->has_gen = true;
            fail->gen = detail_a6::gen_error_of_completion(r);
          }
          if (r.ok() && r.value() == Completion::exhausted)
            return F::failure(CellError::reference_exhausted);
          return F::failure(CellError::reference_failed);
        }
        if (work->ws.store.used != work->ws.store.prefix_count)
          { at_cell(frame.depth, fcount); return F::failure(CellError::invalid_input); }
        for (int k = 0; k < 3; ++k) pools->supports[slot + k] = defs_tmp[k];
        if (cw->reserve_dirty != nullptr)
          cw->reserve_dirty[static_cast<int>(slot_index / 3)] = 1;
        child[side].reference.slot = res.point;
        for (int k = 0; k < 3; ++k) child[side].reference.def[k] = slot + k;
      }
    }
    cw->frames[sp++] = child[1];
    cw->frames[sp++] = child[0];
  }
  *frag_used_io = frag_used;
  *bound_used_io = bound_used;
  *cells_made_io = cells_made;
  *frags_total_io = frags_total;
  *bounds_total_io = bounds_total;
  *leaf_count_io = leaf_count;
  return F::success(collect_only ? leaf_count : out->poly_count);
}

inline Fallible<int, CellError> run_cell_tree(
    const MeshInput& a, const MeshInput& b, BoolOp op, BooleanPass pass, bool collect_only,
    bool enable_early_out, const InputAssumptions& assumptions, const CellLimits& limits,
    const CandidateBudget& budget, PlanePools* pools, BooleanWork* work, CellWork* cw,
    OutputSoup* out, CellLeafJob* leaves, int leaf_capacity, CellTreePlan* plan_out,
    BooleanDiagnostics* bdiag, CellDiagnostics* cdiag, CellFailure* fail,
    int stop_depth = -1) {
  using F = Fallible<int, CellError>;
  namespace d = detail_cells;
  cell_diag_reset(cdiag);
  cell_failure_reset(fail);
  boolean_diag_reset(bdiag);
  cell_tree_plan_reset(plan_out);
  if (pools == nullptr || work == nullptr || cw == nullptr)
    return F::failure(CellError::invalid_input);
  if (!collect_only || enable_early_out) {
    if (op != BoolOp::unite && op != BoolOp::intersect && op != BoolOp::subtract)
      return F::failure(CellError::invalid_input);
  }
  if (collect_only) {
    if (leaves == nullptr || plan_out == nullptr || leaf_capacity < 0)
      return F::failure(CellError::invalid_input);
  } else {
    if (out == nullptr) return F::failure(CellError::invalid_input);
    if (pass != BooleanPass::count && pass != BooleanPass::fill)
      return F::failure(CellError::invalid_input);
  }
  if (!cell_limits_valid(limits)) return F::failure(CellError::invalid_input);
  if (cw->frag == nullptr || cw->bkind == nullptr || cw->bindex == nullptr ||
      cw->bref == nullptr || (!collect_only && cw->leaf_begin == nullptr) ||
      cw->frames == nullptr || cw->split_vertices == nullptr || cw->split_signs == nullptr ||
      cw->sel_vertices == nullptr)
    return F::failure(CellError::invalid_input);
  if (!collect_only) {
    out->poly_count = 0;
    out->bound_count = 0;
  }
  // ★★ 葉を呼ぶとき work の 3 項目を差し替えるので、**入口で退避して必ず戻す**。
  //   ★ 戻さないと、次にこの work で boolean_build を呼んだとき
  //     `face_bound_begin` が葉用の短い配列（max_leaf_fragments + 1）のままになり、F+1 要素を書いて壊す。
  // ★ 「どのセルで落ちたか」を失敗の詳細へ書く（★ セルに入った後の失敗は【すべて】これを通す）
  const auto at_cell = [fail](int depth, int frags) {
    if (fail != nullptr) { fail->has_cell = true; fail->depth = depth; fail->fragments = frags; }
  };
  int* const saved_fbb = work->face_bound_begin;
  CutPlaneRef* const saved_fer = work->face_edge_ref;
  const int saved_bcap = work->bound_capacity;

  // ★★ F1（SPEC 版 0.17）: 基本入口契約を満たすときだけ、根の累積上限を boolean_build より前に照合する。
  const bool entry_ok = a.count >= 0 && b.count >= 0 &&
                        (a.count == 0 || a.tris != nullptr) && (b.count == 0 || b.tris != nullptr) &&
                        a.count <= kBoolArithMaxFaces - b.count;
  const int root_frags = entry_ok ? a.count + b.count : -1;   // ★ entry_ok なら 0..kBoolArithMaxFaces。後の整合検査でも使う
  if (entry_ok) {
    if (static_cast<long long>(root_frags) > limits.max_fragments_total) {
      at_cell(0, root_frags);
      return F::failure(CellError::limit_fragments);
    }
    if (3LL * root_frags > limits.max_bounds_total) {
      at_cell(0, root_frags);
      return F::failure(CellError::limit_bounds);
    }
  }

  // --- [1] 大域の準備（第 1 段と同じ boolean_build を使う）---
  Box root_box;
  DefinedPoint root_ref;
  Fallible<int, BooleanError> built = boolean_build(a, b, pools, work, &root_box, &root_ref);
  if (!built.ok()) {
    if (fail != nullptr) {
      fail->has_bool = true;
      fail->boolean_error = detail_a6::error_of_bool(built);
      // ★ 第 1 段（boolean_execute の組立て失敗）と同じく、段は build とする
      fail->boolean_failure.has_stage = true;
      fail->boolean_failure.stage = BooleanStage::build;
    }
    return F::failure(CellError::build_failed);
  }
  const int total = built.value();
  long long root_bounds = 0;
  for (int i = 0; i < total; ++i) root_bounds += work->soup_faces[i].bounds.count;
  // ★ 内部整合（上限の検査ではない）: 事前に数えた根と、組み立てた根が一致すること。
  //   ★ total == 0 の早期成功より前に置き、非空の入力を誤って空とする不整合を隠さない。
  if (total != root_frags || root_bounds != 3LL * total) {
    at_cell(0, total);
    return F::failure(CellError::invalid_input);
  }
  if (total == 0) {
    if (collect_only) {
      plan_out->total_faces = 0;
      plan_out->faces_a = a.count;
      plan_out->support_count = pools->support_count;
      plan_out->edge_count = pools->edge_count;
      plan_out->leaf_count = 0;
      plan_out->reserve_base = 0;
      plan_out->permanent_base = 0;
    }
    return F::success(0);   // ★ 空入力は「成功の空出力」
  }

  // --- 平面プールの配置（§1.4b）---
  const int R0 = pools->support_count;          // ★ 2F + 6
  const long long slots = 6LL * (static_cast<long long>(limits.max_depth) + 1);   // ★ D <= 60
  work->ws.store.planes = pools->supports;
  work->ws.store.prefix_count = R0;
  work->ws.store.used = R0;
  work->ws.store.capacity = pools->support_capacity;
  // ★ 予約域は【全域】を原型で埋める（§1.4b の Q1）。★ store_push は used しか進めない。
  const SupportPlane proto = pools->supports[0];
  for (long long i = 0; i < slots; ++i)
    if (detail_a5g::store_push(&work->ws, proto) < 0) {
      at_cell(0, total);
      return F::failure(CellError::insufficient_capacity);
    }
  const int P0 = R0 + static_cast<int>(slots);
  work->ws.store.prefix_count = P0;
  pools->support_count = P0;
  cw->reserve_base = R0;
  cw->reserve_slots = static_cast<int>(slots);
  cw->permanent_base = P0;

  // --- 根の面片（元三角形そのもの。境界は自分の 3 辺）---
  if (total > cw->frag_capacity) { at_cell(0, total); return F::failure(CellError::insufficient_capacity); }
  if (root_bounds > cw->bound_capacity) { at_cell(0, total); return F::failure(CellError::insufficient_capacity); }
  int frag_used = 0;
  int bound_used = 0;
  for (int i = 0; i < total; ++i) {
    const SoupFace& src = work->soup_faces[i];
    const int begin = bound_used;
    for (int j = 0; j < src.bounds.count; ++j) {
      cw->bkind[bound_used] = src.bounds.kind[j];
      cw->bindex[bound_used] = src.bounds.index[j];
      cw->bref[bound_used] = work->face_edge_ref[work->face_bound_begin[i] + j];
      ++bound_used;
    }
    SoupFace f = src;
    f.bounds.kind = &cw->bkind[begin];
    f.bounds.index = &cw->bindex[begin];
    f.bounds.edges = pools->edges;
    f.bounds.supports = pools->supports;
    f.bounds.count = src.bounds.count;
    cw->frag[frag_used] = f;
    if (cw->frag_aabb != nullptr) {
      const TriangleInput& tri = (i < a.count) ? a.tris[i] : b.tris[i - a.count];
      FaceAabb box_i;
      for (int ax = 0; ax < 3; ++ax) {
        const std::int64_t v0 = tri.v[0][ax];
        const std::int64_t v1 = tri.v[1][ax];
        const std::int64_t v2 = tri.v[2][ax];
        std::int64_t lo = (v0 < v1) ? v0 : v1;
        if (v2 < lo) lo = v2;
        std::int64_t hi = (v0 > v1) ? v0 : v1;
        if (v2 > hi) hi = v2;
        box_i.lo[ax] = lo;
        box_i.hi[ax] = hi;
      }
      box_i.bounded = true;
      cw->frag_aabb[frag_used] = box_i;
    }
    ++frag_used;
  }
  if (cdiag != nullptr) {
    cdiag->fragments_made += total;
    cdiag->bounds_made += bound_used;
  }

  // --- [2] セル木（明示スタック）---
  if (cw->frame_capacity < limits.max_depth + 2) {
    at_cell(0, total);
    return F::failure(CellError::insufficient_capacity);
  }
  int sp = 0;
  {
    CellFrame& r = cw->frames[sp++];
    r.box = root_box;
    r.reference = root_ref;
    for (int i = 0; i < kBoolDim; ++i) r.w_ref[i] = 0;
    r.frag_begin = 0;
    r.frag_count = total;
    r.depth = 0;
    r.sibling = 0;
  }
  long long cells_made = 1;
  int leaf_count = 0;
  long long frags_total = total;
  long long bounds_total = bound_used;

  Fallible<int, CellError> loop_res = run_cell_loop(
      a.count, total, op, pass, collect_only, enable_early_out, stop_depth, assumptions, limits,
      budget, proto, pools, work, cw, saved_fbb, saved_fer, saved_bcap, &frag_used, &bound_used,
      &cells_made, &frags_total, &bounds_total, out, leaves, leaf_capacity, &leaf_count, bdiag,
      cdiag, fail);
  if (!loop_res.ok()) return loop_res;
  if (collect_only) {
    plan_out->total_faces = total;
    plan_out->faces_a = a.count;
    plan_out->support_count = pools->support_count;
    plan_out->edge_count = pools->edge_count;
    plan_out->leaf_count = leaf_count;
    plan_out->reserve_base = cw->reserve_base;
    plan_out->permanent_base = cw->permanent_base;
    plan_out->frag_used = frag_used;
    plan_out->bound_used = bound_used;
    return F::success(leaf_count);
  }
  return F::success(out->poly_count);
}

}  // namespace detail_cells

inline Fallible<int, CellError> whole_execute(const MeshInput& a, const MeshInput& b, BoolOp op,
                                              BooleanPass pass, const CellLimits& limits,
                                              const CandidateBudget& budget, PlanePools* pools,
                                              BooleanWork* work, CellWork* cw, OutputSoup* out,
                                              BooleanDiagnostics* bdiag, CellDiagnostics* cdiag,
                                              CellFailure* fail,
                                              const InputAssumptions& assumptions =
                                                  InputAssumptions()) {
  return detail_cells::run_cell_tree(a, b, op, pass, /*collect_only=*/false,
                                     /*enable_early_out=*/true, assumptions, limits, budget, pools,
                                     work, cw, out, nullptr, 0, nullptr, bdiag, cdiag, fail);
}

// ★ セル木分割と葉ジョブ収集のみを 1 回行う入口（op 付き・EMBER §4.5.2 早期棄却有効）。
//   戻り値は収集した葉数（= plan_out->leaf_count）。
inline Fallible<int, CellError> whole_build_leaves(
    const MeshInput& a, const MeshInput& b, BoolOp op, const CellLimits& limits,
    const CandidateBudget& budget, PlanePools* pools, BooleanWork* work, CellWork* cw,
    CellLeafJob* leaves, int leaf_capacity, CellTreePlan* plan_out, CellDiagnostics* cdiag,
    CellFailure* fail) {
  return detail_cells::run_cell_tree(a, b, op, BooleanPass::count, /*collect_only=*/true,
                                     /*enable_early_out=*/true, InputAssumptions(), limits, budget,
                                     pools, work, cw, nullptr, leaves, leaf_capacity, plan_out,
                                     nullptr, cdiag, fail);
}

// ★ 旧互換入口（op を受け取らないため早期棄却なし）。
inline Fallible<int, CellError> whole_build_leaves(
    const MeshInput& a, const MeshInput& b, const CellLimits& limits, const CandidateBudget& budget,
    PlanePools* pools, BooleanWork* work, CellWork* cw, CellLeafJob* leaves, int leaf_capacity,
    CellTreePlan* plan_out, CellDiagnostics* cdiag, CellFailure* fail) {
  return detail_cells::run_cell_tree(a, b, BoolOp::unite, BooleanPass::count, /*collect_only=*/true,
                                     /*enable_early_out=*/false, InputAssumptions(), limits, budget,
                                     pools, work, cw, nullptr, leaves, leaf_capacity, plan_out,
                                     nullptr, cdiag, fail);
}

// ★ EMBER §4.5.4 並列木分割用: stop_depth までのフロンティア節点・確定葉を DFS 順で収集する。
inline Fallible<int, CellError> whole_build_frontier(
    const MeshInput& a, const MeshInput& b, BoolOp op, int stop_depth, const CellLimits& limits,
    const CandidateBudget& budget, PlanePools* pools, BooleanWork* work, CellWork* cw,
    CellLeafJob* tasks, int task_capacity, CellTreePlan* plan_out, CellDiagnostics* cdiag,
    CellFailure* fail) {
  return detail_cells::run_cell_tree(a, b, op, BooleanPass::count, /*collect_only=*/true,
                                     /*enable_early_out=*/true, InputAssumptions(), limits, budget,
                                     pools, work, cw, nullptr, tasks, task_capacity, plan_out,
                                     nullptr, cdiag, fail, stop_depth);
}

// ★ EMBER §6 反復 CSG（厳密スープ再入力）用:
//   呼出側が事前構築した一般凸多角形スープ（cw->frag[0..total-1]、cw->bkind/bindex/bref[0..root_bounds-1]、
//   pools->supports[0..R0-1]、pools->edges[0..E0-1]、root_box、root_ref）を根として、
//   通常のセル木分割（stop_depth < 0 で全葉収集、stop_depth >= 0 でフロンティア収集）を実行する。
inline Fallible<int, CellError> whole_build_leaves_preloaded(
    int faces_a, int total, int root_bounds, const Box& root_box, const DefinedPoint& root_ref,
    BoolOp op, const CellLimits& limits, const CandidateBudget& budget, PlanePools* pools,
    BooleanWork* work, CellWork* cw, CellLeafJob* leaves, int leaf_capacity,
    CellTreePlan* plan_out, CellDiagnostics* cdiag, CellFailure* fail, int stop_depth = -1) {
  using F = Fallible<int, CellError>;
  cell_diag_reset(cdiag);
  cell_failure_reset(fail);
  cell_tree_plan_reset(plan_out);
  const auto at_cell = [fail](int depth, int frags) {
    if (fail != nullptr) { fail->has_cell = true; fail->depth = depth; fail->fragments = frags; }
  };
  if (pools == nullptr || work == nullptr || cw == nullptr || leaves == nullptr ||
      plan_out == nullptr || leaf_capacity < 0)
    return F::failure(CellError::invalid_input);
  if (op != BoolOp::unite && op != BoolOp::intersect && op != BoolOp::subtract)
    return F::failure(CellError::invalid_input);
  if (!cell_limits_valid(limits)) return F::failure(CellError::invalid_input);
  if (faces_a < 0 || total < faces_a || total > kBoolArithMaxFaces || root_bounds < 0)
    return F::failure(CellError::invalid_input);
  if (pools->supports == nullptr || pools->support_count < 0 ||
      pools->support_count > pools->support_capacity ||
      (pools->edge_count > 0 && pools->edges == nullptr) || pools->edge_count < 0 ||
      pools->edge_count > pools->edge_capacity)
    return F::failure(CellError::invalid_input);
  if (cw->frag == nullptr || cw->bkind == nullptr || cw->bindex == nullptr ||
      cw->bref == nullptr || cw->frames == nullptr || cw->split_vertices == nullptr ||
      cw->split_signs == nullptr || cw->sel_vertices == nullptr ||
      cw->split_capacity < 0 || cw->sel_capacity < 0)
    return F::failure(CellError::invalid_input);
  if (static_cast<long long>(total) > limits.max_fragments_total) {
    at_cell(0, total);
    return F::failure(CellError::limit_fragments);
  }
  if (static_cast<long long>(root_bounds) > limits.max_bounds_total) {
    at_cell(0, total);
    return F::failure(CellError::limit_bounds);
  }
  if (total > cw->frag_capacity || root_bounds > cw->bound_capacity) {
    at_cell(0, total);
    return F::failure(CellError::insufficient_capacity);
  }
  if (total == 0) {
    plan_out->total_faces = 0;
    plan_out->faces_a = faces_a;
    plan_out->support_count = pools->support_count;
    plan_out->edge_count = pools->edge_count;
    plan_out->leaf_count = 0;
    plan_out->reserve_base = 0;
    plan_out->permanent_base = 0;
    return F::success(0);
  }
  const int R0 = pools->support_count;
  if (R0 < 1) return F::failure(CellError::invalid_input);
  for (int c = 0; c < 3; ++c) {
    if (root_box.lo[c] >= root_box.hi[c] || root_box.lo[c] < -kCoordLimitV ||
        root_box.hi[c] > kCoordLimitV)
      return F::failure(CellError::invalid_input);
  }
  for (int k = 0; k < 6; ++k) {
    if (root_box.face[k] < 0 || root_box.face[k] >= R0)
      return F::failure(CellError::invalid_input);
  }
  for (int k = 0; k < 3; ++k) {
    if (root_ref.def[k] < 0 || root_ref.def[k] >= R0)
      return F::failure(CellError::invalid_input);
  }
  for (int i = 0; i < total; ++i) {
    const SoupFace& sf = cw->frag[i];
    if (sf.support_index < 0 || (sf.support_index & 1) != 0 || sf.support_index + 1 >= R0 ||
        sf.dw == nullptr || sf.bounds.count < 3 || sf.bounds.kind == nullptr ||
        sf.bounds.index == nullptr)
      return F::failure(CellError::invalid_input);
    const std::ptrdiff_t k_off = sf.bounds.kind - cw->bkind;
    const std::ptrdiff_t i_off = sf.bounds.index - cw->bindex;
    if (k_off < 0 || k_off != i_off || k_off > root_bounds ||
        sf.bounds.count > root_bounds - static_cast<int>(k_off))
      return F::failure(CellError::invalid_input);
    const int off = static_cast<int>(k_off);
    for (int j = 0; j < sf.bounds.count; ++j) {
      const BoundKind bk = cw->bkind[off + j];
      const int bi = cw->bindex[off + j];
      const CutPlaneRef& r = cw->bref[off + j];
      const int lim = (bk == BoundKind::edge) ? pools->edge_count : R0;
      if (r.kind != bk || r.index != bi || bi < 0 || bi >= lim || r.index_neg < 0 ||
          r.index_neg >= lim)
        return F::failure(CellError::invalid_input);
    }
  }
  const long long slots = 6LL * (static_cast<long long>(limits.max_depth) + 1);
  work->ws.store.planes = pools->supports;
  work->ws.store.prefix_count = R0;
  work->ws.store.used = R0;
  work->ws.store.capacity = pools->support_capacity;
  const SupportPlane proto = pools->supports[0];
  for (long long i = 0; i < slots; ++i) {
    if (detail_a5g::store_push(&work->ws, proto) < 0) {
      at_cell(0, total);
      return F::failure(CellError::insufficient_capacity);
    }
  }
  const int P0 = R0 + static_cast<int>(slots);
  work->ws.store.prefix_count = P0;
  pools->support_count = P0;
  cw->reserve_base = R0;
  cw->reserve_slots = static_cast<int>(slots);
  cw->permanent_base = P0;

  if (cdiag != nullptr) {
    cdiag->fragments_made += total;
    cdiag->bounds_made += root_bounds;
  }
  if (cw->frame_capacity < limits.max_depth + 2) {
    at_cell(0, total);
    return F::failure(CellError::insufficient_capacity);
  }
  {
    CellFrame& r = cw->frames[0];
    r.box = root_box;
    r.reference = root_ref;
    for (int i = 0; i < kBoolDim; ++i) r.w_ref[i] = 0;
    r.frag_begin = 0;
    r.frag_count = total;
    r.depth = 0;
    r.sibling = 0;
  }
  int frag_used = total;
  int bound_used = root_bounds;
  long long cells_made = 1;
  long long frags_total = total;
  long long bounds_total = root_bounds;
  int leaf_count = 0;
  int* const saved_fbb = work->face_bound_begin;
  CutPlaneRef* const saved_fer = work->face_edge_ref;
  const int saved_bcap = work->bound_capacity;

  Fallible<int, CellError> loop_res = detail_cells::run_cell_loop(
      faces_a, total, op, BooleanPass::count, /*collect_only=*/true, /*enable_early_out=*/true,
      stop_depth, InputAssumptions(), limits, budget, proto, pools, work, cw, saved_fbb, saved_fer,
      saved_bcap, &frag_used, &bound_used, &cells_made, &frags_total, &bounds_total, nullptr,
      leaves, leaf_capacity, &leaf_count, nullptr, cdiag, fail);
  if (!loop_res.ok()) return loop_res;

  plan_out->total_faces = total;
  plan_out->faces_a = faces_a;
  plan_out->support_count = pools->support_count;
  plan_out->edge_count = pools->edge_count;
  plan_out->leaf_count = leaf_count;
  plan_out->reserve_base = cw->reserve_base;
  plan_out->permanent_base = cw->permanent_base;
  plan_out->frag_used = frag_used;
  plan_out->bound_used = bound_used;
  return F::success(leaf_count);
}

// ★ EMBER §4.5.4 並列木分割用: 1 つのフロンティア節点（root_job.is_frontier == true）を
//   ワーカー専有の local_pools / local_work / local_cw 上で完全に葉まで分割する（無確保・無スレッド）。
inline Fallible<int, CellError> subtree_build_leaves(
    const CellLeafJob& root_job, const CellTreePlan& plan, BoolOp op, const CellLimits& limits,
    const CandidateBudget& budget, const CellWork& shared_cw, PlanePools* local_pools,
    BooleanWork* local_work, CellWork* local_cw, CellLeafJob* out_leaves, int leaf_capacity,
    CellDiagnostics* cdiag, CellFailure* fail) {
  using F = Fallible<int, CellError>;
  cell_diag_reset(cdiag);
  cell_failure_reset(fail);
  if (local_pools == nullptr || local_work == nullptr || local_cw == nullptr ||
      out_leaves == nullptr || leaf_capacity < 0)
    return F::failure(CellError::invalid_input);
  if (op != BoolOp::unite && op != BoolOp::intersect && op != BoolOp::subtract)
    return F::failure(CellError::invalid_input);
  if (!cell_limits_valid(limits)) return F::failure(CellError::invalid_input);
  if (local_pools->supports == nullptr || local_cw->frag == nullptr || local_cw->bkind == nullptr ||
      local_cw->bindex == nullptr || local_cw->bref == nullptr || local_cw->frames == nullptr ||
      local_cw->split_vertices == nullptr || local_cw->split_signs == nullptr ||
      local_cw->sel_vertices == nullptr)
    return F::failure(CellError::invalid_input);
  if (shared_cw.frag == nullptr || shared_cw.bkind == nullptr || shared_cw.bindex == nullptr ||
      shared_cw.bref == nullptr || shared_cw.frag_capacity < 0 || shared_cw.bound_capacity < 0)
    return F::failure(CellError::invalid_input);
  if (plan.total_faces < 0 || plan.faces_a < 0 || plan.faces_a > plan.total_faces)
    return F::failure(CellError::invalid_input);
  if (plan.edge_count < 0 || plan.edge_count > local_pools->edge_capacity ||
      (plan.edge_count > 0 && local_pools->edges == nullptr))
    return F::failure(CellError::invalid_input);
  const int req_reserve_slots = 6 * (limits.max_depth + 1);
  if (plan.reserve_base < 0 || plan.permanent_base < plan.reserve_base ||
      plan.permanent_base - plan.reserve_base < req_reserve_slots ||
      plan.support_count < plan.permanent_base || plan.support_count > local_pools->support_capacity)
    return F::failure(CellError::invalid_input);
  if (root_job.depth < 0 || root_job.depth > limits.max_depth ||
      (root_job.sibling != 0 && root_job.sibling != 1))
    return F::failure(CellError::invalid_input);
  if (root_job.frag_count < 0 || root_job.frag_begin < 0 ||
      root_job.frag_begin > shared_cw.frag_capacity ||
      root_job.frag_count > shared_cw.frag_capacity - root_job.frag_begin)
    return F::failure(CellError::invalid_input);
  if (local_cw->frame_capacity < limits.max_depth + 2)
    return F::failure(CellError::insufficient_capacity);
  if (root_job.frag_count > local_cw->frag_capacity)
    return F::failure(CellError::insufficient_capacity);

  local_pools->support_count = plan.support_count;
  local_pools->edge_count = plan.edge_count;
  for (int k = 0; k < 3; ++k) {
    const int idx = root_job.reference.def[k];
    if (idx < 0 || idx >= plan.support_count) return F::failure(CellError::invalid_input);
    if (idx >= plan.reserve_base && idx < plan.permanent_base)
      local_pools->supports[idx] = root_job.ref_defs[k];
  }
  local_work->ws.store.planes = local_pools->supports;
  local_work->ws.store.prefix_count = plan.support_count;
  local_work->ws.store.used = plan.support_count;
  local_work->ws.store.capacity = local_pools->support_capacity;
  local_cw->reserve_base = plan.reserve_base;
  local_cw->reserve_slots = 6 * (limits.max_depth + 1);
  local_cw->permanent_base = plan.permanent_base;

  int frag_used = 0;
  int bound_used = 0;
  const SoupFace* src_frags =
      (root_job.frag_count > 0) ? (shared_cw.frag + root_job.frag_begin) : nullptr;
  const FaceAabb* src_aabbs =
      (shared_cw.frag_aabb != nullptr && root_job.frag_count > 0)
          ? (shared_cw.frag_aabb + root_job.frag_begin)
          : nullptr;
  for (int i = 0; i < root_job.frag_count; ++i) {
    if (src_frags[i].bounds.kind == nullptr) return F::failure(CellError::invalid_input);
    const int bc = src_frags[i].bounds.count;
    if (bc < 0) return F::failure(CellError::invalid_input);
    if (bc > local_cw->bound_capacity - bound_used)
      return F::failure(CellError::insufficient_capacity);
    const std::ptrdiff_t diff = src_frags[i].bounds.kind - shared_cw.bkind;
    if (diff < 0 || diff > shared_cw.bound_capacity - bc)
      return F::failure(CellError::invalid_input);
    const int src_off = static_cast<int>(diff);
    const int dst_off = bound_used;
    for (int j = 0; j < bc; ++j) {
      local_cw->bkind[bound_used] = shared_cw.bkind[src_off + j];
      local_cw->bindex[bound_used] = shared_cw.bindex[src_off + j];
      local_cw->bref[bound_used] = shared_cw.bref[src_off + j];
      ++bound_used;
    }
    SoupFace f = src_frags[i];
    f.bounds.kind = &local_cw->bkind[dst_off];
    f.bounds.index = &local_cw->bindex[dst_off];
    f.bounds.edges = local_pools->edges;
    f.bounds.supports = local_pools->supports;
    local_cw->frag[frag_used] = f;
    if (local_cw->frag_aabb != nullptr) {
      local_cw->frag_aabb[frag_used] =
          (src_aabbs != nullptr) ? src_aabbs[i] : aabb_unbounded();
    }
    ++frag_used;
  }

  CellFrame& rf = local_cw->frames[0];
  rf.box = root_job.box;
  rf.reference = root_job.reference;
  for (int k = 0; k < kBoolDim; ++k) rf.w_ref[k] = root_job.w_ref[k];
  rf.frag_begin = 0;
  rf.frag_count = root_job.frag_count;
  rf.depth = root_job.depth;
  rf.sibling = root_job.sibling;

  long long cells_made = 1;
  long long frags_total = root_job.frag_count;
  long long bounds_total = bound_used;
  int leaf_count = 0;
  const SupportPlane proto = local_pools->supports[0];
  return detail_cells::run_cell_loop(
      plan.faces_a, plan.total_faces, op, BooleanPass::count, /*collect_only=*/true,
      /*enable_early_out=*/true, /*stop_depth=*/-1, InputAssumptions(), limits, budget, proto,
      local_pools, local_work, local_cw, nullptr, nullptr, 0, &frag_used, &bound_used, &cells_made,
      &frags_total, &bounds_total, nullptr, out_leaves, leaf_capacity, &leaf_count, nullptr, cdiag,
      fail);
}

// ★ 収集済みの 1 葉を実行する入口（無確保・無スレッド）。
//   shared_cw（frag/bkind/bindex/bref）と local_pools->edges は読取専用。
//   local_pools->supports・local_work・local_faces・local_leaf_begin・leaf_out は呼出側（ワーカー）専有。
inline Fallible<int, BooleanError> execute_leaf_job(
    const CellLeafJob& job, const CellTreePlan& plan, BoolOp op, BooleanPass pass,
    const CandidateBudget& budget, const CellWork& shared_cw, PlanePools* local_pools,
    BooleanWork* local_work, SoupFace* local_faces, int local_faces_cap, int* local_leaf_begin,
    int local_leaf_begin_cap, OutputSoup* leaf_out, BooleanDiagnostics* bdiag,
    BooleanFailure* bfail, const InputAssumptions& assumptions = InputAssumptions()) {
  using F = Fallible<int, BooleanError>;
  const auto entry_fail = [&](BooleanError e) {
    if (bfail != nullptr) { bfail->has_stage = true; bfail->stage = BooleanStage::build; }
    return F::failure(e);
  };
  if (local_pools == nullptr || local_work == nullptr || local_faces == nullptr ||
      local_leaf_begin == nullptr || leaf_out == nullptr)
    return entry_fail(BooleanError::invalid_input);
  if (local_pools->supports == nullptr || (plan.edge_count > 0 && local_pools->edges == nullptr))
    return entry_fail(BooleanError::invalid_input);
  if (shared_cw.frag == nullptr || shared_cw.bkind == nullptr || shared_cw.bindex == nullptr ||
      shared_cw.bref == nullptr)
    return entry_fail(BooleanError::invalid_input);
  if (shared_cw.frag_capacity < 0 || shared_cw.bound_capacity < 0 ||
      local_faces_cap < 0 || local_leaf_begin_cap < 1)
    return entry_fail(BooleanError::invalid_input);
  if (plan.total_faces < 0 || plan.faces_a < 0 || plan.faces_a > plan.total_faces)
    return entry_fail(BooleanError::invalid_input);
  if (plan.support_count < 0 || plan.support_count > local_pools->support_capacity)
    return entry_fail(BooleanError::invalid_input);
  if (plan.edge_count < 0 || plan.edge_count > local_pools->edge_capacity)
    return entry_fail(BooleanError::invalid_input);
  if (job.frag_count < 0 || job.frag_begin < 0 || job.frag_begin > shared_cw.frag_capacity ||
      job.frag_count > shared_cw.frag_capacity - job.frag_begin)
    return entry_fail(BooleanError::invalid_input);
  if (job.frag_count > local_faces_cap || job.frag_count >= local_leaf_begin_cap ||
      job.frag_count > local_work->face_capacity)
    return entry_fail(BooleanError::insufficient_capacity);

  local_pools->support_count = plan.support_count;
  local_pools->edge_count = plan.edge_count;
  // ★ 予約域の参照定義 3 平面をワーカー専有サポート配列へ復元する
  for (int k = 0; k < 3; ++k) {
    const int idx = job.reference.def[k];
    if (idx < 0 || idx >= plan.support_count) return entry_fail(BooleanError::invalid_input);
    if (idx >= plan.reserve_base && idx < plan.permanent_base)
      local_pools->supports[idx] = job.ref_defs[k];
  }

  // ★ 面片をワーカーローカルへ写し、supports / edges ポインタを local_pools へ揃える
  const SoupFace* src_frag =
      (job.frag_count > 0) ? (shared_cw.frag + job.frag_begin) : nullptr;
  int at = 0;
  for (int i = 0; i < job.frag_count; ++i) {
    if (src_frag[i].bounds.kind == nullptr) return entry_fail(BooleanError::invalid_input);
    const std::ptrdiff_t diff = src_frag[i].bounds.kind - shared_cw.bkind;
    if (diff < 0 || diff > shared_cw.bound_capacity || src_frag[i].bounds.count < 0 ||
        src_frag[i].bounds.count > shared_cw.bound_capacity - static_cast<int>(diff))
      return entry_fail(BooleanError::invalid_input);
    const int off = static_cast<int>(diff);
    local_leaf_begin[i] = off;
    at = off + src_frag[i].bounds.count;
    local_faces[i] = src_frag[i];
    local_faces[i].bounds.supports = local_pools->supports;
    local_faces[i].bounds.edges = local_pools->edges;
  }
  local_leaf_begin[job.frag_count] = at;

  local_work->ws.store.planes = local_pools->supports;
  local_work->ws.store.prefix_count = plan.support_count;
  local_work->ws.store.used = plan.support_count;
  local_work->ws.store.capacity = local_pools->support_capacity;

  int* const saved_fbb = local_work->face_bound_begin;
  CutPlaneRef* const saved_fer = local_work->face_edge_ref;
  const int saved_bcap = local_work->bound_capacity;
  local_work->face_bound_begin = local_leaf_begin;
  local_work->face_edge_ref = shared_cw.bref;
  local_work->bound_capacity = shared_cw.bound_capacity;

  PlaneArrays pl;
  pl.edges = local_pools->edges;
  pl.supports = local_pools->supports;
  Soup soup;
  soup.faces = local_faces;
  soup.count = job.frag_count;
  soup.dim = kBoolDim;
  std::int64_t wref[kBoolDim];
  for (int i = 0; i < kBoolDim; ++i) wref[i] = job.w_ref[i];
  LocalContext ctx;
  ctx.soup = soup;
  ctx.pl = pl;
  ctx.box = job.box;
  ctx.reference = job.reference;
  ctx.w_ref = wref;
  ctx.dim = kBoolDim;
  ctx.face_aabbs = (shared_cw.frag_aabb != nullptr && job.frag_count > 0)
                       ? (shared_cw.frag_aabb + job.frag_begin)
                       : nullptr;

  Fallible<int, BooleanError> r =
      cell_execute(ctx, plan.faces_a, static_cast<long long>(plan.total_faces), op, pass, budget,
                   local_pools, local_work, leaf_out, bdiag, bfail, assumptions);

  local_work->face_bound_begin = saved_fbb;
  local_work->face_edge_ref = saved_fer;
  local_work->bound_capacity = saved_bcap;
  return r;
}

}  // namespace ember

#endif  // EMBER_CELLS_HPP
