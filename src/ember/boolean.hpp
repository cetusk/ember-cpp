#ifndef EMBER_BOOLEAN_HPP
#define EMBER_BOOLEAN_HPP

// ---- A6: 最小 Boolean 統合（SPEC 版0.13・作業案版6）----------------------------
//
// ★ これは「EMBER の再現」ではなく、A0〜A5 をつないで端から端まで 1 度通す最小の形である。
//   空間分割・fast-path・early-out・並列化は入れない。論文の性能特性は何も主張しない。
//
// 範囲（V5-C の採用値）:
//   - 入力は 2 個の向き付き PWN 整数三角形スープ。総面数 F <= 32、座標 ±(V-1)。
//     ★ PWN 検証器は新設しない（呼出側の前提）。
//   - 空入力を許す。F = 0 なら AABB も m の計算にも入らず、三演算とも【成功の空出力】。
//   - 全体 AABB を各軸ちょうど 1 広げ、参照点は lo 側の角。参照 WNV = (0,0)。
//   - 元面 ID は A の入力順、続いて B の入力順の全体通番。自己面は挿入対象から除く。
//   - 通常の WNTV（各メッシュの +e）。内部は非零で判定する（負の巻き数も許す）。
//
// 記憶域はすべて呼出側所有。動的確保・例外・グローバル状態を持たない。
//
// ★ 二走査（V5-A）: 第 1 走査は BSP 構築・分類・選別を【実施して】数えるだけで、
//   出力は 1 つも書かない。呼出側が数えた分を確保し、同じ入力・元面 ID・走査順・予算・
//   seed・平面定義と規定初期状態で第 2 走査をする。第 2 走査は各書込みの前に残容量を検査する。
//   両走査の件数が一致し、全工程が成功したときだけ公開する。
//   ★ 件数の不一致は「二走査の整合性違反」として失敗であり、原因は未確定とする。
//   ★ 件数の一致は内容の一致の証明ではない。増量も第 3 走査もしない。
//
// ★ 出力の寿命（V5-A）: 出力は、境界の kind/index の列と、それが参照する support 領域・
//   edge 領域が【生存し、不変で、再配置されていない】期間だけ有効である。
//   出力領域やプールを次の呼出しで上書きする場合、前の結果は失効する。arena の寿命とは切り離す。

#include <cstdint>
#include <limits>

#include "ember/bsp.hpp"
#include "ember/generate.hpp"

namespace ember {

// 演算。★ 指示関数は各成分の非零で決める（EMBER §3.4 / HANDOVER §2.4）。
enum class BoolOp : unsigned char { unite, intersect, subtract };

// 走査の種別（★ 失敗してからの再試行ではない。V5-A）
enum class BooleanPass : unsigned char { count, fill };

enum class BooleanError : unsigned char {
  invalid_input,          // 契約違反（面数超過・座標範囲外・退化三角形・容量指定の矛盾）
  insufficient_capacity,  // 呼出側の領域が足りない
  arrangement_failed,     // A4 が失敗した
  classification_failed,  // A5 が失敗した
  exhausted_leaf,         // A5 が exhausted を返した（★ A5 の契約では通常完了。A6 の方針で失敗）
  scan_mismatch           // ★ 二走査の件数が一致しない（原因は未確定。非決定性の証拠とはしない）
};

// ★ 失敗の段階と、A0〜A5 の【元の原因】を保持する（R5）。
//   既存の失敗型は拡張しない。A6 の出口で写さずに持ち帰るための入れ物である。
enum class BooleanStage : unsigned char { build, arrangement, classification, output, finalize };
struct BooleanFailure {
  bool has_stage;
  BooleanStage stage;
  bool has_bsp;
  BspError bsp;
  bool has_gen;
  GenerationError gen;
};
inline void boolean_failure_reset(BooleanFailure* f) {
  if (f == nullptr) return;
  f->has_stage = false;
  f->stage = BooleanStage::build;
  f->has_bsp = false;
  f->bsp = BspError::invalid_input;
  f->has_gen = false;
  f->gen = GenerationError::invalid_input;
}

// 二走査の件数
struct BooleanCounts {
  int poly_count;
  int bound_count;
};

// 入力（量子化済みの整数三角形）
struct TriangleInput {
  std::int64_t v[3][3];  // 3 頂点 × (x, y, z)
};
struct MeshInput {
  const TriangleInput* tris;
  int count;
};

// ---- 平面プール（呼出側所有・不変前置）----------------------------------------
//
// ★ support 類だけを PlaneStore の不変前置へ置き、edge 類は別の不変配列へ置く（V5-A）。
struct PlanePools {
  SupportPlane* supports;  // >= 2F + 6（面の S と -S、箱の 6 面）
  int support_capacity;    // ★ A5 の補助枠も含む総容量（前置 + 160 以上を推奨）
  int support_count;       // 書いた枚数 ＝ 不変前置の長さ
  EdgePlane* edges;        // >= 6F（辺とその反転）
  int edge_capacity;
  int edge_count;
};

// ---- 出力（呼出側所有）--------------------------------------------------------
struct OutputPolygon {
  int support_index;  // PlanePools::supports への索引（反転して出す面は -S の索引）
  int bounds_begin;   // OutputSoup の境界列の先頭
  int bounds_count;
};
struct OutputSoup {
  OutputPolygon* polys;
  int poly_capacity;
  int poly_count;
  BoundKind* bound_kind;
  int* bound_index;
  int bound_capacity;
  int bound_count;
};

// ---- 診断（★ 走査別に集計する。二走査を一走査として報告しない）------------------
struct BooleanDiagnostics {
  std::int64_t faces;             // 処理した面
  std::int64_t leaves;            // 走査した葉
  std::int64_t leaves_valid;      // valid 旗が立っていた葉
  std::int64_t published;         // published が真だった葉
  std::int64_t kept;              // (out,in) でそのまま出力
  std::int64_t flipped;           // (in,out) で反転して出力
  std::int64_t dropped;           // 同値で捨てた
  std::int64_t coplanar_area;     // CutDim::area を返した回数（共平面の重なり）
  std::int64_t contact_point;     // CutDim::point を返した回数（C2 一点接触。同一メッシュ内も含む）
  std::int64_t contact_point_cross;  // ★ そのうち【異なるメッシュの面対】だけ（R6）
  std::int64_t flipped_split;     // ★ 反転して出した葉のうち【分割された葉】（R6）
  std::int64_t leaf_splits;       // BspArena::branch_counts[4] の合計
  std::int64_t invalid_excluded;  // A5 診断 invalid_excluded の葉ごとの合計
};
inline void boolean_diag_reset(BooleanDiagnostics* d) {
  if (d == nullptr) return;
  d->faces = 0; d->leaves = 0; d->leaves_valid = 0; d->published = 0;
  d->kept = 0; d->flipped = 0; d->dropped = 0;
  d->coplanar_area = 0; d->contact_point = 0; d->contact_point_cross = 0;
  d->flipped_split = 0; d->leaf_splits = 0; d->invalid_excluded = 0;
}

// ---- 公開配列の前提（★ 呼出側契約。任意の不正ポインタの救済はしない）------------
//
//   - すべての配列は【構築済みの実体】を指し、記載の容量ぶん有効であること。
//   - 非 null であること。ただし例外がある：
//       * 計数走査（BooleanPass::count / boolean_count）は出力配列へ書かないので、
//         OutputSoup の配列は null でよい。★ そのときは容量も 0 を置くこと
//         （製品は容量を 0 へ読み替えない。boolean_count は自前の probe に 0 を置いている）。
//       * MeshInput::tris は count == 0 のとき null でよい。
//       * diag / fail は null でよい（記録しないだけ）。
//   - 入力・作業域・出力・平面プールは【互いに重ならない】こと。ただし
//     Workspace::store.planes は PlanePools::supports と【同一でなければならない】。
//     これは重なりの例外であって、読み取り専用という意味ではない：
//       * [0, prefix_count)  … soup の支持平面。A5 は読むだけ（変更禁止）。
//       * [prefix_count, capacity) … ★ A5 の補助枠。store_push が【ここへ書く】。
//         support_capacity は前置ぶんに加えてこの補助枠を含む大きさが要る。
//   - 参照を取得した後に再配置しないこと（A4 の BspArena・A5 の Workspace と同じ）。
//   - 列挙子は有効値のみ。無効な BoolOp / BooleanPass は入口で invalid_input にする。
//   - ★ 第 2 段（U2）で増えた前提: BooleanWork::face_bound_begin は
//     【F + 1 要素】で、bound_capacity は face_kind / face_index / face_edge_ref の要素数。
//     ★ これらの配列が【非 nullptr であること】は boolean_build では検査しない
//       （face_kind などと同じ流儀で、呼出側の保証に残す）。
//       ★ cell_execute の側は入口で検査する（契約 (13)）。検査する側と残す側を分ける。
//     ★ boolean_build は【入力が空でも】末尾の番兵 face_bound_begin[0] を書く。
//     すなわち「空入力なら作業域の配列を 1 つも触らない」という旧来の性質は【無くなった】。

// ---- 入力仮定（EMBER §4.5.1 の明示オプトイン。既定はすべて false = 一般 PWN 契約）----
//   nsi_a / nsi_b: 各メッシュに自己交差・共面重複がない（単一メッシュ葉の対 BSP を省略可）
//   nnc_a / nnc_b: 上に加え、入れ子成分がなく一貫した向きを持つ閉多様体（単一メッシュ葉の分類を 1 面片に集約可）
//   ★ nnc_* は対応する nsi_* も true のときだけ有効になる。
struct InputAssumptions {
  bool nsi_a = false;
  bool nnc_a = false;
  bool nsi_b = false;
  bool nnc_b = false;
};

// ---- 作業域（呼出側所有）------------------------------------------------------
struct BooleanWork {
  BspArena arena;   // ★ branch_counts は面ごとに 0 へ戻す（bsp_init は初期化しない）
  Workspace ws;     // ★ ws.store.planes は PlanePools::supports と同一でなければならない
  // 面ごとの不変データ。★ 第 2 段（U2）で【面あたり 3 本の固定】をやめ、可変長にした。
  //   面 i の境界は [face_bound_begin[i], face_bound_begin[i+1]) を占める。
  //   ★ boolean_build は 3 本ずつ詰めるので、face_bound_begin[i] == 3i になる（旧と同じ配置）。
  BoundKind* face_kind;        // >= 境界の総数
  int* face_index;             // >= 境界の総数
  CutPlaneRef* face_edge_ref;  // >= 境界の総数。★ 境界ごとの【実際の反転索引】を持つ
  int* face_bound_begin;       // >= F + 1。前置和（★ 第 2 段で追加）
                               // ★ 入力が空（F = 0）でも [0] に番兵を書く
  int bound_capacity;          // 上の 3 配列の要素数（★ 第 2 段で追加）
  PolygonBounds* face_bounds;  // >= F
  SoupFace* soup_faces;        // >= F
  std::int64_t* face_dw;       // >= 2F
  int face_capacity;           // F の上限（>= 実際の F）
  // 葉の借用ビュー（★ アリーナと重ならない別実体へ複製する）
  BoundKind* leaf_kind;
  int* leaf_index;
  int leaf_capacity;
};

// 採用値（V5-C: 旧第 1 段・CLI 限定版の上限定数。コアの算術上限は下の kBoolArithMaxFaces）
constexpr int kBoolMaxFaces = 32;
// ★ コアの算術上限: 6 * total + 6 が int に収まる最大面数（supports=2F+6, bounds=3F, edges=6F の溢れ防止）
constexpr int kBoolArithMaxFaces = (std::numeric_limits<int>::max() - 6) / 6;
constexpr int kBoolDim = 2;

namespace detail_a6 {

// 指示関数（★ 非零で判定する。負の巻き数も内部である）
inline bool indicator(const std::int64_t* w, BoolOp op) {
  const bool a = (w[0] != 0);
  const bool b = (w[1] != 0);
  if (op == BoolOp::unite) return a || b;
  if (op == BoolOp::intersect) return a && b;
  return a && !b;  // subtract: A から B を引く
}

// 軸に平行な平面を 1 枚作る（sign*(X_axis - value) <= 0）。
inline Fallible<SupportPlane, PlaneEntryError> make_axis_plane(int axis, std::int64_t value,
                                                               int sign) {
  using F = Fallible<SupportPlane, PlaneEntryError>;
  BoundedInt<2> n[3];  // 既定構築は零
  BoundedInt<2> one;
  if (!BoundedInt<2>::try_from_i64(sign, one)) return F::failure(PlaneEntryError::out_of_range);
  n[axis] = one;
  BoundedInt<28> d;
  if (!BoundedInt<28>::try_from_i64(-static_cast<std::int64_t>(sign) * value, d))
    return F::failure(PlaneEntryError::out_of_range);
  return Entry::make_plane(n[0], n[1], n[2], d);
}

inline bool push_support(PlanePools* p, const SupportPlane& s, int* out_index) {
  if (p->support_count >= p->support_capacity) return false;
  p->supports[p->support_count] = s;
  *out_index = p->support_count;
  p->support_count += 1;
  return true;
}
inline bool push_edge(PlanePools* p, const EdgePlane& e, int* out_index) {
  if (p->edge_count >= p->edge_capacity) return false;
  p->edges[p->edge_count] = e;
  *out_index = p->edge_count;
  p->edge_count += 1;
  return true;
}

// 失敗理由の写し（★ Fallible は error() を公開しないので、総当たりで対応付ける）
inline BspError bsp_error_of_cut(const Fallible<CutDim, BspError>& r) {
  if (r.has_error(BspError::invalid_input)) return BspError::invalid_input;
  if (r.has_error(BspError::node_capacity)) return BspError::node_capacity;
  if (r.has_error(BspError::bound_capacity)) return BspError::bound_capacity;
  if (r.has_error(BspError::work_capacity)) return BspError::work_capacity;
  if (r.has_error(BspError::depth_limit)) return BspError::depth_limit;
  return BspError::no_unique_intersection;
}
inline GenerationError gen_error_of_completion(const Fallible<Completion, GenerationError>& r) {
  if (r.has_error(GenerationError::invalid_input)) return GenerationError::invalid_input;
  if (r.has_error(GenerationError::insufficient_capacity))
    return GenerationError::insufficient_capacity;
  if (r.has_error(GenerationError::winding_overflow)) return GenerationError::winding_overflow;
  if (r.has_error(GenerationError::internal_inconsistency))
    return GenerationError::internal_inconsistency;
  return GenerationError::unsupported_fp_environment;
}

template <class T>
inline BooleanError error_of_bool(const Fallible<T, BooleanError>& r) {
  if (r.has_error(BooleanError::invalid_input)) return BooleanError::invalid_input;
  if (r.has_error(BooleanError::insufficient_capacity)) return BooleanError::insufficient_capacity;
  if (r.has_error(BooleanError::arrangement_failed)) return BooleanError::arrangement_failed;
  if (r.has_error(BooleanError::classification_failed))
    return BooleanError::classification_failed;
  if (r.has_error(BooleanError::exhausted_leaf)) return BooleanError::exhausted_leaf;
  return BooleanError::scan_mismatch;
}

}  // namespace detail_a6

// ---- M1・M2: 平面プールと面・箱・参照点を組む ----------------------------------
//
// ★ 呼出しのたびに同じ順序で同じものを作る（第 2 走査が第 1 走査と同じ平面定義を使うため）。
inline Fallible<int, BooleanError> boolean_build(const MeshInput& a, const MeshInput& b,
                                                 PlanePools* pools, BooleanWork* work,
                                                 Box* out_box, DefinedPoint* out_ref) {
  using F = Fallible<int, BooleanError>;
  namespace d6 = detail_a6;
  if (pools == nullptr || work == nullptr || out_box == nullptr || out_ref == nullptr)
    return F::failure(BooleanError::invalid_input);
  if (a.count < 0 || b.count < 0) return F::failure(BooleanError::invalid_input);
  if (a.count > 0 && a.tris == nullptr) return F::failure(BooleanError::invalid_input);
  if (b.count > 0 && b.tris == nullptr) return F::failure(BooleanError::invalid_input);
  const int fa = a.count;
  const int fb = b.count;
  if (fa > kBoolArithMaxFaces - fb) return F::failure(BooleanError::invalid_input);  // ★ 加算・6F 溢れを検査
  const int total = fa + fb;
  if (total > kBoolArithMaxFaces) return F::failure(BooleanError::invalid_input);
  if (total > work->face_capacity) return F::failure(BooleanError::insufficient_capacity);
  // ★ U2: 面あたり 3 本ぶんの境界と、前置和の番兵 1 つが要る（6F <= INT_MAX-6 より 3*total も溢れない）
  if (3 * total > work->bound_capacity) return F::failure(BooleanError::insufficient_capacity);

  pools->support_count = 0;
  pools->edge_count = 0;

  // 座標の上限（★ 箱を 1 広げるので ±(V-1) に収める）
  const std::int64_t limit = kCoordLimitV - 1;
  std::int64_t lo[3] = {0, 0, 0};
  std::int64_t hi[3] = {0, 0, 0};
  bool any = false;

  for (int f = 0; f < total; ++f) {
    const TriangleInput& t = (f < fa) ? a.tris[f] : b.tris[f - fa];
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 3; ++c)
        if (t.v[k][c] > limit || t.v[k][c] < -limit) return F::failure(BooleanError::invalid_input);
    Fallible<QuantizedPoint, PointEntryError> q0 =
        Entry::make_point(t.v[0][0], t.v[0][1], t.v[0][2]);
    Fallible<QuantizedPoint, PointEntryError> q1 =
        Entry::make_point(t.v[1][0], t.v[1][1], t.v[1][2]);
    Fallible<QuantizedPoint, PointEntryError> q2 =
        Entry::make_point(t.v[2][0], t.v[2][1], t.v[2][2]);
    if (!q0.ok() || !q1.ok() || !q2.ok()) return F::failure(BooleanError::invalid_input);
    for (int k = 0; k < 3; ++k) {
      for (int c = 0; c < 3; ++c) {
        if (!any || t.v[k][c] < lo[c]) lo[c] = t.v[k][c];
        if (!any || t.v[k][c] > hi[c]) hi[c] = t.v[k][c];
      }
      any = true;
    }
    Fallible<TrianglePlanes, PlaneFromPointsError> tp =
        triangle_planes_from_points(q0.value(), q1.value(), q2.value());
    if (!tp.ok()) return F::failure(BooleanError::invalid_input);  // ★ 退化三角形はここで出る

    int si = -1, sni = -1;
    if (!d6::push_support(pools, tp.value().support(), &si))
      return F::failure(BooleanError::insufficient_capacity);
    if (!d6::push_support(pools, negate_plane(tp.value().support()), &sni))
      return F::failure(BooleanError::insufficient_capacity);
    if (si != 2 * f || sni != 2 * f + 1) return F::failure(BooleanError::invalid_input);

    for (int e = 0; e < 3; ++e) {
      const EdgePlane& ep = tp.value().edge(e);
      int ei = -1, eni = -1;
      if (!d6::push_edge(pools, ep, &ei)) return F::failure(BooleanError::insufficient_capacity);
      if (!d6::push_edge(pools, negate_plane(ep), &eni))
        return F::failure(BooleanError::insufficient_capacity);
      work->face_kind[3 * f + e] = BoundKind::edge;
      work->face_index[3 * f + e] = ei;
      work->face_edge_ref[3 * f + e].kind = BoundKind::edge;
      work->face_edge_ref[3 * f + e].index = ei;
      work->face_edge_ref[3 * f + e].index_neg = eni;
    }
    work->face_bound_begin[f] = 3 * f;  // ★ U2: 三角形なので 3 本ずつ（旧と同じ配置）
    work->face_bounds[f].kind = &work->face_kind[3 * f];
    work->face_bounds[f].index = &work->face_index[3 * f];
    work->face_bounds[f].edges = pools->edges;
    work->face_bounds[f].supports = pools->supports;
    work->face_bounds[f].count = 3;

    // 通常の WNTV: メッシュ A の面は +e0、B の面は +e1（★ 面ごとに符号を変えない）
    work->face_dw[2 * f + 0] = (f < fa) ? 1 : 0;
    work->face_dw[2 * f + 1] = (f < fa) ? 0 : 1;

    work->soup_faces[f].bounds = work->face_bounds[f];
    work->soup_faces[f].support_index = 2 * f;
    work->soup_faces[f].dw = &work->face_dw[2 * f];
    work->soup_faces[f].id = static_cast<long long>(f);  // ★ A の入力順 → B の入力順の通番
  }

  work->face_bound_begin[total] = 3 * total;  // ★ U2: 末尾の番兵

  if (!any) {  // F = 0（空入力）。★ AABB も m の計算にも入らない
    out_box->lo[0] = out_box->lo[1] = out_box->lo[2] = 0;
    out_box->hi[0] = out_box->hi[1] = out_box->hi[2] = 0;
    for (int i = 0; i < 6; ++i) out_box->face[i] = -1;
    return F::success(0);
  }

  // ★ 各軸ちょうど 1 広げる（参照点を入力面の上に載せないため）
  for (int c = 0; c < 3; ++c) {
    lo[c] -= 1;
    hi[c] += 1;
    out_box->lo[c] = lo[c];
    out_box->hi[c] = hi[c];
  }
  for (int axis = 0; axis < 3; ++axis) {
    Fallible<SupportPlane, PlaneEntryError> ph = d6::make_axis_plane(axis, hi[axis], 1);
    Fallible<SupportPlane, PlaneEntryError> pl2 = d6::make_axis_plane(axis, lo[axis], -1);
    if (!ph.ok() || !pl2.ok()) return F::failure(BooleanError::invalid_input);
    int ih = -1, il = -1;
    if (!d6::push_support(pools, ph.value(), &ih) || !d6::push_support(pools, pl2.value(), &il))
      return F::failure(BooleanError::insufficient_capacity);
    out_box->face[2 * axis] = ih;
    out_box->face[2 * axis + 1] = il;
  }

  // ★ 参照点は lo 側の角（x>=lo, y>=lo, z>=lo の交点）
  Fallible<HomogeneousPoint, IntersectError> rp = intersect_3_planes(
      pools->supports[out_box->face[1]], pools->supports[out_box->face[3]],
      pools->supports[out_box->face[5]]);
  if (!rp.ok()) return F::failure(BooleanError::invalid_input);
  out_ref->slot.assign(rp.value());
  out_ref->def[0] = out_box->face[1];
  out_ref->def[1] = out_box->face[3];
  out_ref->def[2] = out_box->face[5];
  return F::success(total);
}

// ---- 一般の葉（＝ 1 セル）の入口（★ 第 2 段 U1）----------------------------------
//
// M3〜M5（arrangement・分類・選別・出力）を、1 セルぶん実行する。
//
// 戻り値: 【この呼出しの後の】out->poly_count（＝ 追記後の累計）。
//   ★ 「この呼出しが足した数」ではない。★ count 走査と fill 走査で同じ値になること。
//
// ★★ 入口契約（呼出側が守ること）:
//  (1) ctx.soup の各面は【一般の凸多角形】でよい。境界は support と edge の混在でよい。
//      ★ bounds.kind / bounds.index は非 nullptr で、count 本ぶん有効であること。
//      ★ bounds.count >= 3（多角形なので）。★ 入口で検査する。
//  (2) ctx.soup.faces[i].support_index は【偶数】で、その反転は support_index + 1 にあること。
//      ★ boolean_build の配置（2i / 2i+1）と同じ。★ 入口で検査する。
//  (3) work->face_bound_begin[i+1] - work->face_bound_begin[i] == ctx.soup.faces[i].bounds.count。
//      その範囲の work->face_edge_ref[] は、面 i の境界 j に対応する
//      【実際の平面索引と、その反転の索引】を持つこと。★ 常に index+1 とは限らない。
//  (4) ctx.w_ref は【非零でよい】。ctx.dim == kBoolDim（＝ 2。★ 二入力に限る）。
//      ★ 可変次元を受けることを「多入力 Boolean 対応」と読み替えない。
//  (5) faces_a は【大域の A の面数】、faces_total は【大域の総面数】。
//      0 <= faces_a <= faces_total であること。
//      faces[i].id < faces_a なら A 由来。0 <= faces[i].id < faces_total であること。
//      ★ セルの面片数（ctx.soup.count）とは【別の量】である（分割で増減する）。
//  (6) out は【追記】する。走査の開始時に poly_count / bound_count を 0 にするのは呼出側。
//      ★ この関数は 0 に戻さない（セルをまたいで積むため）。
//  (7) diag は【走査別】に集計する（count 走査と fill 走査を混ぜない）。★ 呼出側が分ける。
//  (8) pools / work / ctx が指す平面は、出力を使い終わるまで生きていること（再確保しない）。
//  (9) faces[i].id は【この soup の中で相異なる】こと。
//      ★ bsp.hpp:50-53 の契約で、bsp.hpp:596 の t_id > other_id が共平面の対称性を破る。
//      重複すると両方向で偽になり、共平面の面片が【二重出力】になる（失敗せずに壊れる）。
// (10) work->ws.store の planes / prefix_count / used / capacity は呼出側が設定すること。
//      planes == ctx.pl.supports、0 <= prefix_count <= used <= capacity。
//      ★ prefix_count は葉ごとの巻戻し先である（cell_execute が used をそこへ戻す）。
//      ★★【固定前置の契約（★ 今回はここを可変にしない）】
//        prefix_count == pools->support_count、かつ store.capacity <= pools->support_capacity。
//        ★ 前者が崩れると、巻戻しの先が不変前置の外になり、
//          【入力の支持平面が補助平面に上書きされる】（失敗せずに幾何が壊れる）。
//        ★ 後者が崩れると、同じ配列なのに store 側だけが過大な容量を主張でき、
//          store_push が配列の外へ書く。
//        ★ したがって、索引に使うすべての支持平面（面の支持とその反転・境界の支持・
//          箱の 6 面・参照点の定義 3 枚）は【prefix_count 未満】でなければならない。
// (11) ctx.pl.supports == pools->supports、ctx.pl.edges == pools->edges であること。
// (12) 作業域の大きさ: ctx.soup.count <= work->face_capacity、
//      work->face_bound_begin は【ctx.soup.count + 1 要素】、
//      work->face_edge_ref / face_kind / face_index は work->bound_capacity 要素。
//      ★ これは【このセルの面片数】に対する要求であって、大域の F ではない（契約 (5) と別）。
// (13) pools / work / out / ctx.soup.faces / ctx.w_ref / work->face_bound_begin /
//      work->face_edge_ref は非 nullptr。op / pass は有効な列挙子。
//      ★ work->leaf_kind / leaf_index / face_bounds / soup_faces / arena の各配列と、
//        fill 走査での out->polys / bound_kind / bound_index も非 nullptr であること。
//        ★ これらは【入口では検査しない】（容量だけを見る。呼出側の保証に残す）。
//      ★ ただし ctx.soup.count == 0 は先に成功で返すので、そこでは配列を見ない。
//      ★ 支持索引・辺索引の有効長は pools->support_count / pools->edge_count である。
// (14) diag / fail を走査の開始時に戻すのは【呼出側】である（★ この関数は戻さない）。
//      ★ 契約違反で返すときも fail->stage は build（＝ 材料の不備）にする。
//      ★ 誤りの種別は、作業域の大きさ (12) が insufficient_capacity、他は invalid_input。
//      ★ 新しい段の列挙子は今回の範囲外なので足さない。
// (15) pools の件数は 0 <= count <= capacity であること。★ 索引の算術より【先に】見る。
//      ★ 負の件数は負添字へ、過大な件数は配列外へ進む。
// (16) 追記の開始状態: out->poly_count >= 0、out->bound_count >= 0、
//      out->poly_capacity >= 0、out->bound_capacity >= 0。
//      ★ fill 走査ではさらに poly_count <= poly_capacity、bound_count <= bound_capacity。
//      ★ count 走査は容量 0 でも数えるので、fill の上限関係を count へ強制しない。
//
// ★★ この関数は【空間分割をしない】。セル木・分割の選択は呼出側が持つ（★ まだ実装していない）。
inline Fallible<int, BooleanError> cell_execute(const LocalContext& ctx, int faces_a,
                                                long long faces_total, BoolOp op,
                                                BooleanPass pass, const CandidateBudget& budget,
                                                PlanePools* pools, BooleanWork* work,
                                                OutputSoup* out, BooleanDiagnostics* diag,
                                                BooleanFailure* fail,
                                                const InputAssumptions& assumptions =
                                                    InputAssumptions()) {
  using F = Fallible<int, BooleanError>;
  namespace d6 = detail_a6;
  // ★ 契約 (14): 入口契約の違反は【build 段の材料の不備】として報告する。
  //   ★ 直呼びでは直前に boolean_failure_reset されないので、ここで必ず立てる。
  const auto entry_fail = [&](BooleanError e) {
    if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::build; }
    return F::failure(e);
  };
  if (pools == nullptr || work == nullptr || out == nullptr)
    return entry_fail(BooleanError::invalid_input);
  if (op != BoolOp::unite && op != BoolOp::intersect && op != BoolOp::subtract)
    return entry_fail(BooleanError::invalid_input);
  if (pass != BooleanPass::count && pass != BooleanPass::fill)
    return entry_fail(BooleanError::invalid_input);
  if (ctx.dim != kBoolDim) return entry_fail(BooleanError::invalid_input);  // ★ 二入力に限る
  if (ctx.w_ref == nullptr) return entry_fail(BooleanError::invalid_input);  // ★ 契約 (13)
  // ★ 契約 (15): プールの件数を【索引の算術より先に】見る。
  if (pools->support_count < 0 || pools->support_capacity < 0 ||
      pools->support_count > pools->support_capacity)
    return entry_fail(BooleanError::invalid_input);
  if (pools->edge_count < 0 || pools->edge_capacity < 0 ||
      pools->edge_count > pools->edge_capacity)
    return entry_fail(BooleanError::invalid_input);
  // ★ 契約 (16): 追記の開始状態。★ 空セルの早期 return より【前】に見る。
  //   ★ 負の poly_count は書込みで負添字へ、負の bound_count は上限検査の符号付き溢れへ進む。
  if (out->poly_count < 0 || out->bound_count < 0 || out->poly_capacity < 0 ||
      out->bound_capacity < 0)
    return entry_fail(BooleanError::invalid_input);
  if (pass == BooleanPass::fill &&
      (out->poly_count > out->poly_capacity || out->bound_count > out->bound_capacity))
    return entry_fail(BooleanError::invalid_input);
  const int total = ctx.soup.count;
  if (total < 0 || (total > 0 && ctx.soup.faces == nullptr))
    return entry_fail(BooleanError::invalid_input);
  // ★ faces_a / faces_total は【大域】の量。セルの面片数 total とは別（契約 (5)）。
  if (faces_a < 0 || faces_total < faces_a) return entry_fail(BooleanError::invalid_input);
  // ★ 空セルでも【累計】を返す（契約の戻り値。0 を返すとセルをまたいだ集計が壊れる）
  if (total == 0) return F::success(out->poly_count);
  if (total > work->face_capacity) return entry_fail(BooleanError::insufficient_capacity);
  if (work->face_bound_begin == nullptr || work->face_edge_ref == nullptr)
    return entry_fail(BooleanError::invalid_input);
  // ★ 入口契約 (2)(3)(5) を検査する。★ 索引の意味が違うと、失敗せずに幾何が壊れる。
  for (int i = 0; i < total; ++i) {
    const SoupFace& f = ctx.soup.faces[i];
    if (f.support_index < 0 || (f.support_index % 2) != 0)
      return entry_fail(BooleanError::invalid_input);
    if (f.support_index >= pools->support_count - 1)  // ★ +1 を作らずに見る（溢れない）
      return entry_fail(BooleanError::invalid_input);
    if (f.bounds.count < 3) return entry_fail(BooleanError::invalid_input);
    if (f.id < 0 || f.id >= faces_total) return entry_fail(BooleanError::invalid_input);
    const int b0 = work->face_bound_begin[i];
    const int b1 = work->face_bound_begin[i + 1];
    if (b0 < 0 || b1 < b0 || b1 > work->bound_capacity)
      return entry_fail(BooleanError::invalid_input);
    if (b1 - b0 != f.bounds.count) return entry_fail(BooleanError::invalid_input);
    // ★ 契約 (1): 境界の列そのもの
    if (f.bounds.kind == nullptr || f.bounds.index == nullptr)
      return entry_fail(BooleanError::invalid_input);
    // ★ 契約 (3): 反転参照列が【その面の境界と同じ平面】を指していること。
    //   ★ 本数だけ合っていても、中身がずれていれば失敗せずに幾何が壊れる。
    //   ★ 支持の索引は【不変前置の中】でなければならない（＝ 巻戻し後も有効）。
    for (int j = 0; j < f.bounds.count; ++j) {
      const CutPlaneRef& r = work->face_edge_ref[b0 + j];
      if (r.kind != f.bounds.kind[j] || r.index != f.bounds.index[j])
        return entry_fail(BooleanError::invalid_input);
      const int lim = (r.kind == BoundKind::edge) ? pools->edge_count : pools->support_count;
      if (r.index < 0 || r.index >= lim) return entry_fail(BooleanError::invalid_input);
      if (r.index_neg < 0 || r.index_neg >= lim) return entry_fail(BooleanError::invalid_input);
    }
  }
  // ★ 契約 (9): 元面 ID の【一意性】。
  //   ★ 費用は O(total^2)。total は直前の検査で work->face_capacity 以下に抑えてある。
  //   ★ 32 という上限は【旧 CLI（boolean_build）の門】であって、この入口にはない。
  //     呼出側が大きな face_capacity を渡せば、その二乗ぶん掛かる。
  //     ★ 一般化の段で、並べ替えや走査済み集合に置き換えることを検討する（未着手）。
  for (int i = 0; i < total; ++i)
    for (int j = i + 1; j < total; ++j)
      if (ctx.soup.faces[i].id == ctx.soup.faces[j].id)
        return entry_fail(BooleanError::invalid_input);
  // ★ 契約 (11): 平面配列が同一であること（索引の意味が同じであることの前提）
  if (ctx.pl.supports != pools->supports || ctx.pl.edges != pools->edges)
    return entry_fail(BooleanError::invalid_input);
  // ★ 契約 (10): 平面ストア。★ 奥（generate.hpp の context_sane）でも見るが、入口で落とす。
  if (work->ws.store.planes != ctx.pl.supports) return entry_fail(BooleanError::invalid_input);
  if (work->ws.store.prefix_count < 0 || work->ws.store.used < work->ws.store.prefix_count ||
      work->ws.store.used > work->ws.store.capacity)
    return entry_fail(BooleanError::invalid_input);
  // ★ 固定前置の契約（契約 (10)）。★ 巻戻し先とプールの不変前置を一致させる。
  if (work->ws.store.prefix_count != pools->support_count)
    return entry_fail(BooleanError::invalid_input);
  if (work->ws.store.capacity > pools->support_capacity)
    return entry_fail(BooleanError::invalid_input);
  // ★ 箱の 6 面と参照点の定義 3 枚も【不変前置の中】にあること（巻戻し後も有効であること）。
  for (int i = 0; i < 6; ++i)
    if (ctx.box.face[i] < 0 || ctx.box.face[i] >= pools->support_count)
      return entry_fail(BooleanError::invalid_input);
  for (int i = 0; i < 3; ++i)
    if (ctx.reference.def[i] < 0 || ctx.reference.def[i] >= pools->support_count)
      return entry_fail(BooleanError::invalid_input);

  // ★ 単一メッシュ葉の判定（EMBER §4.5.1 NSI/NNC オプトイン用）
  bool all_a = true;
  bool all_b = true;
  for (int i = 0; i < total; ++i) {
    if (ctx.soup.faces[i].id < faces_a) all_b = false;
    else all_a = false;
    if (!all_a && !all_b) break;
  }
  const bool use_nsi = (all_a && assumptions.nsi_a) || (all_b && assumptions.nsi_b);
  const bool use_nnc = use_nsi && ((all_a && assumptions.nnc_a) || (all_b && assumptions.nnc_b));

  // ★ 保守的純整数 AABB（EMBER §4.5.5。動的確保なし、偽離隔ゼロ保証）。
  //   use_nnc の単一メッシュ葉は 1 回しか分類しないため不要。
  //   total <= 128 は頂点ベースのタイトなスタック AABB、total > 128 はセル木由来の保守 AABB を利用する。
  constexpr int kAabbStackMax = 128;
  FaceAabb aabbs[kAabbStackMax];
  const FaceAabb* face_aabbs = (use_nnc || total > kAabbStackMax) ? ctx.face_aabbs : nullptr;
  if (face_aabbs == nullptr && !use_nnc && total <= kAabbStackMax) {
    for (int i = 0; i < total; ++i) {
      const SoupFace& fi = ctx.soup.faces[i];
      if (work->ws.vertices != nullptr && work->ws.vertex_capacity >= fi.bounds.count) {
        PolygonBounds fb = fi.bounds;
        fb.edges = ctx.pl.edges;
        fb.supports = ctx.pl.supports;
        Fallible<int, VertexEnumError> ev =
            enumerate_vertices(ctx.pl.supports[fi.support_index], fb, work->ws.vertices,
                               work->ws.vertex_capacity);
        if (ev.ok() && ev.value() >= 3) {
          FaceAabb bx = point_aabb(work->ws.vertices[0].point());
          for (int vi = 1; vi < ev.value(); ++vi)
            bx = aabb_union(bx, point_aabb(work->ws.vertices[vi].point()));
          aabbs[i] = bx;
        } else {
          aabbs[i] = aabb_unbounded();
        }
      } else {
        aabbs[i] = aabb_unbounded();
      }
    }
    face_aabbs = aabbs;
  }
  LocalContext ctx_local = ctx;
  ctx_local.face_aabbs = face_aabbs;

  if (use_nsi) {
    bool nnc_published = false;
    std::int64_t nnc_wf[kBoolDim] = {0, 0};
    std::int64_t nnc_wb[kBoolDim] = {0, 0};
    for (int t = 0; t < total; ++t) {
      const PolygonBounds& fb = ctx.soup.faces[t].bounds;
      if (diag != nullptr) {
        diag->faces += 1;
        diag->leaves += 1;
        diag->leaves_valid += 1;
      }
      if (fb.count > work->leaf_capacity) {
        if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::arrangement; }
        return F::failure(BooleanError::insufficient_capacity);
      }

      LeafOutcome outcome;
      outcome.published = false;
      std::int64_t wf[kBoolDim] = {0, 0};
      std::int64_t wb[kBoolDim] = {0, 0};
      if (!use_nnc || t == 0) {
        for (int i = 0; i < fb.count; ++i) {
          work->leaf_kind[i] = fb.kind[i];
          work->leaf_index[i] = fb.index[i];
        }
        PolygonBounds lb;
        lb.kind = work->leaf_kind;
        lb.index = work->leaf_index;
        lb.edges = ctx.pl.edges;
        lb.supports = ctx.pl.supports;
        lb.count = fb.count;

        GenerationDiagnostics gd;
        work->ws.store.used = work->ws.store.prefix_count;
        Fallible<Completion, GenerationError> r =
            classify_leaf(ctx_local, budget, ctx.soup.faces[t].support_index, lb, true, &work->ws,
                          &outcome, wf, wb, nullptr, nullptr, &gd);
        if (!r.ok()) {
          if (fail != nullptr) {
            fail->has_stage = true;
            fail->stage = BooleanStage::classification;
            fail->has_gen = true;
            fail->gen = d6::gen_error_of_completion(r);
          }
          return F::failure(BooleanError::classification_failed);
        }
        if (r.value() == Completion::exhausted) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::classification; }
          return F::failure(BooleanError::exhausted_leaf);
        }
        if (diag != nullptr) diag->invalid_excluded += gd.invalid_excluded;
        if (use_nnc) {
          nnc_published = outcome.published;
          for (int k = 0; k < kBoolDim; ++k) {
            nnc_wf[k] = wf[k];
            nnc_wb[k] = wb[k];
          }
        }
      } else {
        outcome.published = nnc_published;
        for (int k = 0; k < kBoolDim; ++k) {
          wf[k] = nnc_wf[k];
          wb[k] = nnc_wb[k];
        }
      }
      if (!outcome.published) continue;
      if (diag != nullptr) diag->published += 1;

      const bool in_f = d6::indicator(wf, op);
      const bool in_b = d6::indicator(wb, op);
      if (in_f == in_b) {
        if (diag != nullptr) diag->dropped += 1;
        continue;
      }
      const bool flip = in_f;
      if (diag != nullptr) {
        if (flip) diag->flipped += 1;
        else diag->kept += 1;
      }

      if (pass == BooleanPass::fill) {
        if (out->poly_count >= out->poly_capacity) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
          return F::failure(BooleanError::insufficient_capacity);
        }
        if (fb.count > out->bound_capacity - out->bound_count) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
          return F::failure(BooleanError::insufficient_capacity);
        }
        OutputPolygon& p = out->polys[out->poly_count];
        p.support_index = flip ? (ctx.soup.faces[t].support_index + 1)
                               : ctx.soup.faces[t].support_index;
        p.bounds_begin = out->bound_count;
        p.bounds_count = fb.count;
        for (int i = 0; i < fb.count; ++i) {
          const int src = flip ? (fb.count - 1 - i) : i;
          out->bound_kind[out->bound_count + i] = fb.kind[src];
          out->bound_index[out->bound_count + i] = fb.index[src];
        }
        out->bound_count += fb.count;
        out->poly_count += 1;
      } else {
        const int kIntMax = std::numeric_limits<int>::max();
        if (out->poly_count == kIntMax || fb.count > kIntMax - out->bound_count) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
          return F::failure(BooleanError::insufficient_capacity);
        }
        out->poly_count += 1;
        out->bound_count += fb.count;
      }
    }
    return F::success(out->poly_count);
  }

  for (int t = 0; t < total; ++t) {
    // ★ bsp_init は branch_counts を初期化しない（bsp.hpp:38）。面ごとに戻す。
    for (int i = 0; i < 5; ++i) work->arena.branch_counts[i] = 0;
    Fallible<int, BspError> bi = bsp_init(&work->arena, ctx.soup.faces[t].bounds);
    if (!bi.ok()) {
      if (fail != nullptr) {
        fail->has_stage = true;
        fail->stage = BooleanStage::arrangement;
        fail->has_bsp = true;
        fail->bsp = error_of(bi);
      }
      return F::failure(BooleanError::arrangement_failed);
    }

    // 面 t の頂点を o ループの外で 1 回だけ列挙して work->ws.vertices にキャッシュする
    // （work->ws.vertices は work->arena.work_vertices と別実体で、classify_leaf まで未使用）
    bool has_t_verts = false;
    if (work->ws.vertices != nullptr && work->ws.vertex_capacity >= ctx.soup.faces[t].bounds.count) {
      PolygonBounds tb = ctx.soup.faces[t].bounds;
      tb.edges = ctx.pl.edges;
      tb.supports = ctx.pl.supports;
      Fallible<int, VertexEnumError> tev =
          enumerate_vertices(ctx.pl.supports[ctx.soup.faces[t].support_index], tb,
                             work->ws.vertices, work->ws.vertex_capacity);
      if (tev.ok()) has_t_verts = true;
    }

    for (int o = 0; o < total; ++o) {
      if (o == t) continue;  // ★ 自己面は挿入対象から除く
      if (face_aabbs != nullptr && aabb_disjoint(face_aabbs[t], face_aabbs[o])) continue;  // ★ 厳密保守 AABB 離隔
      CutPlaneRef osup;
      osup.kind = BoundKind::support;
      osup.index = ctx.soup.faces[o].support_index;          // ★ U3: 並び順ではなく大域索引
      osup.index_neg = ctx.soup.faces[o].support_index + 1;  // ★ 入口契約 (2)
      Fallible<CutDim, BspError> ins =
          has_t_verts
              ? bsp_insert_other_auto_preenum(
                    &work->arena, ctx.pl.supports[ctx.soup.faces[t].support_index], ctx.pl,
                    ctx.soup.faces[t].bounds, work->ws.vertices, ctx.soup.faces[o].bounds, osup,
                    &work->face_edge_ref[work->face_bound_begin[o]],
                    ctx.soup.faces[t].id, ctx.soup.faces[o].id)
              : bsp_insert_other_auto(
                    &work->arena, ctx.pl.supports[ctx.soup.faces[t].support_index], ctx.pl,
                    ctx.soup.faces[t].bounds, ctx.soup.faces[o].bounds, osup,
                    &work->face_edge_ref[work->face_bound_begin[o]],
                    ctx.soup.faces[t].id, ctx.soup.faces[o].id);
      if (!ins.ok()) {
        if (fail != nullptr) {
          fail->has_stage = true;
          fail->stage = BooleanStage::arrangement;
          fail->has_bsp = true;
          fail->bsp = d6::bsp_error_of_cut(ins);  // ★ 元の原因を保持する
        }
        return F::failure(BooleanError::arrangement_failed);
      }
      if (diag != nullptr) {
        if (ins.value() == CutDim::area) diag->coplanar_area += 1;
        if (ins.value() == CutDim::point) {
          diag->contact_point += 1;
          // ★ 異なるメッシュの面対だけを別に数える（同一メッシュ内の接触は証拠にならない）
          // ★ U3: メッシュ所属は【元面の属性】で見る（局所添字と a.count を使わない）
          if ((ctx.soup.faces[t].id < faces_a) != (ctx.soup.faces[o].id < faces_a))
            diag->contact_point_cross += 1;
        }
      }
    }
    if (diag != nullptr) {
      diag->faces += 1;
      diag->leaf_splits += work->arena.branch_counts[4];
    }

    for (int n = 0; n < work->arena.node_count; ++n) {
      const BspNode& node = work->arena.nodes[n];
      if (node.left >= 0) continue;  // 内側ノード
      if (node.bounds_count < 3) continue;
      if (diag != nullptr) diag->leaves += 1;
      if (node.bounds_count > work->leaf_capacity) {
        if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::arrangement; }
        return F::failure(BooleanError::insufficient_capacity);
      }
      // ★ アリーナと重ならない別実体へ複製する
      for (int i = 0; i < node.bounds_count; ++i) {
        work->leaf_kind[i] = work->arena.bound_kind[node.bounds_begin + i];
        work->leaf_index[i] = work->arena.bound_index[node.bounds_begin + i];
      }
      PolygonBounds lb;
      lb.kind = work->leaf_kind;
      lb.index = work->leaf_index;
      lb.edges = ctx.pl.edges;
      lb.supports = ctx.pl.supports;
      lb.count = node.bounds_count;
      if (node.valid && diag != nullptr) diag->leaves_valid += 1;

      GenerationDiagnostics gd;
      LeafOutcome outcome;
      std::int64_t wf[kBoolDim] = {0, 0};
      std::int64_t wb[kBoolDim] = {0, 0};
      work->ws.store.used = work->ws.store.prefix_count;  // ★ 巻戻し先は呼出開始時 used
      Fallible<Completion, GenerationError> r =
          classify_leaf(ctx_local, budget, ctx.soup.faces[t].support_index, lb, node.valid,
                        &work->ws, &outcome, wf, wb, nullptr, nullptr, &gd);
      if (!r.ok()) {
        if (fail != nullptr) {
          fail->has_stage = true;
          fail->stage = BooleanStage::classification;
          fail->has_gen = true;
          fail->gen = d6::gen_error_of_completion(r);  // ★ 元の原因を保持する
        }
        return F::failure(BooleanError::classification_failed);
      }
      if (r.value() == Completion::exhausted) {
        if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::classification; }
        return F::failure(BooleanError::exhausted_leaf);  // ★ A6 の方針で失敗
      }
      if (diag != nullptr) diag->invalid_excluded += gd.invalid_excluded;  // ★ 葉ごとに加算
      // ★ 完了状態だけで WNV を読まない（無効葉は classified・published=false で戻る）
      if (!outcome.published) continue;
      if (diag != nullptr) diag->published += 1;

      const bool in_f = d6::indicator(wf, op);
      const bool in_b = d6::indicator(wb, op);
      if (in_f == in_b) {
        if (diag != nullptr) diag->dropped += 1;
        continue;
      }
      const bool flip = in_f;  // (in, out) なら反転して出す
      if (diag != nullptr) {
        if (flip) {
          diag->flipped += 1;
          // ★ 数えるのは【元の面片の境界に無い support 境界を持つ、反転出力の葉】である。
          //   ★★ U3: 「非共平面の相手に切られた葉」とは【言わない】。
          //     共平面の相手でも境界の挿入で support 境界は増え得る（bsp.hpp:546）ので、
          //     この計数条件は「非共平面に切られた」より【広い】。
          //   ★★ 「support 境界があれば切られた」とも【断定しない】。
          //     一般の葉では、面片が最初から support 境界を持ち得るためである。
          //     そこで「その面【自身の境界に無い】support 境界」があるかを見る。
          //     ★ 旧入口（boolean_build 由来）では面の境界は edge だけなので、
          //       どの support 境界も「自身に無い」ことになり、【旧と同じ意味】になる。
          bool split = false;
          const PolygonBounds& own = ctx.soup.faces[t].bounds;
          for (int i = 0; i < node.bounds_count && !split; ++i) {
            if (work->leaf_kind[i] != BoundKind::support) continue;
            bool is_own = false;
            for (int j = 0; j < own.count && !is_own; ++j)
              if (own.kind[j] == BoundKind::support && own.index[j] == work->leaf_index[i])
                is_own = true;
            if (!is_own) split = true;
          }
          if (split) diag->flipped_split += 1;
        } else {
          diag->kept += 1;
        }
      }

      if (pass == BooleanPass::fill) {
        // ★ 書込みの前に残容量を検査する
        if (out->poly_count >= out->poly_capacity) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
          return F::failure(BooleanError::insufficient_capacity);
        }
        if (node.bounds_count > out->bound_capacity - out->bound_count) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
          return F::failure(BooleanError::insufficient_capacity);
        }
        OutputPolygon& p = out->polys[out->poly_count];
        // ★ U3: 向きは支持索引の偶奇で決まる（入口契約 (2) より、反転は +1）
        p.support_index = flip ? (ctx.soup.faces[t].support_index + 1)
                               : ctx.soup.faces[t].support_index;
        p.bounds_begin = out->bound_count;
        p.bounds_count = node.bounds_count;
        for (int i = 0; i < node.bounds_count; ++i) {
          // ★ 反転では巡回順も反転する（境界の半空間は維持する）
          const int src = flip ? (node.bounds_count - 1 - i) : i;
          out->bound_kind[out->bound_count + i] = work->leaf_kind[src];
          out->bound_index[out->bound_count + i] = work->leaf_index[src];
        }
        out->bound_count += node.bounds_count;
        out->poly_count += 1;
      } else {
        // ★ 追記入口なので、計数走査の加算にも上限検査を置く（設計 §2.2）。
        //   ★ 第 1 段（単一セル・F <= 32）では溢れないが、セルをまたいで積むと別問題になる。
        const int kIntMax = std::numeric_limits<int>::max();
        if (out->poly_count == kIntMax || node.bounds_count > kIntMax - out->bound_count) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
          return F::failure(BooleanError::insufficient_capacity);
        }
        out->poly_count += 1;
        out->bound_count += node.bounds_count;
      }
    }
  }
  return F::success(out->poly_count);
}

inline Fallible<int, BooleanError> boolean_execute(const MeshInput& a, const MeshInput& b,
                                                   BoolOp op, BooleanPass pass,
                                                   const CandidateBudget& budget,
                                                   PlanePools* pools, BooleanWork* work,
                                                   OutputSoup* out, BooleanDiagnostics* diag,
                                                   BooleanFailure* fail,
                                                   const InputAssumptions& assumptions =
                                                       InputAssumptions()) {
  using F = Fallible<int, BooleanError>;
  namespace d6 = detail_a6;
  boolean_diag_reset(diag);
  boolean_failure_reset(fail);
  // ★ 有効な列挙子だけを受ける（既定の枝へ落として黙って別の演算にしない）
  if (op != BoolOp::unite && op != BoolOp::intersect && op != BoolOp::subtract)
    return F::failure(BooleanError::invalid_input);
  if (pass != BooleanPass::count && pass != BooleanPass::fill)
    return F::failure(BooleanError::invalid_input);
  if (out == nullptr) return F::failure(BooleanError::invalid_input);
  out->poly_count = 0;
  out->bound_count = 0;

  Box box;
  DefinedPoint ref;
  Fallible<int, BooleanError> built = boolean_build(a, b, pools, work, &box, &ref);
  if (!built.ok()) {
    if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::build; }
    return F::failure(d6::error_of_bool(built));
  }
  const int total = built.value();
  if (total == 0) return F::success(0);  // ★ 空入力は「成功の空出力」

  // 平面ストア（★ ws.store.planes は pools->supports と同一）
  work->ws.store.planes = pools->supports;
  work->ws.store.prefix_count = pools->support_count;
  work->ws.store.used = pools->support_count;
  work->ws.store.capacity = pools->support_capacity;

  PlaneArrays pl;
  pl.edges = pools->edges;
  pl.supports = pools->supports;
  Soup soup;
  soup.faces = work->soup_faces;
  soup.count = total;
  soup.dim = kBoolDim;

  std::int64_t w_ref[kBoolDim] = {0, 0};  // ★ 参照点は全入力の外なので零ベクトル
  LocalContext ctx;
  ctx.soup = soup;
  ctx.pl = pl;
  ctx.box = box;
  ctx.reference = ref;
  ctx.w_ref = w_ref;
  ctx.dim = kBoolDim;

  // ★ U1: ここから先は一般の葉の入口へ委譲する（★ 振る舞いは変えない）
  return cell_execute(ctx, a.count, static_cast<long long>(total), op, pass, budget, pools, work,
                      out, diag, fail, assumptions);
}

// ---- ★ 二走査の公開手順（R1。公開の責任を API 側へ置く）----------------------
//
// 手順は 3 つに分かれる。呼出側の隠れた規約にしない。
//   1. boolean_count      … 計数だけ。出力は 1 つも書かない。
//   2. 呼出側が、数えた分を確保する。
//   3. boolean_publish    … 期待件数を受け取り、確保量を検査してから充填し、
//                           件数が一致し全工程が成功したときだけ【公開】する。
//
// ★ 公開できなかったときは out の件数を 0 に戻す（部分出力を正常な結果として読ませない）。
//   作業バッファに書きかけが残ること自体は違反ではない。

// 第 1 走査。成功したら必要量を返す。
inline Fallible<BooleanCounts, BooleanError> boolean_count(const MeshInput& a, const MeshInput& b,
                                                           BoolOp op,
                                                           const CandidateBudget& budget,
                                                           PlanePools* pools, BooleanWork* work,
                                                           BooleanDiagnostics* diag,
                                                           BooleanFailure* fail,
                                                           const InputAssumptions& assumptions =
                                                               InputAssumptions()) {
  using F = Fallible<BooleanCounts, BooleanError>;
  OutputSoup probe;
  probe.polys = nullptr;
  probe.poly_capacity = 0;
  probe.poly_count = 0;
  probe.bound_kind = nullptr;
  probe.bound_index = nullptr;
  probe.bound_capacity = 0;
  probe.bound_count = 0;
  Fallible<int, BooleanError> r = boolean_execute(a, b, op, BooleanPass::count, budget, pools, work,
                                                  &probe, diag, fail, assumptions);
  if (!r.ok()) return F::failure(detail_a6::error_of_bool(r));
  BooleanCounts c;
  c.poly_count = probe.poly_count;
  c.bound_count = probe.bound_count;
  return F::success(c);
}

// 第 2 走査と最終化。★ 期待件数（第 1 走査の結果）を必ず受け取る。
inline Fallible<BooleanCounts, BooleanError> boolean_publish(
    const MeshInput& a, const MeshInput& b, BoolOp op, const CandidateBudget& budget,
    const BooleanCounts& expected, PlanePools* pools, BooleanWork* work, OutputSoup* out,
    BooleanDiagnostics* diag, BooleanFailure* fail,
    const InputAssumptions& assumptions = InputAssumptions()) {
  using F = Fallible<BooleanCounts, BooleanError>;
  boolean_failure_reset(fail);
  boolean_diag_reset(diag);  // ★ 事前検査で落ちても、呼出側に古い診断を読ませない
  if (out == nullptr) return F::failure(BooleanError::invalid_input);
  out->poly_count = 0;
  out->bound_count = 0;
  if (expected.poly_count < 0 || expected.bound_count < 0)
    return F::failure(BooleanError::invalid_input);
  // ★ 計数した分が確保されているかを、充填の前に検査する
  if (out->poly_capacity < expected.poly_count || out->bound_capacity < expected.bound_count) {
    if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
    out->poly_count = 0;
    out->bound_count = 0;
    return F::failure(BooleanError::insufficient_capacity);
  }
  Fallible<int, BooleanError> r = boolean_execute(a, b, op, BooleanPass::fill, budget, pools, work,
                                                  out, diag, fail, assumptions);
  if (!r.ok()) {
    out->poly_count = 0;  // ★ 未公開。部分出力を読ませない
    out->bound_count = 0;
    return F::failure(detail_a6::error_of_bool(r));
  }
  if (out->poly_count != expected.poly_count || out->bound_count != expected.bound_count) {
    if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::finalize; }
    out->poly_count = 0;
    out->bound_count = 0;
    return F::failure(BooleanError::scan_mismatch);
  }
  BooleanCounts c;
  c.poly_count = out->poly_count;
  c.bound_count = out->bound_count;
  return F::success(c);  // ★ ここで初めて公開された
}

}  // namespace ember

#endif  // EMBER_BOOLEAN_HPP
