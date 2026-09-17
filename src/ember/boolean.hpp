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

// ---- 作業域（呼出側所有）------------------------------------------------------
struct BooleanWork {
  BspArena arena;   // ★ branch_counts は面ごとに 0 へ戻す（bsp_init は初期化しない）
  Workspace ws;     // ★ ws.store.planes は PlanePools::supports と同一でなければならない
  // M1 が組む面ごとの不変データ
  BoundKind* face_kind;        // >= 3F
  int* face_index;             // >= 3F
  CutPlaneRef* face_edge_ref;  // >= 3F
  PolygonBounds* face_bounds;  // >= F
  SoupFace* soup_faces;        // >= F
  std::int64_t* face_dw;       // >= 2F
  int face_capacity;           // F の上限（>= 実際の F）
  // 葉の借用ビュー（★ アリーナと重ならない別実体へ複製する）
  BoundKind* leaf_kind;
  int* leaf_index;
  int leaf_capacity;
};

// 採用値（V5-C）
constexpr int kBoolMaxFaces = 32;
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
  if (fa > kBoolMaxFaces - fb) return F::failure(BooleanError::invalid_input);  // ★ 加算を検査
  const int total = fa + fb;
  if (total > kBoolMaxFaces) return F::failure(BooleanError::invalid_input);
  if (total > work->face_capacity) return F::failure(BooleanError::insufficient_capacity);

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

// ---- M3〜M5: arrangement・分類・選別・出力 -------------------------------------
//
// 戻り値: 出力多角形の数（count 走査でも同じ数を返す）
inline Fallible<int, BooleanError> boolean_execute(const MeshInput& a, const MeshInput& b,
                                                   BoolOp op, BooleanPass pass,
                                                   const CandidateBudget& budget,
                                                   PlanePools* pools, BooleanWork* work,
                                                   OutputSoup* out, BooleanDiagnostics* diag,
                                                   BooleanFailure* fail) {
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

  for (int t = 0; t < total; ++t) {
    // ★ bsp_init は branch_counts を初期化しない（bsp.hpp:38）。面ごとに戻す。
    for (int i = 0; i < 5; ++i) work->arena.branch_counts[i] = 0;
    Fallible<int, BspError> bi = bsp_init(&work->arena, work->face_bounds[t]);
    if (!bi.ok()) {
      if (fail != nullptr) {
        fail->has_stage = true;
        fail->stage = BooleanStage::arrangement;
        fail->has_bsp = true;
        fail->bsp = error_of(bi);
      }
      return F::failure(BooleanError::arrangement_failed);
    }

    for (int o = 0; o < total; ++o) {
      if (o == t) continue;  // ★ 自己面は挿入対象から除く
      CutPlaneRef osup;
      osup.kind = BoundKind::support;
      osup.index = 2 * o;
      osup.index_neg = 2 * o + 1;
      Fallible<CutDim, BspError> ins = bsp_insert_other_auto(
          &work->arena, pools->supports[2 * t], pl, work->face_bounds[t], work->face_bounds[o],
          osup, &work->face_edge_ref[3 * o], static_cast<long long>(t),
          static_cast<long long>(o));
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
          if ((t < a.count) != (o < a.count)) diag->contact_point_cross += 1;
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
      lb.edges = pools->edges;
      lb.supports = pools->supports;
      lb.count = node.bounds_count;
      if (node.valid && diag != nullptr) diag->leaves_valid += 1;

      GenerationDiagnostics gd;
      LeafOutcome outcome;
      std::int64_t wf[kBoolDim] = {0, 0};
      std::int64_t wb[kBoolDim] = {0, 0};
      work->ws.store.used = work->ws.store.prefix_count;  // ★ 巻戻し先は呼出開始時 used
      Fallible<Completion, GenerationError> r =
          classify_leaf(ctx, budget, 2 * t, lb, node.valid, &work->ws, &outcome, wf, wb, nullptr,
                        nullptr, &gd);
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
          // ★ 【support 平面で】切られた葉か。元の面の境界は edge だけなので、
          //   support があれば非共平面の相手に切られている。
          //   ★ 共平面の相手による切断は edge 平面で行われるので、ここには入らない。
          bool split = false;
          for (int i = 0; i < node.bounds_count; ++i)
            if (work->leaf_kind[i] == BoundKind::support) split = true;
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
        p.support_index = flip ? (2 * t + 1) : (2 * t);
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
        out->poly_count += 1;
        out->bound_count += node.bounds_count;
      }
    }
  }
  return F::success(out->poly_count);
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
                                                           BooleanFailure* fail) {
  using F = Fallible<BooleanCounts, BooleanError>;
  OutputSoup probe;
  probe.polys = nullptr;
  probe.poly_capacity = 0;
  probe.poly_count = 0;
  probe.bound_kind = nullptr;
  probe.bound_index = nullptr;
  probe.bound_capacity = 0;
  probe.bound_count = 0;
  Fallible<int, BooleanError> r =
      boolean_execute(a, b, op, BooleanPass::count, budget, pools, work, &probe, diag, fail);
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
    BooleanDiagnostics* diag, BooleanFailure* fail) {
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
  Fallible<int, BooleanError> r =
      boolean_execute(a, b, op, BooleanPass::fill, budget, pools, work, out, diag, fail);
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
