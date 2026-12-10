// A4: 葉の局所 BSP（SPEC 版0.9 §A4。EMBER §4.3）。
// - 内側ノードは分割平面、葉は凸多角形（A2 の境界列）。
// - 有限線分の add が共通操作。到達した葉だけを切る。
//   到達した葉の中では支持直線まで延ばして切ってよい（Fig.7）。
// - 平面の実体は【呼出側所有】。A4 は kind / index しか書かない（A3 と同じ方針）。
//   反転平面も呼出側が先に置き、その索引を渡す。
// - 同次点の順序比較・等値比較は使わない。
#ifndef EMBER_BSP_HPP
#define EMBER_BSP_HPP

#include "split.hpp"

namespace ember {

// ============================================================================
// 公開契約（SPEC 版0.9 §A4。呼出側が守ること）
//
// (1) 平面索引の共通性
//     t / other / BspArena の境界列 / PlaneArrays で、**同じ (kind, index) は同じ係数**を指す。
//     別々の局所索引を混ぜない。混ぜると誤った交点になる。
//     other_edge_refs[i] は other の境界 i に対応し、index はその平面、index_neg は
//     **その平面を negate_plane で反転したもの**を指す。
//
// (2) 非重複（★ 読取りどうしの共有は許す）
//     **読取り入力（t / other / PlaneArrays）どうしは重なってよい。**
//     同じ多角形を t と other に渡す呼び方も許す（どちらも読むだけ）。
//     **書込み対象（nodes / bound_kind / bound_index）は、入力・作業域
//     （work_vertices / work_signs）・SplitInfo のいずれとも重なってはならない。**
//     作業域は A4 が上書きするので、入力とも出力とも重ねない。
//     （SplitInfo は A4 の公開関数の引数には現れない。A4 が内部で使うだけである。
//     A3 の split_polygon を直接呼ぶ場合は、A3 の契約に従うこと。）
//
// (3) 初期化
//     bsp_init が成功していること。**初期化した直後は**根（nodes[0]）が t に対応する葉である。
//     （挿入を続けると根は内側ノードになる。「根は葉」は初期化直後だけの条件。）
//     node_count / bound_count は bsp_init が設定した値から A4 だけが更新する。
//     work_vertices は **構築済みの VertexSlot**（既定構築でよい）。
//     branch_counts は呼出側が 0 で初期化する。
//
// (4) 寿命と再配置
//     PlaneArrays が指す平面の実体は、BSP を使い終わるまで生かす。
//     参照を取得した後に再配置しない。
//
// (5) 共平面になり得る場合
//     bsp_insert_other / bsp_insert_other_auto に渡す other_edge_refs は、
//     **相手の辺数ぶんの有効な参照**であること（nullptr を渡せるのは、共平面に【ならない】と
//     呼出側が保証できる場合だけ）。auto 入口は共平面かどうかを自分で判定するので、
//     **共平面になり得るなら必ず有効な refs を渡す。**
//
// (6) 一意 ID
//     bsp_insert_other_auto の t_id / other_id は、**すべての対象で共通かつ相異なる**一意 ID。
//     低水準の bsp_insert_other に渡す coplanar と same_id_greater は、
//     **呼出側が正確に与える**前提（下位では検証しない）。
//
// (7) 線分
//     bsp_add_segment に渡す線分は **正の長さ**で、**対象 t の内側へクリップ済み**であること。
//
// (8) ★ 途中失敗の扱い
//     いずれかの操作が失敗したら、**その構築全体の部分 BSP を利用しない**。
//     続けるには **bsp_init からやり直す**。部分的な巻き戻しは行わない。
//
// (9) ★ max_depth と再帰
//     max_depth は**論理的な深さの上限**であって、呼出側アリーナの走査作業域ではない。
//     走査は **C++ の再帰スタック**を使う。
//     **任意に大きな max_depth に対して、depth_limit がスタック枯渇より先に返る保証はない。**
//     呼出側は、実際に使う BSP の深さに見合う値を与えること。
//
// (10) 個数・索引の範囲
//     n <= INT_MAX - 1（A3 と同じ）。0 <= bound_count <= bound_capacity、
//     0 <= node_count <= node_capacity。
//     ★ **境界・切断平面の索引が PlaneArrays の各配列の有効な範囲に入っていることは、
//     呼出側の前提**（A2 が有効索引を呼出側の前提にしているのと同じ。A4 はそれを引き継ぐ）。
//     **PlaneArrays は個数を持たないので、A4 は索引の有効性を検査しない。**
//     配列長は呼出側が保持できる（長さを持たせるかどうかは API の話で、この契約とは別）。
// ============================================================================

enum class BspError : unsigned char {
  node_capacity,           // ノードの容量不足
  bound_capacity,          // 境界列の容量不足
  work_capacity,           // 走査作業域の容量不足
  depth_limit,             // 走査の深さの上限を超えた
  no_unique_intersection,  // 交点が一意でない
  invalid_input,           // 索引や個数が契約の範囲外
};

// 交差の次元（閉集合として）。C1 < C2 < C3 < C4 の順に大きい。
enum class CutDim : unsigned char { none = 0, point = 1, segment = 2, area = 3 };

// 呼出側所有の平面の集まり（読み取り専用）。反転平面も含めて先に置く。
struct PlaneArrays {
  const EdgePlane* edges;
  const SupportPlane* supports;
};

// 線分に乗る平面と、その反転の索引（A3 と同じ形）
struct CutPlaneRef {
  BoundKind kind;
  int index;      // 負側へ入れる平面
  int index_neg;  // 正側へ入れる平面（反転したもの）
};

struct BspNode {
  // 内側ノード: left >= 0。葉: left < 0
  BoundKind plane_kind;
  int plane_index;
  int left, right;
  int bounds_begin;  // 葉のときだけ意味を持つ
  int bounds_count;
  bool valid;        // 葉の有効印。分割時は両子へ継承する
};

// 呼出側所有の記憶域。配置は実装裁量だが、容量・寿命は公開契約。
// ★ 参照を取得した後に再配置しない。出力を使い終わるまで生かす。
struct BspArena {
  BspNode* nodes;
  int node_capacity;
  int node_count;

  BoundKind* bound_kind;
  int* bound_index;
  // ★ 必要量は【累積】する。分割のたびに両子の境界列を末尾へ追加し、
  //   **親の境界列は回収しない**（親の bounds_count は 0 になるが、領域は再利用しない）。
  //   必要量 = 初期の境界数 ＋ 各【成功した】分割で追加した両子の境界数の総和。
  //   ★「現在の全ノードの bounds_count の総和」とは別物（親は 0 になるので不足する）。
  int bound_capacity;
  int bound_count;

  VertexSlot* work_vertices;  // A2 の列挙用
  signed char* work_signs;    // A3 の分類用
  int work_capacity;

  int max_depth;  // 走査の深さの上限（呼出側が決める）

  // ★ 検査用の計数（呼出側所有。0 で初期化して渡す）。
  //   add がどの分岐を通ったかを外から数えるためだけのもので、算術には影響しない。
  //   0: 両端零で停止 / 1: 左だけ / 2: 右だけ / 3: 異符号で分割 / 4: 葉に到達して切った
  //   ★ 上限 kBranchCountMax で【飽和】する（同じ線分を何度でも入れ直せるので、
  //      アリーナの容量では溢れを防げない）。飽和した値は「それ以上」を意味する。
  int branch_counts[5];
};

// 線分の状態
enum class SegState : unsigned char { empty, point, segment };

// 分岐計数の上限。超えたら増やさない（飽和）。
constexpr int kBranchCountMax = 1000000000;

inline void bump_branch(int* counts, int i, int by) {
  if (counts[i] > kBranchCountMax - by) counts[i] = kBranchCountMax;
  else counts[i] += by;
}

// 線分（同次点 2 つ ＋ 状態）。VertexSlot を使うので既定構築できる。
struct Segment {
  VertexSlot a, b;
  SegState state;
};

namespace detail_a4 {

// 平面の種別で分類を選ぶ（E1 / A0）
inline int classify_any(const HomogeneousPoint& h, const PlaneArrays& pl, BoundKind k, int idx) {
  return (k == BoundKind::edge) ? classify(h, pl.edges[idx]) : classify(h, pl.supports[idx]);
}

// S を第一引数に固定した 3 平面の交点（E4。A2 の混合経路）
inline Fallible<HomogeneousPoint, IntersectError> meet(const SupportPlane& S, const PlaneArrays& pl,
                                                       BoundKind k1, int i1, BoundKind k2, int i2) {
  if (k1 == BoundKind::edge) {
    if (k2 == BoundKind::edge)
      return intersect_support_bounds(S, pl.edges[i1], pl.edges[i2]);
    return intersect_support_bounds(S, pl.edges[i1], pl.supports[i2]);
  }
  if (k2 == BoundKind::edge) return intersect_support_bounds(S, pl.supports[i1], pl.edges[i2]);
  return intersect_support_bounds(S, pl.supports[i1], pl.supports[i2]);
}

}  // namespace detail_a4

// ---- 逐次クリップ（SPEC 版0.9 §A4の交差抽出とクリップ）-----------------------
//
// 線分 seg を境界 (bk, bi) の閉半空間（非正側）へ切り詰める。
// ★ 呼ぶたびに【そのときの端点】を分類する。更新後の端点が次の境界の入力になる。
// s は線分が乗る平面（S とともに直線を定める）。
inline Fallible<int, BspError> clip_segment(Segment* seg, const SupportPlane& S,
                                            const PlaneArrays& pl, const CutPlaneRef& s,
                                            BoundKind bk, int bi) {
  using F = Fallible<int, BspError>;
  if (seg->state == SegState::empty) return F::success(0);

  const int s0 = detail_a4::classify_any(seg->a.point(), pl, bk, bi);
  if (seg->state == SegState::point) {
    if (s0 > 0) seg->state = SegState::empty;
    return F::success(0);
  }
  const int s1 = detail_a4::classify_any(seg->b.point(), pl, bk, bi);

  if (s0 > 0 && s1 > 0) {
    seg->state = SegState::empty;
    return F::success(0);
  }
  if (s0 <= 0 && s1 <= 0) return F::success(0);  // 両端非正（両端零も含む）: 保持

  // 片側だけが正
  const bool a_outside = (s0 > 0);
  const int inside_sign = a_outside ? s1 : s0;
  if (inside_sign == 0) {
    // 零と正 → 一点へ退化（零側の端点だけが残る）
    if (a_outside) seg->a = seg->b;
    seg->state = SegState::point;
    return F::success(0);
  }
  // 厳密な異符号 → 外側の端点を (S, s, b) の交点で置換する
  Fallible<HomogeneousPoint, IntersectError> m =
      detail_a4::meet(S, pl, s.kind, s.index, bk, bi);
  if (!m.ok()) return F::failure(BspError::no_unique_intersection);
  if (a_outside) seg->a.assign(m.value()); else seg->b.assign(m.value());
  return F::success(0);
}

// 線分を多角形 in の全境界でクリップする（C4 の相手の辺を t へ入れるときに使う）
inline Fallible<int, BspError> clip_segment_to_polygon(Segment* seg, const SupportPlane& S,
                                                       const PlaneArrays& pl, const CutPlaneRef& s,
                                                       const PolygonBounds& in) {
  using F = Fallible<int, BspError>;
  for (int i = 0; i < in.count && seg->state != SegState::empty; ++i) {
    Fallible<int, BspError> r = clip_segment(seg, S, pl, s, in.kind[i], in.index[i]);
    if (!r.ok()) return r;
  }
  return F::success(0);
}

// ---- BSP の作成と葉の分割 ----------------------------------------------------

// t の境界列を写して根の葉を作る。
inline Fallible<int, BspError> bsp_init(BspArena* ar, const PolygonBounds& t) {
  using F = Fallible<int, BspError>;
  if (t.count < 3) return F::failure(BspError::invalid_input);
  if (ar->node_capacity < 1) return F::failure(BspError::node_capacity);
  if (ar->bound_capacity < t.count) return F::failure(BspError::bound_capacity);
  ar->node_count = 1;
  ar->bound_count = t.count;
  for (int i = 0; i < t.count; ++i) {
    ar->bound_kind[i] = t.kind[i];
    ar->bound_index[i] = t.index[i];
  }
  BspNode& n = ar->nodes[0];
  n.plane_kind = BoundKind::support;
  n.plane_index = -1;
  n.left = -1;
  n.right = -1;
  n.bounds_begin = 0;
  n.bounds_count = t.count;
  n.valid = true;
  return F::success(0);
}

namespace detail_a4 {

// 葉 leaf の境界列を PolygonBounds として見る
inline PolygonBounds leaf_bounds(const BspArena& ar, const PlaneArrays& pl, int leaf) {
  PolygonBounds pb;
  pb.kind = ar.bound_kind + ar.nodes[leaf].bounds_begin;
  pb.index = ar.bound_index + ar.nodes[leaf].bounds_begin;
  pb.edges = pl.edges;
  pb.supports = pl.supports;
  pb.count = ar.nodes[leaf].bounds_count;
  return pb;
}

// 葉を切断平面 s で分ける。crossing でなければ何もしない（新しい葉を作らない）。
// ★ 単一走査版: 頂点列挙と分類を 1 回だけ実施し、work_signs から両子の境界列を直接書き出す。
// 戻り値: 1 = 分けた / 0 = 分けなかった
template <class C>
inline Fallible<int, BspError> split_leaf_typed(BspArena* ar, const SupportPlane& S,
                                                const PlaneArrays& pl, int leaf, const C& cut,
                                                const CutPlaneRef& s) {
  using F = Fallible<int, BspError>;
  const PolygonBounds pb = leaf_bounds(*ar, pl, leaf);
  const int n = pb.count;
  if (n < 3) return F::failure(BspError::invalid_input);
  if (ar->work_capacity < n) return F::failure(BspError::work_capacity);
  const Fallible<int, VertexEnumError> ev =
      enumerate_vertices(S, pb, ar->work_vertices, ar->work_capacity);
  if (!ev.ok()) return F::failure(BspError::no_unique_intersection);

  int cnt_neg = 0, cnt_pos = 0;
  for (int i = 0; i < n; ++i) {
    const int c = classify(ar->work_vertices[i].point(), cut);
    ar->work_signs[i] = static_cast<signed char>(c < 0 ? -1 : (c > 0 ? 1 : 0));
    if (c < 0) ++cnt_neg;
    else if (c > 0) ++cnt_pos;
  }
  if (cnt_neg == 0 || cnt_pos == 0) return F::success(0);  // crossing でない → 新しい葉を作らない

  int need_neg = 0, need_pos = 0;
  for (int i = 0; i < n; ++i) {
    const int a = ar->work_signs[detail_a3::prev_index(i, n)], b = ar->work_signs[i];
    if (a < 0 || b < 0) ++need_neg;
    if (a > 0 || b > 0) ++need_pos;
  }
  ++need_neg;
  ++need_pos;

  // ★ 加算の【前】に、残容量で順に確かめる（int の加算で溢れないように）
  if (ar->bound_count < 0 || ar->bound_count > ar->bound_capacity ||
      ar->node_count < 0 || ar->node_count > ar->node_capacity)
    return F::failure(BspError::invalid_input);
  int remain = ar->bound_capacity - ar->bound_count;  // 0 以上
  if (remain < need_neg) return F::failure(BspError::bound_capacity);
  remain -= need_neg;
  if (remain < need_pos) return F::failure(BspError::bound_capacity);
  if (ar->node_capacity - ar->node_count < 2) return F::failure(BspError::node_capacity);
  const int need = need_neg + need_pos;

  BoundOut on, op;
  on.kind = ar->bound_kind + ar->bound_count;
  on.index = ar->bound_index + ar->bound_count;
  on.capacity = need_neg;
  op.kind = on.kind + need_neg;
  op.index = on.index + need_neg;
  op.capacity = need_pos;

  for (int pass = 0; pass < 2; ++pass) {
    const bool negative_side = (pass == 0);
    const BoundOut& o = negative_side ? on : op;
    const int cut_index = negative_side ? s.index : s.index_neg;
    int start = -1;
    for (int i = 0; i < n && start < 0; ++i) {
      const int a = ar->work_signs[detail_a3::prev_index(i, n)], b = ar->work_signs[i];
      const bool keep = negative_side ? (a < 0 || b < 0) : (a > 0 || b > 0);
      if (keep) start = i;
    }
    int cursor = (start < 0) ? 0 : start;
    int w = 0;
    for (int k = 0; k < n; ++k) {
      const int i = cursor;
      ++cursor;
      if (cursor == n) cursor = 0;
      const int a = ar->work_signs[detail_a3::prev_index(i, n)], b = ar->work_signs[i];
      const bool keep = negative_side ? (a < 0 || b < 0) : (a > 0 || b > 0);
      if (!keep) continue;
      o.kind[w] = pb.kind[i];
      o.index[w] = pb.index[i];
      ++w;
      const bool exit_edge = negative_side ? (b >= 0) : (b <= 0);
      if (exit_edge) {
        o.kind[w] = BoundKindOf<C>::value;
        o.index[w] = cut_index;
        ++w;
      }
    }
  }

  const int lo = ar->node_count, hi = ar->node_count + 1;
  const bool was_valid = ar->nodes[leaf].valid;
  BspNode& L = ar->nodes[lo];
  L.plane_kind = BoundKind::support; L.plane_index = -1;
  L.left = -1; L.right = -1;
  L.bounds_begin = ar->bound_count;
  L.bounds_count = need_neg;
  L.valid = was_valid;                     // ★ 無効印は両子へ継承する
  BspNode& R = ar->nodes[hi];
  R.plane_kind = BoundKind::support; R.plane_index = -1;
  R.left = -1; R.right = -1;
  R.bounds_begin = ar->bound_count + need_neg;
  R.bounds_count = need_pos;
  R.valid = was_valid;
  ar->bound_count += need;
  ar->node_count += 2;

  BspNode& P = ar->nodes[leaf];
  P.plane_kind = s.kind;
  P.plane_index = s.index;
  P.left = lo;
  P.right = hi;
  P.bounds_count = 0;
  return F::success(1);
}

inline Fallible<int, BspError> split_leaf(BspArena* ar, const SupportPlane& S,
                                          const PlaneArrays& pl, int leaf, const CutPlaneRef& s) {
  if (s.kind == BoundKind::edge)
    return split_leaf_typed(ar, S, pl, leaf, pl.edges[s.index], s);
  return split_leaf_typed(ar, S, pl, leaf, pl.supports[s.index], s);
}

// add の再帰。到達した葉だけを s で切る。
inline Fallible<int, BspError> add_at(BspArena* ar, const SupportPlane& S, const PlaneArrays& pl,
                                      int node, Segment seg, const CutPlaneRef& s, int depth) {
  using F = Fallible<int, BspError>;
  if (seg.state != SegState::segment) return F::success(0);
  if (depth > ar->max_depth) return F::failure(BspError::depth_limit);

  if (ar->nodes[node].left < 0) {  // 葉
    Fallible<int, BspError> r = split_leaf(ar, S, pl, node, s);
    if (r.ok()) bump_branch(ar->branch_counts, 4, r.value());
    return r;
  }
  const BoundKind qk = ar->nodes[node].plane_kind;
  const int qi = ar->nodes[node].plane_index;
  const int s0 = classify_any(seg.a.point(), pl, qk, qi);
  const int s1 = classify_any(seg.b.point(), pl, qk, qi);
  const int left = ar->nodes[node].left, right = ar->nodes[node].right;

  if (s0 == 0 && s1 == 0) { bump_branch(ar->branch_counts, 0, 1); return F::success(0); }
  if (s0 <= 0 && s1 <= 0) {
    bump_branch(ar->branch_counts, 1, 1);
    return add_at(ar, S, pl, left, seg, s, depth + 1);
  }
  if (s0 >= 0 && s1 >= 0) {
    bump_branch(ar->branch_counts, 2, 1);
    return add_at(ar, S, pl, right, seg, s, depth + 1);
  }

  // 厳密な異符号 → 交点で分けて両側へ
  Fallible<HomogeneousPoint, IntersectError> m = meet(S, pl, s.kind, s.index, qk, qi);
  if (!m.ok()) return F::failure(BspError::no_unique_intersection);
  bump_branch(ar->branch_counts, 3, 1);
  Segment neg_part = seg, pos_part = seg;
  if (s0 < 0) {
    neg_part.b.assign(m.value());
    pos_part.a.assign(m.value());
  } else {
    neg_part.a.assign(m.value());
    pos_part.b.assign(m.value());
  }
  Fallible<int, BspError> rl = add_at(ar, S, pl, left, neg_part, s, depth + 1);
  if (!rl.ok()) return rl;
  return add_at(ar, S, pl, right, pos_part, s, depth + 1);
}

}  // namespace detail_a4

// 正長の線分を BSP へ足す。★ 事前条件: seg.state == segment（正の長さ）。
inline Fallible<int, BspError> bsp_add_segment(BspArena* ar, const SupportPlane& S,
                                               const PlaneArrays& pl, const Segment& seg,
                                               const CutPlaneRef& s) {
  using F = Fallible<int, BspError>;
  if (seg.state != SegState::segment) return F::failure(BspError::invalid_input);
  return detail_a4::add_at(ar, S, pl, 0, seg, s, 0);
}

// ---- C4: 包含の判定と無効化 --------------------------------------------------
//
// ★ 相手の辺の挿入が 0 本でも必ず走らせる。
// 葉の全頂点が相手の全境界に対して非正なら、その葉は重なりの中にある
// （凸性と、重複境界を埋め込んだ後に葉が重複境界を跨がないことによる）。
// 戻り値: 包含された正面積の葉があれば 1、なければ 0。
// ★ 葉が正面積であることは【入力契約と分割の不変条件】による:
//   根は「A2 の有効な正面積の凸多角形」（入力契約）。子は crossing（厳密な正負の混在）の
//   ときだけ作るので、切断平面の両側に内点が残り、両子とも正面積。帰納的に全葉が正面積。
//   ★ 下の pb.count < 3 は【面積の検査ではない】。count >= 3 は正面積を証明しない。
inline Fallible<int, BspError> bsp_mark_contained(BspArena* ar, const SupportPlane& S,
                                                  const PlaneArrays& pl, const PolygonBounds& other,
                                                  bool invalidate) {
  using F = Fallible<int, BspError>;
  int found = 0;
  for (int n = 0; n < ar->node_count; ++n) {
    if (ar->nodes[n].left >= 0) continue;  // 内側ノードは見ない
    const PolygonBounds pb = detail_a4::leaf_bounds(*ar, pl, n);
    if (pb.count < 3) continue;
    if (ar->work_capacity < pb.count) return F::failure(BspError::work_capacity);
    Fallible<int, VertexEnumError> ev =
        enumerate_vertices(S, pb, ar->work_vertices, ar->work_capacity);
    if (!ev.ok()) return F::failure(BspError::no_unique_intersection);
    bool inside = true;
    for (int v = 0; v < pb.count && inside; ++v) {
      for (int b = 0; b < other.count && inside; ++b) {
        if (detail_a4::classify_any(ar->work_vertices[v].point(), pl, other.kind[b],
                                    other.index[b]) > 0)
          inside = false;
      }
    }
    if (!inside) continue;
    found = 1;
    if (invalidate) ar->nodes[n].valid = false;  // ★ 戻さない
  }
  return F::success(found);
}

// 失敗理由をそのまま伝える（Fallible は理由の照合式しか公開しないので、総当たりで写す）。
// ★ 容量不足を「交点が一意でない」に化けさせないため。
inline BspError error_of(const Fallible<int, BspError>& r) {
  if (r.has_error(BspError::node_capacity)) return BspError::node_capacity;
  if (r.has_error(BspError::bound_capacity)) return BspError::bound_capacity;
  if (r.has_error(BspError::work_capacity)) return BspError::work_capacity;
  if (r.has_error(BspError::depth_limit)) return BspError::depth_limit;
  if (r.has_error(BspError::no_unique_intersection)) return BspError::no_unique_intersection;
  return BspError::invalid_input;
}

// ---- 初期線分の抽出（SPEC 版0.9 §A4の交差抽出）--------------------------------
//
// 多角形 in と、平面 s（S とともに直線を定める）の交わりを取る。
// ★ 零頂点は一度だけ収集し、厳密な異符号の辺だけ新しい交点を作る。
// 結果は empty（C1）/ point（C2）/ segment（C3。正の長さ）。
// ★ 作業域の契約: **work と signs は【ともに】work_capacity 要素**あること。
//   検査するのは work_capacity < in.count の 1 つだけで、signs の長さは検査しない。
//   （BspArena 経由なら work_vertices / work_signs が同じ work_capacity を共有する。）
// 既列挙済み頂点列 verts[0..in.count-1] から初期線分を抽出する（重複 enumerate_vertices 省略）
inline Fallible<int, BspError> extract_segment_from_verts(Segment* out, const SupportPlane& S,
                                                          const PlaneArrays& pl,
                                                          const PolygonBounds& in,
                                                          const CutPlaneRef& s,
                                                          const VertexSlot* verts,
                                                          signed char* signs) {
  using F = Fallible<int, BspError>;
  out->state = SegState::empty;
  const int n = in.count;
  int cnt_neg = 0, cnt_pos = 0, cnt_zero = 0;
  for (int i = 0; i < n; ++i) {
    const int c = detail_a4::classify_any(verts[i].point(), pl, s.kind, s.index);
    signs[i] = static_cast<signed char>(c < 0 ? -1 : (c > 0 ? 1 : 0));
    if (c < 0) ++cnt_neg;
    else if (c > 0) ++cnt_pos;
    else ++cnt_zero;
  }
  if (cnt_zero == 0 && (cnt_neg == 0 || cnt_pos == 0)) return F::success(0);  // 厳密同側 C1
  int found = 0;
  for (int i = 0; i < n && found < 2; ++i) {
    if (signs[i] != 0) continue;
    if (found == 0) out->a.assign(verts[i].point()); else out->b.assign(verts[i].point());
    ++found;
  }
  for (int i = 0; i < n && found < 2; ++i) {
    const int a = signs[detail_a3::prev_index(i, n)], b = signs[i];
    if (!((a < 0 && b > 0) || (a > 0 && b < 0))) continue;
    Fallible<HomogeneousPoint, IntersectError> m =
        detail_a4::meet(S, pl, s.kind, s.index, in.kind[i], in.index[i]);
    if (!m.ok()) return F::failure(BspError::no_unique_intersection);
    if (found == 0) out->a.assign(m.value()); else out->b.assign(m.value());
    ++found;
  }
  if (found == 0) return F::success(0);                                     // C1
  if (found == 1) { out->state = SegState::point; return F::success(0); }  // C2
  out->state = SegState::segment;                                           // C3（正の長さ）
  return F::success(0);
}

inline Fallible<int, BspError> extract_segment(Segment* out, const SupportPlane& S,
                                               const PlaneArrays& pl, const PolygonBounds& in,
                                               const CutPlaneRef& s, VertexSlot* work,
                                               signed char* signs, int work_capacity) {
  using F = Fallible<int, BspError>;
  out->state = SegState::empty;
  const int n = in.count;
  if (n < 3) return F::failure(BspError::invalid_input);
  if (work_capacity < n) return F::failure(BspError::work_capacity);
  Fallible<int, VertexEnumError> ev = enumerate_vertices(S, in, work, work_capacity);
  if (!ev.ok()) return F::failure(BspError::no_unique_intersection);
  return extract_segment_from_verts(out, S, pl, in, s, work, signs);
}

// ---- 相手 1 枚を t の BSP へ入れる --------------------------------------------
//
// 手順（SPEC 版0.9 §A4）:
//   非共平面 … s = 相手の支持平面。交差を抽出し、正長なら add。
//   共平面   … 相手の【各辺】を t へクリップして正長だけ add し、
//              ★ 挿入が 0 本でも、その後に包含を判定する。
// same_id_greater が真（対象 ID > 相手 ID）なら、包含された葉を無効化する。
inline Fallible<CutDim, BspError> bsp_insert_other(BspArena* ar, const SupportPlane& S,
                                                   const PlaneArrays& pl, const PolygonBounds& t,
                                                   const PolygonBounds& other,
                                                   const CutPlaneRef& other_support,
                                                   const CutPlaneRef* other_edge_refs,
                                                   bool coplanar, bool same_id_greater) {
  using F = Fallible<CutDim, BspError>;
  CutDim dim = CutDim::none;

  if (!coplanar) {
    Segment seg;
    Fallible<int, BspError> e =
        extract_segment(&seg, S, pl, t, other_support, ar->work_vertices, ar->work_signs,
                        ar->work_capacity);
    if (!e.ok()) return F::failure(error_of(e));
    if (seg.state == SegState::empty) return F::success(CutDim::none);
    // 相手の境界で閉半空間クリップ（更新後の端点を次の境界で分類する）
    Fallible<int, BspError> c = clip_segment_to_polygon(&seg, S, pl, other_support, other);
    if (!c.ok()) return F::failure(error_of(c));
    if (seg.state == SegState::empty) return F::success(CutDim::none);
    if (seg.state == SegState::point) return F::success(CutDim::point);  // C2: add しない
    Fallible<int, BspError> r = bsp_add_segment(ar, S, pl, seg, other_support);
    if (!r.ok()) return F::failure(error_of(r));
    return F::success(CutDim::segment);
  }

  // 共平面: 相手の各辺を t へクリップして入れる
  for (int i = 0; i < other.count; ++i) {
    Segment seg;
    Fallible<int, BspError> e =
        extract_segment(&seg, S, pl, other, other_edge_refs[i], ar->work_vertices, ar->work_signs,
                        ar->work_capacity);
    if (!e.ok()) return F::failure(error_of(e));
    if (seg.state == SegState::empty) continue;
    Fallible<int, BspError> c = clip_segment_to_polygon(&seg, S, pl, other_edge_refs[i], t);
    if (!c.ok()) return F::failure(error_of(c));
    if (seg.state == SegState::point) {
      if (dim < CutDim::point) dim = CutDim::point;
      continue;  // ★ 一点は add しない
    }
    if (seg.state == SegState::empty) continue;
    if (dim < CutDim::segment) dim = CutDim::segment;
    Fallible<int, BspError> r = bsp_add_segment(ar, S, pl, seg, other_edge_refs[i]);
    if (!r.ok()) return F::failure(error_of(r));
  }
  // ★ 挿入が 0 本でも必ず包含を判定する（完全包含も C4）
  Fallible<int, BspError> m = bsp_mark_contained(ar, S, pl, other, same_id_greater);
  if (!m.ok()) return F::failure(error_of(m));
  if (m.value() == 1) return F::success(CutDim::area);
  return F::success(dim);
}

// ---- 呼出側の接続（共平面と共通 ID の判定を担う薄い入口）---------------------
//
// 相手の支持平面に対する t の全頂点の分類が零なら共平面とする。
// 共通の一意 ID の大小で、どちら側を無効化するかを決める。
// ★ other_support.kind は support（相手の支持平面）であること。
// 既列挙済みの t 頂点列を受け取り、非共平面経路の重複頂点列挙（2 回/面対）を完全に省く高速入口。
// ★ t_verts は ar->work_vertices と重なってはならない（共平面経路・分割で work_vertices を使うため）。
inline Fallible<CutDim, BspError> bsp_insert_other_auto_preenum(
    BspArena* ar, const SupportPlane& S, const PlaneArrays& pl, const PolygonBounds& t,
    const VertexSlot* t_verts, const PolygonBounds& other, const CutPlaneRef& other_support,
    const CutPlaneRef* other_edge_refs, long long t_id, long long other_id) {
  using F = Fallible<CutDim, BspError>;
  if (other_support.kind != BoundKind::support) return F::failure(BspError::invalid_input);
  if (t.count < 3 || t_verts == nullptr) return F::failure(BspError::invalid_input);
  if (ar->work_capacity < t.count) return F::failure(BspError::work_capacity);
  const SupportPlane& osp = pl.supports[other_support.index];
  int cnt_neg = 0, cnt_pos = 0, cnt_zero = 0;
  for (int i = 0; i < t.count; ++i) {
    const int c = classify(t_verts[i].point(), osp);
    ar->work_signs[i] = static_cast<signed char>(c < 0 ? -1 : (c > 0 ? 1 : 0));
    if (c < 0) ++cnt_neg;
    else if (c > 0) ++cnt_pos;
    else ++cnt_zero;
  }
  // 厳密同側 → 非共平面かつ交差なし（C1）を即決
  if (cnt_zero == 0 && (cnt_neg == 0 || cnt_pos == 0)) return F::success(CutDim::none);
  if (cnt_zero == t.count) {
    return bsp_insert_other(ar, S, pl, t, other, other_support, other_edge_refs, true,
                            t_id > other_id);
  }
  // 非共平面: 既に分類済みの ar->work_signs と t_verts から線分を直接抽出
  Segment seg;
  seg.state = SegState::empty;
  int found = 0;
  for (int i = 0; i < t.count && found < 2; ++i) {
    if (ar->work_signs[i] != 0) continue;
    if (found == 0) seg.a.assign(t_verts[i].point()); else seg.b.assign(t_verts[i].point());
    ++found;
  }
  for (int i = 0; i < t.count && found < 2; ++i) {
    const int a = ar->work_signs[detail_a3::prev_index(i, t.count)], b = ar->work_signs[i];
    if (!((a < 0 && b > 0) || (a > 0 && b < 0))) continue;
    Fallible<HomogeneousPoint, IntersectError> m =
        detail_a4::meet(S, pl, other_support.kind, other_support.index, t.kind[i], t.index[i]);
    if (!m.ok()) return F::failure(BspError::no_unique_intersection);
    if (found == 0) seg.a.assign(m.value()); else seg.b.assign(m.value());
    ++found;
  }
  if (found == 0) return F::success(CutDim::none);
  seg.state = (found == 1) ? SegState::point : SegState::segment;
  Fallible<int, BspError> c = clip_segment_to_polygon(&seg, S, pl, other_support, other);
  if (!c.ok()) return F::failure(error_of(c));
  if (seg.state == SegState::empty) return F::success(CutDim::none);
  if (seg.state == SegState::point) return F::success(CutDim::point);
  Fallible<int, BspError> r = bsp_add_segment(ar, S, pl, seg, other_support);
  if (!r.ok()) return F::failure(error_of(r));
  return F::success(CutDim::segment);
}

inline Fallible<CutDim, BspError> bsp_insert_other_auto(BspArena* ar, const SupportPlane& S,
                                                        const PlaneArrays& pl,
                                                        const PolygonBounds& t,
                                                        const PolygonBounds& other,
                                                        const CutPlaneRef& other_support,
                                                        const CutPlaneRef* other_edge_refs,
                                                        long long t_id, long long other_id) {
  using F = Fallible<CutDim, BspError>;
  if (other_support.kind != BoundKind::support) return F::failure(BspError::invalid_input);
  if (t.count < 3) return F::failure(BspError::invalid_input);
  if (ar->work_capacity < t.count) return F::failure(BspError::work_capacity);
  Fallible<int, VertexEnumError> ev =
      enumerate_vertices(S, t, ar->work_vertices, ar->work_capacity);
  if (!ev.ok()) return F::failure(BspError::no_unique_intersection);
  bool coplanar = true;
  for (int i = 0; i < t.count && coplanar; ++i)
    if (classify(ar->work_vertices[i].point(), pl.supports[other_support.index]) != 0)
      coplanar = false;
  if (!coplanar) {
    Segment seg;
    Fallible<int, BspError> e =
        extract_segment_from_verts(&seg, S, pl, t, other_support, ar->work_vertices,
                                   ar->work_signs);
    if (!e.ok()) return F::failure(error_of(e));
    if (seg.state == SegState::empty) return F::success(CutDim::none);
    Fallible<int, BspError> c = clip_segment_to_polygon(&seg, S, pl, other_support, other);
    if (!c.ok()) return F::failure(error_of(c));
    if (seg.state == SegState::empty) return F::success(CutDim::none);
    if (seg.state == SegState::point) return F::success(CutDim::point);
    Fallible<int, BspError> r = bsp_add_segment(ar, S, pl, seg, other_support);
    if (!r.ok()) return F::failure(error_of(r));
    return F::success(CutDim::segment);
  }
  return bsp_insert_other(ar, S, pl, t, other, other_support, other_edge_refs, true,
                          t_id > other_id);
}

}  // namespace ember

#endif  // EMBER_BSP_HPP
