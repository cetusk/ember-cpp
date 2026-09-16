// A2: 平面ベース凸多角形の表現と頂点列挙（SPEC 版0.7 §A2）。
// - 境界の巡回列は【呼出側が所有】する参照で受け取る。ここでは確保しない。
// - 境界は A1 の edge（B27/B54）と support（B55/B83）の 2 種だけ。種別ごとに実体を分ける。
// - 内部は非正（A1 と同じ規約）。凸性・有界性・巡回順は【生成側】が保証する前提であり、
//   ここは「凸性検査済み型」ではない。
// - 頂点 i は (支持, 境界 i, 境界 (i+1)%n) の【固定順】の交点。
#ifndef EMBER_POLYGON_HPP
#define EMBER_POLYGON_HPP

#include "geometry.hpp"

namespace ember {

// ---- 境界の種別と失敗理由（失敗だけを列挙。SPEC §2.3〜2.4、CR-1）---------------

enum class BoundKind : unsigned char { edge, support };
enum class VertexEnumError : unsigned char {
  too_few_bounds,          // n < 3。個数だけを見る（凸性の検査ではない）
  insufficient_capacity,   // 容量 < n。計算・書込みの前に返す
  no_unique_intersection,  // どこかの隣接対で交点が一意でない。列挙全体を失敗にする
};
enum class VertexSlotError : unsigned char { not_written };

// ---- 呼出側が所有する境界の参照束 --------------------------------------------
//
// 前提（SPEC 版0.7 §A2）:
//   - 参照先は呼出し中ずっと生存し、変更されない。
//   - kind[i] に対応する index[i] が、その種別の配列の有効な要素を指す。
//   - n >= 3、非空・有界・面積非零・実際の辺の巡回順・隣接交点が全半空間内にあること。
//   - 入力と出力が重ならない。
struct PolygonBounds {
  const BoundKind* kind;        // n 個
  const int* index;             // n 個。種別ごとの配列への索引
  const EdgePlane* edges;       // edge 種別の実体（個数は呼出側が管理）
  const SupportPlane* supports; // support 種別の実体（同上）
  int count;                    // n
};

// ---- 頂点の格納先 ------------------------------------------------------------
//
// HomogeneousPoint は公開の既定構築を持たない（生成経路を限定しているため）。
// 呼出側が配列を用意できるよう、既定構築できる最小の器をここで定める。
// 新しい汎用のメモリ管理基盤は作らない（Fallible をそのまま使う）。
//
// ★ written() は「そのスロットに書き込みが起きた」ことしか意味しない。
//   【列挙全体が成功したこと】は意味しない。点を使ってよいかは
//   enumerate_vertices の戻り値 ok() で判断する。
//   列挙が失敗した場合、途中まで書き込まれたスロットがあっても利用しない。
//
// 使用例:
//   ember::VertexSlot out[8];                     // 既定構築できる
//   auto r = ember::enumerate_vertices(s, b, out, 8);
//   if (!r.ok()) { /* out は使わない（written() が真でも使わない） */ }
//   else for (int i = 0; i < r.value(); ++i) use(out[i].point());
class VertexSlot {
 public:
  VertexSlot()
      : v_(Fallible<HomogeneousPoint, VertexSlotError>::failure(VertexSlotError::not_written)) {}

  // ★ 書き込みが起きたかだけを返す。列挙全体の成功ではない。
  bool written() const { return v_.ok(); }
  // written() が真のときだけ呼べる。偽への呼出しは契約違反（R5 と同じ扱い）。
  // ★ 列挙が失敗したときは、written() が真でも読まない。
  const HomogeneousPoint& point() const { return v_.value(); }

  // 既に検査済みの同次点を写す。新しく点を作る入口ではない
  // （A4 が線分の端点を差し替えるのに使う）。
  void assign(const HomogeneousPoint& p) {
    v_ = Fallible<HomogeneousPoint, VertexSlotError>::success(p);
  }

 private:
  Fallible<HomogeneousPoint, VertexSlotError> v_;
};

// ---- 幅（SPEC 版0.7 §A2の表。型で表す）----------------------------------------

// E3: 境界の種別を平面の型から決める（SPEC 版0.9 §A4）。
// ★ EdgePlane と SupportPlane にだけ特殊化する（任意の型を受けない）。
template <class P>
struct BoundKindOf;
template <>
struct BoundKindOf<SupportPlane> {
  static constexpr BoundKind value = BoundKind::support;
};
template <>
struct BoundKindOf<EdgePlane> {
  static constexpr BoundKind value = BoundKind::edge;
};

template <class P>
struct BoundPlaneWidth;
template <>
struct BoundPlaneWidth<SupportPlane> {
  static constexpr int normal = NormalComp::bound_bits;   // 55
  static constexpr int offset = PlaneOffset::bound_bits;  // 83
};
template <>
struct BoundPlaneWidth<EdgePlane> {
  static constexpr int normal = EdgeNormalComp::bound_bits;  // 27
  static constexpr int offset = EdgeOffset::bound_bits;      // 54
};

namespace detail_a2 {
template <int X, int Y>
struct MaxPlus1 {
  static constexpr int value = (X > Y ? X : Y) + 1;
};
}  // namespace detail_a2

// 固定順 (支持=p1, 境界 i=p2, 境界 i+1=p3) に対する中間幅。
// A0 と同じ評価順（2x2 小行列式 → 分母 → 分子）を前提にしている。
template <class B2, class B3>
struct VertexWidth {
  static constexpr int n1 = BoundPlaneWidth<SupportPlane>::normal;
  static constexpr int d1 = BoundPlaneWidth<SupportPlane>::offset;
  static constexpr int n2 = BoundPlaneWidth<B2>::normal;
  static constexpr int d2 = BoundPlaneWidth<B2>::offset;
  static constexpr int n3 = BoundPlaneWidth<B3>::normal;
  static constexpr int d3 = BoundPlaneWidth<B3>::offset;
  // 2x2 小行列式（積は加算、差で +1）
  static constexpr int minor23 = n2 + n3 + 1;
  static constexpr int minor13 = n1 + n3 + 1;
  static constexpr int minor12 = n1 + n2 + 1;
  // 分母 w = a1*minor23 - a2*minor13 + a3*minor12
  static constexpr int denom =
      detail_a2::MaxPlus1<detail_a2::MaxPlus1<n1 + minor23, n2 + minor13>::value,
                          n3 + minor12>::value;
  // 分子 x/y/z（d の位置が入れ替わるだけで幅は同じ）
  static constexpr int numer =
      detail_a2::MaxPlus1<detail_a2::MaxPlus1<d2 + minor13, d1 + minor23>::value,
                          d3 + minor12>::value;
};

// SPEC 版0.7 §A2の表と一致することを静的に確かめる（4 順序すべて）。
static_assert(VertexWidth<SupportPlane, SupportPlane>::minor23 == 111, "A2 幅表 (support,support)");
static_assert(VertexWidth<SupportPlane, SupportPlane>::denom == 168, "A2 幅表 (support,support)");
static_assert(VertexWidth<SupportPlane, SupportPlane>::numer == 196, "A2 幅表 (support,support)");
static_assert(VertexWidth<EdgePlane, EdgePlane>::minor23 == 55, "A2 幅表 (edge,edge)");
static_assert(VertexWidth<EdgePlane, EdgePlane>::minor13 == 83, "A2 幅表 (edge,edge)");
static_assert(VertexWidth<EdgePlane, EdgePlane>::minor12 == 83, "A2 幅表 (edge,edge)");
static_assert(VertexWidth<EdgePlane, EdgePlane>::denom == 112, "A2 幅表 (edge,edge)");
static_assert(VertexWidth<EdgePlane, EdgePlane>::numer == 140, "A2 幅表 (edge,edge)");
static_assert(VertexWidth<EdgePlane, SupportPlane>::minor23 == 83, "A2 幅表 (edge,support)");
static_assert(VertexWidth<EdgePlane, SupportPlane>::minor13 == 111, "A2 幅表 (edge,support)");
static_assert(VertexWidth<EdgePlane, SupportPlane>::minor12 == 83, "A2 幅表 (edge,support)");
static_assert(VertexWidth<EdgePlane, SupportPlane>::denom == 140, "A2 幅表 (edge,support)");
static_assert(VertexWidth<EdgePlane, SupportPlane>::numer == 168, "A2 幅表 (edge,support)");
static_assert(VertexWidth<SupportPlane, EdgePlane>::minor23 == 83, "A2 幅表 (support,edge)");
static_assert(VertexWidth<SupportPlane, EdgePlane>::minor13 == 83, "A2 幅表 (support,edge)");
static_assert(VertexWidth<SupportPlane, EdgePlane>::minor12 == 111, "A2 幅表 (support,edge)");
static_assert(VertexWidth<SupportPlane, EdgePlane>::denom == 140, "A2 幅表 (support,edge)");
static_assert(VertexWidth<SupportPlane, EdgePlane>::numer == 168, "A2 幅表 (support,edge)");
// 返却は既存の HomogeneousPoint（分子 B196 / 分母 B168）。拡大だけで縮小は起きない。
static_assert(VertexWidth<SupportPlane, SupportPlane>::numer <= HomoCoord::bound_bits, "拡大方向");
static_assert(VertexWidth<SupportPlane, SupportPlane>::denom <= HomoDenom::bound_bits, "拡大方向");

// ---- 交点（支持 ＋ 境界 2 枚）------------------------------------------------
//
// A0 の intersect_3_planes と同じ評価順・同じ符号付き全式。違いは中間の型だけ。
template <class B2, class B3>
inline Fallible<HomogeneousPoint, IntersectError> intersect_support_bounds(const SupportPlane& s,
                                                                           const B2& q2,
                                                                           const B3& q3) {
  using F = Fallible<HomogeneousPoint, IntersectError>;
  using W = VertexWidth<B2, B3>;
  using M23 = BoundedInt<W::minor23>;
  using M13 = BoundedInt<W::minor13>;
  using M12 = BoundedInt<W::minor12>;

  const M23 bc23 = sub(mul(q2.b(), q3.c()), mul(q3.b(), q2.c()));
  const M13 bc13 = sub(mul(s.b(), q3.c()), mul(q3.b(), s.c()));
  const M12 bc12 = sub(mul(s.b(), q2.c()), mul(q2.b(), s.c()));
  const M23 ac23 = sub(mul(q2.a(), q3.c()), mul(q3.a(), q2.c()));
  const M13 ac13 = sub(mul(s.a(), q3.c()), mul(q3.a(), s.c()));
  const M12 ac12 = sub(mul(s.a(), q2.c()), mul(q2.a(), s.c()));
  const M23 ab23 = sub(mul(q2.a(), q3.b()), mul(q3.a(), q2.b()));
  const M13 ab13 = sub(mul(s.a(), q3.b()), mul(q3.a(), s.b()));
  const M12 ab12 = sub(mul(s.a(), q2.b()), mul(q2.a(), s.b()));

  const BoundedInt<W::denom> w = add(sub(mul(s.a(), bc23), mul(q2.a(), bc13)), mul(q3.a(), bc12));
  if (w.is_zero()) return F::failure(IntersectError::no_unique_intersection);

  const BoundedInt<W::numer> x = sub(sub(mul(q2.d(), bc13), mul(s.d(), bc23)), mul(q3.d(), bc12));
  const BoundedInt<W::numer> y = add(sub(mul(s.d(), ac23), mul(q2.d(), ac13)), mul(q3.d(), ac12));
  const BoundedInt<W::numer> z = sub(sub(mul(q2.d(), ab13), mul(s.d(), ab23)), mul(q3.d(), ab12));

  // 既存の検査済み型へ拡大して返す（BoundedInt の拡大変換。縮小は起きない）
  return F::success(HomogeneousPoint(HomoCoord(x), HomoCoord(y), HomoCoord(z), HomoDenom(w)));
}

namespace detail_a2 {

// 種別の組で 4 通りに分ける。中間幅は VertexWidth が型で持つ。
inline Fallible<HomogeneousPoint, IntersectError> intersect_pair(const SupportPlane& s,
                                                                 const PolygonBounds& b, int i,
                                                                 int j) {
  if (b.kind[i] == BoundKind::edge) {
    if (b.kind[j] == BoundKind::edge)
      return intersect_support_bounds(s, b.edges[b.index[i]], b.edges[b.index[j]]);
    return intersect_support_bounds(s, b.edges[b.index[i]], b.supports[b.index[j]]);
  }
  if (b.kind[j] == BoundKind::edge)
    return intersect_support_bounds(s, b.supports[b.index[i]], b.edges[b.index[j]]);
  return intersect_support_bounds(s, b.supports[b.index[i]], b.supports[b.index[j]]);
}

}  // namespace detail_a2

// ---- 頂点の列挙 --------------------------------------------------------------
//
// 成功なら n（＝ b.count）を返し、out[0..n-1] が有効になる。
// 契約（SPEC 版0.7 §A2）:
//   - capacity < n なら【計算も書込みもせず】insufficient_capacity。出力は変更しない。
//   - どこかの隣接対で交点が一意でなければ no_unique_intersection で【列挙全体】が失敗。
//     このとき部分出力は利用できない（全出力が不変であることは保証しない）。
//   - 成功時のみ n 個が有効。
inline Fallible<int, VertexEnumError> enumerate_vertices(const SupportPlane& s,
                                                         const PolygonBounds& b, VertexSlot* out,
                                                         int capacity) {
  using F = Fallible<int, VertexEnumError>;
  // 個数だけを見る（凸性・有界性の検査ではない）
  if (b.count < 3) return F::failure(VertexEnumError::too_few_bounds);
  // ★ 容量の検査は計算・書込みより前
  if (capacity < b.count) return F::failure(VertexEnumError::insufficient_capacity);

  for (int i = 0; i < b.count; ++i) {
    const int j = (i + 1 == b.count) ? 0 : i + 1;
    const Fallible<HomogeneousPoint, IntersectError> r = detail_a2::intersect_pair(s, b, i, j);
    if (!r.ok()) return F::failure(VertexEnumError::no_unique_intersection);
    out[i].assign(r.value());
  }
  return F::success(b.count);
}

}  // namespace ember

#endif  // EMBER_POLYGON_HPP
