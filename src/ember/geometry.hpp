// A0 幾何演算: OP-1〜OP-5 と入口 H-7a/H-7b。
// 契約: docs/SPEC.md 版0.4 §2〜3、docs/ARITHMETIC_BOUNDS.md 版3 §1〜6、CODE_REVIEW CR-1/CR-2。
// 検査済み型（QuantizedPoint / SupportPlane / HomogeneousPoint）は入口・演算のみが生成でき、
// デフォルト構築・集成体初期化・構築後の変更を提供しない。
// 失敗理由の列挙は【失敗だけ】を表す（成功を表す値を持たない。CR-1）。
#ifndef EMBER_GEOMETRY_HPP
#define EMBER_GEOMETRY_HPP

#include <cfloat>
#include <climits>
#include <limits>

#include "bounded_int.hpp"
#include "fallible.hpp"

// 浮動小数点フィルタの厳密 IEEE-754 binary64 静的ゲート（単体インクルード時も保護）
#if defined(__FAST_MATH__) && __FAST_MATH__
#error "ember: -ffast-math 系のビルドは strict binary64 フィルタ契約に反する"
#endif
#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__
#error "ember: -ffinite-math-only は非有限の検査を消すため使えない"
#endif
#if defined(__ASSOCIATIVE_MATH__) && __ASSOCIATIVE_MATH__
#error "ember: 再結合を許す最適化はフィルタ誤差上界に反する"
#endif

namespace ember {

static_assert(FLT_EVAL_METHOD == 0, "ember: double の中間精度が binary64 でない");
static_assert(std::numeric_limits<double>::is_iec559, "ember: double が IEC 559 でない");
static_assert(std::numeric_limits<double>::radix == 2, "ember: double の基数が 2 でない");
static_assert(std::numeric_limits<double>::digits == 53, "ember: double の仮数が 53 ビットでない");
static_assert(std::numeric_limits<double>::max_exponent == 1024, "ember: max_exponent が 1024 でない");
static_assert(sizeof(double) * CHAR_BIT == 64, "ember: double が 64 ビットでない");

// A0-INPUT の上界（SPEC §0.2）。V = 2^26-1、N = 8V^2（55 ビット、int64 に収まる）。
// D = 24V^3（83 ビット）は Entry::plane_offset_limit_d() が厳密に構成する。
constexpr std::int64_t kCoordLimitV = (static_cast<std::int64_t>(1) << 26) - 1;  // 67,108,863
constexpr std::int64_t kNormalLimitN = 8 * kCoordLimitV * kCoordLimitV;

using Coord = BoundedInt<26>;          // 行 0: 入力成分
using NormalComp = BoundedInt<55>;     // 行 1.3
using PlaneOffset = BoundedInt<83>;    // 行 1.6
using EvalValue = BoundedInt<84>;      // 行 3.4
using HomoCoord = BoundedInt<196>;     // 行 4.8
using HomoDenom = BoundedInt<168>;     // 行 4.5

// A1（SPEC 版0.6 §A1・§A1の幅と受入範囲）。V=2^26-1。
// ne は高々 2 成分が非零で各成分 |ne| <= 2V、de の部分積 <= 2V^2、和 <= 4V^2、
// 範囲内整数点での辺評価 <= 8V^2。A0 の型は拡大しない。
using EdgeNormalComp = BoundedInt<27>;  // |ne_i| <= 2V
using EdgeOffset = BoundedInt<54>;      // |de|   <= 4V^2
using EdgeEvalValue = BoundedInt<55>;   // |ne・q + de| <= 8V^2
// E1（SPEC 版0.9 §A4の型と幅）: EdgePlane による同次点の分類。
// B196×B27 の積 B223 を零軸以外の 2 成分で計算し、和 B224 に B168×B54 の積 B222 を足して B225。
using EdgeClassifyValue = BoundedInt<225>;

// ---- 失敗理由（失敗だけを列挙。SPEC §2.3〜2.4、CR-1） -------------------------

enum class PointEntryError : unsigned char { out_of_range };
enum class PlaneEntryError : unsigned char { out_of_range, degenerate_plane };
enum class PlaneFromPointsError : unsigned char { degenerate_points };
enum class IntersectError : unsigned char { no_unique_intersection };

// ---- 検査済み型 -------------------------------------------------------------

class QuantizedPoint {
 public:
  const Coord& x() const { return x_; }
  const Coord& y() const { return y_; }
  const Coord& z() const { return z_; }

 private:
  QuantizedPoint(const Coord& x, const Coord& y, const Coord& z) : x_(x), y_(y), z_(z) {}
  Coord x_, y_, z_;
  friend struct Entry;  // H-7a のみが生成
};

class SupportPlane {
 public:
  const NormalComp& a() const { return a_; }
  const NormalComp& b() const { return b_; }
  const NormalComp& c() const { return c_; }
  const PlaneOffset& d() const { return d_; }

 private:
  SupportPlane(const NormalComp& a, const NormalComp& b, const NormalComp& c, const PlaneOffset& d)
      : a_(a), b_(b), c_(c), d_(d) {}
  NormalComp a_, b_, c_;
  PlaneOffset d_;
  friend struct Entry;  // H-7b
  friend Fallible<SupportPlane, PlaneFromPointsError> plane_from_points(const QuantizedPoint&,
                                                                        const QuantizedPoint&,
                                                                        const QuantizedPoint&);
  // A3（SPEC 版0.8 §A3）: 検査済み平面の全係数を反転する。任意係数の無検査入口にはしない。
  friend SupportPlane negate_plane(const SupportPlane&);
};

// A3: 符号反転。束縛が対称なので法線 B55 / 定数 B83 を維持する（幅は変わらない）。
inline SupportPlane negate_plane(const SupportPlane& s) {
  return SupportPlane(neg(s.a()), neg(s.b()), neg(s.c()), neg(s.d()));
}

class TrianglePlanes;
class EdgePlane;
class HomogeneousPoint;
Fallible<TrianglePlanes, PlaneFromPointsError> triangle_planes_from_points(const QuantizedPoint&,
                                                                          const QuantizedPoint&,
                                                                          const QuantizedPoint&);
// A2（SPEC 版0.7 §A2）: 支持平面 ＋ 境界平面 2 枚の交点。定義は polygon.hpp。
// 境界の種別で中間幅が変わるので、境界の型で実体化する。
template <class B2, class B3>
Fallible<HomogeneousPoint, IntersectError> intersect_support_bounds(const SupportPlane& s,
                                                                    const B2& q2, const B3& q3);

class HomogeneousPoint {
 public:
  const HomoCoord& x1() const { return x1_; }
  const HomoCoord& x2() const { return x2_; }
  const HomoCoord& x3() const { return x3_; }
  const HomoDenom& x4() const { return x4_; }  // 事後条件: 非零

 private:
  HomogeneousPoint(const HomoCoord& x1, const HomoCoord& x2, const HomoCoord& x3, const HomoDenom& x4)
      : x1_(x1), x2_(x2), x3_(x3), x4_(x4) {}
  HomoCoord x1_, x2_, x3_;
  HomoDenom x4_;
  friend Fallible<HomogeneousPoint, IntersectError> intersect_3_planes(const SupportPlane&,
                                                                       const SupportPlane&,
                                                                       const SupportPlane&);
  // A2: 境界平面を混ぜた交点も検査済み型を作れるようにする（生成経路は限定したまま）
  template <class B2, class B3>
  friend Fallible<HomogeneousPoint, IntersectError> intersect_support_bounds(const SupportPlane&,
                                                                             const B2&, const B3&);
};

// A1: 整数三角形の辺平面。生成は triangle_planes_from_points だけが行う。
// 不変条件: axis() の成分は零。内部は非正（SPEC 版0.6 §A1）。
class EdgePlane {
 public:
  const EdgeNormalComp& a() const { return a_; }
  const EdgeNormalComp& b() const { return b_; }
  const EdgeNormalComp& c() const { return c_; }
  const EdgeOffset& d() const { return d_; }
  int axis() const { return axis_; }  // 0,1,2。この成分だけが必ず零

 private:
  EdgePlane(const EdgeNormalComp& a, const EdgeNormalComp& b, const EdgeNormalComp& c,
            const EdgeOffset& d, int axis)
      : a_(a), b_(b), c_(c), d_(d), axis_(axis) {}
  EdgeNormalComp a_, b_, c_;
  EdgeOffset d_;
  int axis_;
  friend class TrianglePlanes;
  friend struct Entry;
  // E2: 検査済みの辺平面の全係数を反転する（同幅・零軸を保つ）
  friend EdgePlane negate_plane(const EdgePlane&);
  friend Fallible<TrianglePlanes, PlaneFromPointsError> triangle_planes_from_points(
      const QuantizedPoint&, const QuantizedPoint&, const QuantizedPoint&);
};

// A1: 支持平面 1 枚と、巡回辺 (0,1),(1,2),(2,0) の辺平面 3 枚。
class TrianglePlanes {
 public:
  const SupportPlane& support() const { return support_; }
  // i は 0,1,2。辺 (i, (i+1)%3) に対応する
  const EdgePlane& edge(int i) const { return edges_[i]; }

 private:
  TrianglePlanes(const SupportPlane& s, const EdgePlane& e0, const EdgePlane& e1,
                 const EdgePlane& e2)
      : support_(s), edges_{e0, e1, e2} {}
  SupportPlane support_;
  EdgePlane edges_[3];
  friend Fallible<TrianglePlanes, PlaneFromPointsError> triangle_planes_from_points(
      const QuantizedPoint&, const QuantizedPoint&, const QuantizedPoint&);
};

// ---- 検査つき縮小（A5-R1）------------------------------------------------------
//
// 広い型の値を狭い型へ【検査付きで】移す。縮小の暗黙変換はコンパイル時に禁止されているので、
// 生の肢を読んで try_from_limbs に渡す（超過肢の符号拡張の整合も向こうが見る）。
// ★ 値が収まらなければ false。呼出側が範囲を先に検査していても、ここは省かない。
template <int A, int B>
inline bool try_narrow(const BoundedInt<A>& src, BoundedInt<B>* out) {
  std::uint64_t raw[BoundedInt<A>::limb_count];
  for (int i = 0; i < BoundedInt<A>::limb_count; ++i) raw[i] = src.raw_limb(i);
  return BoundedInt<B>::try_from_limbs(raw, BoundedInt<A>::limb_count, *out);
}

// ---- H-7a / H-7b: 検査つき入口（ARITHMETIC_BOUNDS §6） -----------------------

struct Entry {
  // D = 24 * V^3 を厳密に構成（幅: 26 ->(mul) 52 ->(mul) 78 ->(mul 5bit) 83）
  static BoundedInt<83> plane_offset_limit_d() {
    Coord v = Coord::from_i64_trusted(kCoordLimitV);
    BoundedInt<52> v2 = mul(v, v);
    BoundedInt<78> v3 = mul(v2, v);
    BoundedInt<5> c24 = BoundedInt<5>::from_i64_trusted(24);
    return mul(v3, c24);
  }

  // H-7a: 整数点。範囲検査は生値のまま両側比較（abs・符号反転を先に行わない）
  static Fallible<QuantizedPoint, PointEntryError> make_point(std::int64_t x, std::int64_t y,
                                                              std::int64_t z) {
    using F = Fallible<QuantizedPoint, PointEntryError>;
    if (x < -kCoordLimitV || x > kCoordLimitV || y < -kCoordLimitV || y > kCoordLimitV ||
        z < -kCoordLimitV || z > kCoordLimitV)
      return F::failure(PointEntryError::out_of_range);
    return F::success(QuantizedPoint(Coord::from_i64_trusted(x), Coord::from_i64_trusted(y),
                                     Coord::from_i64_trusted(z)));
  }

  // H-7b: 試験用平面。d は 2 の補数 128 ビット（hi, lo）。
  // 検査順は固定: 1. 範囲（|n_i| <= N かつ |d| <= D）→ 2. 零法線。両方違反なら out_of_range。
  static Fallible<SupportPlane, PlaneEntryError> make_test_plane(std::int64_t nx, std::int64_t ny,
                                                                 std::int64_t nz, std::int64_t d_hi,
                                                                 std::uint64_t d_lo) {
    using F = Fallible<SupportPlane, PlaneEntryError>;
    // 1a. 法線の範囲（生値のまま両側比較）
    if (nx < -kNormalLimitN || nx > kNormalLimitN || ny < -kNormalLimitN || ny > kNormalLimitN ||
        nz < -kNormalLimitN || nz > kNormalLimitN)
      return F::failure(PlaneEntryError::out_of_range);
    // 1b. d の範囲: 生の 2 肢を検査つきで 83 ビット束縛へ、さらに |d| <= D
    std::uint64_t raw[2] = {d_lo, static_cast<std::uint64_t>(d_hi)};
    PlaneOffset d;
    if (!PlaneOffset::try_from_limbs(raw, 2, d)) return F::failure(PlaneEntryError::out_of_range);
    BoundedInt<83> dmax = plane_offset_limit_d();
    if (compare(d, dmax) > 0 || compare(d, neg(dmax)) < 0)
      return F::failure(PlaneEntryError::out_of_range);
    // 2. 零法線は「無効な平面」（範囲違反ではない。SPEC §2.3 行 2）
    if (nx == 0 && ny == 0 && nz == 0) return F::failure(PlaneEntryError::degenerate_plane);
    return F::success(SupportPlane(NormalComp::from_i64_trusted(nx), NormalComp::from_i64_trusted(ny),
                                   NormalComp::from_i64_trusted(nz), d));
  }

  // N = 8 * V^2 を厳密に構成（幅: 26 ->(mul) 52 ->(mul 4bit) 56）。
  // ★ 型上の幅は 56 だが値は 55 ビット（N = 2^55 - 2^30 + 8）。比較は異幅どうしで取れる。
  static BoundedInt<56> normal_limit_n() {
    Coord v = Coord::from_i64_trusted(kCoordLimitV);
    BoundedInt<52> v2 = mul(v, v);
    BoundedInt<4> c8 = BoundedInt<4>::from_i64_trusted(8);
    return mul(v2, c8);
  }

  // A5-R1（SPEC 版0.12）: 補助平面の製品入口。広い型の係数を【広いまま】検査してから縮める。
  // 検査順は make_test_plane と同じ: 1. 範囲（|n_i| <= N かつ |d| <= D）→ 2. 零法線。
  // ★ 幅の上限を型で縛る（BN <= 168 は同次点の分母、BD <= 196 は分子が要求する最大）。
  //   任意の B512 を受ける入口にはしない（SPEC 版0.12・草案 §12.1）。
  template <int BN, int BD>
  static Fallible<SupportPlane, PlaneEntryError> make_plane(const BoundedInt<BN>& nx,
                                                            const BoundedInt<BN>& ny,
                                                            const BoundedInt<BN>& nz,
                                                            const BoundedInt<BD>& d) {
    static_assert(BN >= 1 && BN <= 168, "ember: make_plane の法線幅は 1..168");
    static_assert(BD >= 1 && BD <= 196, "ember: make_plane の定数項幅は 1..196");
    using F = Fallible<SupportPlane, PlaneEntryError>;
    const BoundedInt<56> nmax = normal_limit_n();
    const BoundedInt<56> nmin = neg(nmax);
    const BoundedInt<83> dmax = plane_offset_limit_d();
    const BoundedInt<83> dmin = neg(dmax);
    // 1. 範囲（広いまま両側比較。縮めてから見ない）
    if (compare(nx, nmax) > 0 || compare(nx, nmin) < 0) return F::failure(PlaneEntryError::out_of_range);
    if (compare(ny, nmax) > 0 || compare(ny, nmin) < 0) return F::failure(PlaneEntryError::out_of_range);
    if (compare(nz, nmax) > 0 || compare(nz, nmin) < 0) return F::failure(PlaneEntryError::out_of_range);
    if (compare(d, dmax) > 0 || compare(d, dmin) < 0) return F::failure(PlaneEntryError::out_of_range);
    // 2. 零法線（範囲違反ではない）
    if (nx.is_zero() && ny.is_zero() && nz.is_zero())
      return F::failure(PlaneEntryError::degenerate_plane);
    // 3. 検査付きに縮める。★ 1 を通っていれば必ず成功するが、黙って信用しない。
    NormalComp a, b, c;
    PlaneOffset dd;
    if (!try_narrow(nx, &a) || !try_narrow(ny, &b) || !try_narrow(nz, &c) || !try_narrow(d, &dd))
      return F::failure(PlaneEntryError::out_of_range);
    return F::success(SupportPlane(a, b, c, dd));
  }

  // E3: 厳密スープ再入力・GPU パック復元用の検査つき EdgePlane 入口。
  // 契約: axis in {0,1,2}、|n_i| <= 2V、|d| <= 4V^2、axis 成分 == 0、非零法線。
  static Fallible<EdgePlane, PlaneEntryError> make_edge_plane(std::int64_t a, std::int64_t b,
                                                              std::int64_t c, std::int64_t d,
                                                              int axis) {
    using F = Fallible<EdgePlane, PlaneEntryError>;
    if (axis < 0 || axis > 2) return F::failure(PlaneEntryError::out_of_range);
    constexpr std::int64_t kEdgeNMax = 2 * kCoordLimitV;
    constexpr std::int64_t kEdgeDMax = 4 * kCoordLimitV * kCoordLimitV;
    if (a < -kEdgeNMax || a > kEdgeNMax || b < -kEdgeNMax || b > kEdgeNMax ||
        c < -kEdgeNMax || c > kEdgeNMax || d < -kEdgeDMax || d > kEdgeDMax)
      return F::failure(PlaneEntryError::out_of_range);
    if ((axis == 0 && a != 0) || (axis == 1 && b != 0) || (axis == 2 && c != 0))
      return F::failure(PlaneEntryError::out_of_range);
    if (a == 0 && b == 0 && c == 0) return F::failure(PlaneEntryError::degenerate_plane);
    EdgeNormalComp ea, eb, ec;
    EdgeOffset ed;
    if (!EdgeNormalComp::try_from_i64(a, ea) || !EdgeNormalComp::try_from_i64(b, eb) ||
        !EdgeNormalComp::try_from_i64(c, ec) || !EdgeOffset::try_from_i64(d, ed))
      return F::failure(PlaneEntryError::out_of_range);
    return F::success(EdgePlane(ea, eb, ec, ed, axis));
  }
};

// ---- OP-1: 三点から平面（ARITHMETIC_BOUNDS §1） ------------------------------

inline Fallible<SupportPlane, PlaneFromPointsError> plane_from_points(const QuantizedPoint& p,
                                                                      const QuantizedPoint& q,
                                                                      const QuantizedPoint& r) {
  using F = Fallible<SupportPlane, PlaneFromPointsError>;
  // 1.1: 辺の差（B=27）
  BoundedInt<27> e1x = sub(q.x(), p.x()), e1y = sub(q.y(), p.y()), e1z = sub(q.z(), p.z());
  BoundedInt<27> e2x = sub(r.x(), p.x()), e2y = sub(r.y(), p.y()), e2z = sub(r.z(), p.z());
  // 1.2〜1.3: 外積（積項 B=54、成分 B=55）
  BoundedInt<55> nx = sub(mul(e1y, e2z), mul(e1z, e2y));
  BoundedInt<55> ny = sub(mul(e1z, e2x), mul(e1x, e2z));
  BoundedInt<55> nz = sub(mul(e1x, e2y), mul(e1y, e2x));
  if (nx.is_zero() && ny.is_zero() && nz.is_zero())
    return F::failure(PlaneFromPointsError::degenerate_points);
  // 1.4〜1.6: 定数項 offset = -(n·p)（積項 81、部分和 82、和 83）
  BoundedInt<81> t1 = mul(nx, p.x()), t2 = mul(ny, p.y()), t3 = mul(nz, p.z());
  BoundedInt<83> d = neg(add(add(t1, t2), t3));
  return F::success(SupportPlane(nx, ny, nz, d));
}

// ---- OP-2: 平行性（ARITHMETIC_BOUNDS §2） ------------------------------------

inline bool are_planes_parallel(const SupportPlane& p, const SupportPlane& q) {
  // 法線外積の 3 成分がすべて零か（2.1: B=110、2.2: B=111）
  BoundedInt<111> cx = sub(mul(p.b(), q.c()), mul(p.c(), q.b()));
  BoundedInt<111> cy = sub(mul(p.c(), q.a()), mul(p.a(), q.c()));
  BoundedInt<111> cz = sub(mul(p.a(), q.b()), mul(p.b(), q.a()));
  return cx.is_zero() && cy.is_zero() && cz.is_zero();
}

// A5（SPEC 版0.10）: 混合型の平行判定。法線外積の 3 成分の零判定。
// ★ 既存の support/support（積 B110・差 B111）と同じ形で、幅だけが型に従って決まる。
//   SE: mul(B55,B27)=B82 → 差 B83 ／ EE: mul(B27,B27)=B54 → 差 B55。
//   ★ 辺平面は axis() 成分が零だが、外積の式はその事実に依存しない（零を掛けるだけ）。
inline bool are_planes_parallel(const SupportPlane& p, const EdgePlane& q) {
  BoundedInt<83> cx = sub(mul(p.b(), q.c()), mul(p.c(), q.b()));
  BoundedInt<83> cy = sub(mul(p.c(), q.a()), mul(p.a(), q.c()));
  BoundedInt<83> cz = sub(mul(p.a(), q.b()), mul(p.b(), q.a()));
  return cx.is_zero() && cy.is_zero() && cz.is_zero();
}

inline bool are_planes_parallel(const EdgePlane& p, const SupportPlane& q) {
  return are_planes_parallel(q, p);  // 外積の反転は零性を変えない
}

inline bool are_planes_parallel(const EdgePlane& p, const EdgePlane& q) {
  BoundedInt<55> cx = sub(mul(p.b(), q.c()), mul(p.c(), q.b()));
  BoundedInt<55> cy = sub(mul(p.c(), q.a()), mul(p.a(), q.c()));
  BoundedInt<55> cz = sub(mul(p.a(), q.b()), mul(p.b(), q.a()));
  return cx.is_zero() && cy.is_zero() && cz.is_zero();
}

// ---- OP-3: 整数点での平面評価（ARITHMETIC_BOUNDS §3） ------------------------

inline EvalValue evaluate_at_integer_point(const SupportPlane& s, const QuantizedPoint& p) {
  BoundedInt<81> t1 = mul(s.a(), p.x()), t2 = mul(s.b(), p.y()), t3 = mul(s.c(), p.z());
  BoundedInt<83> dot = add(add(t1, t2), t3);
  return add(dot, s.d());  // B=84
}

// ---- OP-4: 三平面の交点（ARITHMETIC_BOUNDS §4。符号付き Cramer） --------------

inline Fallible<HomogeneousPoint, IntersectError> intersect_3_planes(const SupportPlane& p1,
                                                                     const SupportPlane& p2,
                                                                     const SupportPlane& p3) {
  using F = Fallible<HomogeneousPoint, IntersectError>;
  using M = BoundedInt<111>;  // 4.2: 2x2 小行列式
  M bc23 = sub(mul(p2.b(), p3.c()), mul(p3.b(), p2.c()));
  M bc13 = sub(mul(p1.b(), p3.c()), mul(p3.b(), p1.c()));
  M bc12 = sub(mul(p1.b(), p2.c()), mul(p2.b(), p1.c()));
  M ac23 = sub(mul(p2.a(), p3.c()), mul(p3.a(), p2.c()));
  M ac13 = sub(mul(p1.a(), p3.c()), mul(p3.a(), p1.c()));
  M ac12 = sub(mul(p1.a(), p2.c()), mul(p2.a(), p1.c()));
  M ab23 = sub(mul(p2.a(), p3.b()), mul(p3.a(), p2.b()));
  M ab13 = sub(mul(p1.a(), p3.b()), mul(p3.a(), p1.b()));
  M ab12 = sub(mul(p1.a(), p2.b()), mul(p2.a(), p1.b()));
  // 分母 w = a1*bc23 - a2*bc13 + a3*bc12（4.3: 166、4.4: 167、4.5: 168）
  BoundedInt<168> w = add(sub(mul(p1.a(), bc23), mul(p2.a(), bc13)), mul(p3.a(), bc12));
  if (w.is_zero()) return F::failure(IntersectError::no_unique_intersection);
  // 分子（4.6: 194、4.7: 195、4.8: 196。ARITHMETIC_BOUNDS §4 の符号付き全式）
  BoundedInt<196> x = sub(sub(mul(p2.d(), bc13), mul(p1.d(), bc23)), mul(p3.d(), bc12));
  BoundedInt<196> y = add(sub(mul(p1.d(), ac23), mul(p2.d(), ac13)), mul(p3.d(), ac12));
  BoundedInt<196> z = sub(sub(mul(p2.d(), ab13), mul(p1.d(), ab23)), mul(p3.d(), ab12));
  return F::success(HomogeneousPoint(x, y, z, w));
}

// ---- A1: 整数三角形から辺平面（SPEC 版0.6 §A1） ------------------------------

namespace detail_a1 {

// 添字で座標を選ぶ。A0 の型に新しい公開メンバを足さないため、ここで解決する。
inline const Coord& coord_at(const QuantizedPoint& p, int i) {
  return i == 0 ? p.x() : (i == 1 ? p.y() : p.z());
}

// axis() の成分は零なので、非零になりうる 2 つの添字を返す。
inline void other_axes(int k, int& i1, int& i2) {
  i1 = (k == 0) ? 1 : 0;
  i2 = (k == 2) ? 1 : 2;
}

}  // namespace detail_a1

// 整数三角形 (p0,p1,p2) から支持平面と 3 枚の辺平面を作る。
// 共線・重複は plane_from_points と同じ失敗を返し、有効な辺を部分的に返さない。
inline Fallible<TrianglePlanes, PlaneFromPointsError> triangle_planes_from_points(
    const QuantizedPoint& p0, const QuantizedPoint& p1, const QuantizedPoint& p2) {
  using F = Fallible<TrianglePlanes, PlaneFromPointsError>;
  Fallible<SupportPlane, PlaneFromPointsError> sp = plane_from_points(p0, p1, p2);
  if (!sp.ok()) return F::failure(PlaneFromPointsError::degenerate_points);
  const SupportPlane& s = sp.value();

  // 軸 k: 支持法線の絶対値最大成分。同点は小さい添字（x,y,z の順）。
  const NormalComp n[3] = {s.a(), s.b(), s.c()};
  NormalComp an[3];
  for (int i = 0; i < 3; ++i) an[i] = (n[i].sign() < 0) ? neg(n[i]) : n[i];
  int k = 0;
  for (int i = 1; i < 3; ++i)
    if (compare(an[i], an[k]) > 0) k = i;  // 真に大きいときだけ更新 = 同点は小さい添字

  // ne = -sign(n[k]) * (axis[k] x e)。sign(n[k]) > 0 のとき外積を反転する。
  // n[k] は非零（零法線は plane_from_points が失敗させている）。
  const bool negate_cross = (n[k].sign() > 0);

  const QuantizedPoint* pts[3] = {&p0, &p1, &p2};
  EdgeNormalComp ne[3][3];  // [辺][成分]
  EdgeOffset de[3];
  int i1 = 0, i2 = 0;
  detail_a1::other_axes(k, i1, i2);

  for (int t = 0; t < 3; ++t) {
    const QuantizedPoint& pi = *pts[t];
    const QuantizedPoint& pj = *pts[(t + 1) % 3];
    // 辺の差（B=27）
    const EdgeNormalComp ex = sub(pj.x(), pi.x());
    const EdgeNormalComp ey = sub(pj.y(), pi.y());
    const EdgeNormalComp ez = sub(pj.z(), pi.z());
    // axis[k] x e。成分は ±e の成分、k 番目は必ず零（B=27 のまま）
    EdgeNormalComp c0, c1, c2;  // 既定構築は零
    if (k == 0) {        // (1,0,0) x e = (0, -ez, ey)
      c1 = neg(ez);
      c2 = ey;
    } else if (k == 1) {  // (0,1,0) x e = (ez, 0, -ex)
      c0 = ez;
      c2 = neg(ex);
    } else {              // (0,0,1) x e = (-ey, ex, 0)
      c0 = neg(ey);
      c1 = ex;
    }
    if (negate_cross) {
      c0 = neg(c0);
      c1 = neg(c1);
      c2 = neg(c2);
    }
    ne[t][0] = c0;
    ne[t][1] = c1;
    ne[t][2] = c2;
    // de = -(ne・pi)。零成分を掛けないので積は 2 項だけ（部分積 B=53、和 B=54）
    const BoundedInt<53> u1 = mul(ne[t][i1], detail_a1::coord_at(pi, i1));
    const BoundedInt<53> u2 = mul(ne[t][i2], detail_a1::coord_at(pi, i2));
    de[t] = neg(add(u1, u2));
  }

  return F::success(TrianglePlanes(
      s, EdgePlane(ne[0][0], ne[0][1], ne[0][2], de[0], k),
      EdgePlane(ne[1][0], ne[1][1], ne[1][2], de[1], k),
      EdgePlane(ne[2][0], ne[2][1], ne[2][2], de[2], k)));
}

// A1: 範囲内整数点での辺平面の評価。内部は非正、厳密な内点は負。
// axis() の成分は零なので 2 項だけを積む（部分積 B=53、和 B=54、+de で B=55）。
inline EdgeEvalValue evaluate_at_integer_point(const EdgePlane& e, const QuantizedPoint& p) {
  int i1 = 0, i2 = 0;
  detail_a1::other_axes(e.axis(), i1, i2);
  const EdgeNormalComp* comp[3] = {&e.a(), &e.b(), &e.c()};
  const BoundedInt<53> t1 = mul(*comp[i1], detail_a1::coord_at(p, i1));
  const BoundedInt<53> t2 = mul(*comp[i2], detail_a1::coord_at(p, i2));
  return add(add(t1, t2), e.d());  // B=54 -> B=55
}

// ---- OP-5: 同次点の平面分類（ARITHMETIC_BOUNDS §5 + Track I-2 厳密 FP フィルタ）-----

namespace detail_fp_filter {

// キャンセル無し BoundedInt<B> -> binary64 変換（|v| < 2^B, B <= 196）。
// 任意の IEEE-754 丸めモードで相対誤差 <= 6 * 2^-52、符号完全一致、非溢れ・非非正規化を保証。
template <int B>
inline double to_double_no_cancel(const BoundedInt<B>& v) {
  constexpr int k = BoundedInt<B>::limb_count;
  if constexpr (k == 1) {
    return static_cast<double>(static_cast<std::int64_t>(v.raw_limb(0)));
  } else {
    // 上位 2 有効肢からの非打消し変換（neg 不要、相対誤差 < 5e-16 << 1e-12）
    const bool is_neg = v.is_negative_raw();
    const std::uint64_t ext = is_neg ? ~static_cast<std::uint64_t>(0) : 0ULL;
    int top = k - 1;
    while (top > 0 && v.raw_limb(top) == ext &&
           (((v.raw_limb(top - 1) >> 63) != 0) == is_neg)) {
      --top;
    }
    if (top == 0) {
      return static_cast<double>(static_cast<std::int64_t>(v.raw_limb(0)));
    }
    constexpr double kPow64 = 18446744073709551616.0;  // 2^64（binary64 で厳密）
    double acc = static_cast<double>(static_cast<std::int64_t>(v.raw_limb(top))) * kPow64 +
                 static_cast<double>(v.raw_limb(top - 1));
    for (int i = top - 2; i >= 0; --i) {
      acc *= kPow64;
    }
    return acc;
  }
}

inline double dabs(double x) { return (x < 0.0) ? -x : x; }

// 単一軸成分のみの SupportPlane に対する 2 段階判定（2 項 FP フィルタ + 厳密縮約幅経路、EMBER §4.5.5）。
inline int classify_axis(const HomoCoord& x_axis, const NormalComp& n_axis,
                         const HomoDenom& w, const PlaneOffset& d) {
  const std::int64_t nv = static_cast<std::int64_t>(n_axis.raw_limb(0));
  if (d.is_zero()) {
    const int sx = x_axis.sign();
    if (sx == 0) return 0;
    return ((nv > 0) ? sx : -sx) * w.sign();
  }
  const double dw = to_double_no_cancel(w);
  if (dw != 0.0) {
    const double p1 = to_double_no_cancel(x_axis) * static_cast<double>(nv);
    const double p4 = dw * to_double_no_cancel(d);
    const double val = p1 + p4;
    const double err = (dabs(p1) + dabs(p4)) * 1e-12;
    if (val > err) return (dw > 0.0) ? 1 : -1;
    if (val < -err) return (dw > 0.0) ? -1 : 1;
  }
  BoundedInt<251> t1;
  if (nv == 1) t1 = BoundedInt<251>(x_axis);
  else if (nv == -1) t1 = BoundedInt<251>(neg(x_axis));
  else t1 = mul(x_axis, n_axis);
  const BoundedInt<251> t4 = mul(w, d);
  const BoundedInt<252> total = add(t1, t4);
  return total.sign() * w.sign();
}

}  // namespace detail_fp_filter

inline int classify(const HomogeneousPoint& h, const SupportPlane& s) {
  // 軸平行平面（セル分割平面・箱面・軸経路平面）を先に 2 項経路へ分岐（EMBER §4.5.5）
  if (s.b().is_zero() && s.c().is_zero())
    return detail_fp_filter::classify_axis(h.x1(), s.a(), h.x4(), s.d());
  if (s.a().is_zero() && s.c().is_zero())
    return detail_fp_filter::classify_axis(h.x2(), s.b(), h.x4(), s.d());
  if (s.a().is_zero() && s.b().is_zero())
    return detail_fp_filter::classify_axis(h.x3(), s.c(), h.x4(), s.d());
  // Stage 1: 誤差上界付き binary64 高速フィルタ（任意丸めモードで数学的誤判定ゼロ）。
  // 最悪相対誤差 < 20 * 2^-52 (< 5e-15) に対し 200 倍以上の安全率 1e-12 で判定する。
  {
    const double dw = detail_fp_filter::to_double_no_cancel(h.x4());
    if (dw != 0.0) {
      const double p1 = detail_fp_filter::to_double_no_cancel(h.x1()) *
                        detail_fp_filter::to_double_no_cancel(s.a());
      const double p2 = detail_fp_filter::to_double_no_cancel(h.x2()) *
                        detail_fp_filter::to_double_no_cancel(s.b());
      const double p3 = detail_fp_filter::to_double_no_cancel(h.x3()) *
                        detail_fp_filter::to_double_no_cancel(s.c());
      const double p4 = dw * detail_fp_filter::to_double_no_cancel(s.d());
      const double val = (p1 + p2) + (p3 + p4);
      const double mag = detail_fp_filter::dabs(p1) + detail_fp_filter::dabs(p2) +
                         detail_fp_filter::dabs(p3) + detail_fp_filter::dabs(p4);
      const double err = mag * 1e-12;
      if (val > err) return (dw > 0.0) ? 1 : -1;
      if (val < -err) return (dw > 0.0) ? -1 : 1;
    }
  }
  // Stage 2: 一般平面の完全厳密 BoundedInt<254> 経路
  BoundedInt<251> t1 = mul(h.x1(), s.a());  // 5.1
  BoundedInt<251> t2 = mul(h.x2(), s.b());
  BoundedInt<251> t3 = mul(h.x3(), s.c());
  BoundedInt<251> t4 = mul(h.x4(), s.d());  // 5.2
  BoundedInt<254> total = add(add(add(t1, t2), t3), t4);  // 5.3: 252、5.4: 253、5.5: 254
  return total.sign() * h.x4().sign();  // 5.6
}

// ---- E1: EdgePlane による同次点の分類（SPEC 版0.9 §A4 + Track I-2 厳密 FP フィルタ）---
//
// axis() の成分は零なので、非零 2 成分だけを積む（A1・A2 と同じ理由）。
// 符号の規約は A0 の classify と同じ（残差の符号 × 分母の符号）。
inline int classify(const HomogeneousPoint& h, const EdgePlane& e) {
  int i1 = 0, i2 = 0;
  detail_a1::other_axes(e.axis(), i1, i2);
  const EdgeNormalComp* comp[3] = {&e.a(), &e.b(), &e.c()};
  const HomoCoord* x[3] = {&h.x1(), &h.x2(), &h.x3()};
  // Stage 1: 誤差上界付き binary64 高速フィルタ（任意丸めモードで数学的誤判定ゼロ）
  {
    const double dw = detail_fp_filter::to_double_no_cancel(h.x4());
    if (dw != 0.0) {
      const double p1 = detail_fp_filter::to_double_no_cancel(*x[i1]) *
                        detail_fp_filter::to_double_no_cancel(*comp[i1]);
      const double p2 = detail_fp_filter::to_double_no_cancel(*x[i2]) *
                        detail_fp_filter::to_double_no_cancel(*comp[i2]);
      const double p4 = dw * detail_fp_filter::to_double_no_cancel(e.d());
      const double val = (p1 + p2) + p4;
      const double mag = detail_fp_filter::dabs(p1) + detail_fp_filter::dabs(p2) +
                         detail_fp_filter::dabs(p4);
      const double err = mag * 1e-12;
      if (val > err) return (dw > 0.0) ? 1 : -1;
      if (val < -err) return (dw > 0.0) ? -1 : 1;
    }
  }
  // Stage 2: 完全厳密 BoundedInt<225> 経路
  const BoundedInt<223> t1 = mul(*x[i1], *comp[i1]);
  const BoundedInt<223> t2 = mul(*x[i2], *comp[i2]);
  const BoundedInt<222> t4 = mul(h.x4(), e.d());
  const EdgeClassifyValue total = add(add(t1, t2), t4);  // B224 -> B225
  return total.sign() * h.x4().sign();
}

// ---- E2: EdgePlane の符号反転（同幅。零軸を保つ） -----------------------------
inline EdgePlane negate_plane(const EdgePlane& e) {
  // neg(0) == 0 なので axis() の成分は零のまま。幅も B27 / B54 のまま。
  return EdgePlane(neg(e.a()), neg(e.b()), neg(e.c()), neg(e.d()), e.axis());
}

// ---- 保守的純整数 AABB（浮動小数点不使用・偽の離隔ゼロ保証）----------------------
//
// 同次点 (x, y, z, w) の各座標 x/w に対し、整数区間 [lo, hi] を
//   lo <= x/w <= hi  （実数上で常に成立）
// となるように純整数シフト・除算のみで算出する。表現範囲を超える場合は bounded=false
// （無界扱い → aabb_disjoint は常に false）へ安全に倒す。
struct FaceAabb {
  std::int64_t lo[3];
  std::int64_t hi[3];
  bool bounded;
};

namespace detail_aabb {

inline int msb_u64(std::uint64_t v) {
  int r = 0;
  if (v >> 32) { v >>= 32; r += 32; }
  if (v >> 16) { v >>= 16; r += 16; }
  if (v >> 8) { v >>= 8; r += 8; }
  if (v >> 4) { v >>= 4; r += 4; }
  if (v >> 2) { v >>= 2; r += 2; }
  if (v >> 1) { r += 1; }
  return r;
}

// 非零絶対値 mag の最上位 1 ビット位置（0 始まり）。零なら -1。
template <int B>
inline int msb_pos(const BoundedInt<B>& mag) {
  for (int i = BoundedInt<B>::limb_count - 1; i >= 0; --i) {
    const std::uint64_t w = mag.raw_limb(i);
    if (w != 0) return i * 64 + msb_u64(w);
  }
  return -1;
}

// floor(mag / 2^shift) を uint64_t として取り出す（呼出側が msb_pos(mag) - shift <= 61 を保証）。
template <int B>
inline std::uint64_t extract_u64_shifted(const BoundedInt<B>& mag, int shift) {
  const int limb_idx = shift / 64;
  const int bit_off = shift % 64;
  std::uint64_t res = 0;
  if (limb_idx < BoundedInt<B>::limb_count) res = mag.raw_limb(limb_idx) >> bit_off;
  if (bit_off != 0 && limb_idx + 1 < BoundedInt<B>::limb_count)
    res |= mag.raw_limb(limb_idx + 1) << (64 - bit_off);
  return res;
}

// 実数 x/w を包含する整数区間 [*out_lo, *out_hi] を算出する。
// 失敗（w == 0 または商が 2^62 級に大きい）時は false を返す。
inline bool coord_interval(const HomoCoord& x, const HomoDenom& w, std::int64_t* out_lo,
                           std::int64_t* out_hi) {
  const int sw = w.sign();
  if (sw == 0) return false;
  const int sx = x.sign();
  if (sx == 0) {
    *out_lo = 0;
    *out_hi = 0;
    return true;
  }
  const bool neg_val = (sx != sw);
  const HomoCoord ax = (sx < 0) ? neg(x) : x;
  const HomoDenom aw = (sw < 0) ? neg(w) : w;
  const int msb_w = msb_pos(aw);
  const int msb_x = msb_pos(ax);
  if (msb_w < 0 || msb_x < 0) return false;

  const int shift = (msb_w > 30) ? (msb_w - 30) : 0;
  if (msb_x - shift >= 62) return false;

  std::uint64_t q_lo = 0;
  std::uint64_t q_hi = 0;
  if (shift == 0) {
    const std::uint64_t x_hi = ax.raw_limb(0);
    const std::uint64_t w_hi = aw.raw_limb(0);  // 1 <= w_hi < 2^31
    q_lo = x_hi / w_hi;
    q_hi = (x_hi + (w_hi - 1u)) / w_hi;  // x_hi < 2^62, w_hi < 2^31 ゆえ非溢れ
  } else {
    const std::uint64_t w_hi = extract_u64_shifted(aw, shift);  // 2^30 <= w_hi < 2^31
    const std::uint64_t x_hi = (msb_x >= shift) ? extract_u64_shifted(ax, shift) : 0ULL;
    // x_hi * 2^shift <= |x| < (x_hi + 1) * 2^shift, w_hi * 2^shift <= |w| < (w_hi + 1) * 2^shift
    // よって floor(x_hi / (w_hi + 1)) <= |x|/|w| <= ceil((x_hi + 1) / w_hi) = floor((x_hi + w_hi) / w_hi)
    q_lo = x_hi / (w_hi + 1u);
    q_hi = (x_hi + w_hi) / w_hi;  // x_hi < 2^62, w_hi < 2^31 ゆえ非溢れ
  }
  // q_hi <= x_hi + 1 <= 2^62 < INT64_MAX ゆえ負符号反転も INT64_MIN に達しない
  if (!neg_val) {
    *out_lo = static_cast<std::int64_t>(q_lo);
    *out_hi = static_cast<std::int64_t>(q_hi);
  } else {
    *out_lo = -static_cast<std::int64_t>(q_hi);
    *out_hi = -static_cast<std::int64_t>(q_lo);
  }
  return true;
}

}  // namespace detail_aabb

inline FaceAabb aabb_unbounded() {
  FaceAabb b;
  for (int i = 0; i < 3; ++i) {
    b.lo[i] = std::numeric_limits<std::int64_t>::min();
    b.hi[i] = std::numeric_limits<std::int64_t>::max();
  }
  b.bounded = false;
  return b;
}

inline FaceAabb point_aabb(const HomogeneousPoint& p) {
  FaceAabb b;
  const HomoCoord* coords[3] = {&p.x1(), &p.x2(), &p.x3()};
  for (int i = 0; i < 3; ++i) {
    if (!detail_aabb::coord_interval(*coords[i], p.x4(), &b.lo[i], &b.hi[i]))
      return aabb_unbounded();
  }
  b.bounded = true;
  return b;
}

inline FaceAabb aabb_union(const FaceAabb& a, const FaceAabb& b) {
  if (!a.bounded || !b.bounded) return aabb_unbounded();
  FaceAabb r;
  for (int i = 0; i < 3; ++i) {
    r.lo[i] = (a.lo[i] < b.lo[i]) ? a.lo[i] : b.lo[i];
    r.hi[i] = (a.hi[i] > b.hi[i]) ? a.hi[i] : b.hi[i];
  }
  r.bounded = true;
  return r;
}

// 厳密不等号による保守的離隔判定（境界接触・1 点接触でも false を返し偽離隔を起こさない）。
inline bool aabb_disjoint(const FaceAabb& a, const FaceAabb& b) {
  if (!a.bounded || !b.bounded) return false;
  return a.hi[0] < b.lo[0] || b.hi[0] < a.lo[0] || a.hi[1] < b.lo[1] || b.hi[1] < a.lo[1] ||
         a.hi[2] < b.lo[2] || b.hi[2] < a.lo[2];
}

}  // namespace ember

#endif  // EMBER_GEOMETRY_HPP
