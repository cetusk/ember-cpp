// A0 幾何演算: OP-1〜OP-5 と入口 H-7a/H-7b。
// 契約: docs/SPEC.md 版0.4 §2〜3、docs/ARITHMETIC_BOUNDS.md 版3 §1〜6、CODE_REVIEW CR-1/CR-2。
// 検査済み型（QuantizedPoint / SupportPlane / HomogeneousPoint）は入口・演算のみが生成でき、
// デフォルト構築・集成体初期化・構築後の変更を提供しない。
// 失敗理由の列挙は【失敗だけ】を表す（成功を表す値を持たない。CR-1）。
#ifndef EMBER_GEOMETRY_HPP
#define EMBER_GEOMETRY_HPP

#include "bounded_int.hpp"
#include "fallible.hpp"

namespace ember {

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
};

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
};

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

// ---- OP-5: 同次点の平面分類（ARITHMETIC_BOUNDS §5） --------------------------

inline int classify(const HomogeneousPoint& h, const SupportPlane& s) {
  BoundedInt<251> t1 = mul(h.x1(), s.a());  // 5.1
  BoundedInt<251> t2 = mul(h.x2(), s.b());
  BoundedInt<251> t3 = mul(h.x3(), s.c());
  BoundedInt<251> t4 = mul(h.x4(), s.d());  // 5.2
  BoundedInt<254> total = add(add(add(t1, t2), t3), t4);  // 5.3: 252、5.4: 253、5.5: 254
  return total.sign() * h.x4().sign();  // 5.6
}

}  // namespace ember

#endif  // EMBER_GEOMETRY_HPP
