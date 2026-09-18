#ifndef EMBER_TOOL_TEST_REGIONS_HPP
#define EMBER_TOOL_TEST_REGIONS_HPP

// ---- 期待する有理面領域との比較（R1）------------------------------------------
//
// ★ 体積と完全重複の検査だけでは被覆を保証できない。
//   期待する【有理座標の面片】と、その【期待外向き法線】を並べ、次を厳密に見る。
//
//   C1 包含・被覆: 出力 1 枚を「同じ幾何平面の全期待片」へ切り取った面積の合計が、
//                  その 1 枚自身の面積に等しい（またぎを受理し、はみ出しを拒否する）。
//   C2 総量:       期待片 1 つを「全出力」へ切り取った面積の合計が、その片の面積に等しい
//                  （★ 面が欠けていれば、ここで落ちる）。
//   C3 部分重複:   同じ幾何平面の出力どうしの交差面積が 0（★ 完全重複だけでなく部分重複も）。
//   C4 向き:       出力の支持法線が、期待外向き法線と【正の比例】（★ 反転を捕まえる）。
//   C5 巡回順:     自分の法線に対する 2 倍面積が正。
//
// ★ 期待片は【凸】であること（切り取りに半空間クリップを使うため）。非凸の期待域は
//   凸な片へ分けて並べる。
// ★ **出力多角形も凸であることを前提にする**（BSP の葉由来なので凸のはずだが、前提である）。
//   C2 は出力を、C3 は相手の出力を、それぞれ切り取り用の凸多角形として使う。
//   → 入口で【凸性を検査する】（各頂点の外積の符号が一定であること）。
// ★ 同じ幾何平面に載る期待片は、**同じ法線ベクトル**で与えること（C1 の倍率を 1 つで決めるため）。
// ★ `make_region` は整数頂点しか受けない。有理の切断点を書きたい場合は Region を直に組む。

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "gmp_oracle.hpp"
#include "tool_judge.hpp"

namespace tool_regions {

using Q3 = std::array<oracle::Q, 3>;

struct Region {
  oracle::Q n[3];              // 期待する外向き法線（比例のみ照合。正の倍率）
  std::vector<Q3> poly;        // 期待外向きに対して反時計回りの凸多角形
};

namespace detail {

inline oracle::Q q_from_i(long v) {
  oracle::Q q;
  mpq_set_si(q.v, v, 1);
  return q;
}

inline Q3 pt(long x, long y, long z) {
  Q3 p;
  p[0] = q_from_i(x);
  p[1] = q_from_i(y);
  p[2] = q_from_i(z);
  return p;
}

// n·x + d の符号（d は n·p0 から作る）
inline oracle::Q eval(const oracle::Q n[3], const oracle::Q& d, const Q3& p) {
  oracle::Q acc;
  mpq_set_ui(acc.v, 0, 1);
  for (int c = 0; c < 3; ++c) {
    oracle::Q t;
    mpq_mul(t.v, n[c].v, p[static_cast<std::size_t>(c)].v);
    mpq_add(acc.v, acc.v, t.v);
  }
  mpq_add(acc.v, acc.v, d.v);
  return acc;
}

// 半空間 n·x + d <= 0 で凸多角形を切る（★ 有理数のまま。Sutherland–Hodgman）
inline std::vector<Q3> clip_half(const std::vector<Q3>& in, const oracle::Q n[3],
                                 const oracle::Q& d) {
  std::vector<Q3> out;
  const std::size_t m = in.size();
  if (m == 0) return out;
  for (std::size_t i = 0; i < m; ++i) {
    const Q3& a = in[i];
    const Q3& b = in[(i + 1) % m];
    const oracle::Q fa = eval(n, d, a);
    const oracle::Q fb = eval(n, d, b);
    const int sa = mpq_sgn(fa.v);
    const int sb = mpq_sgn(fb.v);
    if (sa <= 0) out.push_back(a);
    if ((sa < 0 && sb > 0) || (sa > 0 && sb < 0)) {
      // 交点 = a + t (b - a)、t = fa / (fa - fb)
      oracle::Q den, t;
      mpq_sub(den.v, fa.v, fb.v);
      mpq_div(t.v, fa.v, den.v);
      Q3 p;
      for (int c = 0; c < 3; ++c) {
        oracle::Q diff, off;
        mpq_sub(diff.v, b[static_cast<std::size_t>(c)].v, a[static_cast<std::size_t>(c)].v);
        mpq_mul(off.v, diff.v, t.v);
        mpq_add(p[static_cast<std::size_t>(c)].v, a[static_cast<std::size_t>(c)].v, off.v);
      }
      out.push_back(p);
    }
  }
  return out;
}

// 凸多角形 poly を、凸多角形 by の各辺の内側半空間で切る（共平面である前提）
inline std::vector<Q3> clip_to_convex(const std::vector<Q3>& poly, const std::vector<Q3>& by,
                                      const oracle::Q nrm[3]) {
  std::vector<Q3> cur = poly;
  const std::size_t m = by.size();
  for (std::size_t i = 0; i < m && !cur.empty(); ++i) {
    const Q3& a = by[i];
    const Q3& b = by[(i + 1) % m];
    // 辺 a→b の外向き半空間: e = (b-a) × n。内部は e·x + d <= 0（d = -e·a）
    oracle::Q e[3], ab[3];
    for (int c = 0; c < 3; ++c)
      mpq_sub(ab[c].v, b[static_cast<std::size_t>(c)].v, a[static_cast<std::size_t>(c)].v);
    for (int c = 0; c < 3; ++c) {
      const int c1 = (c + 1) % 3, c2 = (c + 2) % 3;
      oracle::Q t1, t2;
      mpq_mul(t1.v, ab[c1].v, nrm[c2].v);
      mpq_mul(t2.v, ab[c2].v, nrm[c1].v);
      mpq_sub(e[c].v, t1.v, t2.v);
    }
    oracle::Q d;
    mpq_set_ui(d.v, 0, 1);
    for (int c = 0; c < 3; ++c) {
      oracle::Q t;
      mpq_mul(t.v, e[c].v, a[static_cast<std::size_t>(c)].v);
      mpq_add(d.v, d.v, t.v);
    }
    mpq_neg(d.v, d.v);
    cur = clip_half(cur, e, d);
  }
  return cur;
}

// 2 倍面積ベクトル · n（符号も大きさも厳密）
inline oracle::Q measure(const std::vector<Q3>& p, const oracle::Q n[3]) {
  oracle::Q acc;
  mpq_set_ui(acc.v, 0, 1);
  const std::size_t m = p.size();
  if (m < 3) return acc;
  for (std::size_t i = 0; i < m; ++i) {
    const Q3& u = p[i];
    const Q3& w = p[(i + 1) % m];
    for (int c = 0; c < 3; ++c) {
      const int c1 = (c + 1) % 3, c2 = (c + 2) % 3;
      oracle::Q t1, t2, dd;
      mpq_mul(t1.v, u[static_cast<std::size_t>(c1)].v, w[static_cast<std::size_t>(c2)].v);
      mpq_mul(t2.v, u[static_cast<std::size_t>(c2)].v, w[static_cast<std::size_t>(c1)].v);
      mpq_sub(dd.v, t1.v, t2.v);
      mpq_mul(dd.v, dd.v, n[c].v);
      mpq_add(acc.v, acc.v, dd.v);
    }
  }
  return acc;
}

// 同じ【幾何平面】か（係数の比例。符号は無視する）
inline bool same_plane(const oracle::PlaneRef& p, const oracle::PlaneRef& q) {
  const oracle::Z* pc[4] = {&p.a, &p.b, &p.c, &p.d};
  const oracle::Z* qc[4] = {&q.a, &q.b, &q.c, &q.d};
  int base = -1;
  for (int i = 0; i < 4 && base < 0; ++i)
    if (mpz_sgn(pc[i]->v) != 0 && mpz_sgn(qc[i]->v) != 0) base = i;
  if (base < 0) return false;
  for (int i = 0; i < 4; ++i) {
    oracle::Z l, r;
    mpz_mul(l.v, pc[i]->v, qc[base]->v);
    mpz_mul(r.v, qc[i]->v, pc[base]->v);
    if (mpz_cmp(l.v, r.v) != 0) return false;
  }
  return true;
}

// 法線が【正の比例】か（★ 反転を捕まえる）
inline bool positive_parallel(const oracle::Q a[3], const oracle::Q b[3]) {
  int base = -1;
  for (int i = 0; i < 3 && base < 0; ++i)
    if (mpq_sgn(a[i].v) != 0 && mpq_sgn(b[i].v) != 0) base = i;
  if (base < 0) return false;
  if (mpq_sgn(a[base].v) * mpq_sgn(b[base].v) <= 0) return false;  // ★ 符号が逆なら不可
  for (int i = 0; i < 3; ++i) {
    oracle::Q l, r;
    mpq_mul(l.v, a[i].v, b[base].v);
    mpq_mul(r.v, b[i].v, a[base].v);
    if (mpq_cmp(l.v, r.v) != 0) return false;
  }
  return true;
}

}  // namespace detail

struct RegionReport {
  bool ok;
  std::string err;
  int checked;
  int rational_vertices;  // ★ 既約分母が 1 より大きい頂点の数（有理切断が起きた証拠）
};

// ★ 出力（保存済みファイルを読み戻したもの）と、期待する有理面領域を突き合わせる。
inline RegionReport judge_regions(const tool_judge::Soup& s, const std::vector<Region>& regions) {
  RegionReport r;
  r.ok = false;
  r.checked = 0;
  r.rational_vertices = 0;
  if (!s.ok) { r.err = "soup not parsed"; return r; }
  if (s.polys.empty() && regions.empty()) { r.ok = true; return r; }

  // 出力の頂点を GMP で解き直す（tool_judge と同じ規約）
  std::vector<std::vector<Q3>> pts;
  std::vector<oracle::PlaneRef> sref;
  std::vector<std::array<oracle::Q, 3>> snrm;
  for (std::size_t i = 0; i < s.polys.size(); ++i) {
    const tool_judge::Poly& p = s.polys[i];
    if (p.support_index < 0 || p.support_index >= static_cast<int>(s.supports.size())) {
      r.err = "support index"; return r;
    }
    // ★ 境界索引の範囲（これを落とすと範囲外参照になる）
    for (std::size_t k = 0; k < p.index.size(); ++k) {
      const int lim = (p.kind[k] == 's') ? static_cast<int>(s.supports.size())
                                         : static_cast<int>(s.edges.size());
      if (p.index[k] < 0 || p.index[k] >= lim) { r.err = "bound index out of range"; return r; }
    }
    const tool_judge::PlaneCoef& sp = s.supports[static_cast<std::size_t>(p.support_index)];
    oracle::PlaneRef sr;
    mpz_set(sr.a.v, sp.a.v); mpz_set(sr.b.v, sp.b.v);
    mpz_set(sr.c.v, sp.c.v); mpz_set(sr.d.v, sp.d.v);
    std::array<oracle::Q, 3> nn;
    mpq_set_z(nn[0].v, sp.a.v); mpq_set_z(nn[1].v, sp.b.v); mpq_set_z(nn[2].v, sp.c.v);
    const int n = static_cast<int>(p.kind.size());
    std::vector<Q3> vs;
    for (int k = 0; k < n; ++k) {
      const int j = (k + 1 == n) ? 0 : k + 1;
      const tool_judge::PlaneCoef& b1 =
          (p.kind[k] == 's') ? s.supports[static_cast<std::size_t>(p.index[k])]
                             : s.edges[static_cast<std::size_t>(p.index[k])];
      const tool_judge::PlaneCoef& b2 =
          (p.kind[j] == 's') ? s.supports[static_cast<std::size_t>(p.index[j])]
                             : s.edges[static_cast<std::size_t>(p.index[j])];
      oracle::PlaneRef r1, r2;
      mpz_set(r1.a.v, b1.a.v); mpz_set(r1.b.v, b1.b.v); mpz_set(r1.c.v, b1.c.v); mpz_set(r1.d.v, b1.d.v);
      mpz_set(r2.a.v, b2.a.v); mpz_set(r2.b.v, b2.b.v); mpz_set(r2.c.v, b2.c.v); mpz_set(r2.d.v, b2.d.v);
      std::optional<std::array<oracle::Q, 3>> v = oracle::solve_intersection(sr, r1, r2);
      if (!v.has_value()) { r.err = "no unique intersection"; return r; }
      vs.push_back(*v);
    }
    // ★ 出力の凸性（切り取りの前提）。外積の符号が一定であること。
    if (vs.size() >= 3) {
      int sign = 0;
      for (std::size_t k = 0; k < vs.size(); ++k) {
        const Q3& a = vs[k];
        const Q3& b = vs[(k + 1) % vs.size()];
        const Q3& c2 = vs[(k + 2) % vs.size()];
        oracle::Q acc2;
        mpq_set_ui(acc2.v, 0, 1);
        for (int cc = 0; cc < 3; ++cc) {
          const int c1 = (cc + 1) % 3, cx = (cc + 2) % 3;
          oracle::Q u1, u2, w1, w2, t1, t2, dd;
          mpq_sub(u1.v, b[static_cast<std::size_t>(c1)].v, a[static_cast<std::size_t>(c1)].v);
          mpq_sub(u2.v, b[static_cast<std::size_t>(cx)].v, a[static_cast<std::size_t>(cx)].v);
          mpq_sub(w1.v, c2[static_cast<std::size_t>(c1)].v, b[static_cast<std::size_t>(c1)].v);
          mpq_sub(w2.v, c2[static_cast<std::size_t>(cx)].v, b[static_cast<std::size_t>(cx)].v);
          mpq_mul(t1.v, u1.v, w2.v);
          mpq_mul(t2.v, u2.v, w1.v);
          mpq_sub(dd.v, t1.v, t2.v);
          mpq_mul(dd.v, dd.v, nn[static_cast<std::size_t>(cc)].v);
          mpq_add(acc2.v, acc2.v, dd.v);
        }
        const int sg = mpq_sgn(acc2.v);
        if (sg == 0) continue;
        if (sign == 0) sign = sg;
        else if (sign != sg) { r.err = "output polygon not convex"; return r; }
      }
    }
    // ★ 有理切断の証拠: 既約分母が 1 より大きい成分を持つ頂点を数える
    for (std::size_t k = 0; k < vs.size(); ++k) {
      bool frac = false;
      for (int c = 0; c < 3 && !frac; ++c)
        if (mpz_cmp_ui(mpq_denref(vs[k][static_cast<std::size_t>(c)].v), 1) != 0) frac = true;
      if (frac) ++r.rational_vertices;
    }
    pts.push_back(vs);
    sref.push_back(sr);
    snrm.push_back(nn);
  }

  // 期待片の平面を PlaneRef 化（n·x + d = 0、d = -n·p0）
  std::vector<oracle::PlaneRef> rref;
  for (std::size_t i = 0; i < regions.size(); ++i) {
    if (regions[i].poly.size() < 3) { r.err = "region has < 3 vertices"; return r; }
    oracle::Q d;
    mpq_set_ui(d.v, 0, 1);
    for (int c = 0; c < 3; ++c) {
      oracle::Q t;
      mpq_mul(t.v, regions[i].n[c].v, regions[i].poly[0][static_cast<std::size_t>(c)].v);
      mpq_add(d.v, d.v, t.v);
    }
    mpq_neg(d.v, d.v);
    oracle::PlaneRef pr;
    // ★ 期待の n と d は整数で与える前提（分母 1）。そうでなければ拒否する。
    for (int c = 0; c < 3; ++c) {
      if (mpz_cmp_ui(mpq_denref(regions[i].n[c].v), 1) != 0) { r.err = "region normal not integral"; return r; }
    }
    if (mpz_cmp_ui(mpq_denref(d.v), 1) != 0) { r.err = "region offset not integral"; return r; }
    mpz_set(pr.a.v, mpq_numref(regions[i].n[0].v));
    mpz_set(pr.b.v, mpq_numref(regions[i].n[1].v));
    mpz_set(pr.c.v, mpq_numref(regions[i].n[2].v));
    mpz_set(pr.d.v, mpq_numref(d.v));
    rref.push_back(pr);
  }

  // ---- C1 / C4 / C5: 出力 1 枚ごと ----
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const oracle::Q own = detail::measure(pts[i], snrm[i].data());
    if (mpq_sgn(own.v) <= 0) { r.err = "C5: cyclic order not positive"; return r; }
    oracle::Q acc;
    mpq_set_ui(acc.v, 0, 1);
    bool matched = false;
    for (std::size_t g = 0; g < regions.size(); ++g) {
      if (!detail::same_plane(sref[i], rref[g])) continue;
      if (!detail::positive_parallel(snrm[i].data(), regions[g].n)) {
        r.err = "C4: normal not positively parallel to expected"; return r;
      }
      matched = true;
      const std::vector<Q3> cl = detail::clip_to_convex(pts[i], regions[g].poly, regions[g].n);
      if (cl.size() >= 3) {
        const oracle::Q m = detail::measure(cl, regions[g].n);
        mpq_add(acc.v, acc.v, m.v);
      }
    }
    if (!matched) { r.err = "C1: no expected region on this plane"; return r; }
    // ★ own は自分の法線基準、acc は期待法線基準。正の比例なので倍率をそろえて比べる。
    //   期待法線 g と支持法線 s が k 倍（k>0）なら own = k * acc になる。
    //   比較は「own * |n_g| 成分」ではなく、比例定数を消して交差積で行う。
    //   ここでは同じ平面の最初の期待片の法線を基準にする。
    bool ratio_ok = false;
    for (std::size_t g = 0; g < regions.size() && !ratio_ok; ++g) {
      if (!detail::same_plane(sref[i], rref[g])) continue;
      int base = -1;
      for (int c = 0; c < 3 && base < 0; ++c)
        if (mpq_sgn(regions[g].n[c].v) != 0) base = c;
      if (base < 0) break;
      oracle::Q k;
      mpq_div(k.v, snrm[i][static_cast<std::size_t>(base)].v, regions[g].n[base].v);
      oracle::Q scaled;
      mpq_mul(scaled.v, acc.v, k.v);
      if (mpq_cmp(own.v, scaled.v) != 0) { r.err = "C1: coverage mismatch (sticks out)"; return r; }
      ratio_ok = true;
    }
    if (!ratio_ok) { r.err = "C1: cannot compare coverage"; return r; }
    ++r.checked;
  }

  // ---- C3: 同じ幾何平面の出力どうしの交差面積が 0（★ 部分重複も捕まえる）----
  for (std::size_t i = 0; i < pts.size(); ++i)
    for (std::size_t j = i + 1; j < pts.size(); ++j) {
      if (!detail::same_plane(sref[i], sref[j])) continue;
      const std::vector<Q3> cl = detail::clip_to_convex(pts[i], pts[j], snrm[j].data());
      if (cl.size() < 3) continue;
      const oracle::Q m = detail::measure(cl, snrm[i].data());
      if (mpq_sgn(m.v) != 0) { r.err = "C3: overlapping output on the same plane"; return r; }
    }

  // ---- C2: 期待片ごとの総量（★ 面が欠けていればここで落ちる）----
  //   ★ C3（重なり 0）の【後】に置く。合計で覆いを測る形は、重なりが無いことを前提にしている。
  for (std::size_t g = 0; g < regions.size(); ++g) {
    const oracle::Q want = detail::measure(regions[g].poly, regions[g].n);
    oracle::Q acc;
    mpq_set_ui(acc.v, 0, 1);
    for (std::size_t i = 0; i < pts.size(); ++i) {
      if (!detail::same_plane(sref[i], rref[g])) continue;
      const std::vector<Q3> cl = detail::clip_to_convex(regions[g].poly, pts[i], snrm[i].data());
      if (cl.size() >= 3) {
        const oracle::Q m = detail::measure(cl, regions[g].n);
        mpq_add(acc.v, acc.v, m.v);
      }
    }
    if (mpq_cmp(want.v, acc.v) != 0) { r.err = "C2: region not fully covered"; return r; }
  }

  r.ok = true;
  return r;
}

// 便利: 整数の頂点から期待片を作る
inline Region make_region(long nx, long ny, long nz,
                          const std::vector<std::array<long, 3>>& verts) {
  Region g;
  g.n[0] = detail::q_from_i(nx);
  g.n[1] = detail::q_from_i(ny);
  g.n[2] = detail::q_from_i(nz);
  for (std::size_t i = 0; i < verts.size(); ++i)
    g.poly.push_back(detail::pt(verts[i][0], verts[i][1], verts[i][2]));
  return g;
}

}  // namespace tool_regions

#endif  // EMBER_TOOL_TEST_REGIONS_HPP
