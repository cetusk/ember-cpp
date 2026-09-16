// GMP 独立正解器（SPEC 版0.4 §6.1、CODE_REVIEW CR-4）。
// - 被検体からは生の肢列（raw_limb）だけを読み、符号の復元も正解器側で最上位生肢から行う
//   （被検体の is_negative_raw 等の符号ヘルパーを使わない）。
// - 64 ビット値の GMP への変換は mpz_import 経由で行い、long / unsigned long の幅
//   （LLP64 では 32 ビット）に依存しない。
// - 三平面交点は mpq のガウス消去（被検体と同じ余因子展開の GMP 化ではない）。
// - 分類は独立に求めた有理座標を元の平面方程式へ代入した符号。
// 試験コードは算術コアと違い、確保・例外を使ってよい。
#ifndef EMBER_TESTS_GMP_ORACLE_HPP
#define EMBER_TESTS_GMP_ORACLE_HPP

#include <gmp.h>

#include <array>
#include <cstdint>
#include <optional>

#include "ember/bounded_int.hpp"

namespace oracle {

// RAII 最小ラッパ
struct Z {
  mpz_t v;
  Z() { mpz_init(v); }
  Z(const Z& o) { mpz_init_set(v, o.v); }
  Z& operator=(const Z& o) {
    mpz_set(v, o.v);
    return *this;
  }
  ~Z() { mpz_clear(v); }
};
struct Q {
  mpq_t v;
  Q() { mpq_init(v); }
  Q(const Q& o) {
    mpq_init(v);
    mpq_set(v, o.v);
  }
  Q& operator=(const Q& o) {
    mpq_set(v, o.v);
    return *this;
  }
  ~Q() { mpq_clear(v); }
};

// uint64 -> mpz（long 幅に依存しない）
inline Z z_from_u64(std::uint64_t u) {
  Z r;
  mpz_import(r.v, 1, -1, sizeof(std::uint64_t), 0, 0, &u);
  return r;
}
// int64 -> mpz（INT64_MIN も含め正確。long 幅に依存しない）
inline Z z_from_i64(std::int64_t s) {
  if (s >= 0) return z_from_u64(static_cast<std::uint64_t>(s));
  // s < 0: u = s + 2^64 を取り込んで 2^64 を引く
  Z r = z_from_u64(static_cast<std::uint64_t>(s));
  Z p;
  mpz_ui_pow_ui(p.v, 2, 64);
  mpz_sub(r.v, r.v, p.v);
  return r;
}

// BoundedInt -> mpz。生の肢列だけを読み、符号は最上位生肢のビット 63 から正解器側で復元する。
template <int B>
inline Z to_mpz(const ember::BoundedInt<B>& x) {
  constexpr int k = ember::BoundedInt<B>::limb_count;
  std::uint64_t limbs[k];
  for (int i = 0; i < k; ++i) limbs[i] = x.raw_limb(i);
  Z r;
  mpz_import(r.v, static_cast<size_t>(k), -1, sizeof(std::uint64_t), 0, 0, limbs);
  const bool negative = (limbs[k - 1] >> 63) != 0;  // 2 の補数の符号ビット（正解器側で判定）
  if (negative) {
    Z m;
    mpz_ui_pow_ui(m.v, 2, static_cast<unsigned long>(64 * k));
    mpz_sub(r.v, r.v, m.v);
  }
  return r;
}

// 正解器側の平面表現
struct PlaneRef {
  Z a, b, c, d;
};

inline PlaneRef plane_ref(std::int64_t a, std::int64_t b, std::int64_t c, const Z& d) {
  PlaneRef p;
  p.a = z_from_i64(a);
  p.b = z_from_i64(b);
  p.c = z_from_i64(c);
  mpz_set(p.d.v, d.v);
  return p;
}

// 三点からの平面（GMP で外積・内積を直接計算。int64 入力）
inline PlaneRef plane_from_points_ref(const std::array<std::int64_t, 3>& p,
                                      const std::array<std::int64_t, 3>& q,
                                      const std::array<std::int64_t, 3>& r) {
  Z e1[3], e2[3];
  for (int i = 0; i < 3; ++i) {
    e1[i] = z_from_i64(q[i]);
    Z t = z_from_i64(p[i]);
    mpz_sub(e1[i].v, e1[i].v, t.v);
    e2[i] = z_from_i64(r[i]);
    mpz_sub(e2[i].v, e2[i].v, t.v);
  }
  PlaneRef out;
  Z t1, t2;
  auto crossc = [&](int i, int j, mpz_t dst) {
    mpz_mul(t1.v, e1[i].v, e2[j].v);
    mpz_mul(t2.v, e1[j].v, e2[i].v);
    mpz_sub(dst, t1.v, t2.v);
  };
  crossc(1, 2, out.a.v);
  crossc(2, 0, out.b.v);
  crossc(0, 1, out.c.v);
  // d = -(n·p)
  Z acc, t;
  mpz_set_ui(acc.v, 0);
  const mpz_t* n[3] = {&out.a.v, &out.b.v, &out.c.v};
  for (int i = 0; i < 3; ++i) {
    Z pi = z_from_i64(p[i]);
    mpz_mul(t.v, *n[i], pi.v);
    mpz_add(acc.v, acc.v, t.v);
  }
  mpz_neg(out.d.v, acc.v);
  return out;
}

// 三平面の交点: mpq のガウス消去。特異なら nullopt。
inline std::optional<std::array<Q, 3>> solve_intersection(const PlaneRef& p1, const PlaneRef& p2,
                                                          const PlaneRef& p3) {
  Q m[3][4];
  const PlaneRef* ps[3] = {&p1, &p2, &p3};
  for (int i = 0; i < 3; ++i) {
    mpq_set_z(m[i][0].v, ps[i]->a.v);
    mpq_set_z(m[i][1].v, ps[i]->b.v);
    mpq_set_z(m[i][2].v, ps[i]->c.v);
    mpq_set_z(m[i][3].v, ps[i]->d.v);
    mpq_neg(m[i][3].v, m[i][3].v);  // 右辺 -d
  }
  Q f, t;
  for (int col = 0; col < 3; ++col) {
    int piv = -1;
    for (int i = col; i < 3; ++i)
      if (mpq_sgn(m[i][col].v) != 0) {
        piv = i;
        break;
      }
    if (piv < 0) return std::nullopt;
    if (piv != col)
      for (int j = 0; j < 4; ++j) mpq_swap(m[col][j].v, m[piv][j].v);
    for (int i = 0; i < 3; ++i) {
      if (i == col || mpq_sgn(m[i][col].v) == 0) continue;
      mpq_div(f.v, m[i][col].v, m[col][col].v);
      for (int j = 0; j < 4; ++j) {
        mpq_mul(t.v, f.v, m[col][j].v);
        mpq_sub(m[i][j].v, m[i][j].v, t.v);
      }
    }
  }
  std::array<Q, 3> sol;
  for (int i = 0; i < 3; ++i) {
    if (mpq_sgn(m[i][i].v) == 0) return std::nullopt;
    mpq_div(sol[static_cast<size_t>(i)].v, m[i][3].v, m[i][i].v);
  }
  return sol;
}

// 有理点を平面方程式に代入した符号（分類の正解器）
inline int classify_ref(const std::array<Q, 3>& pos, const PlaneRef& s) {
  Q acc, t, coef;
  mpq_set_si(acc.v, 0, 1);
  const mpz_t* ns[3] = {&s.a.v, &s.b.v, &s.c.v};
  for (int i = 0; i < 3; ++i) {
    mpq_set_z(coef.v, *ns[i]);
    mpq_mul(t.v, coef.v, pos[static_cast<size_t>(i)].v);
    mpq_add(acc.v, acc.v, t.v);
  }
  mpq_set_z(coef.v, s.d.v);
  mpq_add(acc.v, acc.v, coef.v);
  return mpq_sgn(acc.v);
}

// O-1: 重心座標（A1 の独立正解器。SPEC 版0.6 §A1の幅と受入範囲）。
//   q = l0*p0 + l1*p1 + l2*p2、l0+l1+l2 = 1 の 4x3 系を mpq のガウス消去（部分ピボット選択）
//   で解く。被検体は整数の外積・内積で符号を出すので、経路が異なる。
//   q が支持平面上に無ければ系が両立しないので nullopt を返す（これも独立な検査になる）。
inline std::optional<std::array<Q, 3>> solve_barycentric(const std::array<std::int64_t, 3>& p0,
                                                         const std::array<std::int64_t, 3>& p1,
                                                         const std::array<std::int64_t, 3>& p2,
                                                         const std::array<Q, 3>& q) {
  // 行 0: 和の制約、行 1..3: 各座標
  Q m[4][4];
  for (int j = 0; j < 3; ++j) mpq_set_si(m[0][j].v, 1, 1);
  mpq_set_si(m[0][3].v, 1, 1);
  const std::array<std::int64_t, 3>* ps[3] = {&p0, &p1, &p2};
  for (int r = 0; r < 3; ++r) {
    for (int j = 0; j < 3; ++j) {
      Z c = z_from_i64((*ps[j])[static_cast<size_t>(r)]);  // long 幅に依存しない
      mpq_set_z(m[r + 1][j].v, c.v);
      mpq_canonicalize(m[r + 1][j].v);
    }
    mpq_set(m[r + 1][3].v, q[static_cast<size_t>(r)].v);
  }
  Q f, t;
  int row = 0;
  int pivot_row[3] = {-1, -1, -1};
  for (int col = 0; col < 3 && row < 4; ++col) {
    int piv = -1;
    for (int i = row; i < 4; ++i)
      if (mpq_sgn(m[i][col].v) != 0) {
        piv = i;
        break;
      }
    if (piv < 0) return std::nullopt;  // 退化（共線など）
    if (piv != row)
      for (int j = 0; j < 4; ++j) mpq_swap(m[row][j].v, m[piv][j].v);
    for (int i = 0; i < 4; ++i) {
      if (i == row || mpq_sgn(m[i][col].v) == 0) continue;
      mpq_div(f.v, m[i][col].v, m[row][col].v);
      for (int j = 0; j < 4; ++j) {
        mpq_mul(t.v, f.v, m[row][j].v);
        mpq_sub(m[i][j].v, m[i][j].v, t.v);
      }
    }
    pivot_row[col] = row;
    ++row;
  }
  // 残りの行がすべて 0 = 0 でなければ両立しない（q が支持平面上に無い）
  for (int i = row; i < 4; ++i)
    if (mpq_sgn(m[i][3].v) != 0) return std::nullopt;
  std::array<Q, 3> sol;
  for (int c = 0; c < 3; ++c) {
    const int r = pivot_row[c];
    if (r < 0 || mpq_sgn(m[r][c].v) == 0) return std::nullopt;
    mpq_div(sol[static_cast<size_t>(c)].v, m[r][3].v, m[r][c].v);
  }
  return sol;
}

// 平面方程式への同次点の残差 a*x1+b*x2+c*x3+d*x4（== 0 なら平面上）
inline Z residual(const PlaneRef& s, const Z& x1, const Z& x2, const Z& x3, const Z& x4) {
  Z acc, t;
  mpz_set_ui(acc.v, 0);
  const mpz_t* ns[4] = {&s.a.v, &s.b.v, &s.c.v, &s.d.v};
  const Z* xs[4] = {&x1, &x2, &x3, &x4};
  for (int i = 0; i < 4; ++i) {
    mpz_mul(t.v, *ns[i], xs[i]->v);
    mpz_add(acc.v, acc.v, t.v);
  }
  return acc;
}

}  // namespace oracle

#endif  // EMBER_TESTS_GMP_ORACLE_HPP
