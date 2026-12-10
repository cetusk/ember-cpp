// A0 算術コア: 固定幅符号付き整数 BoundedInt<B>
// 契約: docs/SPEC.md 版0.4 §2〜4、docs/ARITHMETIC_BOUNDS.md 版3 §7〜8。
// 型不変条件: |値| <= 2^B - 1。格納は ceil((B+1)/64) 肢の uint64_t（2 の補数、リトルエンディアン）。
// 算術コアの制約: 動的確保・例外・可変グローバル状態を持たない。__int128 や処理系組込みを使わない。
#ifndef EMBER_BOUNDED_INT_HPP
#define EMBER_BOUNDED_INT_HPP

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace ember {

struct Entry;  // 検査つき入口（geometry.hpp）。trusted 生成の唯一の権限者。

namespace detail {

// 64+64+carry -> (和, carry)。carry_out は {0,1}（ARITHMETIC_BOUNDS §8.2 の c1/c2 排他性による）
inline std::uint64_t add64(std::uint64_t a, std::uint64_t b, unsigned& carry) {
  std::uint64_t t = a + b;
  unsigned c1 = (t < a) ? 1u : 0u;
  std::uint64_t s = t + carry;
  unsigned c2 = (s < t) ? 1u : 0u;
  carry = c1 + c2;
  return s;
}

// 64-64-borrow -> (差, borrow)。borrow_out は {0,1}
inline std::uint64_t sub64(std::uint64_t a, std::uint64_t b, unsigned& borrow) {
  std::uint64_t t = a - b;
  unsigned c1 = (a < b) ? 1u : 0u;
  std::uint64_t s = t - borrow;
  unsigned c2 = (t < static_cast<std::uint64_t>(borrow)) ? 1u : 0u;
  borrow = c1 + c2;
  return s;
}

// 64x64 -> 128 の可搬な乗算核（ARITHMETIC_BOUNDS §8.3。32 ビット分割、固定シフトのみ）。
// hi の安全性は carry_mid の場合分けで証明済み（同 §8.3）。
inline void mul64(std::uint64_t a, std::uint64_t b, std::uint64_t& lo, std::uint64_t& hi) {
  const std::uint64_t mask = 0xFFFFFFFFu;
  std::uint64_t a0 = a & mask, a1 = a >> 32;
  std::uint64_t b0 = b & mask, b1 = b >> 32;
  std::uint64_t p00 = a0 * b0, p01 = a0 * b1, p10 = a1 * b0, p11 = a1 * b1;
  std::uint64_t mid = p01 + p10;
  std::uint64_t carry_mid = (mid < p01) ? 1u : 0u;
  std::uint64_t lo_t = p00 + (mid << 32);
  std::uint64_t c_lo = (lo_t < p00) ? 1u : 0u;
  lo = lo_t;
  hi = p11 + (mid >> 32) + (carry_mid << 32) + c_lo;
}

}  // namespace detail

// B: 値のビット長束縛（|v| <= 2^B - 1）。格納幅は導出（束縛が型に載る。ARITHMETIC_BOUNDS §7）
template <int B>
class BoundedInt {
  static_assert(B >= 1 && B <= 512, "ember: BoundedInt bound out of supported range");

 public:
  static constexpr int bound_bits = B;
  static constexpr int limb_count = (B + 1 + 63) / 64;

  // 零で構成（契約範囲内）
  BoundedInt() {
    for (int i = 0; i < limb_count; ++i) limb_[i] = 0;
  }

  // 拡大変換（暗黙可、符号拡張）。縮小はコンパイルエラー（EA-12 の負の試験対象）
  template <int A>
  BoundedInt(const BoundedInt<A>& other) {
    static_assert(A <= B, "ember: narrowing BoundedInt conversion is forbidden");
    constexpr int ka = BoundedInt<A>::limb_count;
    std::uint64_t ext = other.is_negative_raw() ? ~static_cast<std::uint64_t>(0) : 0;
    for (int i = 0; i < limb_count; ++i) limb_[i] = (i < ka) ? other.raw_limb(i) : ext;
  }

  // 実行時検査つきの構成（H-1 の入口）。範囲内なら true を返して out を設定。
  // 範囲検査は生値のまま行い、abs・符号反転を先に行わない（ARITHMETIC_BOUNDS §6 H-7）。
  static bool try_from_i64(std::int64_t v, BoundedInt& out) {
    // if constexpr で分岐ごと実体化を分ける（B >= 63 で 1<<B を評価しないため）
    if constexpr (B < 63) {
      const std::int64_t hi = (static_cast<std::int64_t>(1) << B) - 1;
      if (v > hi || v < -hi) return false;
    } else if constexpr (B == 63) {
      if (v == INT64_MIN) return false;  // |INT64_MIN| = 2^63 > 2^63-1
    }
    // B >= 64 は int64 の全域が契約内
    out = from_i64_trusted(v);
    return true;
  }

  // 生の肢列（2 の補数、n 肢、リトルエンディアン）から検査つきで構成
  static bool try_from_limbs(const std::uint64_t* raw, int n, BoundedInt& out) {
    if (n <= 0) return false;
    bool neg = (raw[n - 1] >> 63) != 0;
    // 値を limb_count 肢へ符号拡張（n が大きい場合は上位が正しい符号拡張かを検査）
    std::uint64_t ext = neg ? ~static_cast<std::uint64_t>(0) : 0;
    BoundedInt tmp;
    for (int i = 0; i < limb_count; ++i) tmp.limb_[i] = (i < n) ? raw[i] : ext;
    for (int i = limb_count; i < n; ++i)
      if (raw[i] != ext) return false;  // 表現できない広い値
    if (n >= limb_count) {
      // 符号ビット位置より上が正しい拡張かの確認は下の範囲検査に含まれる
      bool neg_stored = (tmp.limb_[limb_count - 1] >> 63) != 0;
      if (n > limb_count && neg_stored != neg) return false;
    }
    if (!tmp.within_bound()) return false;
    out = tmp;
    return true;
  }

  std::uint64_t raw_limb(int i) const { return limb_[i]; }
  bool is_negative_raw() const { return (limb_[limb_count - 1] >> 63) != 0; }

  bool is_zero() const {
    for (int i = 0; i < limb_count; ++i)
      if (limb_[i] != 0) return false;
    return true;  // 零判定は全肢（ARITHMETIC_BOUNDS §8.5、EA-08）
  }

  // {-1, 0, +1}
  int sign() const {
    if (is_negative_raw()) return -1;
    return is_zero() ? 0 : +1;
  }

  // |値| <= 2^B - 1 か（デバッグ検査・入口検査用）
  bool within_bound() const {
    // 大きさ = 非負なら値、負なら 2 の補数反転 + 1（格納の最小値は下で個別に検出）
    std::uint64_t mag[static_cast<std::size_t>(limb_count)];
    if (!is_negative_raw()) {
      for (int i = 0; i < limb_count; ++i) mag[i] = limb_[i];
    } else {
      unsigned carry = 1;
      for (int i = 0; i < limb_count; ++i) mag[i] = detail::add64(~limb_[i], 0, carry);
      if ((mag[limb_count - 1] >> 63) != 0) return false;  // -2^(64k-1) の反転は負のまま → 契約外
    }
    // mag < 2^B か: ビット B 以上がすべて 0
    for (int bit = B; bit < 64 * limb_count; ++bit)
      if ((mag[bit / 64] >> (bit % 64)) & 1u) return false;
    return true;
  }

 private:
  // 検査済みの経路専用（値が範囲内であることを呼び出し側が保証する）。
  // 公開せず、検査つき入口 Entry だけに権限を与える（CODE_REVIEW CR-2）。
  static BoundedInt from_i64_trusted(std::int64_t v) {
    BoundedInt r;
    std::uint64_t ext = (v < 0) ? ~static_cast<std::uint64_t>(0) : 0;
    r.limb_[0] = static_cast<std::uint64_t>(v);
    for (int i = 1; i < limb_count; ++i) r.limb_[i] = ext;
    assert(r.within_bound());
    return r;
  }
  friend struct Entry;

  std::uint64_t limb_[static_cast<std::size_t>(limb_count)];

  template <int A>
  friend class BoundedInt;
  template <int A, int C>
  friend BoundedInt<((A > C ? A : C) + 1)> add(const BoundedInt<A>&, const BoundedInt<C>&);
  template <int A, int C>
  friend BoundedInt<((A > C ? A : C) + 1)> sub(const BoundedInt<A>&, const BoundedInt<C>&);
  template <int A, int C>
  friend BoundedInt<A + C> mul(const BoundedInt<A>&, const BoundedInt<C>&);
  template <int A>
  friend BoundedInt<A> neg(const BoundedInt<A>&);
};

// 加算: (A, C) -> max(A,C)+1（ARITHMETIC_BOUNDS §7。§8.2 の肢手順）
template <int A, int C>
BoundedInt<((A > C ? A : C) + 1)> add(const BoundedInt<A>& a, const BoundedInt<C>& b) {
  using R = BoundedInt<((A > C ? A : C) + 1)>;
  R wa(a), wb(b);  // 出力肢数へ符号拡張
  R r;
  unsigned carry = 0;
  for (int i = 0; i < R::limb_count; ++i) r.limb_[i] = detail::add64(wa.limb_[i], wb.limb_[i], carry);
  // 最終 carry の破棄は mod 2^(64k) の縮約（表現可能性が保証済み。ARITHMETIC_BOUNDS §8.2）
  assert(r.within_bound());
  return r;
}

// 減算: (A, C) -> max(A,C)+1
template <int A, int C>
BoundedInt<((A > C ? A : C) + 1)> sub(const BoundedInt<A>& a, const BoundedInt<C>& b) {
  using R = BoundedInt<((A > C ? A : C) + 1)>;
  R wa(a), wb(b);
  R r;
  unsigned borrow = 0;
  for (int i = 0; i < R::limb_count; ++i) r.limb_[i] = detail::sub64(wa.limb_[i], wb.limb_[i], borrow);
  assert(r.within_bound());
  return r;
}

// 符号反転: 幅不変（契約範囲では常に安全。ARITHMETIC_BOUNDS §8.4）
template <int A>
BoundedInt<A> neg(const BoundedInt<A>& a) {
  BoundedInt<A> r;
  unsigned carry = 1;
  for (int i = 0; i < BoundedInt<A>::limb_count; ++i) r.limb_[i] = detail::add64(~a.limb_[i], 0, carry);
  assert(r.within_bound());
  return r;
}

// 乗算: (A, C) -> A+C。符号・絶対値方式 + 単一走査 schoolbook 蓄積（ARITHMETIC_BOUNDS §8.3）
template <int A, int C>
BoundedInt<A + C> mul(const BoundedInt<A>& a, const BoundedInt<C>& b) {
  using R = BoundedInt<A + C>;
  // 零短絡: 軸平行平面や疎な座標で零係数が頻出するため即座に零を返す
  if (b.is_zero() || a.is_zero()) return R();
  constexpr int ka = BoundedInt<A>::limb_count;
  constexpr int kb = BoundedInt<C>::limb_count;
  constexpr int kr = R::limb_count;
  // (1) 絶対値化（契約範囲で安全）
  std::uint64_t ua[static_cast<std::size_t>(ka)], ub[static_cast<std::size_t>(kb)];
  const bool na = a.sign() < 0, nb = b.sign() < 0;
  {
    const BoundedInt<A> ma = na ? neg(a) : a;
    for (int i = 0; i < ka; ++i) ua[i] = ma.raw_limb(i);
    const BoundedInt<C> mb = nb ? neg(b) : b;
    for (int i = 0; i < kb; ++i) ub[i] = mb.raw_limb(i);
  }
  // (2) 単一走査 schoolbook 蓄積（各 (i,j) 対で mul64 を高々 1 回だけ呼ぶ）。
  //     carry = hi + c1 + c2 の非溢れ証明:
  //       ai * bj <= (2^64-1)^2 = (2^64-2)*2^64 + 1。
  //       hi == 2^64-2 のとき lo == 1 ゆえ prod[i+j] + lo + carry <= 2*(2^64-1) + 1 < 2*2^64 で
  //       c1 + c2 <= 1、よって hi + c1 + c2 <= 2^64-1。
  //       hi <= 2^64-3 のときは c1 + c2 <= 2 ゆえ hi + c1 + c2 <= 2^64-1。
  //     数学的積 < 2^(A+C) <= 2^(64*kr) により kr 肢以上は 0。非負和ゆえ各繰上げ・上位積も 0。
  std::uint64_t prod[static_cast<std::size_t>(kr)] = {};
  for (int i = 0; i < ka; ++i) {
    const std::uint64_t ai = ua[i];
    if (ai == 0) continue;
    std::uint64_t carry = 0;
    const int j_end = (kb < kr - i) ? kb : (kr - i);
    for (int j = 0; j < j_end; ++j) {
      const std::uint64_t bj = ub[j];
      std::uint64_t lo = 0, hi = 0;
      if (bj != 0) detail::mul64(ai, bj, lo, hi);
      unsigned c1 = 0, c2 = 0;
      std::uint64_t s = detail::add64(prod[i + j], lo, c1);
      s = detail::add64(s, carry, c2);
      prod[i + j] = s;
      carry = hi + static_cast<std::uint64_t>(c1) + static_cast<std::uint64_t>(c2);
    }
    if (i + j_end < kr) {
      // 前行までに書かれた最高肢は (i-1)+kb = i+kb-1 < i+j_end なので prod[i+j_end] == 0
      prod[i + j_end] = carry;
    } else {
      assert(carry == 0);
    }
#ifndef NDEBUG
    for (int j = j_end; j < kb; ++j) assert(ub[j] == 0);
#endif
  }
  R r;
  for (int t = 0; t < kr; ++t) r.limb_[t] = prod[t];
  // (3) 符号付け
  if (na != nb) r = neg(r);
  assert(r.within_bound());
  return r;
}

// 比較: sign(a - b)
template <int A, int C>
int compare(const BoundedInt<A>& a, const BoundedInt<C>& b) {
  return sub(a, b).sign();
}

}  // namespace ember

#endif  // EMBER_BOUNDED_INT_HPP
