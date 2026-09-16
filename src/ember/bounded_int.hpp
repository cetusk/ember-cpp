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

// 乗算: (A, C) -> A+C。符号・絶対値方式 + 列蓄積（ARITHMETIC_BOUNDS §8.3）
template <int A, int C>
BoundedInt<A + C> mul(const BoundedInt<A>& a, const BoundedInt<C>& b) {
  using R = BoundedInt<A + C>;
  constexpr int ka = BoundedInt<A>::limb_count;
  constexpr int kb = BoundedInt<C>::limb_count;
  constexpr int kr = R::limb_count;
  // (1) 絶対値化（契約範囲で安全）
  std::uint64_t ua[static_cast<std::size_t>(ka)], ub[static_cast<std::size_t>(kb)];
  bool na = a.sign() < 0, nb = b.sign() < 0;
  {
    BoundedInt<A> ma = na ? neg(a) : a;
    for (int i = 0; i < ka; ++i) ua[i] = ma.raw_limb(i);
    BoundedInt<C> mb = nb ? neg(b) : b;
    for (int i = 0; i < kb; ++i) ub[i] = mb.raw_limb(i);
  }
  // (3) 列蓄積: 列 t は「i+j==t の積の lo」「i+j==t-1 の積の hi」「前列の繰上げ」を合算。
  //     1 列は「lo（<= min(ka,kb) 項）」「前列の hi（<= min(ka,kb) 項）」「前列の繰上げ（1 項）」の和。
  //     適用範囲（SPEC「保証範囲の補足」）: 幅表 §8.3 の「最大 9 項」は
  //       入力が各 4 肢以下の組合せに対する上界である。型上許される A+C <= 512 では
  //       min(A,C) <= 256 なので min(ka,kb) <= 5、すなわち lo 最大 5 項・hi 最大 5 項・
  //       繰上げ 1 項の【最大 11 項】。列総和は 11*(2^64-1) < 2^68。
  //       初期繰上げ 0 から carry_next < 16 を仮定すると次の繰上げも 10 以下となり、
  //       2 肢蓄積（acc0 / acc1）の帰納は維持できる。
  //     これは列蓄積の補足証明であり、512 ビット範囲の全 API の認定ではない。
  R r;
  std::uint64_t carry_next = 0;  // acc1 相当（< 2^4）
  for (int t = 0; t < kr; ++t) {
    std::uint64_t acc0 = carry_next, acc1 = 0;
    unsigned c;
    // i+j == t の lo
    for (int i = (t - kb + 1 > 0 ? t - kb + 1 : 0); i <= (t < ka - 1 ? t : ka - 1); ++i) {
      std::uint64_t lo, hi;
      detail::mul64(ua[i], ub[t - i], lo, hi);
      c = 0;
      acc0 = detail::add64(acc0, lo, c);
      acc1 += c;
    }
    // i+j == t-1 の hi
    if (t >= 1) {
      int s = t - 1;
      for (int i = (s - kb + 1 > 0 ? s - kb + 1 : 0); i <= (s < ka - 1 ? s : ka - 1); ++i) {
        std::uint64_t lo, hi;
        detail::mul64(ua[i], ub[s - i], lo, hi);
        c = 0;
        acc0 = detail::add64(acc0, hi, c);
        acc1 += c;
      }
    }
    r.limb_[t] = acc0;
    carry_next = acc1;
  }
  // 数学的積 < 2^(A+C) により kr 列より上は 0（ARITHMETIC_BOUNDS §8.3）。
  // 列 kr に入るはずの量（最終列の繰上げと、i+j >= kr-1 の積の hi / i+j >= kr の積の lo）は
  // すべて非負なので、総和 0 ⇔ 各項 0。項ごとに検査する。
  assert(carry_next == 0);
#ifndef NDEBUG
  for (int i = 0; i < ka; ++i)
    for (int j = 0; j < kb; ++j) {
      if (i + j < kr - 1) continue;
      std::uint64_t lo, hi;
      detail::mul64(ua[i], ub[j], lo, hi);
      if (i + j >= kr - 1) assert(hi == 0 || i + j + 1 < kr);
      if (i + j >= kr) assert(lo == 0);
    }
#endif
  // (4) 符号付け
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
