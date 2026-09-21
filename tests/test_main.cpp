// A0 GMP 差分試験（SPEC 版0.4 §6、ARITHMETIC_BOUNDS 版3 §10、CODE_REVIEW CR-1〜CR-4 反映）。
// EA-01〜EA-12 を実装する。番人: 必須経路の発火件数を数え、0 なら試験全体を失敗させる。
// 「*_case」カウンタは固定ケースの実行回数であり、内部の carry 等の発火回数そのものではない。
// 乱択は固定シードで決定的。EA-12(c) の停止検査は fork した子プロセスで行う（POSIX。MSVC 未対応・未実行）。
#include <poll.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <cfenv>
#include <limits>
#include <map>
#include <new>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ember/geometry.hpp"
#include "ember/polygon.hpp"
#include "ember/split.hpp"
#include "ember/bsp.hpp"
#include "ember/trace.hpp"
#include "ember/boolean.hpp"
#include "ember/generate.hpp"

// ★ FP 異常対照でだけ使う（本番コードは MXCSR を触らない。試験側にアーキで囲って置く）
#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
#define EMBER_TEST_HAS_MXCSR 1
#include <pmmintrin.h>  // ★ DAZ（_MM_SET_DENORMALS_ZERO_MODE）は SSE3 側にある
#include <xmmintrin.h>  // FTZ（_MM_SET_FLUSH_ZERO_MODE）
#else
#define EMBER_TEST_HAS_MXCSR 0
#endif
#include "gmp_oracle.hpp"

using namespace ember;
using oracle::PlaneRef;
using oracle::Q;
using oracle::Z;

// ---- 試験の骨組み -----------------------------------------------------------

static int g_failures = 0;
static std::map<std::string, long> g_count;

#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      ++g_failures;                                                     \
      std::printf("CHECK FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    }                                                                   \
  } while (0)

static void bump(const char* name) { ++g_count[name]; }
static void track_max(const char* name, long v) {
  long& cur = g_count[name];
  if (v > cur) cur = v;
}

// 決定的な乱数（xorshift64*）
static std::uint64_t g_rng = 0x9E3779B97F4A7C15ull;
static std::uint64_t rnd64() {
  std::uint64_t x = g_rng;
  x ^= x >> 12;
  x ^= x << 25;
  x ^= x >> 27;
  g_rng = x;
  return x * 0x2545F4914F6CDD1Dull;
}
static std::int64_t rnd_range(std::int64_t lo, std::int64_t hi) {  // [lo, hi]
  return lo + static_cast<std::int64_t>(rnd64() % static_cast<std::uint64_t>(hi - lo + 1));
}

// ---- 補助: 値の生成と変換 ---------------------------------------------------

// 検査つき入口経由の構成（範囲内である前提。EA-12 の trusted 非公開化に伴い試験もこれを使う）
template <int B>
static BoundedInt<B> must_i64(std::int64_t v) {
  BoundedInt<B> out;
  bool ok = BoundedInt<B>::try_from_i64(v, out);
  CHECK(ok);
  return out;
}

// GMP 値 -> 2 の補数 128 ビット (hi, lo)
static void d128_from_mpz(const Z& z, std::int64_t& hi, std::uint64_t& lo) {
  Z m(z);
  if (mpz_sgn(m.v) < 0) {
    Z p;
    mpz_ui_pow_ui(p.v, 2, 128);
    mpz_add(m.v, m.v, p.v);
  }
  std::uint64_t limbs[2] = {0, 0};
  size_t cnt = 0;
  mpz_export(limbs, &cnt, -1, sizeof(std::uint64_t), 0, 0, m.v);
  lo = limbs[0];
  hi = static_cast<std::int64_t>(limbs[1]);
}

// 一様な |大きさ| < 2^bits の乱数を GMP で作る（64 ビット語は import 経由。CR-4）
static Z rnd_mpz_signed(int bits) {
  Z r;
  mpz_set_ui(r.v, 0);
  for (int i = 0; i < (bits + 63) / 64; ++i) {
    Z t = oracle::z_from_u64(rnd64());
    mpz_mul_2exp(t.v, t.v, static_cast<unsigned long>(64 * i));
    mpz_add(r.v, r.v, t.v);
  }
  Z mask;
  mpz_ui_pow_ui(mask.v, 2, static_cast<unsigned long>(bits));
  mpz_sub_ui(mask.v, mask.v, 1);
  mpz_and(r.v, r.v, mask.v);
  if (rnd64() & 1) mpz_neg(r.v, r.v);
  return r;
}

// GMP 値 -> BoundedInt<B>（try_from_limbs 経由。範囲内である前提で CHECK）
template <int B>
static BoundedInt<B> from_mpz_checked(const Z& z) {
  constexpr int k = BoundedInt<B>::limb_count;
  Z m(z);
  if (mpz_sgn(m.v) < 0) {
    Z p;
    mpz_ui_pow_ui(p.v, 2, static_cast<unsigned long>(64 * k));
    mpz_add(m.v, m.v, p.v);
  }
  std::uint64_t limbs[k];
  std::memset(limbs, 0, sizeof(limbs));
  size_t cnt = 0;
  mpz_export(limbs, &cnt, -1, sizeof(std::uint64_t), 0, 0, m.v);
  BoundedInt<B> out;
  bool ok = BoundedInt<B>::try_from_limbs(limbs, k, out);
  CHECK(ok);
  Z back = oracle::to_mpz(out);
  CHECK(mpz_cmp(back.v, z.v) == 0);  // 往復一致（独立検査）
  return out;
}

static Fallible<SupportPlane, PlaneEntryError> make_tp_i64(std::int64_t nx, std::int64_t ny,
                                                           std::int64_t nz, std::int64_t d) {
  return Entry::make_test_plane(nx, ny, nz, d < 0 ? -1 : 0, static_cast<std::uint64_t>(d));
}
static PlaneRef ref_i64(std::int64_t nx, std::int64_t ny, std::int64_t nz, std::int64_t d) {
  return oracle::plane_ref(nx, ny, nz, oracle::z_from_i64(d));
}

// ---- 交点 + 分類の差分検査（3 者照合: 残差・独立座標・分類） -----------------

struct ClassifyCase {
  const SupportPlane* subject;
  const PlaneRef* ref;
};

static void check_intersect(const SupportPlane& s1, const SupportPlane& s2, const SupportPlane& s3,
                            const PlaneRef& r1, const PlaneRef& r2, const PlaneRef& r3,
                            const std::vector<ClassifyCase>& extra) {
  auto res = intersect_3_planes(s1, s2, s3);
  auto sol = oracle::solve_intersection(r1, r2, r3);
  if (!sol) {
    CHECK(!res.ok());
    CHECK(res.has_error(IntersectError::no_unique_intersection));
    bump("no_unique_intersection");
    return;
  }
  CHECK(res.ok());
  if (!res.ok()) return;
  const HomogeneousPoint& h = res.value();
  Z x1 = oracle::to_mpz(h.x1()), x2 = oracle::to_mpz(h.x2()), x3 = oracle::to_mpz(h.x3()),
    x4 = oracle::to_mpz(h.x4());
  CHECK(mpz_sgn(x4.v) != 0);
  bump(mpz_sgn(x4.v) > 0 ? "denominator_positive" : "denominator_negative");
  // (1) 元の 3 平面への残差
  const PlaneRef* rs[3] = {&r1, &r2, &r3};
  for (int i = 0; i < 3; ++i) CHECK(mpz_sgn(oracle::residual(*rs[i], x1, x2, x3, x4).v) == 0);
  // (2) 独立に解いた座標との一致
  Q qc, qx;
  const Z* xs[3] = {&x1, &x2, &x3};
  for (int i = 0; i < 3; ++i) {
    mpq_set_z(qx.v, xs[i]->v);
    mpq_set_z(qc.v, x4.v);
    mpq_div(qx.v, qx.v, qc.v);
    CHECK(mpq_cmp(qx.v, (*sol)[static_cast<size_t>(i)].v) == 0);
  }
  // (3) 分類の照合（EA-11 の到達幅も記録）
  for (const auto& e : extra) {
    int got = classify(h, *e.subject);
    int want = oracle::classify_ref(*sol, *e.ref);
    CHECK(got == want);
    if (want == 0) bump("classify_zero");
    Z dot = oracle::residual(*e.ref, x1, x2, x3, x4);
    if (mpz_sgn(dot.v) != 0)
      track_max("max_bits_classify_dot", static_cast<long>(mpz_sizeinbase(dot.v, 2)));
  }
  for (int i = 0; i < 3; ++i)
    if (mpz_sgn(xs[i]->v) != 0)
      track_max("max_bits_numerator", static_cast<long>(mpz_sizeinbase(xs[i]->v, 2)));
  track_max("max_bits_denominator", static_cast<long>(mpz_sizeinbase(x4.v, 2)));
}

// ---- EA-01: 基礎演算の差分（carry/borrow・積の上位肢・正負・0） ---------------

template <int A, int C>
static void ea01_ops_random(int iters, int bits_a, int bits_c) {
  for (int it = 0; it < iters; ++it) {
    Z za = rnd_mpz_signed(bits_a), zc = rnd_mpz_signed(bits_c);
    BoundedInt<A> a = from_mpz_checked<A>(za);
    BoundedInt<C> c = from_mpz_checked<C>(zc);
    Z zsum, zdif, zmul, zneg;
    mpz_add(zsum.v, za.v, zc.v);
    mpz_sub(zdif.v, za.v, zc.v);
    mpz_mul(zmul.v, za.v, zc.v);
    mpz_neg(zneg.v, za.v);
    CHECK(mpz_cmp(oracle::to_mpz(add(a, c)).v, zsum.v) == 0);
    CHECK(mpz_cmp(oracle::to_mpz(sub(a, c)).v, zdif.v) == 0);
    CHECK(mpz_cmp(oracle::to_mpz(mul(a, c)).v, zmul.v) == 0);
    CHECK(mpz_cmp(oracle::to_mpz(neg(a)).v, zneg.v) == 0);
    CHECK(compare(a, c) == ((mpz_cmp(za.v, zc.v) > 0) ? 1 : (mpz_cmp(za.v, zc.v) < 0 ? -1 : 0)));
  }
}

static void ea01() {
  // 固定ケース: 肢境界の carry 連鎖（低位肢が全 1）
  {
    std::uint64_t raw[2] = {~0ull, 0};  // 2^64-1
    BoundedInt<127> a;
    CHECK(BoundedInt<127>::try_from_limbs(raw, 2, a));
    BoundedInt<5> one = must_i64<5>(1);
    Z want;
    mpz_ui_pow_ui(want.v, 2, 64);
    CHECK(mpz_cmp(oracle::to_mpz(add(a, one)).v, want.v) == 0);
    bump("ea01_case_carry_chain");
  }
  // 固定ケース: borrow 連鎖 0 - 1
  {
    BoundedInt<127> zero;
    BoundedInt<5> one = must_i64<5>(1);
    CHECK(mpz_cmp_si(oracle::to_mpz(sub(zero, one)).v, -1) == 0);
    bump("ea01_case_borrow_chain");
  }
  // 固定ケース: (2^64-1)^2 -> 乗算核の carry_mid=1 経路と hi 上界 2^64-2 への到達
  //（ARITHMETIC_BOUNDS §8.3 の場合分けの到達例）
  {
    std::uint64_t raw[2] = {~0ull, 0};
    BoundedInt<64> a;
    CHECK(BoundedInt<64>::try_from_limbs(raw, 2, a));
    BoundedInt<128> p = mul(a, a);
    Z want;
    mpz_ui_pow_ui(want.v, 2, 64);
    mpz_sub_ui(want.v, want.v, 1);
    mpz_mul(want.v, want.v, want.v);
    CHECK(mpz_cmp(oracle::to_mpz(p).v, want.v) == 0);
    CHECK(p.raw_limb(1) == ~0ull - 1);  // hi = 2^64 - 2
    bump("ea01_case_mul_carrymid");
  }
  // 固定ケース: 上位肢のみ非零（零・符号判定が全肢を見ることの検査。ARITHMETIC_BOUNDS §8.6）
  {
    std::uint64_t raw[2] = {0, 1};  // 2^64（下位肢は 0）
    BoundedInt<127> v;
    CHECK(BoundedInt<127>::try_from_limbs(raw, 2, v));
    CHECK(!v.is_zero() && v.sign() == +1);
    BoundedInt<127> zero;
    CHECK(compare(v, zero) == +1 && compare(zero, v) == -1);
    CHECK(neg(v).sign() == -1);
    bump("ea01_case_high_limb_only");
  }
  // 正負・0 の組み合わせ + 乱択（A0 で使う幅の組）
  ea01_ops_random<26, 26>(400, 26, 26);
  ea01_ops_random<55, 26>(400, 55, 26);
  ea01_ops_random<83, 83>(400, 83, 83);
  ea01_ops_random<111, 55>(400, 111, 55);
  ea01_ops_random<196, 55>(400, 196, 55);
  ea01_ops_random<168, 83>(400, 168, 83);
  ea01_ops_random<251, 251>(200, 251, 251);
  {
    BoundedInt<26> z;
    CHECK(z.sign() == 0 && z.is_zero());
    BoundedInt<26> m = must_i64<26>(-5);
    CHECK(m.sign() == -1 && neg(m).sign() == +1 && neg(neg(m)).sign() == -1);
  }
}

// ---- EA-02: 入口の境界と try_from_i64（CR-2 の追加試験を含む） ----------------

static void ea02() {
  const std::int64_t V = kCoordLimitV, N = kNormalLimitN;
  // 点: 境界の受理と拒否
  for (std::int64_t s : {+1, -1}) CHECK(Entry::make_point(s * V, s * V, s * V).ok());
  {
    auto r = Entry::make_point(V + 1, 0, 0);
    CHECK(!r.ok() && r.has_error(PointEntryError::out_of_range));
    auto r2 = Entry::make_point(0, -(V + 1), 0);
    CHECK(!r2.ok() && r2.has_error(PointEntryError::out_of_range));
    auto r3 = Entry::make_point(0, 0, INT64_MIN);  // 生値の最小負値（abs を先に取らない検査）
    CHECK(!r3.ok() && r3.has_error(PointEntryError::out_of_range));
    bump("point_out_of_range");
    bump("point_out_of_range");
    bump("point_out_of_range");
  }
  // 平面: 法線境界
  {
    CHECK(make_tp_i64(N, -N, N, 1).ok());
    auto r2 = make_tp_i64(N + 1, 0, 1, 0);
    CHECK(!r2.ok() && r2.has_error(PlaneEntryError::out_of_range));
    auto r3 = make_tp_i64(INT64_MIN, 0, 1, 0);
    CHECK(!r3.ok() && r3.has_error(PlaneEntryError::out_of_range));
    bump("plane_out_of_range");
    bump("plane_out_of_range");
  }
  // 平面: d の境界 ±D 受理、|d| = D+1 拒否
  {
    Z D = oracle::z_from_i64(V);  // D = 24 V^3 を GMP で独立に構成
    mpz_pow_ui(D.v, D.v, 3);
    mpz_mul_si(D.v, D.v, 24);
    CHECK(mpz_cmp(oracle::to_mpz(Entry::plane_offset_limit_d()).v, D.v) == 0);  // 定数の再導出検査
    std::int64_t hi;
    std::uint64_t lo;
    d128_from_mpz(D, hi, lo);
    CHECK(Entry::make_test_plane(1, 0, 0, hi, lo).ok());
    Z negD;
    mpz_neg(negD.v, D.v);
    d128_from_mpz(negD, hi, lo);
    CHECK(Entry::make_test_plane(1, 0, 0, hi, lo).ok());
    Z Dp1(D);
    mpz_add_ui(Dp1.v, Dp1.v, 1);
    d128_from_mpz(Dp1, hi, lo);
    auto r = Entry::make_test_plane(1, 0, 0, hi, lo);
    CHECK(!r.ok() && r.has_error(PlaneEntryError::out_of_range));
    bump("plane_out_of_range");
    // 負側 -(D+1) も範囲外（A1_ADOPTION §受け渡し 3。上側だけの検査にしない）
    Z negDp1;
    mpz_neg(negDp1.v, Dp1.v);
    d128_from_mpz(negDp1, hi, lo);
    auto rn = Entry::make_test_plane(1, 0, 0, hi, lo);
    CHECK(!rn.ok() && rn.has_error(PlaneEntryError::out_of_range));
    bump("plane_out_of_range");
    bump("plane_offset_negative_out_of_range");
  }
  // try_from_i64 の境界・符号・INT64_MIN・失敗時の出力不変（CR-2）
  {
    BoundedInt<26> out26 = must_i64<26>(7);  // 失敗時に変わらないことを見るための既知値
    const std::int64_t b26 = (static_cast<std::int64_t>(1) << 26) - 1;
    BoundedInt<26> t;
    CHECK(BoundedInt<26>::try_from_i64(b26, t));
    CHECK(mpz_cmp(oracle::to_mpz(t).v, oracle::z_from_i64(b26).v) == 0);
    CHECK(BoundedInt<26>::try_from_i64(-b26, t));
    CHECK(mpz_cmp(oracle::to_mpz(t).v, oracle::z_from_i64(-b26).v) == 0);
    CHECK(!BoundedInt<26>::try_from_i64(b26 + 1, out26));
    CHECK(!BoundedInt<26>::try_from_i64(-(b26 + 1), out26));
    CHECK(!BoundedInt<26>::try_from_i64(INT64_MIN, out26));
    CHECK(mpz_cmp_si(oracle::to_mpz(out26).v, 7) == 0);  // 失敗しても out は不変
    BoundedInt<63> t63;
    CHECK(!BoundedInt<63>::try_from_i64(INT64_MIN, t63));      // |INT64_MIN| = 2^63 > 2^63-1
    CHECK(BoundedInt<63>::try_from_i64(INT64_MIN + 1, t63));   // -(2^63-1) は受理
    CHECK(mpz_cmp(oracle::to_mpz(t63).v, oracle::z_from_i64(INT64_MIN + 1).v) == 0);
    BoundedInt<64> t64;
    CHECK(BoundedInt<64>::try_from_i64(INT64_MIN, t64));  // B=64: |v| <= 2^64-1 なので受理
    CHECK(mpz_cmp(oracle::to_mpz(t64).v, oracle::z_from_i64(INT64_MIN).v) == 0);
    bump("try_from_i64_boundary_case");
  }
}

// ---- EA-03: 退化した三点と零法線 ---------------------------------------------

static void ea03() {
  auto p = Entry::make_point(1, 2, 3).value();
  auto q = Entry::make_point(4, 5, 6).value();
  auto big = Entry::make_point(kCoordLimitV, kCoordLimitV - 1, kCoordLimitV - 2).value();
  auto r1 = plane_from_points(p, p, q);
  CHECK(!r1.ok() && r1.has_error(PlaneFromPointsError::degenerate_points));
  bump("degenerate_points");
  auto c0 = Entry::make_point(0, 0, 0).value();
  auto c1 = Entry::make_point(1, 1, 1).value();
  auto c2 = Entry::make_point(kCoordLimitV, kCoordLimitV, kCoordLimitV).value();
  auto r2 = plane_from_points(c0, c1, c2);
  CHECK(!r2.ok() && r2.has_error(PlaneFromPointsError::degenerate_points));
  bump("degenerate_points");
  auto r3 = plane_from_points(p, q, big);
  CHECK(r3.ok());
  if (r3.ok()) {
    PlaneRef ref = oracle::plane_from_points_ref({1, 2, 3}, {4, 5, 6},
                                                 {kCoordLimitV, kCoordLimitV - 1, kCoordLimitV - 2});
    CHECK(mpz_cmp(oracle::to_mpz(r3.value().a()).v, ref.a.v) == 0);
    CHECK(mpz_cmp(oracle::to_mpz(r3.value().b()).v, ref.b.v) == 0);
    CHECK(mpz_cmp(oracle::to_mpz(r3.value().c()).v, ref.c.v) == 0);
    CHECK(mpz_cmp(oracle::to_mpz(r3.value().d()).v, ref.d.v) == 0);
  }
  auto z1 = make_tp_i64(0, 0, 0, 5);
  CHECK(!z1.ok() && z1.has_error(PlaneEntryError::degenerate_plane));
  bump("zero_normal_plane");
  {
    Z big_d;
    mpz_ui_pow_ui(big_d.v, 2, 100);
    std::int64_t hi;
    std::uint64_t lo;
    d128_from_mpz(big_d, hi, lo);
    auto z2 = Entry::make_test_plane(0, 0, 0, hi, lo);  // 範囲外 + 零法線 → 検査順により範囲違反
    CHECK(!z2.ok() && z2.has_error(PlaneEntryError::out_of_range));
  }
}

// ---- EA-04: 平行性 ------------------------------------------------------------

static void ea04() {
  auto p1 = make_tp_i64(1, 2, 3, -7).value();
  auto p1s = make_tp_i64(2, 4, 6, 11).value();
  auto p1n = make_tp_i64(-1, -2, -3, 7).value();
  auto p2 = make_tp_i64(1, 2, 4, -7).value();
  auto same = make_tp_i64(1, 2, 3, -7).value();
  CHECK(are_planes_parallel(p1, same));
  CHECK(are_planes_parallel(p1, p1s));
  CHECK(are_planes_parallel(p1, p1n));
  CHECK(!are_planes_parallel(p1, p2));
  bump("parallel_true");
  bump("parallel_false");
}

// ---- EA-05〜EA-07・EA-09・EA-10: 交点と分類 -----------------------------------

static void ea05_to_10() {
  const std::int64_t N = kNormalLimitN;
  auto s1 = make_tp_i64(1, 0, 0, -1).value();
  auto s2 = make_tp_i64(0, 1, 0, -2).value();
  auto s3 = make_tp_i64(0, 0, 1, -3).value();
  PlaneRef r1 = ref_i64(1, 0, 0, -1), r2 = ref_i64(0, 1, 0, -2), r3 = ref_i64(0, 0, 1, -3);
  {
    auto h = intersect_3_planes(s1, s2, s3);
    CHECK(h.ok());
    if (h.ok()) {
      CHECK(mpz_cmp_si(oracle::to_mpz(h.value().x1()).v, 1) == 0);
      CHECK(mpz_cmp_si(oracle::to_mpz(h.value().x2()).v, 2) == 0);
      CHECK(mpz_cmp_si(oracle::to_mpz(h.value().x3()).v, 3) == 0);
      CHECK(mpz_cmp_si(oracle::to_mpz(h.value().x4()).v, 1) == 0);
    }
    auto h2 = intersect_3_planes(s2, s1, s3);
    CHECK(h2.ok());
    if (h2.ok()) {
      CHECK(mpz_cmp_si(oracle::to_mpz(h2.value().x1()).v, -1) == 0);
      CHECK(mpz_cmp_si(oracle::to_mpz(h2.value().x4()).v, -1) == 0);
    }
  }
  auto s4on = make_tp_i64(1, 1, 1, -6).value();
  PlaneRef r4on = ref_i64(1, 1, 1, -6);
  auto s4off = make_tp_i64(1, 1, 1, -7).value();
  PlaneRef r4off = ref_i64(1, 1, 1, -7);
  auto s4off2 = make_tp_i64(-1, -1, -1, 7).value();
  PlaneRef r4off2 = ref_i64(-1, -1, -1, 7);
  const SupportPlane* ss[3] = {&s1, &s2, &s3};
  const PlaneRef* rr[3] = {&r1, &r2, &r3};
  int perm[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
  std::vector<ClassifyCase> extra = {{&s4on, &r4on}, {&s4off, &r4off}, {&s4off2, &r4off2}};
  for (auto& pm : perm)
    check_intersect(*ss[pm[0]], *ss[pm[1]], *ss[pm[2]], *rr[pm[0]], *rr[pm[1]], *rr[pm[2]], extra);
  auto s1f = make_tp_i64(-1, 0, 0, 1).value();
  PlaneRef r1f = ref_i64(-1, 0, 0, 1);
  check_intersect(s1f, s2, s3, r1f, r2, r3, extra);
  // 全平面反転 → 同次点の全成分符号反転（EA-10）。分類は不変のはず。
  {
    auto s2f = make_tp_i64(0, -1, 0, 2).value();
    auto s3f = make_tp_i64(0, 0, -1, 3).value();
    auto ha = intersect_3_planes(s1, s2, s3);
    auto hb = intersect_3_planes(s1f, s2f, s3f);
    CHECK(ha.ok() && hb.ok());
    if (ha.ok() && hb.ok()) {
      Z a1 = oracle::to_mpz(ha.value().x1()), b1 = oracle::to_mpz(hb.value().x1());
      Z a4 = oracle::to_mpz(ha.value().x4()), b4 = oracle::to_mpz(hb.value().x4());
      mpz_neg(b1.v, b1.v);
      mpz_neg(b4.v, b4.v);
      CHECK(mpz_cmp(a1.v, b1.v) == 0 && mpz_cmp(a4.v, b4.v) == 0);
      CHECK(classify(ha.value(), s4off) == classify(hb.value(), s4off));
      CHECK(classify(ha.value(), s4on) == 0 && classify(hb.value(), s4on) == 0);
      auto s4scaled = make_tp_i64(2, 2, 2, -14).value();
      auto s4neg = make_tp_i64(-1, -1, -1, 7).value();
      CHECK(classify(ha.value(), s4scaled) == classify(ha.value(), s4off));
      CHECK(classify(ha.value(), s4neg) == -classify(ha.value(), s4off));
    }
  }
  // EA-06: 非整数交点 (1/2, 1/3, 1/5)
  {
    auto t1 = make_tp_i64(2, 0, 0, -1).value();
    auto t2 = make_tp_i64(0, 3, 0, -1).value();
    auto t3 = make_tp_i64(0, 0, 5, -1).value();
    PlaneRef q1 = ref_i64(2, 0, 0, -1), q2 = ref_i64(0, 3, 0, -1), q3 = ref_i64(0, 0, 5, -1);
    auto on = make_tp_i64(30, 30, 30, -31).value();
    auto up = make_tp_i64(30, 30, 30, -30).value();
    auto dn = make_tp_i64(30, 30, 30, -32).value();
    PlaneRef qon = ref_i64(30, 30, 30, -31), qup = ref_i64(30, 30, 30, -30),
             qdn = ref_i64(30, 30, 30, -32);
    std::vector<ClassifyCase> ex = {{&on, &qon}, {&up, &qup}, {&dn, &qdn}};
    check_intersect(t1, t2, t3, q1, q2, q3, ex);
    bump("noninteger_intersection");
  }
  // EA-07: 特異な法線行列（非一意）と分類 0 の区別
  {
    auto a = make_tp_i64(1, 0, 0, 0).value();
    auto b = make_tp_i64(1, 0, 0, -1).value();
    auto c = make_tp_i64(0, 1, 0, 0).value();
    check_intersect(a, b, c, ref_i64(1, 0, 0, 0), ref_i64(1, 0, 0, -1), ref_i64(0, 1, 0, 0), {});
    auto d2 = make_tp_i64(2, 0, 0, 0).value();
    check_intersect(a, d2, c, ref_i64(1, 0, 0, 0), ref_i64(2, 0, 0, 0), ref_i64(0, 1, 0, 0), {});
    auto e = make_tp_i64(1, 1, 0, 0).value();
    check_intersect(a, c, e, ref_i64(1, 0, 0, 0), ref_i64(0, 1, 0, 0), ref_i64(1, 1, 0, 0), {});
  }
  // EA-08: 大係数の相殺で小さな非零の行列式（w = -1 を厳密に）
  {
    auto k1 = make_tp_i64(N, N - 1, 0, 3).value();
    auto k2 = make_tp_i64(N - 1, N - 2, 0, -2).value();
    auto k3 = make_tp_i64(0, 0, 1, 1).value();
    auto h = intersect_3_planes(k1, k2, k3);
    CHECK(h.ok());
    if (h.ok()) CHECK(mpz_cmp_si(oracle::to_mpz(h.value().x4()).v, -1) == 0);
    check_intersect(k1, k2, k3, ref_i64(N, N - 1, 0, 3), ref_i64(N - 1, N - 2, 0, -2),
                    ref_i64(0, 0, 1, 1), {});
    bump("cancellation_small_det");
  }
  // EA-08/EA-09 の整数点版: OP-3 の相殺と厳密 0
  {
    auto pl = make_tp_i64(N, -N, 0, 1).value();
    auto pt = Entry::make_point(kCoordLimitV, kCoordLimitV, 12345).value();
    CHECK(mpz_cmp_si(oracle::to_mpz(evaluate_at_integer_point(pl, pt)).v, 1) == 0);
    auto pl0 = make_tp_i64(N, -N, 0, 0).value();
    CHECK(evaluate_at_integer_point(pl0, pt).sign() == 0);
    bump("eval_exact_zero");
    auto plp = make_tp_i64(N, -N, 0, -1).value();
    CHECK(evaluate_at_integer_point(plp, pt).sign() == -1);
    CHECK(evaluate_at_integer_point(pl, pt).sign() == +1);
  }
}

// ---- EA-11: 到達幅（区分 2 と 3。ARITHMETIC_BOUNDS §10.2） --------------------

static void ea11() {
  const std::int64_t N = kNormalLimitN;
  Z D = oracle::z_from_i64(kCoordLimitV);
  mpz_pow_ui(D.v, D.v, 3);
  mpz_mul_si(D.v, D.v, 24);
  std::int64_t dhi;
  std::uint64_t dlo;
  d128_from_mpz(D, dhi, dlo);
  auto p = Entry::make_test_plane(N, N, N, dhi, dlo).value();
  Z negD;
  mpz_neg(negD.v, D.v);
  std::int64_t nhi;
  std::uint64_t nlo;
  d128_from_mpz(negD, nhi, nlo);
  auto q = Entry::make_test_plane(N, -N, N, nhi, nlo).value();
  auto r = Entry::make_test_plane(N, N, -N, nhi, nlo).value();
  auto s = Entry::make_test_plane(N, -N, -N, dhi, dlo).value();
  auto h = intersect_3_planes(p, q, r);
  CHECK(h.ok());
  if (h.ok()) {
    Z n2 = oracle::z_from_i64(N);
    mpz_mul(n2.v, n2.v, n2.v);
    Z want_num;
    mpz_mul(want_num.v, D.v, n2.v);
    mpz_mul_si(want_num.v, want_num.v, 4);
    Z want_den = oracle::z_from_i64(N);
    mpz_pow_ui(want_den.v, want_den.v, 3);
    mpz_mul_si(want_den.v, want_den.v, 4);
    Z x1 = oracle::to_mpz(h.value().x1()), x2 = oracle::to_mpz(h.value().x2()),
      x3 = oracle::to_mpz(h.value().x3()), x4 = oracle::to_mpz(h.value().x4());
    CHECK(mpz_cmp(x1.v, want_num.v) == 0);
    mpz_neg(want_num.v, want_num.v);
    CHECK(mpz_cmp(x2.v, want_num.v) == 0 && mpz_cmp(x3.v, want_num.v) == 0);
    CHECK(mpz_cmp(x4.v, want_den.v) == 0);
    PlaneRef rs;
    rs.a = oracle::z_from_i64(N);
    rs.b = oracle::z_from_i64(-N);
    rs.c = oracle::z_from_i64(-N);
    mpz_set(rs.d.v, D.v);
    Z dot = oracle::residual(rs, x1, x2, x3, x4);
    Z want_dot = oracle::z_from_i64(N);
    mpz_pow_ui(want_dot.v, want_dot.v, 3);
    mpz_mul(want_dot.v, want_dot.v, D.v);
    mpz_mul_si(want_dot.v, want_dot.v, 16);
    CHECK(mpz_cmp(dot.v, want_dot.v) == 0);  // dot(H, s) = 16 D N^3
    CHECK(classify(h.value(), s) == +1);
    track_max("max_bits_numerator", static_cast<long>(mpz_sizeinbase(x1.v, 2)));
    track_max("max_bits_denominator", static_cast<long>(mpz_sizeinbase(x4.v, 2)));
    track_max("max_bits_classify_dot", static_cast<long>(mpz_sizeinbase(dot.v, 2)));
    bump("ea11_case_r4_fixed");
  }
  // 区分 3: ヘルパー直接試験（束縛の端。幾何構成とは独立の算術ドメイン）
  {
    Z m253;
    mpz_ui_pow_ui(m253.v, 2, 253);
    mpz_sub_ui(m253.v, m253.v, 1);
    BoundedInt<253> a = from_mpz_checked<253>(m253);
    Z want;
    mpz_mul_si(want.v, m253.v, 2);
    CHECK(mpz_cmp(oracle::to_mpz(add(a, a)).v, want.v) == 0);  // 254 ビットの和
    Z m196, m55;
    mpz_ui_pow_ui(m196.v, 2, 196);
    mpz_sub_ui(m196.v, m196.v, 1);
    mpz_ui_pow_ui(m55.v, 2, 55);
    mpz_sub_ui(m55.v, m55.v, 1);
    BoundedInt<196> b = from_mpz_checked<196>(m196);
    BoundedInt<55> c = from_mpz_checked<55>(m55);
    Z wm;
    mpz_mul(wm.v, m196.v, m55.v);
    CHECK(mpz_cmp(oracle::to_mpz(mul(b, c)).v, wm.v) == 0);
    Z nm(m253);
    mpz_neg(nm.v, nm.v);
    BoundedInt<253> an = from_mpz_checked<253>(nm);
    Z want_neg;
    mpz_neg(want_neg.v, want.v);
    CHECK(mpz_cmp(oracle::to_mpz(add(an, an)).v, want_neg.v) == 0);  // -(2^254-2)
    bump("ea11_case_helper_edge");
  }
}

// ---- 乱択の差分（OP-1〜OP-5 を通しで） ----------------------------------------

static void randomized_differential(int iters) {
  const std::int64_t V = kCoordLimitV;
  for (int it = 0; it < iters; ++it) {
    std::array<std::array<std::int64_t, 3>, 3> pts;
    for (auto& pt : pts)
      for (auto& c : pt) {
        int mode = static_cast<int>(rnd64() % 4);
        c = (mode == 0) ? rnd_range(-V, V)
                        : (mode == 1 ? rnd_range(V - 3, V)
                                     : (mode == 2 ? rnd_range(-V, -V + 3) : rnd_range(-8, 8)));
      }
    auto mp = [&](int i) {
      return Entry::make_point(pts[static_cast<size_t>(i)][0], pts[static_cast<size_t>(i)][1],
                               pts[static_cast<size_t>(i)][2]);
    };
    auto a = mp(0), b = mp(1), c = mp(2);
    CHECK(a.ok() && b.ok() && c.ok());
    auto pl = plane_from_points(a.value(), b.value(), c.value());
    PlaneRef ref = oracle::plane_from_points_ref(pts[0], pts[1], pts[2]);
    bool ref_degenerate = mpz_sgn(ref.a.v) == 0 && mpz_sgn(ref.b.v) == 0 && mpz_sgn(ref.c.v) == 0;
    CHECK(pl.ok() == !ref_degenerate);
    if (!pl.ok()) {
      bump("degenerate_points");
      continue;
    }
    CHECK(mpz_cmp(oracle::to_mpz(pl.value().a()).v, ref.a.v) == 0);
    CHECK(mpz_cmp(oracle::to_mpz(pl.value().d()).v, ref.d.v) == 0);
    // OP-3: 乱択点での評価を GMP と照合（構成 3 点では厳密 0）
    {
      std::int64_t ex = rnd_range(-V, V), ey = rnd_range(-V, V), ez = rnd_range(-V, V);
      auto epr = Entry::make_point(ex, ey, ez);
      CHECK(epr.ok());
      Z want, t;
      mpz_set(want.v, ref.d.v);
      const std::int64_t es[3] = {ex, ey, ez};
      const mpz_t* ns[3] = {&ref.a.v, &ref.b.v, &ref.c.v};
      for (int i = 0; i < 3; ++i) {
        Z ei = oracle::z_from_i64(es[i]);
        mpz_mul(t.v, *ns[i], ei.v);
        mpz_add(want.v, want.v, t.v);
      }
      CHECK(mpz_cmp(oracle::to_mpz(evaluate_at_integer_point(pl.value(), epr.value())).v, want.v) ==
            0);
      CHECK(evaluate_at_integer_point(pl.value(), a.value()).sign() == 0);
      bump("eval_exact_zero");
    }
    // OP-2: 自身と平行、乱択平面との判定を GMP 外積と照合
    {
      CHECK(are_planes_parallel(pl.value(), pl.value()));
      std::int64_t nx = rnd_range(-50, 50), ny = rnd_range(-50, 50), nz = rnd_range(-50, 50);
      if (nx | ny | nz) {
        auto tp = make_tp_i64(nx, ny, nz, rnd_range(-100, 100));
        CHECK(tp.ok());
        Z cx, cy, cz, t1, t2;
        Z znx = oracle::z_from_i64(nx), zny = oracle::z_from_i64(ny), znz = oracle::z_from_i64(nz);
        mpz_mul(t1.v, ref.b.v, znz.v);
        mpz_mul(t2.v, ref.c.v, zny.v);
        mpz_sub(cx.v, t1.v, t2.v);
        mpz_mul(t1.v, ref.c.v, znx.v);
        mpz_mul(t2.v, ref.a.v, znz.v);
        mpz_sub(cy.v, t1.v, t2.v);
        mpz_mul(t1.v, ref.a.v, zny.v);
        mpz_mul(t2.v, ref.b.v, znx.v);
        mpz_sub(cz.v, t1.v, t2.v);
        bool want_par = mpz_sgn(cx.v) == 0 && mpz_sgn(cy.v) == 0 && mpz_sgn(cz.v) == 0;
        CHECK(are_planes_parallel(pl.value(), tp.value()) == want_par);
      }
    }
    // OP-4/OP-5: 点由来の平面 3 枚 + 乱択の判定平面（参照は生成入力から作り直す。CR-4）
    if (it % 3 == 0) {
      std::array<std::array<std::int64_t, 3>, 3> pts2, pts3;
      for (auto* arr : {&pts2, &pts3})
        for (auto& pt : *arr)
          for (auto& cc : pt) cc = rnd_range(-V, V);
      auto pl2 = plane_from_points(Entry::make_point(pts2[0][0], pts2[0][1], pts2[0][2]).value(),
                                   Entry::make_point(pts2[1][0], pts2[1][1], pts2[1][2]).value(),
                                   Entry::make_point(pts2[2][0], pts2[2][1], pts2[2][2]).value());
      auto pl3 = plane_from_points(Entry::make_point(pts3[0][0], pts3[0][1], pts3[0][2]).value(),
                                   Entry::make_point(pts3[1][0], pts3[1][1], pts3[1][2]).value(),
                                   Entry::make_point(pts3[2][0], pts3[2][1], pts3[2][2]).value());
      if (pl2.ok() && pl3.ok()) {
        PlaneRef ref2 = oracle::plane_from_points_ref(pts2[0], pts2[1], pts2[2]);
        PlaneRef ref3 = oracle::plane_from_points_ref(pts3[0], pts3[1], pts3[2]);
        std::int64_t rx = rnd_range(-40, 40), ry = rnd_range(-40, 40),
                     rz = rnd_range(-40, 40) | 1, rd = rnd_range(-1000, 1000);
        auto e1 = make_tp_i64(rx, ry, rz, rd);
        CHECK(e1.ok());
        PlaneRef er1 = ref_i64(rx, ry, rz, rd);  // 元の生成入力から独立に構成
        std::vector<ClassifyCase> ex = {{&e1.value(), &er1}, {&pl2.value(), &ref2}};
        check_intersect(pl.value(), pl2.value(), pl3.value(), ref, ref2, ref3, ex);
      }
    }
  }
}

// ---- CR-3 / RR-3: 結果型のコピー・代入・自己代入・has_error の負の対照 --------

// 1 つの結果型について、状態遷移とアクセス契約を網羅的に検査する。
// eq: 成功ペイロードの同値判定。errs: その型の【全】失敗理由。
template <class F, class Eq, class E>
static void check_result_type(const char* label, const F& success_src, const F& failure_src,
                              E failure_reason, const std::vector<E>& errs, Eq eq) {
  CHECK(success_src.ok());
  CHECK(!failure_src.ok());
  // has_error の負の対照（RR-3）: 成功時は【全理由】で false
  for (E e : errs) CHECK(!success_src.has_error(e));
  // 失敗時は該当理由だけ true、他の理由は false
  for (E e : errs) CHECK(failure_src.has_error(e) == (e == failure_reason));

  // コピー構成（成功・失敗）
  F ok_copy(success_src);
  CHECK(ok_copy.ok() && eq(ok_copy.value(), success_src.value()));
  F ng_copy(failure_src);
  CHECK(!ng_copy.ok() && ng_copy.has_error(failure_reason));

  // 名前付きオブジェクトの右辺値からの構成（コピー省略が起きない経路。RR-3）
  F ok_named(success_src);
  F ok_from_rvalue(std::move(ok_named));
  CHECK(ok_from_rvalue.ok() && eq(ok_from_rvalue.value(), success_src.value()));
  F ng_named(failure_src);
  F ng_from_rvalue(std::move(ng_named));
  CHECK(!ng_from_rvalue.ok() && ng_from_rvalue.has_error(failure_reason));

  // 代入: 交差状態（成功 <- 失敗、失敗 <- 成功）
  ok_copy = failure_src;
  CHECK(!ok_copy.ok() && ok_copy.has_error(failure_reason));
  ng_copy = success_src;
  CHECK(ng_copy.ok() && eq(ng_copy.value(), success_src.value()));

  // 代入: 同状態間（成功 <- 成功、失敗 <- 失敗。別オブジェクト同士。RR-3）
  F ok_other(success_src);
  ok_other = success_src;
  CHECK(ok_other.ok() && eq(ok_other.value(), success_src.value()));
  F ng_other(failure_src);
  ng_other = failure_src;
  CHECK(!ng_other.ok() && ng_other.has_error(failure_reason));

  // 名前付き右辺値からの代入
  F ok_mv_src(success_src);
  ng_other = std::move(ok_mv_src);
  CHECK(ng_other.ok() && eq(ng_other.value(), success_src.value()));

  // 自己代入（参照経由。意味は自己代入そのもの）
  F& ok_alias = ok_other;
  ok_other = ok_alias;
  CHECK(ok_other.ok() && eq(ok_other.value(), success_src.value()));
  F& ng_alias = ok_copy;  // ok_copy は現在【失敗】状態
  ok_copy = ng_alias;
  CHECK(!ok_copy.ok() && ok_copy.has_error(failure_reason));

  bump(label);
}


static void ea12_result_type_checks() {
  auto p = Entry::make_point(0, 0, 0).value();
  auto q = Entry::make_point(1, 0, 0).value();
  auto r = Entry::make_point(0, 1, 0).value();
  auto eq_plane = [](const SupportPlane& x, const SupportPlane& y) {
    return mpz_cmp(oracle::to_mpz(x.a()).v, oracle::to_mpz(y.a()).v) == 0 &&
           mpz_cmp(oracle::to_mpz(x.b()).v, oracle::to_mpz(y.b()).v) == 0 &&
           mpz_cmp(oracle::to_mpz(x.c()).v, oracle::to_mpz(y.c()).v) == 0 &&
           mpz_cmp(oracle::to_mpz(x.d()).v, oracle::to_mpz(y.d()).v) == 0;
  };
  auto eq_point = [](const QuantizedPoint& x, const QuantizedPoint& y) {
    return mpz_cmp(oracle::to_mpz(x.x()).v, oracle::to_mpz(y.x()).v) == 0 &&
           mpz_cmp(oracle::to_mpz(x.y()).v, oracle::to_mpz(y.y()).v) == 0 &&
           mpz_cmp(oracle::to_mpz(x.z()).v, oracle::to_mpz(y.z()).v) == 0;
  };
  // 4 成分すべてを比較する（N-1: x2/x3 の欠損を見逃さない）
  auto eq_homo = [](const HomogeneousPoint& x, const HomogeneousPoint& y) {
    return mpz_cmp(oracle::to_mpz(x.x1()).v, oracle::to_mpz(y.x1()).v) == 0 &&
           mpz_cmp(oracle::to_mpz(x.x2()).v, oracle::to_mpz(y.x2()).v) == 0 &&
           mpz_cmp(oracle::to_mpz(x.x3()).v, oracle::to_mpz(y.x3()).v) == 0 &&
           mpz_cmp(oracle::to_mpz(x.x4()).v, oracle::to_mpz(y.x4()).v) == 0;
  };

  // OP-1 の結果（失敗理由 1 種）
  check_result_type("result_type_plane_from_points", plane_from_points(p, q, r),
                    plane_from_points(p, p, q), PlaneFromPointsError::degenerate_points,
                    {PlaneFromPointsError::degenerate_points}, eq_plane);

  // H-7a 点入口（失敗理由 1 種）
  check_result_type("result_type_point_entry", Entry::make_point(1, 2, 3),
                    Entry::make_point(kCoordLimitV + 1, 0, 0), PointEntryError::out_of_range,
                    {PointEntryError::out_of_range}, eq_point);

  // H-7b 平面入口（失敗理由 2 種 → has_error の別理由 false を実際に検査できる。RR-3）
  const std::vector<PlaneEntryError> plane_errs = {PlaneEntryError::out_of_range,
                                                   PlaneEntryError::degenerate_plane};
  check_result_type("result_type_plane_entry_oor", make_tp_i64(1, 2, 3, -4),
                    make_tp_i64(kNormalLimitN + 1, 0, 1, 0), PlaneEntryError::out_of_range,
                    plane_errs, eq_plane);
  check_result_type("result_type_plane_entry_degenerate", make_tp_i64(1, 2, 3, -4),
                    make_tp_i64(0, 0, 0, 5), PlaneEntryError::degenerate_plane, plane_errs,
                    eq_plane);
  // 失敗理由の異なる結果どうしの代入（理由が正しく入れ替わること。RR-3）
  {
    auto oor = make_tp_i64(kNormalLimitN + 1, 0, 1, 0);
    auto deg = make_tp_i64(0, 0, 0, 5);
    CHECK(oor.has_error(PlaneEntryError::out_of_range));
    CHECK(deg.has_error(PlaneEntryError::degenerate_plane));
    auto t = oor;
    t = deg;
    CHECK(!t.ok() && t.has_error(PlaneEntryError::degenerate_plane) &&
          !t.has_error(PlaneEntryError::out_of_range));
    t = oor;
    CHECK(!t.ok() && t.has_error(PlaneEntryError::out_of_range) &&
          !t.has_error(PlaneEntryError::degenerate_plane));
    bump("result_type_error_reason_swap");
  }

  // OP-4 の結果（失敗理由 1 種）
  {
    auto s1 = make_tp_i64(1, 0, 0, -1).value();
    auto s2 = make_tp_i64(0, 1, 0, -2).value();
    auto s3 = make_tp_i64(0, 0, 1, -3).value();
    auto par = make_tp_i64(1, 0, 0, -5).value();  // s1 と平行 → 非一意
    check_result_type("result_type_intersect", intersect_3_planes(s1, s2, s3),
                      intersect_3_planes(s1, par, s2), IntersectError::no_unique_intersection,
                      {IntersectError::no_unique_intersection}, eq_homo);
  }
}

// ---- EA-12(c): 失敗ペイロードへのアクセスは停止（子プロセス検査） -------------

static int ea12_abort_child() {
  auto p = Entry::make_point(1, 1, 1).value();
  auto q = Entry::make_point(2, 2, 2).value();
  auto r = Entry::make_point(3, 3, 3).value();
  auto res = plane_from_points(p, q, r);  // 共線 → 失敗
  if (res.ok()) return 3;
  if (!res.has_error(PlaneFromPointsError::degenerate_points)) return 4;
  std::fputs("EA12-CHILD-BEFORE-VALUE\n", stdout);
  std::fflush(stdout);
  (void)res.value();  // 契約違反 → abort（R5）
  return 5;
}

static int ea12_ok_child() {
  auto p = Entry::make_point(0, 0, 0).value();
  auto q = Entry::make_point(1, 0, 0).value();
  auto r = Entry::make_point(0, 1, 0).value();
  auto res = plane_from_points(p, q, r);
  if (!res.ok()) return 3;
  (void)res.value();
  std::fputs("EA12-CHILD-VALUE-OK\n", stdout);
  std::fflush(stdout);
  return 0;
}

// 負の対照: R5 と無関係の abort（固有診断なし）。判定器がこれを R5 停止と誤認しないこと。
static int ea12_other_abort_child() {
  std::fputs("EA12-CHILD-BEFORE-VALUE\n", stdout);  // マーカーだけでは R5 と判定しない
  std::fflush(stdout);
  std::abort();
}

// 負の対照（RR-2）: 両出力を閉じてから停止しない子。EOF を「子の終了」と同一視すると
// 無期限に待ち続ける経路を露出させる。
static int ea12_hang_child() {
  close(1);
  close(2);
  for (;;) pause();  // シグナルが来るまで眠り続ける（SIGKILL で回収されるはず）
}

// 負の対照（RR-2）: stdout だけ閉じ、stderr に書いてから正常終了する子（片側 EOF）
static int ea12_halfclose_child() {
  close(1);
  std::fputs("EA12-CHILD-STDERR-ONLY\n", stderr);
  std::fflush(stderr);
  return 0;
}

struct ChildResult {
  bool reaped = false;        // 子を回収できた
  bool timed_out = false;     // 期限に達して強制終了を試みた
  int wait_status = 0;
  std::string out, err;
  const char* infra_error = nullptr;  // clock/pipe/fork/poll/read/waitpid 自体の失敗
};

// 試験用フック（§14.2 の注入）: >= 0 のとき、残り回数を使い切った後の呼び出しを失敗させる。
// -1 なら無効。試験からのみ設定する。
static int g_clock_fail_countdown = -1;

// 単調時計。失敗を握りつぶさない（N-2）
static bool monotonic_seconds(double& out) {
  if (g_clock_fail_countdown >= 0) {
    if (g_clock_fail_countdown == 0) return false;
    --g_clock_fail_countdown;
  }
  struct timespec ts;
  if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return false;
  out = static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
  return true;
}

// SIGKILL を送り、【有界に】回収を試みる（§14.2）。
// 時計が使える場合は 5 秒、使えない場合は反復回数（250 × 20ms）で上限を設ける。
// ブロッキング waitpid は使わない。回収できなければ reaped=false のまま戻り、
// 既存の infra_error を保持する（上書きしない）。
static void reap_bounded(pid_t pid, struct ChildResult& res);

// fork + 2 本のパイプで stdout / stderr を回収する。
// RR-2: 単調時計の deadline を出力回収と終了確認（waitpid WNOHANG）で共有し、
// EOF と子の終了を同一視しない。EOF 済み fd は poll から外し、EINTR を扱う。
// 契約（N-2）: 期限に達したら SIGKILL を送り、さらに最大 5 秒だけ回収を試みる。
// それでも回収できなければ reaped=false・infra_error="reap_after_kill" を返す
//（「必ず回収する」ことは保証しない）。時計・read の恒久エラーも基盤エラーとして返す。
static ChildResult run_child(const char* self, const char* flag, double timeout_sec = 30.0) {
  ChildResult res;
  int po[2], pe[2];
  if (pipe(po) != 0) {
    res.infra_error = "pipe(stdout)";
    return res;
  }
  if (pipe(pe) != 0) {
    res.infra_error = "pipe(stderr)";
    close(po[0]);
    close(po[1]);
    return res;
  }
  pid_t pid = fork();
  if (pid < 0) {
    res.infra_error = "fork";
    close(po[0]);
    close(po[1]);
    close(pe[0]);
    close(pe[1]);
    return res;
  }
  if (pid == 0) {
    if (dup2(po[1], 1) < 0 || dup2(pe[1], 2) < 0) _exit(98);
    close(po[0]);
    close(po[1]);
    close(pe[0]);
    close(pe[1]);
    execl(self, self, flag, static_cast<char*>(nullptr));
    _exit(99);  // exec 失敗（起動失敗）
  }
  close(po[1]);
  close(pe[1]);
  int fd[2] = {po[0], pe[0]};
  bool open_fd[2] = {true, true};
  double now = 0.0;
  if (!monotonic_seconds(now)) {  // 時計の失敗は基盤エラー（N-2）
    res.infra_error = "clock_gettime";
    close(fd[0]);
    close(fd[1]);
    reap_bounded(pid, res);  // §14.2: ここもブロッキング待機に落ちない
    return res;
  }
  const double deadline = now + timeout_sec;
  char buf[512];
  for (;;) {
    // (1) 終了確認（EOF とは独立に確認する）
    if (!res.reaped) {
      int st = 0;
      pid_t w = waitpid(pid, &st, WNOHANG);
      if (w == pid) {
        res.reaped = true;
        res.wait_status = st;
      } else if (w < 0 && errno != EINTR) {
        res.infra_error = "waitpid";
        break;
      }
    }
    // (2) 回収も終了も済んだら完了
    if (res.reaped && !open_fd[0] && !open_fd[1]) break;
    // (3) 期限（実経過時間。poll の回数ではない）
    if (!monotonic_seconds(now)) {
      res.infra_error = "clock_gettime";
      break;
    }
    double remaining = deadline - now;
    if (remaining <= 0.0) {
      res.timed_out = true;
      break;
    }
    // (4) 開いている fd だけを poll する
    struct pollfd pfds[2];
    int nfds = 0;
    int idx[2] = {-1, -1};
    for (int i = 0; i < 2; ++i)
      if (open_fd[i]) {
        pfds[nfds].fd = fd[i];
        pfds[nfds].events = POLLIN;
        pfds[nfds].revents = 0;
        idx[nfds] = i;
        ++nfds;
      }
    int slice = static_cast<int>(remaining * 1000.0);
    if (slice > 100) slice = 100;  // 子の終了も定期的に確認するため細かく刻む
    if (slice < 1) slice = 1;
    if (nfds == 0) {
      // 両方 EOF だが未回収: 期限まで終了だけを待つ（ビジーにしない）
      struct timespec ts = {0, 20L * 1000L * 1000L};
      nanosleep(&ts, nullptr);
      continue;
    }
    int pr = poll(pfds, static_cast<nfds_t>(nfds), slice);
    if (pr < 0) {
      if (errno == EINTR) continue;
      res.infra_error = "poll";
      break;
    }
    for (int k = 0; k < nfds; ++k) {
      if (!(pfds[k].revents & (POLLIN | POLLHUP | POLLERR))) continue;
      ssize_t n = read(pfds[k].fd, buf, sizeof(buf));
      if (n > 0) {
        (idx[k] == 0 ? res.out : res.err).append(buf, static_cast<size_t>(n));
      } else if (n == 0) {
        open_fd[idx[k]] = false;  // 正常な EOF
      } else if (errno == EINTR || errno == EAGAIN) {
        // 一時的。次の周回で再試行する
      } else {
        // 恒久エラーは EOF と同一視せず基盤エラーにする（N-2）
        if (res.infra_error == nullptr) res.infra_error = "read";
        open_fd[idx[k]] = false;
      }
    }
    if (res.infra_error != nullptr) break;
  }
  close(fd[0]);
  close(fd[1]);
  // (5) 未回収なら有界に回収を試みる（§14.2）
  reap_bounded(pid, res);
  return res;
}

// 定義（前方宣言は上）。時計が使える場合は 5 秒、使えない場合は反復回数で上限を設ける。
static void reap_bounded(pid_t pid, ChildResult& res) {
  if (res.reaped) return;
  kill(pid, SIGKILL);
  double t = 0.0;
  const bool clock_ok = monotonic_seconds(t);
  const double deadline = t + 5.0;
  const int max_iters = 250;  // 250 × 20ms = 5 秒（時計が使えない場合の代替上限）
  for (int i = 0; i < max_iters; ++i) {
    int st = 0;
    pid_t w = waitpid(pid, &st, WNOHANG);
    if (w == pid) {
      res.reaped = true;
      res.wait_status = st;
      return;
    }
    if (w < 0 && errno != EINTR) break;
    struct timespec ts = {0, 20L * 1000L * 1000L};
    nanosleep(&ts, nullptr);
    if (clock_ok) {
      double now2 = 0.0;
      if (!monotonic_seconds(now2)) continue;  // 途中で時計を失っても反復上限で有界
      if (now2 >= deadline) break;
    }
  }
  if (!res.reaped && res.infra_error == nullptr) res.infra_error = "reap_after_kill";
}

// R5 停止の判定器: SIGABRT + 固有診断（stderr）+ 直前マーカー（stdout）の 3 点で判定する。
// 期限到達や基盤エラーは R5 停止と数えない。
static bool is_r5_stop(const ChildResult& r) {
  return r.reaped && !r.timed_out && r.infra_error == nullptr && WIFSIGNALED(r.wait_status) &&
         WTERMSIG(r.wait_status) == SIGABRT &&
         r.err.find("ember: contract violation: value() on failed result") != std::string::npos &&
         r.out.find("EA12-CHILD-BEFORE-VALUE") != std::string::npos;
}

static void ea12_process_checks(const char* self) {
  // 停止経路: 失敗 status を観測した後の value() → R5 停止と判定される
  {
    ChildResult r = run_child(self, "--ea12-abort-child");
    CHECK(r.infra_error == nullptr);
    CHECK(r.reaped && !r.timed_out);
    CHECK(is_r5_stop(r));
    bump("ea12_abort_confirmed");
  }
  // 負の対照 1: 成功結果の value() は停止しない
  {
    ChildResult r = run_child(self, "--ea12-ok-child");
    CHECK(r.infra_error == nullptr && r.reaped && !r.timed_out);
    CHECK(WIFEXITED(r.wait_status) && WEXITSTATUS(r.wait_status) == 0);
    CHECK(r.out.find("EA12-CHILD-VALUE-OK") != std::string::npos);
    CHECK(!is_r5_stop(r));
  }
  // 負の対照 2: 固有診断を伴わない別理由の abort は R5 停止と判定しない
  {
    ChildResult r = run_child(self, "--ea12-other-abort-child");
    CHECK(r.infra_error == nullptr && r.reaped && !r.timed_out);
    CHECK(WIFSIGNALED(r.wait_status) && WTERMSIG(r.wait_status) == SIGABRT);
    CHECK(!is_r5_stop(r));  // マーカーがあっても固有診断が無ければ R5 と誤認しない
    bump("ea12_other_abort_distinguished");
  }
  // 負の対照 3（RR-2）: 両出力を閉じて停止しない子。期限で打ち切り、SIGKILL 後に回収し、
  // R5 停止と判定しない。短い期限で検査する（ハングしないことの確認）。
  {
    double t0 = 0.0, t1 = 0.0;
    CHECK(monotonic_seconds(t0));
    ChildResult r = run_child(self, "--ea12-hang-child", 2.0);
    CHECK(monotonic_seconds(t1));
    double elapsed = t1 - t0;
    CHECK(r.timed_out);
    CHECK(r.reaped && WIFSIGNALED(r.wait_status) && WTERMSIG(r.wait_status) == SIGKILL);
    CHECK(r.infra_error == nullptr);
    CHECK(!is_r5_stop(r));
    CHECK(elapsed < 10.0);  // 期限 2 秒 + 回収。無期限待機なら到達しない
    bump("ea12_hang_child_timed_out");
  }
  // 負の対照 4（RR-2）: 片側 EOF（stdout だけ閉じる）でも stderr を取りこぼさず正常回収
  {
    ChildResult r = run_child(self, "--ea12-halfclose-child", 10.0);
    CHECK(r.infra_error == nullptr && r.reaped && !r.timed_out);
    CHECK(WIFEXITED(r.wait_status) && WEXITSTATUS(r.wait_status) == 0);
    CHECK(r.out.empty());
    CHECK(r.err.find("EA12-CHILD-STDERR-ONLY") != std::string::npos);
    bump("ea12_halfclose_child");
  }
  // 負の対照 5（RR-2）: 起動失敗（存在しない実行ファイル）は exec 失敗として観測される
  {
    ChildResult r = run_child("/nonexistent/ember-a0-tests", "--ea12-ok-child", 10.0);
    CHECK(r.infra_error == nullptr && r.reaped && !r.timed_out);
    CHECK(WIFEXITED(r.wait_status) && WEXITSTATUS(r.wait_status) == 99);  // exec 失敗の印
    CHECK(!is_r5_stop(r));
    bump("ea12_launch_failure_detected");
  }
  // 負の対照 6（§14.2）: 最初の時計取得が失敗しても、無期限待機に落ちず有界に戻る。
  // 停止しない子を相手に、時計を全面的に失敗させて注入する。
  {
    double t0 = 0.0, t1 = 0.0;
    CHECK(monotonic_seconds(t0));  // 注入前に計測
    g_clock_fail_countdown = 0;    // 以降の時計取得をすべて失敗させる
    ChildResult r = run_child(self, "--ea12-hang-child", 2.0);
    g_clock_fail_countdown = -1;
    CHECK(monotonic_seconds(t1));
    CHECK(r.infra_error != nullptr && std::strcmp(r.infra_error, "clock_gettime") == 0);
    CHECK(!is_r5_stop(r));                    // 失敗を R5 停止や成功として扱わない
    CHECK(r.reaped);                          // 反復上限の回収で回収できている
    CHECK(WIFSIGNALED(r.wait_status) && WTERMSIG(r.wait_status) == SIGKILL);
    CHECK(t1 - t0 < 15.0);                    // 有界に戻る（無期限待機なら到達しない）
    bump("ea12_clock_failure_initial_bounded");
  }
  // 負の対照 7（§14.2）: 途中で時計を失った場合も有界に戻り、基盤エラーを保持する
  {
    double t0 = 0.0, t1 = 0.0;
    CHECK(monotonic_seconds(t0));
    g_clock_fail_countdown = 3;  // 数回成功した後に失敗させる（ループ途中での喪失）
    ChildResult r = run_child(self, "--ea12-hang-child", 2.0);
    g_clock_fail_countdown = -1;
    CHECK(monotonic_seconds(t1));
    CHECK(r.infra_error != nullptr && std::strcmp(r.infra_error, "clock_gettime") == 0);
    CHECK(!is_r5_stop(r));
    CHECK(r.reaped);
    CHECK(t1 - t0 < 15.0);
    bump("ea12_clock_failure_midway_bounded");
  }
}

// ---- A1: 整数三角形の辺平面（SPEC 版0.6 §A1。T-1〜T-13 / O-1） ---------------

using P3 = std::array<std::int64_t, 3>;

static ember::QuantizedPoint qp(const P3& a) {
  auto r = Entry::make_point(a[0], a[1], a[2]);
  CHECK(r.ok());
  return r.value();
}

template <int B>
static long bitlen_of(const BoundedInt<B>& x) {
  Z z = oracle::to_mpz(x);
  if (mpz_sgn(z.v) == 0) return 0;
  Z m;
  mpz_abs(m.v, z.v);
  return static_cast<long>(mpz_sizeinbase(m.v, 2));
}

template <int B>
static void to_q(const BoundedInt<B>& x, Q& out) {
  Z z = oracle::to_mpz(x);
  mpq_set_z(out.v, z.v);
  mpq_canonicalize(out.v);
}

// 支持法線から軸 k（絶対値最大、同点は小さい添字）を独立に求める
static int axis_ref(const oracle::PlaneRef& s) {
  Z an[3];
  const mpz_t* ns[3] = {&s.a.v, &s.b.v, &s.c.v};
  for (int i = 0; i < 3; ++i) mpz_abs(an[i].v, *ns[i]);
  int k = 0;
  for (int i = 1; i < 3; ++i)
    if (mpz_cmp(an[i].v, an[k].v) > 0) k = i;
  return k;
}

// 辺 t (= i -> j) の対向頂点の添字
static int opposite_of(int t) { return (t + 2) % 3; }

// q（支持平面上の整数点）について、3 辺の評価が -|n[k]|*lambda_r と厳密に一致することを検査
static void a1_check_point(const TrianglePlanes& tp, const oracle::PlaneRef& ref, const P3& p0,
                           const P3& p1, const P3& p2, const P3& qi) {
  const int k = axis_ref(ref);
  Z ank;
  const mpz_t* ns[3] = {&ref.a.v, &ref.b.v, &ref.c.v};
  mpz_abs(ank.v, *ns[k]);

  std::array<Q, 3> qq;
  for (int i = 0; i < 3; ++i) {
    Z c = oracle::z_from_i64(qi[static_cast<size_t>(i)]);  // long 幅に依存しない
    mpq_set_z(qq[static_cast<size_t>(i)].v, c.v);
    mpq_canonicalize(qq[static_cast<size_t>(i)].v);
  }
  auto lam = oracle::solve_barycentric(p0, p1, p2, qq);
  CHECK(lam.has_value());
  if (!lam) return;

  const ember::QuantizedPoint qp_q = qp(qi);
  for (int t = 0; t < 3; ++t) {
    const EdgeEvalValue got = evaluate_at_integer_point(tp.edge(t), qp_q);
    track_max("max_bits_edge_eval", bitlen_of(got));
    CHECK(bitlen_of(got) <= 55);
    // 期待値 = -|n[k]| * lambda_r（O-1 の消去法による独立経路）
    Q want, ankq;
    mpq_set_z(ankq.v, ank.v);
    mpq_canonicalize(ankq.v);
    mpq_mul(want.v, ankq.v, (*lam)[static_cast<size_t>(opposite_of(t))].v);
    mpq_neg(want.v, want.v);
    Q gotq;
    to_q(got, gotq);
    CHECK(mpq_cmp(gotq.v, want.v) == 0);
    const int sg = mpq_sgn(gotq.v);
    if (sg == 0) bump("a1_sign_zero");
    else if (sg < 0) bump("a1_sign_negative");
    else bump("a1_sign_positive");
  }
}

// 三角形 1 つ分の検査（T-1, T-2, T-3〜T-6 を格子走査で覆う）
static void a1_triangle(const P3& p0, const P3& p1, const P3& p2, const P3& e1, const P3& e2,
                        int m, const char* axis_counter) {
  auto tpr = triangle_planes_from_points(qp(p0), qp(p1), qp(p2));
  CHECK(tpr.ok());
  if (!tpr.ok()) return;
  const TrianglePlanes& tp = tpr.value();
  oracle::PlaneRef ref = oracle::plane_from_points_ref(p0, p1, p2);

  // 軸の選択が独立計算と一致する（T-9 / T-10）
  const int k = axis_ref(ref);
  for (int t = 0; t < 3; ++t) CHECK(tp.edge(t).axis() == k);
  bump(axis_counter);

  // 支持平面の係数が A0 と一致する（A1 は支持平面の向きを変えない）
  auto sp = plane_from_points(qp(p0), qp(p1), qp(p2));
  CHECK(sp.ok());
  CHECK(compare(tp.support().a(), sp.value().a()) == 0);
  CHECK(compare(tp.support().b(), sp.value().b()) == 0);
  CHECK(compare(tp.support().c(), sp.value().c()) == 0);
  CHECK(compare(tp.support().d(), sp.value().d()) == 0);

  // 幅と不変条件（axis の成分は零）
  for (int t = 0; t < 3; ++t) {
    const EdgePlane& e = tp.edge(t);
    const EdgeNormalComp* comp[3] = {&e.a(), &e.b(), &e.c()};
    CHECK(comp[k]->is_zero());
    int nonzero = 0;
    for (int i = 0; i < 3; ++i) {
      track_max("max_bits_edge_normal", bitlen_of(*comp[i]));
      CHECK(bitlen_of(*comp[i]) <= 27);
      if (!comp[i]->is_zero()) ++nonzero;
    }
    CHECK(nonzero <= 2);
    track_max("max_bits_edge_offset", bitlen_of(e.d()));
    CHECK(bitlen_of(e.d()) <= 54);
  }

  const P3* vs[3] = {&p0, &p1, &p2};
  // T-1: 辺の両端点で 0 / T-2: 対向頂点で -|n[k]|
  for (int t = 0; t < 3; ++t) {
    a1_check_point(tp, ref, p0, p1, p2, *vs[t]);
  }
  bump("a1_case_vertices");

  // T-3〜T-6: 格子走査（内点・辺上・外点）。q = p0 + u*e1 + v*e2 は支持平面上の整数点。
  const int lo = -1, hi = m + 1;
  bool saw_interior = false;
  for (int u = lo; u <= hi; ++u) {
    for (int v = lo; v <= hi; ++v) {
      P3 q;
      bool in_range = true;
      for (int i = 0; i < 3; ++i) {
        const std::int64_t c = p0[static_cast<size_t>(i)] +
                               static_cast<std::int64_t>(u) * e1[static_cast<size_t>(i)] +
                               static_cast<std::int64_t>(v) * e2[static_cast<size_t>(i)];
        if (c < -kCoordLimitV || c > kCoordLimitV) in_range = false;
        q[static_cast<size_t>(i)] = c;
      }
      if (!in_range) continue;
      a1_check_point(tp, ref, p0, p1, p2, q);
      if (u > 0 && v > 0 && u + v < m) saw_interior = true;
    }
  }
  CHECK(saw_interior);
  bump("a1_case_interior_integer");
}

static void a1_edge_planes() {
  // T-9: 3 つの軸それぞれが選ばれる三角形。e1/e2 を m 倍して整数内点を作る。
  {  // n が z 方向 -> 軸 z
    const P3 e1 = {1, 0, 0}, e2 = {0, 1, 0}, p0 = {0, 0, 0};
    const int m = 5;
    const P3 p1 = {m * e1[0], m * e1[1], m * e1[2]};
    const P3 p2 = {m * e2[0], m * e2[1], m * e2[2]};
    a1_triangle(p0, p1, p2, e1, e2, m, "a1_axis_z");
  }
  {  // 軸 x
    const P3 e1 = {0, 1, 0}, e2 = {0, 0, 1}, p0 = {3, -2, 5};
    const int m = 5;
    P3 p1, p2;
    for (int i = 0; i < 3; ++i) {
      p1[static_cast<size_t>(i)] = p0[static_cast<size_t>(i)] + m * e1[static_cast<size_t>(i)];
      p2[static_cast<size_t>(i)] = p0[static_cast<size_t>(i)] + m * e2[static_cast<size_t>(i)];
    }
    a1_triangle(p0, p1, p2, e1, e2, m, "a1_axis_x");
  }
  {  // 軸 y
    const P3 e1 = {0, 0, 1}, e2 = {1, 0, 0}, p0 = {-4, 7, 1};
    const int m = 5;
    P3 p1, p2;
    for (int i = 0; i < 3; ++i) {
      p1[static_cast<size_t>(i)] = p0[static_cast<size_t>(i)] + m * e1[static_cast<size_t>(i)];
      p2[static_cast<size_t>(i)] = p0[static_cast<size_t>(i)] + m * e2[static_cast<size_t>(i)];
    }
    a1_triangle(p0, p1, p2, e1, e2, m, "a1_axis_y");
  }
  {  // 斜め（軸に平行でない辺）
    const P3 e1 = {1, 1, 0}, e2 = {0, 1, 1}, p0 = {2, 3, -4};
    const int m = 6;
    P3 p1, p2;
    for (int i = 0; i < 3; ++i) {
      p1[static_cast<size_t>(i)] = p0[static_cast<size_t>(i)] + m * e1[static_cast<size_t>(i)];
      p2[static_cast<size_t>(i)] = p0[static_cast<size_t>(i)] + m * e2[static_cast<size_t>(i)];
    }
    auto ref = oracle::plane_from_points_ref(p0, p1, p2);
    a1_triangle(p0, p1, p2, e1, e2, m, axis_ref(ref) == 0 ? "a1_axis_x"
                                        : (axis_ref(ref) == 1 ? "a1_axis_y" : "a1_axis_z"));
  }

  // T-10: |n| の同点 -> 小さい添字（反例の三角形: n = (0,-1,1)）
  {
    const P3 p0 = {0, 0, 0}, p1 = {1, 0, 0}, p2 = {0, 1, 1};
    auto tpr = triangle_planes_from_points(qp(p0), qp(p1), qp(p2));
    CHECK(tpr.ok());
    oracle::PlaneRef ref = oracle::plane_from_points_ref(p0, p1, p2);
    CHECK(mpz_cmp_si(ref.a.v, 0) == 0);
    CHECK(mpz_cmpabs(ref.b.v, ref.c.v) == 0);  // |n_y| == |n_z| の同点
    CHECK(tpr.value().edge(0).axis() == 1);    // 小さい添字（y）
    bump("a1_tie_smallest_index");
    // 版2 §2 の反例: 候補 A の法線 (0,1,1) とは平行でない（係数一致を期待しない）
    const EdgePlane& e0 = tpr.value().edge(0);
    CHECK(e0.a().is_zero() && e0.b().is_zero() && !e0.c().is_zero());
  }

  // T-7: 巡回置換で辺列が対応して並び替わる
  {
    const P3 p0 = {0, 0, 0}, p1 = {9, 0, 0}, p2 = {0, 9, 3};
    auto A = triangle_planes_from_points(qp(p0), qp(p1), qp(p2));
    auto B = triangle_planes_from_points(qp(p1), qp(p2), qp(p0));
    CHECK(A.ok() && B.ok());
    for (int t = 0; t < 3; ++t) {
      const EdgePlane& x = A.value().edge((t + 1) % 3);
      const EdgePlane& y = B.value().edge(t);
      CHECK(x.axis() == y.axis());
      CHECK(compare(x.a(), y.a()) == 0 && compare(x.b(), y.b()) == 0 &&
            compare(x.c(), y.c()) == 0 && compare(x.d(), y.d()) == 0);
    }
    bump("a1_case_cyclic");
  }

  // T-8: 頂点順の反転。支持平面の係数は反転するが、同じ幾何学的辺の係数は不変。
  {
    const P3 p0 = {0, 0, 0}, p1 = {9, 0, 0}, p2 = {0, 9, 3};
    auto A = triangle_planes_from_points(qp(p0), qp(p1), qp(p2));
    auto R = triangle_planes_from_points(qp(p0), qp(p2), qp(p1));
    CHECK(A.ok() && R.ok());
    // 支持平面の係数は反転
    CHECK(compare(A.value().support().a(), neg(R.value().support().a())) == 0);
    CHECK(compare(A.value().support().b(), neg(R.value().support().b())) == 0);
    CHECK(compare(A.value().support().c(), neg(R.value().support().c())) == 0);
    CHECK(compare(A.value().support().d(), neg(R.value().support().d())) == 0);
    // 同じ幾何学的辺の対応: A の辺 (0,1),(1,2),(2,0) は R の辺 (2,0),(1,2),(0,1)
    const int map_a[3] = {0, 1, 2};
    const int map_r[3] = {2, 1, 0};
    for (int t = 0; t < 3; ++t) {
      const EdgePlane& x = A.value().edge(map_a[t]);
      const EdgePlane& y = R.value().edge(map_r[t]);
      CHECK(x.axis() == y.axis());
      CHECK(compare(x.a(), y.a()) == 0 && compare(x.b(), y.b()) == 0 &&
            compare(x.c(), y.c()) == 0 && compare(x.d(), y.d()) == 0);
    }
    bump("a1_case_reversed");
  }

  // T-11: 共線・重複は失敗（有効な辺を部分的に返さない）
  {
    const P3 a = {0, 0, 0}, b = {2, 4, 6}, c = {4, 8, 12};  // 共線
    auto r = triangle_planes_from_points(qp(a), qp(b), qp(c));
    CHECK(!r.ok() && r.has_error(PlaneFromPointsError::degenerate_points));
    bump("a1_degenerate_failure");
    auto r2 = triangle_planes_from_points(qp(a), qp(a), qp(b));  // 重複
    CHECK(!r2.ok() && r2.has_error(PlaneFromPointsError::degenerate_points));
    bump("a1_degenerate_failure");
    auto r3 = triangle_planes_from_points(qp(a), qp(a), qp(a));  // 3 点同一
    CHECK(!r3.ok() && r3.has_error(PlaneFromPointsError::degenerate_points));
    bump("a1_degenerate_failure");
  }

  // T-12: 座標限界
  {
    const std::int64_t V = kCoordLimitV;
    const P3 p0 = {-V, -V, -V}, p1 = {V, -V, -V}, p2 = {-V, V, V};
    auto tpr = triangle_planes_from_points(qp(p0), qp(p1), qp(p2));
    CHECK(tpr.ok());
    oracle::PlaneRef ref = oracle::plane_from_points_ref(p0, p1, p2);
    const TrianglePlanes& tp = tpr.value();
    CHECK(tp.edge(0).axis() == axis_ref(ref));
    for (int t = 0; t < 3; ++t) {
      const EdgePlane& e = tp.edge(t);
      const EdgeNormalComp* comp[3] = {&e.a(), &e.b(), &e.c()};
      for (int i = 0; i < 3; ++i) {
        track_max("max_bits_edge_normal", bitlen_of(*comp[i]));
        CHECK(bitlen_of(*comp[i]) <= 27);
      }
      track_max("max_bits_edge_offset", bitlen_of(e.d()));
      CHECK(bitlen_of(e.d()) <= 54);
    }
    const P3* vs[3] = {&p0, &p1, &p2};
    for (int t = 0; t < 3; ++t) a1_check_point(tp, ref, p0, p1, p2, *vs[t]);
    bump("a1_case_limits");
  }

  // T-13: 細長い三角形（長辺を持ちつつ |n[k]| == 1）。
  //   e1 x e2 = (0, (M-1)^2 - M(M-2), 0) = (0, 1, 0)。A1_REVIEW の指定どおり M = V。
  {
    const std::int64_t M = kCoordLimitV;
    const P3 p0 = {0, 0, 0}, p1 = {M, 0, M - 1}, p2 = {M - 1, 0, M - 2};
    auto tpr = triangle_planes_from_points(qp(p0), qp(p1), qp(p2));
    CHECK(tpr.ok());
    oracle::PlaneRef ref = oracle::plane_from_points_ref(p0, p1, p2);
    const int k = axis_ref(ref);
    Z ank;
    const mpz_t* ns[3] = {&ref.a.v, &ref.b.v, &ref.c.v};
    mpz_abs(ank.v, *ns[k]);
    CHECK(mpz_cmp_si(ank.v, 1) == 0);  // |n[k]| == 1
    const P3* vs[3] = {&p0, &p1, &p2};
    for (int t = 0; t < 3; ++t) a1_check_point(tpr.value(), ref, p0, p1, p2, *vs[t]);
    bump("a1_case_sliver");
  }
}

// ---- A2: 凸多角形の表現と頂点列挙（SPEC 版0.7 §A2） --------------------------

// 平面（支持・辺のどちらでも）を正解器の PlaneRef へ写す
template <class P>
static oracle::PlaneRef plane_ref_of(const P& p) {
  oracle::PlaneRef r;
  mpz_set(r.a.v, oracle::to_mpz(p.a()).v);
  mpz_set(r.b.v, oracle::to_mpz(p.b()).v);
  mpz_set(r.c.v, oracle::to_mpz(p.c()).v);
  mpz_set(r.d.v, oracle::to_mpz(p.d()).v);
  return r;
}

// 同次点を平面式へ代入した符号（A0 の classify と同じ規約: 残差の符号 × x4 の符号）
static int side_of(const oracle::PlaneRef& pl, const HomogeneousPoint& h) {
  Z x1 = oracle::to_mpz(h.x1()), x2 = oracle::to_mpz(h.x2()), x3 = oracle::to_mpz(h.x3()),
    x4 = oracle::to_mpz(h.x4());
  Z res = oracle::residual(pl, x1, x2, x3, x4);
  return mpz_sgn(res.v) * mpz_sgn(x4.v);
}

// 同次点の有理座標
static std::array<Q, 3> rational_of(const HomogeneousPoint& h) {
  std::array<Q, 3> out;
  Z x4 = oracle::to_mpz(h.x4());
  const Z xs[3] = {oracle::to_mpz(h.x1()), oracle::to_mpz(h.x2()), oracle::to_mpz(h.x3())};
  for (int i = 0; i < 3; ++i) {
    mpq_set_num(out[static_cast<size_t>(i)].v, xs[i].v);
    mpq_set_den(out[static_cast<size_t>(i)].v, x4.v);
    mpq_canonicalize(out[static_cast<size_t>(i)].v);
  }
  return out;
}

// 交点の独立照合（O-2）: 3 平面への残差 0 と、消去法で解いた座標との一致
static void a2_check_vertex(const oracle::PlaneRef& s, const oracle::PlaneRef& b1,
                            const oracle::PlaneRef& b2, const HomogeneousPoint& h) {
  Z x1 = oracle::to_mpz(h.x1()), x2 = oracle::to_mpz(h.x2()), x3 = oracle::to_mpz(h.x3()),
    x4 = oracle::to_mpz(h.x4());
  CHECK(mpz_sgn(x4.v) != 0);
  const oracle::PlaneRef* rs[3] = {&s, &b1, &b2};
  for (int i = 0; i < 3; ++i) CHECK(mpz_sgn(oracle::residual(*rs[i], x1, x2, x3, x4).v) == 0);
  auto sol = oracle::solve_intersection(s, b1, b2);
  CHECK(sol.has_value());
  if (sol) {
    std::array<Q, 3> got = rational_of(h);
    for (int i = 0; i < 3; ++i)
      CHECK(mpq_cmp(got[static_cast<size_t>(i)].v, (*sol)[static_cast<size_t>(i)].v) == 0);
  }
  // 分子は 3 成分すべてを見る（x1 だけでは最大を取り逃がす）
  track_max("max_bits_a2_numerator", static_cast<long>(mpz_sizeinbase(x1.v, 2)));
  track_max("max_bits_a2_numerator", static_cast<long>(mpz_sizeinbase(x2.v, 2)));
  track_max("max_bits_a2_numerator", static_cast<long>(mpz_sizeinbase(x3.v, 2)));
  track_max("max_bits_a2_denominator", static_cast<long>(mpz_sizeinbase(x4.v, 2)));
}

// 種別の組の到達を数える
static void a2_bump_order(BoundKind k1, BoundKind k2) {
  if (k1 == BoundKind::edge && k2 == BoundKind::edge) bump("a2_order_edge_edge");
  else if (k1 == BoundKind::edge) bump("a2_order_edge_support");
  else if (k2 == BoundKind::edge) bump("a2_order_support_edge");
  else bump("a2_order_support_support");
}

static void a2_polygons() {
  // 支持平面の法線が +z になる大きめの三角形
  const P3 A = {0, 0, 0}, B = {20, 0, 0}, C = {0, 20, 0};
  auto tpr = triangle_planes_from_points(qp(A), qp(B), qp(C));
  CHECK(tpr.ok());
  if (!tpr.ok()) return;
  const TrianglePlanes& tp = tpr.value();
  const SupportPlane& S = tp.support();
  const oracle::PlaneRef Sref = oracle::plane_from_points_ref(A, B, C);

  const EdgePlane edges[3] = {tp.edge(0), tp.edge(1), tp.edge(2)};  // (A,B) (B,C) (C,A)

  // ---- 場面 1: 三角形そのもの（境界 3 枚すべて edge）----------------------
  {
    const BoundKind kind[3] = {BoundKind::edge, BoundKind::edge, BoundKind::edge};
    const int idx[3] = {0, 1, 2};
    PolygonBounds pb;
    pb.kind = kind; pb.index = idx; pb.edges = edges; pb.supports = nullptr; pb.count = 3;
    VertexSlot out[3];
    auto r = enumerate_vertices(S, pb, out, 3);
    CHECK(r.ok());
    if (r.ok()) {
      CHECK(r.value() == 3);
      const P3* vs[3] = {&A, &B, &C};
      for (int i = 0; i < 3; ++i) {
        CHECK(out[i].written());
        a2_bump_order(kind[i], kind[(i + 1) % 3]);
        oracle::PlaneRef b1 = plane_ref_of(edges[i]), b2 = plane_ref_of(edges[(i + 1) % 3]);
        a2_check_vertex(Sref, b1, b2, out[i].point());
        // 頂点 i は元の p(i+1) に対応する（SPEC 版0.7 §A2）
        std::array<Q, 3> got = rational_of(out[i].point());
        const P3& want = *vs[(i + 1) % 3];
        for (int c = 0; c < 3; ++c) {
          Q w;
          Z wz = oracle::z_from_i64(want[static_cast<size_t>(c)]);
          mpq_set_z(w.v, wz.v);
          mpq_canonicalize(w.v);
          CHECK(mpq_cmp(got[static_cast<size_t>(c)].v, w.v) == 0);
        }
      }
      bump("a2_case_triangle");
    }
  }

  // ---- 場面 2: 正方形（4 順序すべてに到達）--------------------------------
  // 境界: AB(y>=0) / x<=6 / y<=6 / CA(x>=0)。内部は非正側。
  {
    const P3 cx0 = {6, 0, 0}, cx1 = {6, 1, 0}, cx2 = {6, 0, 1};   // x = 6
    const P3 cy0 = {0, 6, 0}, cy1 = {0, 6, 1}, cy2 = {1, 6, 0};   // y = 6
    auto px = plane_from_points(qp(cx0), qp(cx1), qp(cx2));
    auto py = plane_from_points(qp(cy0), qp(cy1), qp(cy2));
    CHECK(px.ok() && py.ok());
    if (!px.ok() || !py.ok()) return;
    const SupportPlane sups[2] = {px.value(), py.value()};
    const oracle::PlaneRef sup_refs[2] = {oracle::plane_from_points_ref(cx0, cx1, cx2),
                                          oracle::plane_from_points_ref(cy0, cy1, cy2)};

    const BoundKind kind[4] = {BoundKind::edge, BoundKind::support, BoundKind::support,
                               BoundKind::edge};
    const int idx[4] = {0, 0, 1, 2};  // AB / x=6 / y=6 / CA
    PolygonBounds pb;
    pb.kind = kind; pb.index = idx; pb.edges = edges; pb.supports = sups; pb.count = 4;
    VertexSlot out[4];
    auto r = enumerate_vertices(S, pb, out, 4);
    CHECK(r.ok());
    if (r.ok()) {
      CHECK(r.value() == 4);
      // 期待する頂点（反時計回り）: (6,0) (6,6) (0,6) (0,0)
      const std::int64_t want[4][3] = {{6, 0, 0}, {6, 6, 0}, {0, 6, 0}, {0, 0, 0}};
      for (int i = 0; i < 4; ++i) {
        const int j = (i + 1) % 4;
        CHECK(out[i].written());
        a2_bump_order(kind[i], kind[j]);
        oracle::PlaneRef b1 = (kind[i] == BoundKind::edge) ? plane_ref_of(edges[idx[i]])
                                                           : sup_refs[idx[i]];
        oracle::PlaneRef b2 = (kind[j] == BoundKind::edge) ? plane_ref_of(edges[idx[j]])
                                                           : sup_refs[idx[j]];
        a2_check_vertex(Sref, b1, b2, out[i].point());
        std::array<Q, 3> got = rational_of(out[i].point());
        for (int c = 0; c < 3; ++c) {
          Q w;
          Z wz = oracle::z_from_i64(want[i][c]);
          mpq_set_z(w.v, wz.v);
          mpq_canonicalize(w.v);
          CHECK(mpq_cmp(got[static_cast<size_t>(c)].v, w.v) == 0);
        }
        // 混合多角形の照合: 支持平面上（残差 0）で、全境界が非正。
        // 指定の隣接 2 枚は 0。0 になる枚数は数えるが「ちょうど 2 枚」とは仮定しない。
        int zero_count = 0;
        for (int t = 0; t < 4; ++t) {
          oracle::PlaneRef pr = (kind[t] == BoundKind::edge) ? plane_ref_of(edges[idx[t]])
                                                             : sup_refs[idx[t]];
          const int sd = side_of(pr, out[i].point());
          CHECK(sd <= 0);  // 内部は非正
          if (sd == 0) ++zero_count;
          if (t == i || t == j) CHECK(sd == 0);  // 指定の 2 枚は 0
        }
        CHECK(zero_count >= 2);
        track_max("max_a2_zero_bounds_at_vertex", static_cast<long>(zero_count));
        bump("a2_vertex_all_bounds_nonpositive");
      }
      bump("a2_case_square_mixed");
    }
  }

  // ---- 場面 3: 容量不足（計算・書込みの前に失敗し、出力を変更しない）-------
  {
    const BoundKind kind[3] = {BoundKind::edge, BoundKind::edge, BoundKind::edge};
    const int idx[3] = {0, 1, 2};
    PolygonBounds pb;
    pb.kind = kind; pb.index = idx; pb.edges = edges; pb.supports = nullptr; pb.count = 3;
    VertexSlot out[3];
    auto r = enumerate_vertices(S, pb, out, 2);
    CHECK(!r.ok() && r.has_error(VertexEnumError::insufficient_capacity));
    for (int i = 0; i < 3; ++i) CHECK(!out[i].written());  // 出力は変更されない
    bump("a2_insufficient_capacity");
  }

  // ---- 場面 4: 境界が 3 枚未満 -------------------------------------------
  {
    const BoundKind kind[2] = {BoundKind::edge, BoundKind::edge};
    const int idx[2] = {0, 1};
    PolygonBounds pb;
    pb.kind = kind; pb.index = idx; pb.edges = edges; pb.supports = nullptr; pb.count = 2;
    VertexSlot out[2];
    auto r = enumerate_vertices(S, pb, out, 2);
    CHECK(!r.ok() && r.has_error(VertexEnumError::too_few_bounds));
    bump("a2_too_few_bounds");
  }

  // ---- 場面 5: 【途中】で非一意になる → 列挙全体が失敗 --------------------
  // 並びを (CA, AB, y=6) にすると、最初の対 (CA, AB) は一意で 1 点が計算され、
  // 次の対 (AB, y=6) が平行で失敗する。最初の交点で失敗する経路ではない。
  {
    const P3 cy0 = {0, 6, 0}, cy1 = {0, 6, 1}, cy2 = {1, 6, 0};  // y = 6。AB(y=0) と平行
    auto py = plane_from_points(qp(cy0), qp(cy1), qp(cy2));
    CHECK(py.ok());
    if (!py.ok()) return;
    const SupportPlane sups[1] = {py.value()};
    const oracle::PlaneRef sup_ref = oracle::plane_from_points_ref(cy0, cy1, cy2);
    const BoundKind kind[3] = {BoundKind::edge, BoundKind::edge, BoundKind::support};
    const int idx[3] = {2, 0, 0};  // CA / AB / y=6
    PolygonBounds pb;
    pb.kind = kind; pb.index = idx; pb.edges = edges; pb.supports = sups; pb.count = 3;

    // 既存 O-2 で、一意／非一意を独立に照合する
    oracle::PlaneRef ca = plane_ref_of(edges[2]), ab = plane_ref_of(edges[0]);
    auto s01 = oracle::solve_intersection(Sref, ca, ab);
    CHECK(s01.has_value());  // 対 (CA, AB) は一意
    bump("a2_pair_unique_confirmed");
    auto s12 = oracle::solve_intersection(Sref, ab, sup_ref);
    CHECK(!s12.has_value());  // 対 (AB, y=6) は非一意
    bump("a2_pair_singular_confirmed");

    VertexSlot out[3];
    auto r = enumerate_vertices(S, pb, out, 3);
    CHECK(!r.ok() && r.has_error(VertexEnumError::no_unique_intersection));
    // ★ 契約: 列挙が失敗した以上、部分出力は利用しない。
    //   out[0] は書き込まれている可能性があるが、point() を読まない。
    //   （全出力が不変であることは保証していない。）
    bump("a2_no_unique_intersection_midway");
  }
}

// ---- A3: 平面による分類と切断（SPEC 版0.8 §A3） ------------------------------

// 出力側の多角形を検査する: 頂点を列挙し、全境界が非正、各頂点を O-2 で照合する。
static void a3_check_side(const SupportPlane& S, const oracle::PlaneRef& Sref,
                          const EdgePlane* edges, const SupportPlane* sups, const BoundKind* kind,
                          const int* index, int count) {
  PolygonBounds pb;
  pb.kind = kind; pb.index = index; pb.edges = edges; pb.supports = sups; pb.count = count;
  VertexSlot vs[8];
  CHECK(count <= 8);
  auto r = enumerate_vertices(S, pb, vs, 8);
  CHECK(r.ok());
  if (!r.ok()) return;
  for (int i = 0; i < count; ++i) {
    const int j = (i + 1) % count;
    oracle::PlaneRef b1 = (kind[i] == BoundKind::edge) ? plane_ref_of(edges[index[i]])
                                                       : plane_ref_of(sups[index[i]]);
    oracle::PlaneRef b2 = (kind[j] == BoundKind::edge) ? plane_ref_of(edges[index[j]])
                                                       : plane_ref_of(sups[index[j]]);
    a2_check_vertex(Sref, b1, b2, vs[i].point());
    for (int t = 0; t < count; ++t) {
      oracle::PlaneRef pr = (kind[t] == BoundKind::edge) ? plane_ref_of(edges[index[t]])
                                                         : plane_ref_of(sups[index[t]]);
      CHECK(side_of(pr, vs[i].point()) <= 0);  // 内部非正
    }
  }
  bump("a3_side_nonpositive");
}

static void a3_split() {
  // 支持平面の法線が +z の三角形。頂点 i = 元の p(i+1)（A2）。
  const P3 A = {0, 0, 0}, B = {20, 0, 0}, C = {0, 20, 0};
  auto tpr = triangle_planes_from_points(qp(A), qp(B), qp(C));
  CHECK(tpr.ok());
  if (!tpr.ok()) return;
  const SupportPlane& S = tpr.value().support();
  const oracle::PlaneRef Sref = oracle::plane_from_points_ref(A, B, C);
  const EdgePlane edges[3] = {tpr.value().edge(0), tpr.value().edge(1), tpr.value().edge(2)};
  const BoundKind in_kind[3] = {BoundKind::edge, BoundKind::edge, BoundKind::edge};
  const int in_index[3] = {0, 1, 2};
  PolygonBounds in;
  in.kind = in_kind; in.index = in_index; in.edges = edges; in.supports = nullptr; in.count = 3;

  // 切断平面（すべて整数 3 点から作る。内部非正の向き）
  struct Cut { P3 p0, p1, p2; };
  // x <= 30（全負） / x <= -5 相当 -x-5<=0 は作れないので x+5<=0 を 3 点で作る
  const Cut c_in   = {{30, 0, 0}, {30, 1, 0}, {30, 0, 1}};   // n=(1,0,0) d=-30
  const Cut c_out  = {{-5, 0, 0}, {-5, 1, 0}, {-5, 0, 1}};   // n=(1,0,0) d=+5
  const Cut c_cor  = {{15, 0, 0}, {15, 1, 0}, {15, 0, 1}};   // n=(1,0,0) d=-15（角を落とす）
  const Cut c_zero = {{0, 0, 0}, {1, 1, 0}, {0, 0, 1}};      // n=(1,-1,0) d=0（頂点 A を通る）
  const Cut c_tneg = {{0, 0, 0}, {0, 0, 1}, {0, 1, 0}};      // n=(-1,0,0) d=0（辺 CA 上・負側）
  const Cut c_tpos = {{0, 0, 0}, {0, 1, 0}, {0, 0, 1}};      // n=(1,0,0) d=0（辺 CA 上・正側）
  const Cut c_cop  = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};      // n=(0,0,1) d=0（支持平面と共平面）

  auto make_cut = [&](const Cut& c) {
    auto r = plane_from_points(qp(c.p0), qp(c.p1), qp(c.p2));
    CHECK(r.ok());
    return r;
  };

  // ケース対応表: 分類・側・必要数・戻り値
  struct Expect { PolygonCut kind; CutSide side; int need_neg; int need_pos; int ret; };
  struct Case { const Cut* cut; Expect e; const char* counter; };
  const Case table[] = {
      {&c_in,   {PolygonCut::inside,   CutSide::negative, 3, 0, 1}, "a3_kind_inside"},
      {&c_out,  {PolygonCut::outside,  CutSide::positive, 0, 3, 1}, "a3_kind_outside"},
      {&c_cor,  {PolygonCut::crossing, CutSide::both,     4, 3, 2}, "a3_case_no_drop"},
      {&c_zero, {PolygonCut::crossing, CutSide::both,     3, 3, 2}, "a3_case_zero_vertex"},
      {&c_tneg, {PolygonCut::touching, CutSide::negative, 3, 0, 1}, "a3_touching_negative"},
      {&c_tpos, {PolygonCut::touching, CutSide::positive, 0, 3, 1}, "a3_touching_positive"},
      {&c_cop,  {PolygonCut::coplanar, CutSide::negative, 3, 0, 1}, "a3_kind_coplanar"},
  };

  for (const Case& cs : table) {
    auto cr = make_cut(*cs.cut);
    if (!cr.ok()) continue;
    const SupportPlane Q = cr.value();
    const SupportPlane negQ = negate_plane(Q);
    const SupportPlane out_sups[2] = {Q, negQ};  // 0 = 負側用、1 = 正側用

    VertexSlot work_v[3];
    signed char work_s[3];
    SplitWork work;
    work.vertices = work_v; work.signs = work_s; work.capacity = 3;

    BoundKind nk[4], pk[4];
    int ni[4], pi[4];
    BoundOut on, op;
    on.kind = nk; on.index = ni; on.capacity = 4;
    op.kind = pk; op.index = pi; op.capacity = 4;
    SplitInfo info;

    auto r = split_polygon(S, in, Q, 0, 1, work, on, op, &info);
    CHECK(r.ok());
    if (!r.ok()) continue;
    CHECK(r.value() == cs.e.ret);
    CHECK(info.valid);
    CHECK(info.kind == cs.e.kind);
    CHECK(info.side == cs.e.side);
    CHECK(info.negative_bounds == cs.e.need_neg);
    CHECK(info.positive_bounds == cs.e.need_pos);
    bump(cs.counter);
    if (cs.e.kind == PolygonCut::crossing) bump("a3_kind_crossing");

    // 切られない場合は元の並びがそのまま写る
    if (cs.e.kind != PolygonCut::crossing) {
      const BoundKind* ok_ = (cs.e.side == CutSide::negative) ? nk : pk;
      const int* oi = (cs.e.side == CutSide::negative) ? ni : pi;
      for (int i = 0; i < 3; ++i) {
        CHECK(ok_[i] == in_kind[i]);
        CHECK(oi[i] == in_index[i]);
      }
      bump("a3_order_preserved");
    }
    // 出た側の多角形を検査する
    if (cs.e.need_neg > 0) a3_check_side(S, Sref, edges, out_sups, nk, ni, cs.e.need_neg);
    if (cs.e.need_pos > 0) a3_check_side(S, Sref, edges, out_sups, pk, pi, cs.e.need_pos);
  }

  // ---- 循環順の確認（角を落とす例。負側は [b0,b1,Q,b2]、正側は [b0,b1,-Q]）----
  {
    auto cr = make_cut(c_cor);
    if (cr.ok()) {
      const SupportPlane Q = cr.value();
      const SupportPlane negQ = negate_plane(Q);
      const SupportPlane out_sups[2] = {Q, negQ};
      VertexSlot work_v[3];
      signed char work_s[3];
      SplitWork work; work.vertices = work_v; work.signs = work_s; work.capacity = 3;
      BoundKind nk[4], pk[4];
      int ni[4], pi[4];
      BoundOut on, op;
      on.kind = nk; on.index = ni; on.capacity = 4;
      op.kind = pk; op.index = pi; op.capacity = 4;
      SplitInfo info;
      auto r = split_polygon(S, in, Q, 0, 1, work, on, op, &info);
      CHECK(r.ok() && r.value() == 2);
      // 頂点 v0=B(+) v1=C(-) v2=A(-)。負側は 3 辺すべて保持し、退出辺 b0 の直後に Q。
      const BoundKind want_nk[4] = {BoundKind::edge, BoundKind::support, BoundKind::edge,
                                    BoundKind::edge};
      const int want_ni[4] = {0, 0, 1, 2};
      for (int i = 0; i < 4; ++i) {
        CHECK(nk[i] == want_nk[i]);
        CHECK(ni[i] == want_ni[i]);
      }
      // 正側は b0,b1 を保持し、退出辺 b1 の直後に -Q。
      const BoundKind want_pk[3] = {BoundKind::edge, BoundKind::edge, BoundKind::support};
      const int want_pi[3] = {0, 1, 1};
      for (int i = 0; i < 3; ++i) {
        CHECK(pk[i] == want_pk[i]);
        CHECK(pi[i] == want_pi[i]);
      }
      bump("a3_cyclic_order");
      (void)out_sups;
    }
  }

  // ---- 容量不足 → info は有効。必要数どおりに用意し直すと成功（契約の検査）----
  {
    auto cr = make_cut(c_cor);
    if (cr.ok()) {
      const SupportPlane Q = cr.value();
      const SupportPlane negQ = negate_plane(Q);
      const SupportPlane out_sups[2] = {Q, negQ};
      VertexSlot work_v[3];
      signed char work_s[3];
      SplitWork work; work.vertices = work_v; work.signs = work_s; work.capacity = 3;
      BoundKind nk[4], pk[4];
      int ni[4], pi[4];
      for (int i = 0; i < 4; ++i) { nk[i] = BoundKind::support; ni[i] = -7;
                                    pk[i] = BoundKind::support; pi[i] = -7; }
      BoundOut on, op;
      SplitInfo info;
      // (a) 負側だけ不足
      on.kind = nk; on.index = ni; on.capacity = 3;  // 必要 4 に対して 3
      op.kind = pk; op.index = pi; op.capacity = 4;
      auto r = split_polygon(S, in, Q, 0, 1, work, on, op, &info);
      CHECK(!r.ok() && r.has_error(SplitError::insufficient_capacity));
      CHECK(info.valid);                       // ★ 必要数は読める
      CHECK(info.kind == PolygonCut::crossing); // ★ 分類も有効
      CHECK(info.side == CutSide::both);
      CHECK(info.negative_bounds == 4);
      CHECK(info.positive_bounds == 3);
      // ★ 両側の kind / index がどちらも未変更
      for (int i = 0; i < 4; ++i) {
        CHECK(ni[i] == -7); CHECK(pi[i] == -7);
        CHECK(nk[i] == BoundKind::support); CHECK(pk[i] == BoundKind::support);
      }
      bump("a3_insufficient_capacity");
      // (b) ★ 正側だけ不足
      on.capacity = 4;
      op.capacity = 2;  // 必要 3 に対して 2
      auto rb = split_polygon(S, in, Q, 0, 1, work, on, op, &info);
      CHECK(!rb.ok() && rb.has_error(SplitError::insufficient_capacity));
      CHECK(info.valid);
      CHECK(info.kind == PolygonCut::crossing);
      CHECK(info.side == CutSide::both);
      CHECK(info.negative_bounds == 4 && info.positive_bounds == 3);
      for (int i = 0; i < 4; ++i) {
        CHECK(ni[i] == -7); CHECK(pi[i] == -7);
        CHECK(nk[i] == BoundKind::support); CHECK(pk[i] == BoundKind::support);
      }
      bump("a3_insufficient_capacity_positive");
      // 必要数どおりに用意し直して呼ぶ（同一試験内の契約検査）
      on.capacity = info.negative_bounds;
      op.capacity = info.positive_bounds;
      auto r2 = split_polygon(S, in, Q, 0, 1, work, on, op, &info);
      CHECK(r2.ok() && r2.value() == 2);
      bump("a3_recall_after_capacity");
      (void)out_sups;
    }
  }

  // ---- 作業容量不足 → 計算前に失敗。info は無効。境界出力も未変更 ----
  {
    auto cr = make_cut(c_cor);
    if (cr.ok()) {
      const SupportPlane Q = cr.value();
      BoundKind nk[4], pk[4];
      int ni[4], pi[4];
      for (int i = 0; i < 4; ++i) { ni[i] = -7; pi[i] = -7; nk[i] = BoundKind::support;
                                    pk[i] = BoundKind::support; }
      BoundOut on, op;
      on.kind = nk; on.index = ni; on.capacity = 4;
      op.kind = pk; op.index = pi; op.capacity = 4;
      SplitInfo info;
      // ★ まず成功させて info.valid を真にしておく（次の失敗で偽へ戻ることを見る）
      {
        VertexSlot ok_v[3];
        signed char ok_s[3];
        SplitWork ok_w; ok_w.vertices = ok_v; ok_w.signs = ok_s; ok_w.capacity = 3;
        auto r0 = split_polygon(S, in, Q, 0, 1, ok_w, on, op, &info);
        CHECK(r0.ok() && info.valid);
        for (int i = 0; i < 4; ++i) { ni[i] = -7; pi[i] = -7; nk[i] = BoundKind::support;
                                      pk[i] = BoundKind::support; }
      }
      VertexSlot work_v[2];
      signed char work_s[2];
      for (int i = 0; i < 2; ++i) work_s[i] = 127;  // 作業領域の番兵
      SplitWork work; work.vertices = work_v; work.signs = work_s; work.capacity = 2;  // < 3
      auto r = split_polygon(S, in, Q, 0, 1, work, on, op, &info);
      CHECK(!r.ok() && r.has_error(SplitError::insufficient_workspace));
      CHECK(!info.valid);  // ★ 真 → 偽
      for (int i = 0; i < 4; ++i) {
        CHECK(ni[i] == -7); CHECK(pi[i] == -7);
        CHECK(nk[i] == BoundKind::support); CHECK(pk[i] == BoundKind::support);
      }
      // ★ 作業領域も未変更
      for (int i = 0; i < 2; ++i) { CHECK(work_s[i] == 127); CHECK(!work_v[i].written()); }
      bump("a3_insufficient_workspace");
      bump("a3_info_valid_cleared");
    }
  }

  // ---- 境界 3 枚未満 → info は無効 ----
  {
    auto cr = make_cut(c_cor);
    if (cr.ok()) {
      const SupportPlane Q = cr.value();
      PolygonBounds two = in;
      two.count = 2;
      VertexSlot work_v[3];
      signed char work_s[3];
      for (int i = 0; i < 3; ++i) work_s[i] = 127;  // 作業領域の番兵
      SplitWork work; work.vertices = work_v; work.signs = work_s; work.capacity = 3;
      BoundKind nk[4], pk[4];
      int ni[4], pi[4];
      for (int i = 0; i < 4; ++i) { ni[i] = -7; pi[i] = -7; nk[i] = BoundKind::support;
                                    pk[i] = BoundKind::support; }
      BoundOut on, op;
      on.kind = nk; on.index = ni; on.capacity = 4;
      op.kind = pk; op.index = pi; op.capacity = 4;
      SplitInfo info;
      info.valid = true;  // ★ 入口で偽になることを見る
      auto r = split_polygon(S, two, Q, 0, 1, work, on, op, &info);
      CHECK(!r.ok() && r.has_error(SplitError::too_few_bounds));
      CHECK(!info.valid);
      for (int i = 0; i < 4; ++i) {
        CHECK(ni[i] == -7); CHECK(pi[i] == -7);
        CHECK(nk[i] == BoundKind::support); CHECK(pk[i] == BoundKind::support);
      }
      // ★ 作業領域も未変更
      for (int i = 0; i < 3; ++i) { CHECK(work_s[i] == 127); CHECK(!work_v[i].written()); }
      bump("a3_too_few_bounds");
    }
  }

  // ---- 非一意（隣接 2 境界が平行）→ 全体失敗。info は無効。境界出力は未変更 ----
  {
    const P3 cy0 = {0, 6, 0}, cy1 = {0, 6, 1}, cy2 = {1, 6, 0};  // y = 6。AB と平行
    auto py = plane_from_points(qp(cy0), qp(cy1), qp(cy2));
    auto cr = make_cut(c_cor);
    if (py.ok() && cr.ok()) {
      const SupportPlane sups[1] = {py.value()};
      const BoundKind kind3[3] = {BoundKind::edge, BoundKind::edge, BoundKind::support};
      const int idx3[3] = {2, 0, 0};  // CA / AB / y=6
      PolygonBounds bad;
      bad.kind = kind3; bad.index = idx3; bad.edges = edges; bad.supports = sups; bad.count = 3;
      VertexSlot work_v[3];
      signed char work_s[3];
      SplitWork work; work.vertices = work_v; work.signs = work_s; work.capacity = 3;
      BoundKind nk[4], pk[4];
      int ni[4], pi[4];
      for (int i = 0; i < 4; ++i) { ni[i] = -7; pi[i] = -7; nk[i] = BoundKind::support;
                                    pk[i] = BoundKind::support; }
      BoundOut on, op;
      on.kind = nk; on.index = ni; on.capacity = 4;
      op.kind = pk; op.index = pi; op.capacity = 4;
      SplitInfo info;
      info.valid = true;  // ★ 入口で偽へ更新されることを見る
      auto r = split_polygon(S, bad, cr.value(), 0, 1, work, on, op, &info);
      CHECK(!r.ok() && r.has_error(SplitError::no_unique_intersection));
      CHECK(!info.valid);  // ★ 真 → 偽
      // ★ 境界出力は両側とも未変更（作業領域の不変は契約に含まれない）
      for (int i = 0; i < 4; ++i) {
        CHECK(ni[i] == -7); CHECK(pi[i] == -7);
        CHECK(nk[i] == BoundKind::support); CHECK(pk[i] == BoundKind::support);
      }
      bump("a3_no_unique_intersection");
    }
  }

  // ---- negate_plane: 全係数が反転し、幅は変わらない ----
  {
    auto cr = make_cut(c_cor);
    if (cr.ok()) {
      const SupportPlane Q = cr.value();
      const SupportPlane N = negate_plane(Q);
      CHECK(compare(N.a(), neg(Q.a())) == 0);
      CHECK(compare(N.b(), neg(Q.b())) == 0);
      CHECK(compare(N.c(), neg(Q.c())) == 0);
      CHECK(compare(N.d(), neg(Q.d())) == 0);
      bump("a3_negate_plane");
    }
  }
}

// ---- A4: 葉の局所 BSP（SPEC 版0.9 §A4） --------------------------------------

static void a4_reset_arena(BspArena* ar) {
  ar->node_count = 0;
  ar->bound_count = 0;
  for (int i = 0; i < 5; ++i) ar->branch_counts[i] = 0;
}

// 葉をすべて数え、各葉を A2 で列挙し直して全境界非正を照合する
static void a4_check_leaves(const BspArena& ar, const SupportPlane& S,
                            const oracle::PlaneRef& Sref, const PlaneArrays& pl, int* out_leaves,
                            int* out_valid) {
  int leaves = 0, valid = 0;
  for (int n = 0; n < ar.node_count; ++n) {
    if (ar.nodes[n].left >= 0) continue;
    ++leaves;
    if (ar.nodes[n].valid) ++valid;
    PolygonBounds pb;
    pb.kind = ar.bound_kind + ar.nodes[n].bounds_begin;
    pb.index = ar.bound_index + ar.nodes[n].bounds_begin;
    pb.edges = pl.edges;
    pb.supports = pl.supports;
    pb.count = ar.nodes[n].bounds_count;
    CHECK(pb.count >= 3);
    VertexSlot vs[12];
    CHECK(pb.count <= 12);
    auto r = enumerate_vertices(S, pb, vs, 12);
    CHECK(r.ok());
    if (!r.ok()) continue;
    for (int i = 0; i < pb.count; ++i) {
      // ★ O-2: 支持面 ＋ 隣接 2 境界への残差 0 と、消去法で解いた座標との一致
      const int j = (i + 1) % pb.count;
      oracle::PlaneRef b1 = (pb.kind[i] == BoundKind::edge) ? plane_ref_of(pl.edges[pb.index[i]])
                                                            : plane_ref_of(pl.supports[pb.index[i]]);
      oracle::PlaneRef b2 = (pb.kind[j] == BoundKind::edge) ? plane_ref_of(pl.edges[pb.index[j]])
                                                            : plane_ref_of(pl.supports[pb.index[j]]);
      a2_check_vertex(Sref, b1, b2, vs[i].point());
      for (int b = 0; b < pb.count; ++b) {
        oracle::PlaneRef pr = (pb.kind[b] == BoundKind::edge)
                                  ? plane_ref_of(pl.edges[pb.index[b]])
                                  : plane_ref_of(pl.supports[pb.index[b]]);
        CHECK(side_of(pr, vs[i].point()) <= 0);  // 全境界が非正
      }
    }
    bump("a4_leaf_nonpositive");
  }
  *out_leaves = leaves;
  *out_valid = valid;
}

// ---- B-5: 参照の反転整合。★ 期待値は GMP 側で mpz_neg により作る ---------------
//   期待値側で製品の negate_plane / BoundedInt の neg は【呼ばない】
//   （製品の反転結果を写すだけでは、同じ誤りを再現して通ってしまう）。
static void a4_check_neg_coeffs(const oracle::PlaneRef& src, const oracle::PlaneRef& dst) {
  Z t;
  mpz_neg(t.v, src.a.v); CHECK(mpz_cmp(t.v, dst.a.v) == 0);
  mpz_neg(t.v, src.b.v); CHECK(mpz_cmp(t.v, dst.b.v) == 0);
  mpz_neg(t.v, src.c.v); CHECK(mpz_cmp(t.v, dst.c.v) == 0);
  mpz_neg(t.v, src.d.v); CHECK(mpz_cmp(t.v, dst.d.v) == 0);
}

static void a4_check_ref_negation(const PlaneArrays& pl, const CutPlaneRef& r) {
  if (r.kind == BoundKind::edge) {
    const EdgePlane& pe = pl.edges[r.index];
    const EdgePlane& qe = pl.edges[r.index_neg];
    CHECK(pe.axis() == qe.axis());  // ★ 反転は軸を保存する
    a4_check_neg_coeffs(plane_ref_of(pe), plane_ref_of(qe));
  } else {
    a4_check_neg_coeffs(plane_ref_of(pl.supports[r.index]),
                        plane_ref_of(pl.supports[r.index_neg]));
  }
  bump("a4_ref_negation_consistent");
}

// ---- B-1〜B-3: 葉の境界列を【順序どおり】照合する ------------------------------
//   頂点集合の照合では巡回反転・回転を区別できない（A4_B_TESTPLAN §3）。
struct BoundSpec {
  BoundKind kind;
  int index;
};
static bool a4_bounds_are(const BspArena& ar, int leaf, const BoundSpec* want, int n) {
  if (ar.nodes[leaf].bounds_count != n) return false;
  for (int i = 0; i < n; ++i) {
    if (ar.bound_kind[ar.nodes[leaf].bounds_begin + i] != want[i].kind) return false;
    if (ar.bound_index[ar.nodes[leaf].bounds_begin + i] != want[i].index) return false;
  }
  return true;
}

static void a4_bsp() {
  const P3 A = {0, 0, 0}, B = {20, 0, 0}, C = {0, 20, 0};
  auto T = triangle_planes_from_points(qp(A), qp(B), qp(C));
  CHECK(T.ok());
  if (!T.ok()) return;
  const SupportPlane& S = T.value().support();
  const oracle::PlaneRef Sref = oracle::plane_from_points_ref(A, B, C);

  // --- 非共平面の相手（x = 10 の三角形）-------------------------------------
  const P3 D = {10, 0, 0}, E = {10, 20, 0}, Fp = {10, 0, 20};
  auto O1 = triangle_planes_from_points(qp(D), qp(E), qp(Fp));
  // --- 交わらない相手（x = 30）----------------------------------------------
  const P3 D2 = {30, 0, 0}, E2 = {30, 20, 0}, F2 = {30, 0, 20};
  auto O2 = triangle_planes_from_points(qp(D2), qp(E2), qp(F2));
  // --- 一点接触の相手（x = 20）----------------------------------------------
  const P3 D3 = {20, 0, 0}, E3 = {20, 20, 0}, F3 = {20, 0, 20};
  auto O3 = triangle_planes_from_points(qp(D3), qp(E3), qp(F3));
  CHECK(O1.ok() && O2.ok() && O3.ok());
  if (!O1.ok() || !O2.ok() || !O3.ok()) return;

  const EdgePlane edges6[6] = {T.value().edge(0), T.value().edge(1), T.value().edge(2),
                               O1.value().edge(0), O1.value().edge(1), O1.value().edge(2)};
  const SupportPlane sups6[6] = {O1.value().support(), negate_plane(O1.value().support()),
                                 O2.value().support(), negate_plane(O2.value().support()),
                                 O3.value().support(), negate_plane(O3.value().support())};
  PlaneArrays pl;
  pl.edges = edges6;
  pl.supports = sups6;

  const BoundKind tk[3] = {BoundKind::edge, BoundKind::edge, BoundKind::edge};
  const int ti[3] = {0, 1, 2};
  PolygonBounds t;
  t.kind = tk; t.index = ti; t.edges = edges6; t.supports = sups6; t.count = 3;
  const BoundKind ok3[3] = {BoundKind::edge, BoundKind::edge, BoundKind::edge};
  const int oi1[3] = {3, 4, 5};
  PolygonBounds o1;
  o1.kind = ok3; o1.index = oi1; o1.edges = edges6; o1.supports = sups6; o1.count = 3;

  BspNode nodes[32];
  BoundKind bk[128];
  int bi[128];
  VertexSlot wv[16];
  signed char ws[16];
  BspArena ar;
  ar.nodes = nodes; ar.node_capacity = 32;
  ar.bound_kind = bk; ar.bound_index = bi; ar.bound_capacity = 128;
  ar.work_vertices = wv; ar.work_signs = ws; ar.work_capacity = 16;
  ar.max_depth = 16;

  // ---- C3: 交差する（x = 10）----------------------------------------------
  {
    a4_reset_arena(&ar);
    { auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return; }
    CutPlaneRef q;
    q.kind = BoundKind::support; q.index = 0; q.index_neg = 1;
    a4_check_ref_negation(pl, q);  // B-5
    auto r = bsp_insert_other(&ar, S, pl, t, o1, q, nullptr, false, false);
    CHECK(r.ok());
    if (r.ok()) {
      CHECK(r.value() == CutDim::segment);
      bump("a4_c3_segment");
      CHECK(ar.branch_counts[4] == 1);  // 葉に到達して切った
      int leaves = 0, valid = 0;
      a4_check_leaves(ar, S, Sref, pl, &leaves, &valid);
      CHECK(leaves == 2);
      CHECK(valid == 2);
      bump("a4_split_two_leaves");
    }
  }

  // ---- C1: 交わらない（x = 30）--------------------------------------------
  {
    a4_reset_arena(&ar);
    { auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return; }
    CutPlaneRef q;
    q.kind = BoundKind::support; q.index = 2; q.index_neg = 3;
    a4_check_ref_negation(pl, q);  // B-5
    PolygonBounds dummy = o1;  // 相手の境界は使われない（交差が空なので）
    auto r = bsp_insert_other(&ar, S, pl, t, dummy, q, nullptr, false, false);
    CHECK(r.ok());
    if (r.ok()) {
      CHECK(r.value() == CutDim::none);
      CHECK(ar.branch_counts[4] == 0);  // 切っていない
      bump("a4_c1_none");
    }
  }

  // ---- C2: 一点で接する（x = 20）------------------------------------------
  {
    a4_reset_arena(&ar);
    { auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return; }
    CutPlaneRef q;
    q.kind = BoundKind::support; q.index = 4; q.index_neg = 5;
    a4_check_ref_negation(pl, q);  // B-5
    PolygonBounds dummy = o1;
    auto r = bsp_insert_other(&ar, S, pl, t, dummy, q, nullptr, false, false);
    CHECK(r.ok());
    if (r.ok()) {
      CHECK(r.value() == CutDim::point);
      CHECK(ar.branch_counts[4] == 0);  // ★ 一点では add しない
      bump("a4_c2_point");
    }
  }
}


// ---- A4: 共平面（C4）と無効化 ------------------------------------------------
static void a4_coplanar() {
  const P3 A = {0, 0, 0}, B = {20, 0, 0}, C = {0, 20, 0};
  auto T = triangle_planes_from_points(qp(A), qp(B), qp(C));
  CHECK(T.ok());
  if (!T.ok()) return;
  const SupportPlane& S = T.value().support();
  const oracle::PlaneRef Sref = oracle::plane_from_points_ref(A, B, C);

  // 部分的に重なる相手（同じ z=0 平面）
  const P3 G = {5, 5, 0}, H = {25, 5, 0}, I = {5, 25, 0};
  auto O = triangle_planes_from_points(qp(G), qp(H), qp(I));
  // t を完全に含む相手
  const P3 J = {-10, -10, 0}, K = {50, -10, 0}, L = {-10, 50, 0};
  auto W = triangle_planes_from_points(qp(J), qp(K), qp(L));
  CHECK(O.ok() && W.ok());
  if (!O.ok() || !W.ok()) return;

  const EdgePlane edges15[15] = {
      T.value().edge(0), T.value().edge(1), T.value().edge(2),
      O.value().edge(0), O.value().edge(1), O.value().edge(2),
      negate_plane(O.value().edge(0)), negate_plane(O.value().edge(1)),
      negate_plane(O.value().edge(2)),
      W.value().edge(0), W.value().edge(1), W.value().edge(2),
      negate_plane(W.value().edge(0)), negate_plane(W.value().edge(1)),
      negate_plane(W.value().edge(2))};
  // ★ B-6: 反転参照の契約（公開契約 (1)）に揃えるため -S を置く。
  //   dummy_support は共平面経路からは参照されないが、参照整合の検査対象にする。
  const SupportPlane sups1[2] = {S, negate_plane(S)};
  PlaneArrays pl;
  pl.edges = edges15;
  pl.supports = sups1;

  const BoundKind k3[3] = {BoundKind::edge, BoundKind::edge, BoundKind::edge};
  const int ti[3] = {0, 1, 2};
  PolygonBounds t;
  t.kind = k3; t.index = ti; t.edges = edges15; t.supports = sups1; t.count = 3;
  const int oi[3] = {3, 4, 5};
  PolygonBounds o;
  o.kind = k3; o.index = oi; o.edges = edges15; o.supports = sups1; o.count = 3;
  const int wi[3] = {9, 10, 11};
  PolygonBounds w;
  w.kind = k3; w.index = wi; w.edges = edges15; w.supports = sups1; w.count = 3;

  CutPlaneRef o_edges[3], w_edges[3];
  for (int i = 0; i < 3; ++i) {
    o_edges[i].kind = BoundKind::edge; o_edges[i].index = 3 + i; o_edges[i].index_neg = 6 + i;
    w_edges[i].kind = BoundKind::edge; w_edges[i].index = 9 + i; w_edges[i].index_neg = 12 + i;
  }
  CutPlaneRef dummy_support;
  dummy_support.kind = BoundKind::support; dummy_support.index = 0; dummy_support.index_neg = 1;
  for (int i = 0; i < 3; ++i) {  // B-5
    a4_check_ref_negation(pl, o_edges[i]);
    a4_check_ref_negation(pl, w_edges[i]);
  }
  a4_check_ref_negation(pl, dummy_support);

  BspNode nodes[32];
  BoundKind bk[192];
  int bi[192];
  VertexSlot wv[16];
  signed char ws[16];
  BspArena ar;
  ar.nodes = nodes; ar.node_capacity = 32;
  ar.bound_kind = bk; ar.bound_index = bi; ar.bound_capacity = 192;
  ar.work_vertices = wv; ar.work_signs = ws; ar.work_capacity = 16;
  ar.max_depth = 16;

  // ---- C4: 部分的な重なり。ID が大きい側（t）を無効化する ------------------
  {
    a4_reset_arena(&ar);
    { auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return; }
    auto r = bsp_insert_other(&ar, S, pl, t, o, dummy_support, o_edges, true, true);
    CHECK(r.ok());
    if (r.ok()) {
      CHECK(r.value() == CutDim::area);
      bump("a4_c4_area");
      int leaves = 0, valid = 0;
      a4_check_leaves(ar, S, Sref, pl, &leaves, &valid);
      CHECK(leaves == 3);   // y=5 と x=5 で 2 回切れる
      CHECK(valid == 2);    // 重なりの葉だけ無効
      bump("a4_c4_invalidated");
      // ★ 同じ相手をもう一度入れると、辺は既存の分割平面上にあるので両端零で停止する
      const int before = ar.branch_counts[4];
      auto r2 = bsp_insert_other(&ar, S, pl, t, o, dummy_support, o_edges, true, true);
      CHECK(r2.ok());
      if (!r2.ok()) return;  // ★ 失敗したら部分 BSP を読まずに抜ける
      CHECK(ar.branch_counts[0] > 0);         // 両端零で停止した
      CHECK(ar.branch_counts[4] == before);   // 新しい葉を作っていない
      bump("a4_branch_both_zero");
    }
  }

  // ---- C4: 同じ重なりでも ID が小さければ無効化しない ----------------------
  {
    a4_reset_arena(&ar);
    { auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return; }
    auto r = bsp_insert_other(&ar, S, pl, t, o, dummy_support, o_edges, true, false);
    CHECK(r.ok());
    if (r.ok()) {
      CHECK(r.value() == CutDim::area);
      int leaves = 0, valid = 0;
      a4_check_leaves(ar, S, Sref, pl, &leaves, &valid);
      CHECK(leaves == 3);
      CHECK(valid == 3);  // ★ 無効化しない
      bump("a4_c4_id_order");
    }
  }

  // ---- C4: 完全包含（相手の辺が 1 本も届かない）--------------------------
  {
    a4_reset_arena(&ar);
    { auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return; }
    auto r = bsp_insert_other(&ar, S, pl, t, w, dummy_support, w_edges, true, true);
    CHECK(r.ok());
    if (r.ok()) {
      CHECK(r.value() == CutDim::area);
      CHECK(ar.branch_counts[4] == 0);  // ★ 挿入 0 本
      int leaves = 0, valid = 0;
      a4_check_leaves(ar, S, Sref, pl, &leaves, &valid);
      CHECK(leaves == 1);
      CHECK(valid == 0);  // ★ 唯一の葉が無効化される
      bump("a4_c4_full_containment");
    }
  }

  // ---- 分岐の発火（左だけ・右だけ・異符号）--------------------------------
  {
    a4_reset_arena(&ar);
    { auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return; }
    auto r = bsp_insert_other(&ar, S, pl, t, o, dummy_support, o_edges, true, false);
    CHECK(r.ok());
    if (!r.ok()) return;  // ★ 失敗したら部分 BSP を読まずに抜ける
    // 2 本目の辺は根（1 本目の分割平面）で片側へ降りる
    CHECK(ar.branch_counts[1] + ar.branch_counts[2] > 0);
    bump("a4_branch_one_side");
  }

  // ---- 容量不足は全体失敗（途中の部分 BSP は使わない）---------------------
  {
    a4_reset_arena(&ar);
    const int save = ar.bound_capacity;
    { auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return; }
    ar.bound_capacity = 3;  // 根の 3 本しか入らない
    auto r = bsp_insert_other(&ar, S, pl, t, o, dummy_support, o_edges, true, true);
    CHECK(!r.ok());
    // ★ 容量不足がそのまま伝わる（「交点が一意でない」に化けない）
    CHECK(r.has_error(BspError::bound_capacity));
    bump("a4_capacity_failure");
    ar.bound_capacity = save;
  }
}


// ---- A4: 残りの必須項目 ------------------------------------------------------

// 葉の頂点集合が、期待する整数点の集合と一致するか（順序は問わない）
static bool a4_leaf_matches(const BspArena& ar, const SupportPlane& S, const PlaneArrays& pl,
                            int leaf, const std::int64_t (*want)[3], int want_n) {
  PolygonBounds pb;
  pb.kind = ar.bound_kind + ar.nodes[leaf].bounds_begin;
  pb.index = ar.bound_index + ar.nodes[leaf].bounds_begin;
  pb.edges = pl.edges; pb.supports = pl.supports;
  pb.count = ar.nodes[leaf].bounds_count;
  if (pb.count != want_n) return false;
  VertexSlot vs[12];
  if (pb.count > 12) return false;
  auto r = enumerate_vertices(S, pb, vs, 12);
  if (!r.ok()) return false;
  for (int w = 0; w < want_n; ++w) {
    bool hit = false;
    for (int i = 0; i < pb.count && !hit; ++i) {
      std::array<Q, 3> got = rational_of(vs[i].point());
      bool same = true;
      for (int c = 0; c < 3 && same; ++c) {
        Q e;
        Z z = oracle::z_from_i64(want[w][c]);
        mpq_set_z(e.v, z.v);
        mpq_canonicalize(e.v);
        if (mpq_cmp(got[static_cast<size_t>(c)].v, e.v) != 0) same = false;
      }
      if (same) hit = true;
    }
    if (!hit) return false;
  }
  return true;
}

static void a4_more() {
  const P3 A = {0, 0, 0}, B = {20, 0, 0}, C = {0, 20, 0};
  auto T = triangle_planes_from_points(qp(A), qp(B), qp(C));
  CHECK(T.ok());
  if (!T.ok()) return;
  const SupportPlane& S = T.value().support();
  const oracle::PlaneRef Sref = oracle::plane_from_points_ref(A, B, C);

  const P3 G = {5, 5, 0}, H = {25, 5, 0}, I = {5, 25, 0};       // 部分重なり
  const P3 M = {8, 2, 0}, N = {18, 2, 0}, O2 = {8, 12, 0};       // 追加の共平面
  const P3 P1 = {2, 2, 0}, P2 = {12, 2, 0}, P3v = {2, 12, 0};    // t に含まれる
  const P3 R1 = {30, 0, 0}, R2 = {50, 0, 0}, R3 = {30, 20, 0};   // 重ならない
  const P3 Y1 = {0, 0, 0}, Y2 = {20, 0, 0}, Y3 = {0, 0, 20};     // y=0（辺 AB が乗る）
  const P3 Z1 = {0, 0, 0}, Z2 = {1, 1, 0}, Z3 = {0, 0, 1};       // x-y=0（頂点 A を通る）
  const P3 K1 = {2, 1, 0}, K2 = {4, 1, 0}, K3 = {2, 3, 0};       // 下側の葉だけに届く小三角形
  const P3 W1 = {0, 0, 0}, W2 = {0, 20, 0}, W3 = {-20, 0, 0};    // 辺 CA だけを共有
  auto OG = triangle_planes_from_points(qp(G), qp(H), qp(I));
  auto OM = triangle_planes_from_points(qp(M), qp(N), qp(O2));
  auto OP = triangle_planes_from_points(qp(P1), qp(P2), qp(P3v));
  auto OR = triangle_planes_from_points(qp(R1), qp(R2), qp(R3));
  auto OY = triangle_planes_from_points(qp(Y1), qp(Y2), qp(Y3));
  auto OK = triangle_planes_from_points(qp(K1), qp(K2), qp(K3));
  auto OW = triangle_planes_from_points(qp(W1), qp(W2), qp(W3));
  auto OZ = plane_from_points(qp(Z1), qp(Z2), qp(Z3));
  CHECK(OG.ok() && OM.ok() && OP.ok() && OR.ok() && OY.ok() && OK.ok() && OW.ok() && OZ.ok());
  if (!OG.ok() || !OM.ok() || !OP.ok() || !OR.ok() || !OY.ok() || !OK.ok() || !OW.ok() || !OZ.ok())
    return;

  // 辺: 0-2 t / 3-5 OG / 6-8 -OG / 9-11 OM / 12-14 -OM / 15-17 OP / 18-20 -OP /
  //     21-23 OR / 24-26 -OR / 27-29 OY / 30-32 -OY / 33-35 -t /
  //     36-38 OK / 39-41 -OK / 42-44 OW / 45-47 -OW
  const EdgePlane E[48] = {
      T.value().edge(0), T.value().edge(1), T.value().edge(2),
      OG.value().edge(0), OG.value().edge(1), OG.value().edge(2),
      negate_plane(OG.value().edge(0)), negate_plane(OG.value().edge(1)),
      negate_plane(OG.value().edge(2)),
      OM.value().edge(0), OM.value().edge(1), OM.value().edge(2),
      negate_plane(OM.value().edge(0)), negate_plane(OM.value().edge(1)),
      negate_plane(OM.value().edge(2)),
      OP.value().edge(0), OP.value().edge(1), OP.value().edge(2),
      negate_plane(OP.value().edge(0)), negate_plane(OP.value().edge(1)),
      negate_plane(OP.value().edge(2)),
      OR.value().edge(0), OR.value().edge(1), OR.value().edge(2),
      negate_plane(OR.value().edge(0)), negate_plane(OR.value().edge(1)),
      negate_plane(OR.value().edge(2)),
      OY.value().edge(0), OY.value().edge(1), OY.value().edge(2),
      negate_plane(OY.value().edge(0)), negate_plane(OY.value().edge(1)),
      negate_plane(OY.value().edge(2)),
      negate_plane(T.value().edge(0)), negate_plane(T.value().edge(1)),
      negate_plane(T.value().edge(2)),
      OK.value().edge(0), OK.value().edge(1), OK.value().edge(2),
      negate_plane(OK.value().edge(0)), negate_plane(OK.value().edge(1)),
      negate_plane(OK.value().edge(2)),
      OW.value().edge(0), OW.value().edge(1), OW.value().edge(2),
      negate_plane(OW.value().edge(0)), negate_plane(OW.value().edge(1)),
      negate_plane(OW.value().edge(2))};
  // 支持: 0 S / 1 -S / 2 OG / 3 -OG / 4 OM / 5 -OM / 6 OP / 7 -OP / 8 OR / 9 -OR /
  //       10 OY / 11 -OY / 12 OZ / 13 -OZ / 14 OK / 15 -OK / 16 OW / 17 -OW
  // ★ 偶数が平面・奇数がその反転。S の反転も置く（逆向きの呼出しで索引対が要る）。
  const SupportPlane SP[18] = {S, negate_plane(S),
      OG.value().support(), negate_plane(OG.value().support()),
      OM.value().support(), negate_plane(OM.value().support()),
      OP.value().support(), negate_plane(OP.value().support()),
      OR.value().support(), negate_plane(OR.value().support()),
      OY.value().support(), negate_plane(OY.value().support()),
      OZ.value(), negate_plane(OZ.value()),
      OK.value().support(), negate_plane(OK.value().support()),
      OW.value().support(), negate_plane(OW.value().support())};
  PlaneArrays pl;
  pl.edges = E; pl.supports = SP;

  const BoundKind k3[3] = {BoundKind::edge, BoundKind::edge, BoundKind::edge};
  const int ti[3] = {0, 1, 2};
  PolygonBounds t;
  t.kind = k3; t.index = ti; t.edges = E; t.supports = SP; t.count = 3;
  auto make_poly = [&](const int* idx) {
    PolygonBounds p;
    p.kind = k3; p.index = idx; p.edges = E; p.supports = SP; p.count = 3;
    return p;
  };
  const int gi[3] = {3, 4, 5}, mi[3] = {9, 10, 11}, pi3[3] = {15, 16, 17}, ri[3] = {21, 22, 23},
            yi[3] = {27, 28, 29}, ki[3] = {36, 37, 38}, wi[3] = {42, 43, 44};
  PolygonBounds og = make_poly(gi), om = make_poly(mi), op = make_poly(pi3), orr = make_poly(ri),
                oy = make_poly(yi), ok_ = make_poly(ki), ow = make_poly(wi);
  auto refs = [&](int base, CutPlaneRef* out) {
    for (int i = 0; i < 3; ++i) {
      out[i].kind = BoundKind::edge; out[i].index = base + i; out[i].index_neg = base + 3 + i;
    }
  };
  CutPlaneRef g_ref[3], m_ref[3], p_ref[3], r_ref[3], y_ref[3], k_ref[3], w_ref[3], t_ref[3];
  refs(3, g_ref); refs(9, m_ref); refs(15, p_ref); refs(21, r_ref); refs(27, y_ref);
  refs(36, k_ref); refs(42, w_ref);
  for (int i = 0; i < 3; ++i) {  // ★ t の辺と、その反転（逆向きの共平面呼出しで要る）
    t_ref[i].kind = BoundKind::edge; t_ref[i].index = i; t_ref[i].index_neg = 33 + i;
  }
  CutPlaneRef sup_of[18];
  for (int i = 0; i < 18; ++i) {
    sup_of[i].kind = BoundKind::support; sup_of[i].index = i;
    sup_of[i].index_neg = (i % 2 == 0) ? i + 1 : i - 1;
  }
  const SupportPlane& Sg = SP[2];  // OG 側を対象にする逆向きの照合で使う

  // ---- B-5: 試験が使う参照すべてで index_neg が index の反転であることを見る ----
  {
    const CutPlaneRef* const all[8] = {g_ref, m_ref, p_ref, r_ref, y_ref, k_ref, w_ref, t_ref};
    for (int a = 0; a < 8; ++a)
      for (int i = 0; i < 3; ++i) a4_check_ref_negation(pl, all[a][i]);
    for (int i = 0; i < 18; ++i) a4_check_ref_negation(pl, sup_of[i]);
  }

  BspNode nodes[64];
  BoundKind bk[512];
  int bidx[512];
  VertexSlot wv[16];
  signed char ws[16];
  BspArena ar;
  ar.nodes = nodes; ar.node_capacity = 64;
  ar.bound_kind = bk; ar.bound_index = bidx; ar.bound_capacity = 512;
  ar.work_vertices = wv; ar.work_signs = ws; ar.work_capacity = 16;
  ar.max_depth = 16;

  // 期待形状（z は 0。静的導出。A4_REVIEW の値と一致）
  const std::int64_t low_quad[4][3] = {{0, 0, 0}, {20, 0, 0}, {15, 5, 0}, {0, 5, 0}};
  const std::int64_t up_quad[4][3] = {{0, 5, 0}, {5, 5, 0}, {5, 15, 0}, {0, 20, 0}};
  const std::int64_t overlap[3][3] = {{5, 5, 0}, {15, 5, 0}, {5, 15, 0}};
  const std::int64_t og_outer[4][3] = {{15, 5, 0}, {25, 5, 0}, {5, 25, 0}, {5, 15, 0}};

  // ---- 左だけ / 右だけ / 異符号 を個別に発火させる -------------------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    int before[5], after1[5];
    for (int i = 0; i < 5; ++i) before[i] = ar.branch_counts[i];
    auto r1 = bsp_insert_other_auto(&ar, S, pl, t, og, sup_of[2], g_ref, 2, 1);
    CHECK(r1.ok()); if (!r1.ok()) return;
    CHECK(r1.value() == CutDim::area);
    bump("a4_auto_entry");
    CHECK(ar.branch_counts[1] > 0);  // ★ 左だけ
    // ★ B-4: OG の寄与は厳密に [0,1,0,0,2]（E3 で直接分割 / E4 は空 / E5 は左へ降りて分割）。
    //   Δ[2]・Δ[3] が 0 のままであることが「次の挿入の寄与」を言うための核。
    const int want1[5] = {0, 1, 0, 0, 2};
    for (int i = 0; i < 5; ++i) {
      after1[i] = ar.branch_counts[i];
      CHECK(after1[i] - before[i] == want1[i]);
    }
    auto r2 = bsp_insert_other_auto(&ar, S, pl, t, om, sup_of[4], m_ref, 2, 3);
    CHECK(r2.ok()); if (!r2.ok()) return;
    CHECK(ar.branch_counts[2] > 0);  // ★ 右だけ
    CHECK(ar.branch_counts[3] > 0);  // ★ 異符号で分割
    // ★ B-4: OM の寄与は厳密に [0,4,1,2,3]（E9 右→分割 / E10 異符号・両側とも切らない / E11 異符号→2 分割）
    const int want2[5] = {0, 4, 1, 2, 3};
    for (int i = 0; i < 5; ++i) CHECK(ar.branch_counts[i] - after1[i] == want2[i]);
    bump("a4_branch_delta_per_insert");
    // ★ 下の bump は【ケースへ到達した】ことの記録であって、条件が成立したことの計数ではない。
    //   条件の成立は上の CHECK が見る（CHECK の失敗は最終結果を落とすので、bump が無条件でも
    //   偽の合格にはならない）。「到達の計数」と「成立の計数」は別物として読むこと。
    bump("a4_branch_left_only");
    bump("a4_branch_right_only");
    bump("a4_branch_opposite");
  }

  // ---- 有限辺が届かない葉は、境界の【内容】まで変わらない ------------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    auto r1 = bsp_insert_other_auto(&ar, S, pl, t, og, sup_of[2], g_ref, 2, 1);
    CHECK(r1.ok()); if (!r1.ok()) return;
    // 上側 2 葉（上左四角形・重なり三角形）を控える
    int keep_node[2], nk = 0;
    BoundKind keep_kind[2][8];
    int keep_index[2][8], keep_count[2];
    for (int n = 0; n < ar.node_count && nk < 2; ++n) {
      if (ar.nodes[n].left >= 0) continue;
      if (a4_leaf_matches(ar, S, pl, n, up_quad, 4) || a4_leaf_matches(ar, S, pl, n, overlap, 3)) {
        keep_node[nk] = n;
        keep_count[nk] = ar.nodes[n].bounds_count;
        CHECK(keep_count[nk] <= 8);
        if (keep_count[nk] > 8) return;
        for (int i = 0; i < keep_count[nk]; ++i) {
          keep_kind[nk][i] = ar.bound_kind[ar.nodes[n].bounds_begin + i];
          keep_index[nk][i] = ar.bound_index[ar.nodes[n].bounds_begin + i];
        }
        ++nk;
      }
    }
    CHECK(nk == 2);
    // ★ 下側の葉にしか届かない小三角形を入れる
    auto r2 = bsp_insert_other_auto(&ar, S, pl, t, ok_, sup_of[14], k_ref, 2, 13);
    CHECK(r2.ok()); if (!r2.ok()) return;
    for (int k = 0; k < nk; ++k) {
      const int n = keep_node[k];
      CHECK(ar.nodes[n].left < 0);  // まだ葉のまま
      CHECK(ar.nodes[n].bounds_count == keep_count[k]);
      for (int i = 0; i < keep_count[k]; ++i) {
        CHECK(ar.bound_kind[ar.nodes[n].bounds_begin + i] == keep_kind[k][i]);
        CHECK(ar.bound_index[ar.nodes[n].bounds_begin + i] == keep_index[k][i]);
      }
    }
    bump("a4_untouched_leaf_unchanged");
  }

  // ---- 共平面 OG 対 t: 全葉の期待集合と有効印を【両方向】で照合 ------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    auto r = bsp_insert_other_auto(&ar, S, pl, t, og, sup_of[2], g_ref, 2, 1);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == CutDim::area);  // ★ B-7 の対照（4 項目を 1 か所で揃える）
    // ★ B-7 の対照: 切る場合は葉・境界・葉分割計数がすべて動く
    //   根 3 ＋ 各分割の両子 7 を 2 回 = 17。節点は 1 + 2 + 2 = 5。
    CHECK(ar.node_count == 5);
    CHECK(ar.bound_count == 17);
    CHECK(ar.branch_counts[4] == 2);
    // ★ B-1: 期待する境界列（静的導出。A4_B_TESTPLAN §2.1）
    const BoundSpec seq_low[4] = {{BoundKind::edge, 0}, {BoundKind::edge, 1},
                                  {BoundKind::edge, 6}, {BoundKind::edge, 2}};
    const BoundSpec seq_ov[3] = {{BoundKind::edge, 1}, {BoundKind::edge, 5},
                                 {BoundKind::edge, 3}};
    const BoundSpec seq_up[4] = {{BoundKind::edge, 1}, {BoundKind::edge, 2},
                                 {BoundKind::edge, 3}, {BoundKind::edge, 8}};
    int n_low = 0, n_up = 0, n_ov = 0, n_leaf = 0, ov_invalid = 0;
    for (int n = 0; n < ar.node_count; ++n) {
      if (ar.nodes[n].left >= 0) continue;
      ++n_leaf;
      if (a4_leaf_matches(ar, S, pl, n, low_quad, 4)) { ++n_low; CHECK(ar.nodes[n].valid);
                                                       CHECK(a4_bounds_are(ar, n, seq_low, 4)); }
      else if (a4_leaf_matches(ar, S, pl, n, up_quad, 4)) { ++n_up; CHECK(ar.nodes[n].valid);
                                                           CHECK(a4_bounds_are(ar, n, seq_up, 4)); }
      else if (a4_leaf_matches(ar, S, pl, n, overlap, 3)) { ++n_ov;
                                                           if (!ar.nodes[n].valid) ++ov_invalid;
                                                           CHECK(a4_bounds_are(ar, n, seq_ov, 3)); }
      else CHECK(false);  // ★ 余分な葉がない
    }
    bump("a4_bound_sequence_split");
    CHECK(n_leaf == 3 && n_low == 1 && n_up == 1 && n_ov == 1);
    CHECK(ov_invalid == 1);  // ★ ID が大きい t 側の重なりだけ無効
    bump("a4_known_all_leaves");

    // 逆向き: OG 対 t（★ t の辺の参照を渡す。共平面経路で使われる）
    a4_reset_arena(&ar);
    auto ir2 = bsp_init(&ar, og); CHECK(ir2.ok()); if (!ir2.ok()) return;
    const oracle::PlaneRef OGref = oracle::plane_from_points_ref(G, H, I);
    auto r2 = bsp_insert_other_auto(&ar, Sg, pl, og, t, sup_of[0], t_ref, 1, 2);
    CHECK(r2.ok()); if (!r2.ok()) return;
    // ★ B-3: 期待する境界列（A4_B_TESTPLAN §2.3）。外側には -t の辺 E34 が入る。
    const BoundSpec seq_rev_ov[3] = {{BoundKind::edge, 3}, {BoundKind::edge, 1},
                                     {BoundKind::edge, 5}};
    const BoundSpec seq_rev_out[4] = {{BoundKind::edge, 3}, {BoundKind::edge, 4},
                                      {BoundKind::edge, 5}, {BoundKind::edge, 34}};
    int m_ov = 0, m_out = 0, m_leaf = 0, m_invalid = 0;
    for (int n = 0; n < ar.node_count; ++n) {
      if (ar.nodes[n].left >= 0) continue;
      ++m_leaf;
      if (!ar.nodes[n].valid) ++m_invalid;
      if (a4_leaf_matches(ar, Sg, pl, n, overlap, 3)) { ++m_ov;
                                                       CHECK(a4_bounds_are(ar, n, seq_rev_ov, 3)); }
      else if (a4_leaf_matches(ar, Sg, pl, n, og_outer, 4)) {
        ++m_out; CHECK(a4_bounds_are(ar, n, seq_rev_out, 4));
      }
      else CHECK(false);
    }
    bump("a4_bound_sequence_reverse");
    CHECK(m_leaf == 2 && m_ov == 1 && m_out == 1);
    CHECK(m_invalid == 0);  // ★ ID が小さい OG 側は無効化されない
    int lv = 0, vv = 0;
    a4_check_leaves(ar, Sg, OGref, pl, &lv, &vv);
    CHECK(lv == 2 && vv == 2);
    bump("a4_dedup_one_side");
  }

  // ---- touching の辺（AB が乗る）→ C3 だが新しい葉は作らない ---------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    auto r = bsp_insert_other(&ar, S, pl, t, oy, sup_of[10], y_ref, false, false);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == CutDim::segment);
    CHECK(ar.branch_counts[4] == 0);
    // ★ B-7: 非切断【結果】。葉も境界も増えていない。
    //   ただし「add を省略して segment を返す」変更はこの結果だけでは検出できない
    //   （到達そのものの計数は S-1 として分離したまま）。
    CHECK(ar.node_count == 1);
    CHECK(ar.bound_count == 3);
    bump("a4_no_split_counts_unchanged");
    bump("a4_touching_edge_c3");
  }

  // ---- 共平面だが共有辺だけ（C3。分割も無効化も起きない）-------------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    auto r = bsp_insert_other_auto(&ar, S, pl, t, ow, sup_of[16], w_ref, 2, 1);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == CutDim::segment);   // ★ 面積ではなく線分
    CHECK(ar.branch_counts[4] == 0);       // ★ 新しい葉を作らない
    CHECK(ar.node_count == 1);             // ★ B-7
    CHECK(ar.bound_count == 3);            // ★ B-7
    int leaves = 0, valid = 0;
    a4_check_leaves(ar, S, Sref, pl, &leaves, &valid);
    CHECK(leaves == 1 && valid == 1);      // ★ 無効化も起きない
    bump("a4_coplanar_shared_edge");
  }

  // ---- 零頂点を通る crossing（x - y = 0）------------------------------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    auto r = bsp_insert_other(&ar, S, pl, t, t, sup_of[12], nullptr, false, false);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == CutDim::segment);
    CHECK(ar.branch_counts[4] == 1);
    int leaves = 0, valid = 0;
    a4_check_leaves(ar, S, Sref, pl, &leaves, &valid);
    CHECK(leaves == 2);
    const std::int64_t want_neg[3][3] = {{0, 20, 0}, {0, 0, 0}, {10, 10, 0}};
    const std::int64_t want_pos[3][3] = {{20, 0, 0}, {10, 10, 0}, {0, 0, 0}};
    // ★ B-2: 期待する境界列（A4_B_TESTPLAN §2.2）。負側に S12、正側に反転の S13 が入る。
    const BoundSpec seq_zn[3] = {{BoundKind::edge, 1}, {BoundKind::edge, 2},
                                 {BoundKind::support, 12}};
    const BoundSpec seq_zp[3] = {{BoundKind::edge, 0}, {BoundKind::edge, 1},
                                 {BoundKind::support, 13}};
    int hit_neg = 0, hit_pos = 0;
    for (int n = 0; n < ar.node_count; ++n) {
      if (ar.nodes[n].left >= 0) continue;
      if (a4_leaf_matches(ar, S, pl, n, want_neg, 3)) { ++hit_neg;
                                                       CHECK(a4_bounds_are(ar, n, seq_zn, 3)); }
      else if (a4_leaf_matches(ar, S, pl, n, want_pos, 3)) {
        ++hit_pos; CHECK(a4_bounds_are(ar, n, seq_zp, 3));
      }
      else CHECK(false);
    }
    bump("a4_bound_sequence_support_cut");
    CHECK(hit_neg == 1 && hit_pos == 1);
    bump("a4_known_leaf_vertices");
    bump("a4_zero_vertex_crossing");
  }

  // ---- 逆方向の包含と、空の共平面 ------------------------------------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    auto r = bsp_insert_other_auto(&ar, S, pl, t, op, sup_of[6], p_ref, 2, 5);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == CutDim::area);
    bump("a4_reverse_containment");

    a4_reset_arena(&ar);
    auto ir2 = bsp_init(&ar, t); CHECK(ir2.ok()); if (!ir2.ok()) return;
    auto r2 = bsp_insert_other_auto(&ar, S, pl, t, orr, sup_of[8], r_ref, 2, 7);
    CHECK(r2.ok()); if (!r2.ok()) return;
    CHECK(r2.value() == CutDim::none);
    CHECK(ar.branch_counts[4] == 0);
    bump("a4_coplanar_empty");
  }

  // ---- 無効な葉を分割したら、子孫の葉がすべて無効 --------------------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    auto r1 = bsp_insert_other_auto(&ar, S, pl, t, og, sup_of[2], g_ref, 2, 1);
    CHECK(r1.ok()); if (!r1.ok()) return;
    int target = -1;
    for (int n = 0; n < ar.node_count; ++n)
      if (ar.nodes[n].left < 0 && !ar.nodes[n].valid) { CHECK(target < 0); target = n; }
    CHECK(target >= 0); if (target < 0) return;
    auto r2 = bsp_insert_other_auto(&ar, S, pl, t, om, sup_of[4], m_ref, 2, 3);
    CHECK(r2.ok()); if (!r2.ok()) return;
    CHECK(ar.nodes[target].left >= 0);  // ★ 実際に分割された
    if (ar.nodes[target].left < 0) return;  // ★ CHECK は止まらない。nodes[-1] を読まない
    // 子孫の葉をたどって、すべて無効であることを確かめる
    int stack[64], sp2 = 0, seen = 0;
    stack[sp2++] = ar.nodes[target].left;
    stack[sp2++] = ar.nodes[target].right;
    while (sp2 > 0) {
      const int n = stack[--sp2];
      if (ar.nodes[n].left >= 0) {
        CHECK(sp2 + 2 <= 64);
        if (sp2 + 2 > 64) break;  // ★ CHECK は止まらないので、ここで打ち切る
        stack[sp2++] = ar.nodes[n].left;
        stack[sp2++] = ar.nodes[n].right;
      } else {
        CHECK(!ar.nodes[n].valid);  // ★ 無効印が両子へ継承されている
        ++seen;
      }
    }
    CHECK(seen >= 2);
    bump("a4_invalid_inherited");
  }

  // ---- 途中失敗: 一度分割に成功した後の容量不足 ---------------------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    const int save = ar.bound_capacity;
    ar.bound_capacity = 12;
    auto r = bsp_insert_other_auto(&ar, S, pl, t, og, sup_of[2], g_ref, 2, 1);
    CHECK(!r.ok());
    CHECK(r.has_error(BspError::bound_capacity));
    CHECK(ar.branch_counts[4] >= 1);  // ★ 一度は分割に成功している
    bump("a4_midway_capacity_failure");
    ar.bound_capacity = save;
  }

  // ---- work / node / depth を意図した理由で失敗させる ----------------------
  {
    a4_reset_arena(&ar);
    auto ir = bsp_init(&ar, t); CHECK(ir.ok()); if (!ir.ok()) return;
    const int sw = ar.work_capacity;
    ar.work_capacity = 2;
    auto r = bsp_insert_other_auto(&ar, S, pl, t, og, sup_of[2], g_ref, 2, 1);
    CHECK(!r.ok() && r.has_error(BspError::work_capacity));
    bump("a4_work_capacity_failure");
    ar.work_capacity = sw;

    a4_reset_arena(&ar);
    auto ir2 = bsp_init(&ar, t); CHECK(ir2.ok()); if (!ir2.ok()) return;
    const int sn = ar.node_capacity;
    ar.node_capacity = 1;
    auto r2 = bsp_insert_other_auto(&ar, S, pl, t, og, sup_of[2], g_ref, 2, 1);
    CHECK(!r2.ok() && r2.has_error(BspError::node_capacity));
    bump("a4_node_capacity_failure");
    ar.node_capacity = sn;

    a4_reset_arena(&ar);
    auto ir3 = bsp_init(&ar, t); CHECK(ir3.ok()); if (!ir3.ok()) return;
    ar.max_depth = 0;
    auto r3 = bsp_insert_other_auto(&ar, S, pl, t, og, sup_of[2], g_ref, 2, 1);
    CHECK(!r3.ok() && r3.has_error(BspError::depth_limit));
    bump("a4_depth_limit_failure");
    ar.max_depth = 16;
  }
}

// ---- A5: 指定経路の WNV 伝播（SPEC 版0.10） ----------------------------------
//
// 箱 [-2,2]^3（外向き）。面は支持平面 ＋ 隣接 4 面の支持平面を境界にする。
// ★ 境界の並びは「隣接対が平行にならない」ことだけが必須（[y+,z+,y-,z-] は一例）。
// ★ SupportPlane / EdgePlane は既定構築を持たない（生成経路を限定しているため）。
//   したがって配列は作らず、【std::vector へ積む】（push_back はコピー構築なので既定構築が要らない）。
//   ★ 構成に失敗したら CHECK で記録したうえで false を返し、呼出側がケースを打ち切る
//     （value() の契約違反停止へ進めない）。

// 軸に平行な支持平面を積む。normal = sign * e_axis、その軸の座標が value。
// ★ 生成に失敗したら false を返して呼出側でケースを打ち切る（value() の abort へ進めない）。
static bool a5_push_axis(std::vector<SupportPlane>* v, int axis, std::int64_t value, int sign) {
  P3 p0{0, 0, 0}, p1{0, 0, 0}, p2{0, 0, 0};
  if (axis == 0) { p0 = {value, 0, 0}; p1 = {value, 1, 0}; p2 = {value, 0, 1}; }
  else if (axis == 1) { p0 = {0, value, 0}; p1 = {0, value, 1}; p2 = {1, value, 0}; }
  else { p0 = {0, 0, value}; p1 = {1, 0, value}; p2 = {0, 1, value}; }
  if (sign < 0) { const P3 t = p1; p1 = p2; p2 = t; }  // 並びを入れ替えて法線を反転
  auto r = plane_from_points(qp(p0), qp(p1), qp(p2));
  CHECK(r.ok());
  if (!r.ok()) return false;
  v->push_back(r.value());
  return true;
}

static bool a5_push_neg_axis(std::vector<SupportPlane>* v, int axis, std::int64_t value, int sign) {
  std::vector<SupportPlane> tmp;
  if (!a5_push_axis(&tmp, axis, value, sign)) return false;
  v->push_back(negate_plane(tmp[0]));
  return true;
}

static bool a5_push_plane3(std::vector<SupportPlane>* v, const P3& a, const P3& b, const P3& c) {
  auto r = plane_from_points(qp(a), qp(b), qp(c));
  CHECK(r.ok());
  if (!r.ok()) return false;
  v->push_back(r.value());
  return true;
}

// ★ 分母の非零を【正規化より前】に確かめる（mpq_canonicalize は分母 0 で未定義動作）
static bool a5_denom_ok(const HomogeneousPoint& h) {
  const bool ok = mpz_sgn(oracle::to_mpz(h.x4()).v) != 0;
  CHECK(ok);
  return ok;
}

// 3 つの軸平面の交点として点を作る（★ 同次点は交点としてしか作れない）
static bool a5_point(std::int64_t x, std::int64_t y, std::int64_t z, VertexSlot* out) {
  std::vector<SupportPlane> t;
  if (!a5_push_axis(&t, 0, x, 1) || !a5_push_axis(&t, 1, y, 1) || !a5_push_axis(&t, 2, z, 1))
    return false;
  auto r = intersect_3_planes(t[0], t[1], t[2]);
  CHECK(r.ok());
  if (!r.ok()) return false;
  // ★ 作った点の有理座標を GMP で照合する（すべての端点が対象になる）
  {
    if (!a5_denom_ok(r.value())) return false;  // ★ 正規化より前に確かめる
    const std::int64_t want[3] = {x, y, z};
    std::array<Q, 3> got = rational_of(r.value());
    for (int i = 0; i < 3; ++i) {
      Q e; Z zz = oracle::z_from_i64(want[i]);
      mpq_set_z(e.v, zz.v); mpq_canonicalize(e.v);
      CHECK(mpq_cmp(got[(size_t)i].v, e.v) == 0);
    }
    bump("a5_gmp_endpoint");
  }
  out->assign(r.value());
  return true;
}

static CutPlaneRef a5_sref(int index) {
  CutPlaneRef r;
  r.kind = BoundKind::support; r.index = index; r.index_neg = index;
  return r;
}
static CutPlaneRef a5_eref(int index) {
  CutPlaneRef r;
  r.kind = BoundKind::edge; r.index = index; r.index_neg = index;
  return r;
}

// ★ 有限区間と凸多角形の重なりを GMP の有理数だけで判定する（製品の clip とは別経路）。
//   P(t) = a + t(b-a)、f(P(t)) = (1-t) f(a) + t f(b) は t について 1 次。
//   各境界の f <= 0 が与える t の区間を交差させる。戻り値 -1 離隔 / 0 点接触 / +1 正長重複。
static int a5_gmp_overlap(const PolygonBounds& pb, const SupportPlane* sp, const EdgePlane* ep,
                          const HomogeneousPoint& a, const HomogeneousPoint& b) {
  Q lo, hi;            // [lo, hi] = 多角形の中に入る t の範囲（初期 [0,1]）
  mpq_set_ui(lo.v, 0, 1);
  mpq_set_ui(hi.v, 1, 1);
  for (int i = 0; i < pb.count; ++i) {
    oracle::PlaneRef pr = (pb.kind[i] == BoundKind::edge) ? plane_ref_of(ep[pb.index[i]])
                                                          : plane_ref_of(sp[pb.index[i]]);
    // f(a), f(b) は同次の残差を分母で割ったもの（分母の符号ごと有理数で持つ）
    Z ra = oracle::residual(pr, oracle::to_mpz(a.x1()), oracle::to_mpz(a.x2()),
                            oracle::to_mpz(a.x3()), oracle::to_mpz(a.x4()));
    Z rb = oracle::residual(pr, oracle::to_mpz(b.x1()), oracle::to_mpz(b.x2()),
                            oracle::to_mpz(b.x3()), oracle::to_mpz(b.x4()));
    Q fa, fb, t, d;
    mpq_set_num(fa.v, ra.v); mpq_set_den(fa.v, oracle::to_mpz(a.x4()).v); mpq_canonicalize(fa.v);
    mpq_set_num(fb.v, rb.v); mpq_set_den(fb.v, oracle::to_mpz(b.x4()).v); mpq_canonicalize(fb.v);
    const int sa = mpq_sgn(fa.v), sb = mpq_sgn(fb.v);
    if (sa > 0 && sb > 0) return -1;              // その半空間の外に丸ごと出ている
    if (sa <= 0 && sb <= 0) continue;             // 丸ごと内側
    mpq_sub(d.v, fa.v, fb.v);                     // t* = fa / (fa - fb)
    mpq_div(t.v, fa.v, d.v);
    if (sa > 0) { if (mpq_cmp(t.v, lo.v) > 0) mpq_set(lo.v, t.v); }
    else { if (mpq_cmp(t.v, hi.v) < 0) mpq_set(hi.v, t.v); }
  }
  const int c = mpq_cmp(lo.v, hi.v);
  return (c > 0) ? -1 : ((c == 0) ? 0 : 1);
}

// 固定入力ごとの幾何を GMP で別経路照合する補助。
//  - 線 2 平面 ＋ 対象 support の交点が want と一致するか（want == nullptr なら「一意でない」を期待）
//  - 制限 2 平面に対する符号（区間内なら両方 <= 0）
//  - 対象多角形の境界 4 枚に対する符号の分類（-1 内部 / 0 境界 / +1 外）
//  - want == nullptr のときは「一意な交点が無い」ことを GMP の行列式で独立に確かめ、
//    さらに端点の残差から【平行離隔】(want_coplanar==0) と【共面】(want_coplanar==1) を切り分ける。
static void a5_gmp_case(const SupportPlane& s_face, const SupportPlane* sp, const EdgePlane* ep,
                        const CutPlaneRef& la, const CutPlaneRef& lb, const CutPlaneRef& ra,
                        const CutPlaneRef& rb, const int* bounds4, const std::int64_t* want,
                        int want_in_interval, int want_locate, const char* tag,
                        const VertexSlot* seg_a = nullptr, const VertexSlot* seg_b = nullptr,
                        int want_coplanar = -1, const PolygonBounds* face_bounds = nullptr,
                        int want_overlap = -2) {
  auto pick = [&](const CutPlaneRef& r) {
    return r.kind == BoundKind::edge ? plane_ref_of(ep[r.index]) : plane_ref_of(sp[r.index]);
  };
  Fallible<HomogeneousPoint, IntersectError> m =
      (la.kind == BoundKind::edge)
          ? ((lb.kind == BoundKind::edge)
                 ? intersect_support_bounds(s_face, ep[la.index], ep[lb.index])
                 : intersect_support_bounds(s_face, ep[la.index], sp[lb.index]))
          : ((lb.kind == BoundKind::edge)
                 ? intersect_support_bounds(s_face, sp[la.index], ep[lb.index])
                 : intersect_support_bounds(s_face, sp[la.index], sp[lb.index]));
  if (want == nullptr) {  // 平行・共面（一意な交点が無い）
    CHECK(!m.ok());
    // ★ 製品の失敗を見るだけにしない。GMP の行列式で独立に確かめる。
    oracle::PlaneRef r0 = plane_ref_of(s_face), r1 = pick(la), r2 = pick(lb);
    Z m1, m2, m3, t1, t2, det, acc;
    mpz_mul(t1.v, r1.b.v, r2.c.v); mpz_mul(t2.v, r1.c.v, r2.b.v); mpz_sub(m1.v, t1.v, t2.v);
    mpz_mul(t1.v, r1.a.v, r2.c.v); mpz_mul(t2.v, r1.c.v, r2.a.v); mpz_sub(m2.v, t1.v, t2.v);
    mpz_mul(t1.v, r1.a.v, r2.b.v); mpz_mul(t2.v, r1.b.v, r2.a.v); mpz_sub(m3.v, t1.v, t2.v);
    mpz_mul(det.v, r0.a.v, m1.v);
    mpz_mul(acc.v, r0.b.v, m2.v); mpz_sub(det.v, det.v, acc.v);
    mpz_mul(acc.v, r0.c.v, m3.v); mpz_add(det.v, det.v, acc.v);
    CHECK(mpz_sgn(det.v) == 0);  // ★ 3 平面の法線行列式が零＝一意な交点が無い
    // ★ 切り分けの材料が省略されていたら落とす（番人が空振りで緑にならないように）
    CHECK(seg_a != nullptr && seg_b != nullptr && want_coplanar >= 0);
    // ★ 平行離隔と共面を、端点の残差（GMP）で切り分ける
    if (seg_a != nullptr && seg_b != nullptr && want_coplanar >= 0) {
      // 端点が線（la ∩ lb）の上にあることも確かめる（前提を仮定にしない）
      CHECK(side_of(r1, seg_a->point()) == 0 && side_of(r2, seg_a->point()) == 0);
      CHECK(side_of(r1, seg_b->point()) == 0 && side_of(r2, seg_b->point()) == 0);
      const int sa = side_of(r0, seg_a->point()), sb = side_of(r0, seg_b->point());
      if (want_coplanar == 1) {
        CHECK(sa == 0 && sb == 0);  // 共面（区間が支持平面の中）
      } else {
        CHECK(sa != 0 && sb != 0 && sa == sb);  // 平行離隔（同じ側に離れている）
      }
      // ★ 有限区間と多角形の離隔／点接触／正長重複も GMP で照合する
      if (face_bounds != nullptr && want_overlap != -2) {
        if (a5_denom_ok(seg_a->point()) && a5_denom_ok(seg_b->point())) {
          CHECK(a5_gmp_overlap(*face_bounds, sp, ep, seg_a->point(), seg_b->point()) ==
                want_overlap);
          bump("a5_gmp_overlap_checked");  // ★ 重なり照合そのものが走ったことを数える
        }
      }
    }
    bump(tag);
    return;
  }
  CHECK(m.ok());
  if (!m.ok()) return;
  if (!a5_denom_ok(m.value())) return;
  {  // ★ 同じ余因子展開で det != 0（一意な交点がある）ことも見る
    oracle::PlaneRef q0 = plane_ref_of(s_face), q1 = pick(la), q2 = pick(lb);
    Z n1, n2, n3, u1, u2, dt, ac;
    mpz_mul(u1.v, q1.b.v, q2.c.v); mpz_mul(u2.v, q1.c.v, q2.b.v); mpz_sub(n1.v, u1.v, u2.v);
    mpz_mul(u1.v, q1.a.v, q2.c.v); mpz_mul(u2.v, q1.c.v, q2.a.v); mpz_sub(n2.v, u1.v, u2.v);
    mpz_mul(u1.v, q1.a.v, q2.b.v); mpz_mul(u2.v, q1.b.v, q2.a.v); mpz_sub(n3.v, u1.v, u2.v);
    mpz_mul(dt.v, q0.a.v, n1.v);
    mpz_mul(ac.v, q0.b.v, n2.v); mpz_sub(dt.v, dt.v, ac.v);
    mpz_mul(ac.v, q0.c.v, n3.v); mpz_add(dt.v, dt.v, ac.v);
    CHECK(mpz_sgn(dt.v) != 0);
  }
  std::array<Q, 3> got = rational_of(m.value());  // ★ 分母の非零は上の a5_denom_ok で確認済み
  for (int i = 0; i < 3; ++i) {
    Q e; Z z = oracle::z_from_i64(want[i]);
    mpq_set_z(e.v, z.v); mpq_canonicalize(e.v);
    CHECK(mpq_cmp(got[(size_t)i].v, e.v) == 0);
  }
  CHECK(side_of(plane_ref_of(s_face), m.value()) == 0);  // 支持平面の上
  const int in_a = side_of(pick(ra), m.value()), in_b = side_of(pick(rb), m.value());
  const bool inside = (in_a <= 0 && in_b <= 0);
  CHECK(inside == (want_in_interval != 0));
  int loc = -1;
  for (int i = 0; i < 4; ++i) {
    const int c = side_of(plane_ref_of(sp[bounds4[i]]), m.value());
    if (c > 0) { loc = 1; break; }
    if (c == 0) loc = 0;
  }
  CHECK(loc == want_locate);
  bump(tag);
}

// GMP の外積で平行性を求める（★ 期待値は製品の述語を使わずに作る）
template <class PA, class PB>
static void a5_check_parallel_gmp(const PA& a, const PB& b, bool got) {
  oracle::PlaneRef ra = plane_ref_of(a), rb = plane_ref_of(b);
  Z cx, cy, cz, t1, t2;
  mpz_mul(t1.v, ra.b.v, rb.c.v); mpz_mul(t2.v, ra.c.v, rb.b.v); mpz_sub(cx.v, t1.v, t2.v);
  mpz_mul(t1.v, ra.c.v, rb.a.v); mpz_mul(t2.v, ra.a.v, rb.c.v); mpz_sub(cy.v, t1.v, t2.v);
  mpz_mul(t1.v, ra.a.v, rb.b.v); mpz_mul(t2.v, ra.b.v, rb.a.v); mpz_sub(cz.v, t1.v, t2.v);
  const bool want = mpz_sgn(cx.v) == 0 && mpz_sgn(cy.v) == 0 && mpz_sgn(cz.v) == 0;
  CHECK(got == want);
}

static void a5_trace() {
  // 支持平面の配置（★ 既定構築が無いので vector へ積む。生成失敗はその場で打ち切る）
  std::vector<SupportPlane> spv;
  spv.reserve(47);
  bool ok = true;
  const int fa[6] = {0, 0, 1, 1, 2, 2};
  const std::int64_t fv[6] = {2, -2, 2, -2, 2, -2};
  const int fs[6] = {1, -1, 1, -1, 1, -1};
  for (int i = 0; i < 6 && ok; ++i) ok = a5_push_axis(&spv, fa[i], fv[i], fs[i]);        // 0-5
  for (int i = 0; i < 6 && ok; ++i) ok = a5_push_axis(&spv, fa[i], fv[i], fs[i]);        // 6-11
  for (int i = 0; i < 6 && ok; ++i) ok = a5_push_neg_axis(&spv, fa[i], fv[i], fs[i]);    // 12-17
  // 42: z>=0（z 軸上の区間を下から縛る。★ x=0 の平面では z 軸を縛れない）
  // 43: z<=5 / 44: z>=3 / 45: z>=2（(d) の対照で、区間の【内部】だけが重なる面を作る）
  const int ax[28] = {1, 2, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2, 2, -1, 1, 2,
                      2, 2, 2};
  const std::int64_t vv[28] = {0, 0, 3, 0, 4, 3, 2, 2, 2, 3, 1, -1, 0, 1, 0, 4, 3, -1,
                               3, -3, 6, 5, 0, -3, 0, 5, 3, 2};
  const int sg[28] = {1, 1, 1, -1, 1, -1, -1, 1, 1, 1, 1, -1, 1, 1, -1, 1, -1, -1,
                      1, -1, 1, -1, 0, -1, -1, 1, -1, -1};
  for (int i = 0; i < 28 && ok; ++i) {
    if (ax[i] < 0) ok = a5_push_plane3(&spv, P3{3, 0, 0}, P3{0, 3, 0}, P3{3, 0, 1});  // 40 x+y=3
    else ok = a5_push_axis(&spv, ax[i], vv[i], sg[i]);
  }
  CHECK(ok);
  if (!ok) return;
  // 46: x+y+z=3（法線 (9,9,9)。余因子の【第 3 項】を含む退化 3 枚組のため）
  if (ok) ok = a5_push_plane3(&spv, P3{3, 0, 0}, P3{0, 3, 0}, P3{0, 0, 3});
  CHECK(ok);
  if (!ok) return;
  CHECK(spv.size() == 47);
  if (spv.size() != 47) return;
  const SupportPlane* sp = spv.data();

  auto tri = triangle_planes_from_points(qp(P3{0, 0, 0}), qp(P3{4, 0, 0}), qp(P3{0, 4, 0}));
  auto tri2 = triangle_planes_from_points(qp(P3{0, 1, 0}), qp(P3{4, 1, 0}), qp(P3{0, 5, 0}));
  // ★ y=0 平面上の三角形。辺平面の法線が z 成分を持つので、外積の x/y 成分を検査できる
  auto tri3 = triangle_planes_from_points(qp(P3{0, 0, 0}), qp(P3{4, 0, 0}), qp(P3{0, 0, 4}));
  CHECK(tri.ok() && tri2.ok() && tri3.ok());
  if (!tri.ok() || !tri2.ok() || !tri3.ok()) return;
  const EdgePlane ep[6] = {tri.value().edge(0), tri.value().edge(1), tri.value().edge(2),
                           tri2.value().edge(0), tri3.value().edge(0), tri3.value().edge(2)};
  // 0: y=0 / 1: 4x+4y-16 / 2: x=0 / 3: y=1 / 4,5: y=0 平面上の三角形の辺（法線に z 成分）
  PlaneArrays pl;
  pl.edges = ep; pl.supports = sp;

  // ★ 混合型の平行判定（SE=B83 / EE=B55）。期待値は GMP の外積で作る。
  a5_check_parallel_gmp(sp[30], ep[2], are_planes_parallel(sp[30], ep[2]));  // x=0 同士 → 平行
  a5_check_parallel_gmp(sp[30], ep[0], are_planes_parallel(sp[30], ep[0]));  // x=0 と y=0
  a5_check_parallel_gmp(sp[18], ep[0], are_planes_parallel(sp[18], ep[0]));  // y=0 同士
  a5_check_parallel_gmp(ep[0], ep[3], are_planes_parallel(ep[0], ep[3]));    // y=0 と y=1 → 平行
  a5_check_parallel_gmp(ep[0], ep[2], are_planes_parallel(ep[0], ep[2]));    // y=0 と x=0
  a5_check_parallel_gmp(ep[1], ep[2], are_planes_parallel(ep[1], ep[2]));
  // ★ 外積の x/y 成分が非零になる組（xy 平面内の法線どうしだと z 成分しか出ない）
  a5_check_parallel_gmp(sp[0], ep[4], are_planes_parallel(sp[0], ep[4]));
  a5_check_parallel_gmp(sp[4], ep[4], are_planes_parallel(sp[4], ep[4]));
  a5_check_parallel_gmp(sp[2], ep[5], are_planes_parallel(sp[2], ep[5]));
  a5_check_parallel_gmp(ep[0], ep[4], are_planes_parallel(ep[0], ep[4]));
  a5_check_parallel_gmp(ep[2], ep[5], are_planes_parallel(ep[2], ep[5]));
  a5_check_parallel_gmp(ep[4], ep[5], are_planes_parallel(ep[4], ep[5]));
  a5_check_parallel_gmp(sp[18], ep[4], are_planes_parallel(sp[18], ep[4]));  // 外積の x 成分
  CHECK(are_planes_parallel(sp[30], ep[2]));
  CHECK(!are_planes_parallel(sp[30], ep[0]));
  CHECK(are_planes_parallel(ep[0], ep[3]));
  CHECK(!are_planes_parallel(ep[0], ep[2]));
  a5_check_parallel_gmp(ep[2], sp[30], are_planes_parallel(ep[2], sp[30]));  // 逆順も同義
  CHECK(are_planes_parallel(ep[2], sp[30]));
  bump("a5_mixed_parallel_predicate");

  // ---- soup（箱の 6 面）------------------------------------------------------
  // ★★ ここの境界の並びは【支持法線に対する向きを合わせていない】（負側の 3 面は逆手）。
  //   `trace.hpp` は enumerate_vertices を使わず、半空間と支持平面の符号だけで判定するので、
  //   この固定物では結果に影響しない。★ **向きが要る場面へこの形を写さないこと。**
  //   （a6_cell_general_leaf は同じ表を写して逆手になり、独立判定で見つかった。）
  static const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                                  BoundKind::support};
  static int bidx[6][4];
  static const int tbl[3][4] = {{2, 4, 3, 5}, {4, 0, 5, 1}, {0, 2, 1, 3}};
  const int face_axis[6] = {0, 0, 1, 1, 2, 2};
  std::int64_t dw_one[1] = {1}, dw_a[2] = {1, 0}, dw_b[2] = {0, 1};
  SoupFace f1[6], f12[12], f12f[12];
  for (int f = 0; f < 6; ++f) {
    for (int i = 0; i < 4; ++i) bidx[f][i] = tbl[face_axis[f]][i];
    f1[f].bounds.kind = bk; f1[f].bounds.index = bidx[f];
    f1[f].bounds.edges = ep; f1[f].bounds.supports = sp; f1[f].bounds.count = 4;
    f1[f].support_index = f; f1[f].dw = dw_one; f1[f].id = 100 + f;
    f12[f] = f1[f]; f12[f].dw = dw_a;
    f12[6 + f] = f1[f]; f12[6 + f].support_index = 6 + f; f12[6 + f].dw = dw_b;
    f12[6 + f].id = 200 + f;
    f12f[f] = f12[f];
    f12f[6 + f] = f1[f]; f12f[6 + f].support_index = 12 + f; f12f[6 + f].dw = dw_b;
    f12f[6 + f].id = 300 + f;
  }
  Soup s1; s1.faces = f1; s1.count = 6; s1.dim = 1;
  Soup s2; s2.faces = f12; s2.count = 12; s2.dim = 2;
  Soup s2f; s2f.faces = f12f; s2f.count = 12; s2f.dim = 2;

  VertexSlot p300, p000, p400, p200, p210, p310, p010, p120, pm120, p130, pm130, p1m10, p110,
      p030, p0m30, p040, p003, p00m3, p005, p006, p31m1;
  if (!a5_point(3, 0, 0, &p300) || !a5_point(0, 0, 0, &p000) || !a5_point(4, 0, 0, &p400) ||
      !a5_point(2, 0, 0, &p200) || !a5_point(2, 1, 0, &p210) || !a5_point(3, 1, 0, &p310) ||
      !a5_point(0, 1, 0, &p010) || !a5_point(1, 2, 0, &p120) || !a5_point(-1, 2, 0, &pm120) ||
      !a5_point(1, 3, 0, &p130) || !a5_point(-1, 3, 0, &pm130) || !a5_point(1, -1, 0, &p1m10) ||
      !a5_point(1, 1, 0, &p110) || !a5_point(0, 3, 0, &p030) || !a5_point(0, -3, 0, &p0m30) ||
      !a5_point(0, 4, 0, &p040) || !a5_point(0, 0, 3, &p003) || !a5_point(0, 0, -3, &p00m3) ||
      !a5_point(0, 0, 5, &p005) || !a5_point(0, 0, 6, &p006) || !a5_point(3, 1, -1, &p31m1))
    return;
  bump("a5_fixture_built");

  std::int64_t wout[2], wf[2], wb[2];
  TraceOut out; out.w = wout; out.wf = wf; out.wb = wb; out.capacity = 2;
  auto mkseg = [&](CutPlaneRef la, CutPlaneRef lb, CutPlaneRef ra, CutPlaneRef rb,
                   const VertexSlot& a, const VertexSlot& b) {
    PathSegment s;
    s.line_a = la; s.line_b = lb; s.limit_a = ra; s.limit_b = rb;
    s.start.assign(a.point()); s.end.assign(b.point());
    return s;
  };
  const CutPlaneRef L_y0 = a5_sref(18), L_z0 = a5_sref(19);
  const std::int64_t w0[2] = {0, 0}, w1[1] = {1};

  // ---- F1 / F1' / F1''（通過方向と区間外の対照）-----------------------------
  {
    PathSegment sg = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(21), p300, p000);
    auto r = trace_path(s1, pl, w0, &sg, 1, nullptr, out);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == TraceStatus::traced);
    // ★ 状態が traced でなければ出力は部分結果。読まずに打ち切る
    if (r.value() != TraceStatus::traced) return;
    CHECK(wout[0] == 1);
    bump("a5_cross_front_to_back");

    PathSegment sr = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(21), p000, p300);
    auto r2 = trace_path(s1, pl, w1, &sr, 1, nullptr, out);
    CHECK(r2.ok()); if (!r2.ok()) return;
    CHECK(r2.value() == TraceStatus::traced);  // ★ 相殺で 0 でも no_crossing ではない
    if (r2.value() != TraceStatus::traced) return;
    CHECK(wout[0] == 0);
    bump("a5_cross_back_to_front");

    PathSegment so = mkseg(L_y0, L_z0, a5_sref(22), a5_sref(23), p300, p400);
    auto r3 = trace_path(s1, pl, w0, &so, 1, nullptr, out);
    CHECK(r3.ok()); if (!r3.ok()) return;
    CHECK(r3.value() == TraceStatus::no_crossing);  // 交点 (2,0,0) は区間外
    if (r3.value() != TraceStatus::no_crossing) return;
    CHECK(wout[0] == 0);  // ★ no_crossing は「横断が無い」状態なので出力を読んでよい
    bump("a5_outside_interval");
  }

  // ---- F2 / F2'（表面終点。前後 WNV）----------------------------------------
  SurfaceTarget tgt;
  tgt.support_index = 0; tgt.bounds = f1[0].bounds;
  {
    PathSegment sg = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(24), p300, p200);
    auto r = trace_path(s1, pl, w0, &sg, 1, &tgt, out);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == TraceStatus::traced);
    if (r.value() != TraceStatus::traced) return;
    CHECK(wf[0] == 0 && wb[0] == 1);
    bump("a5_endpoint_front");

    PathSegment sb = mkseg(L_y0, L_z0, a5_sref(21), a5_sref(25), p000, p200);
    auto r2 = trace_path(s1, pl, w1, &sb, 1, &tgt, out);
    CHECK(r2.ok()); if (!r2.ok()) return;
    CHECK(r2.value() == TraceStatus::traced);
    if (r2.value() != TraceStatus::traced) return;
    CHECK(wf[0] == 0 && wb[0] == 1);  // 裏側到達でも (wF,wB)=(0,1)
    bump("a5_endpoint_back");
  }

  // ---- F3 / F4（同位置の 2 箱。集約と負の巻き数）-----------------------------
  {
    PathSegment sg = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(24), p300, p200);
    auto r = trace_path(s2, pl, w0, &sg, 1, &tgt, out);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == TraceStatus::traced);  // ★ ineligible でも ok() なので状態まで見る
    if (r.value() != TraceStatus::traced) return;
    CHECK(wf[0] == 0 && wf[1] == 0 && wb[0] == 1 && wb[1] == 1);
    bump("a5_aggregate_multi_face");

    auto r2 = trace_path(s2f, pl, w0, &sg, 1, &tgt, out);
    CHECK(r2.ok()); if (!r2.ok()) return;
    CHECK(r2.value() == TraceStatus::traced);
    if (r2.value() != TraceStatus::traced) return;
    CHECK(wf[0] == 0 && wf[1] == 0 && wb[0] == 1 && wb[1] == -1);  // ★ 支持だけ反転 → σ が反転
    bump("a5_negative_winding");
  }

  // ---- F5 / F5' / F6 / F6' / F6''（単一面）-----------------------------------
  {
    SoupFace one;
    one.bounds.kind = bk; one.bounds.index = bidx[0];  // y+,z+,y-,z- の広がり
    one.bounds.edges = ep; one.bounds.supports = sp; one.bounds.count = 4;
    one.support_index = 30;  // x=0、法線 +x
    one.dw = dw_one; one.id = 500;
    Soup so; so.faces = &one; so.count = 1; so.dim = 1;

    PathSegment f5 = mkseg(a5_sref(26), L_z0, a5_sref(28), a5_sref(29), p120, pm120);
    auto r = trace_path(so, pl, w0, &f5, 1, nullptr, out);
    CHECK(r.ok() && r.value() == TraceStatus::ineligible);  // 辺接触
    bump("a5_edge_touch");

    PathSegment f5b = mkseg(a5_sref(27), L_z0, a5_sref(28), a5_sref(29), p130, pm130);
    auto r2 = trace_path(so, pl, w0, &f5b, 1, nullptr, out);
    CHECK(r2.ok() && r2.value() == TraceStatus::no_crossing);  // 面の外
    bump("a5_miss");

    PathSegment f6 = mkseg(a5_sref(28), L_z0, a5_sref(31), a5_sref(35), p1m10, p110);
    auto r3 = trace_path(so, pl, w0, &f6, 1, nullptr, out);
    CHECK(r3.ok() && r3.value() == TraceStatus::no_crossing);  // 平行離隔
    bump("a5_parallel_apart");

    PathSegment f6b = mkseg(a5_sref(30), L_z0, a5_sref(33), a5_sref(34), p030, p040);
    auto r4 = trace_path(so, pl, w0, &f6b, 1, nullptr, out);
    CHECK(r4.ok() && r4.value() == TraceStatus::no_crossing);  // 共面離隔
    bump("a5_coplanar_apart");

    // ★ 共面重複: 両端を多角形の【外】に置き、区間が多角形を跨ぐ形にする
    //   （両端が内部だと「開始点が閉領域上」で先に止まり、共面クリップを通らない）
    PathSegment f6c = mkseg(a5_sref(30), L_z0, a5_sref(27), a5_sref(41), p0m30, p030);
    auto r5 = trace_path(so, pl, w0, &f6c, 1, nullptr, out);
    CHECK(r5.ok() && r5.value() == TraceStatus::ineligible);  // 共面の正長重複
    bump("a5_coplanar_overlap");
  }

  // ---- F7（複数区間と、中間点が面上の負の対照）------------------------------
  {
    PathSegment segs[2];
    segs[0] = mkseg(a5_sref(20), L_z0, a5_sref(31), a5_sref(32), p300, p310);
    segs[1] = mkseg(a5_sref(31), L_z0, a5_sref(20), a5_sref(21), p310, p010);
    auto r = trace_path(s1, pl, w0, segs, 2, nullptr, out);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == TraceStatus::traced);
    if (r.value() != TraceStatus::traced) return;
    CHECK(wout[0] == 1);
    bump("a5_multi_segment");

    PathSegment neg[2];
    neg[0] = mkseg(a5_sref(40), L_z0, a5_sref(31), a5_sref(32), p300, p210);
    neg[1] = mkseg(a5_sref(31), L_z0, a5_sref(25), a5_sref(21), p210, p010);
    auto r2 = trace_path(s1, pl, w0, neg, 2, nullptr, out);
    CHECK(r2.ok() && r2.value() == TraceStatus::ineligible);  // 中間点が面上
    bump("a5_point_on_polygon");
  }

  // ---- F8（平面の奇置換で全同次成分が反転しても結果は同じ）-------------------
  {
    auto a = intersect_support_bounds(sp[20], sp[18], sp[19]);  // x=3 ∩ y=0 ∩ z=0
    auto b = intersect_support_bounds(sp[20], sp[19], sp[18]);  // 第2・第3を入替
    CHECK(a.ok() && b.ok());
    if (a.ok() && b.ok()) {
      // ★ 分母の非零を【正規化より前】に確かめる
      if (!a5_denom_ok(a.value()) || !a5_denom_ok(b.value())) return;
      std::array<Q, 3> ra = rational_of(a.value()), rb = rational_of(b.value());
      for (int i = 0; i < 3; ++i) CHECK(mpq_cmp(ra[(size_t)i].v, rb[(size_t)i].v) == 0);
      // ★ 4 成分すべてが厳密に反転していることを GMP で照合する
      {
        Z n1, n2, n3, n4;
        mpz_neg(n1.v, oracle::to_mpz(a.value().x1()).v);
        mpz_neg(n2.v, oracle::to_mpz(a.value().x2()).v);
        mpz_neg(n3.v, oracle::to_mpz(a.value().x3()).v);
        mpz_neg(n4.v, oracle::to_mpz(a.value().x4()).v);
        CHECK(mpz_cmp(n1.v, oracle::to_mpz(b.value().x1()).v) == 0);
        CHECK(mpz_cmp(n2.v, oracle::to_mpz(b.value().x2()).v) == 0);
        CHECK(mpz_cmp(n3.v, oracle::to_mpz(b.value().x3()).v) == 0);
        CHECK(mpz_cmp(n4.v, oracle::to_mpz(b.value().x4()).v) == 0);
        CHECK(mpz_sgn(oracle::to_mpz(a.value().x4()).v) != 0);  // 分母は零でない
      }
      // ★ F8 の端点も既知座標と照合する
      for (int k = 0; k < 2; ++k) {
        const HomogeneousPoint& h = (k == 0) ? a.value() : b.value();
        if (!a5_denom_ok(h)) continue;  // ★ 正規化より前に分母を確かめる
        std::array<Q, 3> g = rational_of(h);
        const std::int64_t w300[3] = {3, 0, 0};
        for (int i = 0; i < 3; ++i) {
          Q e; Z z = oracle::z_from_i64(w300[i]);
          mpq_set_z(e.v, z.v); mpq_canonicalize(e.v);
          CHECK(mpq_cmp(g[(size_t)i].v, e.v) == 0);
        }
      }
      VertexSlot va, vb;
      va.assign(a.value()); vb.assign(b.value());
      PathSegment sa = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(21), va, p000);
      PathSegment sb2 = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(21), vb, p000);
      auto r1 = trace_path(s1, pl, w0, &sa, 1, nullptr, out);
      CHECK(r1.ok() && r1.value() == TraceStatus::traced && wout[0] == 1);
      auto r2 = trace_path(s1, pl, w0, &sb2, 1, nullptr, out);
      CHECK(r2.ok() && r2.value() == TraceStatus::traced && wout[0] == 1);
      bump("a5_negation_invariant");
    }
  }

  // ---- M1 / M1'（混合型・共面クリップの平面選択・EEE 回避）-------------------
  {
    SoupFace q;
    q.bounds.kind = bk; q.bounds.index = bidx[0];
    q.bounds.edges = ep; q.bounds.supports = sp; q.bounds.count = 4;
    q.support_index = 30; q.dw = dw_one; q.id = 600;
    Soup sq; sq.faces = &q; sq.count = 1; sq.dim = 1;
    // 線は EE（辺 x=0 と 辺 y=0）、制限は support（z=±3）→ 端点は (S,E,E)
    PathSegment m1 = mkseg(a5_eref(2), a5_eref(0), a5_sref(36), a5_sref(37), p003, p00m3);
    auto r = trace_path(sq, pl, w0, &m1, 1, nullptr, out);
    CHECK(r.ok() && r.value() == TraceStatus::ineligible);  // 共面重複
    bump("a5_mixed_plane_path");

    PathSegment m1b = mkseg(a5_eref(2), a5_eref(0), a5_sref(38), a5_sref(39), p005, p006);
    auto r2 = trace_path(sq, pl, w0, &m1b, 1, nullptr, out);
    CHECK(r2.ok() && r2.value() == TraceStatus::no_crossing);  // 共面離隔
    bump("a5_mixed_coplanar_apart");

    // EEE: 線 EE ＋ 制限に辺平面 → 生成経路が無い（★ 線は非平行。退化と区別できている）
    PathSegment eee = mkseg(a5_eref(2), a5_eref(0), a5_eref(1), a5_sref(37), p003, p00m3);
    auto r3 = trace_path(sq, pl, w0, &eee, 1, nullptr, out);
    CHECK(!r3.ok() && r3.has_error(TraceError::unsupported_plane_triple));
    bump("a5_err_unsupported_triple");

    // ★ EE の退化線（同じ辺 2 枚ではなく、平行な辺平面 y=0 と y=1）＋ support 制限
    // ★ SPEC の字面どおり「同じ辺 2 枚」も見る（同一平面なので当然平行）
    PathSegment eesame = mkseg(a5_eref(0), a5_eref(0), a5_sref(36), a5_sref(37), p003, p00m3);
    auto r4 = trace_path(sq, pl, w0, &eesame, 1, nullptr, out);
    CHECK(!r4.ok() && r4.has_error(TraceError::degenerate_line));
    // ★ 別々の平行な辺平面（y=0 と y=1）でも同じ理由で落ちる
    PathSegment eedeg = mkseg(a5_eref(0), a5_eref(3), a5_sref(36), a5_sref(37), p003, p00m3);
    auto r5 = trace_path(sq, pl, w0, &eedeg, 1, nullptr, out);
    CHECK(!r5.ok() && r5.has_error(TraceError::degenerate_line));
    bump("a5_err_degenerate_line_ee");
  }

  // ---- E1（意図した理由で失敗する）------------------------------------------
  {
    // 退化線（SS）: 平行な 2 平面で線を定義
    PathSegment dl = mkseg(a5_sref(18), a5_sref(31), a5_sref(20), a5_sref(21), p300, p000);
    auto r = trace_path(s1, pl, w0, &dl, 1, nullptr, out);
    CHECK(!r.ok() && r.has_error(TraceError::degenerate_line));
    bump("a5_err_degenerate_line");

    PathSegment sg = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(21), p300, p000);
    TraceOut small = out; small.capacity = 0;
    auto r2 = trace_path(s1, pl, w0, &sg, 1, nullptr, small);
    CHECK(!r2.ok() && r2.has_error(TraceError::insufficient_capacity));
    bump("a5_err_capacity");

    Soup bad = s1; bad.dim = 0;
    auto r3 = trace_path(bad, pl, w0, &sg, 1, nullptr, out);
    CHECK(!r3.ok() && r3.has_error(TraceError::invalid_input));
    auto r4 = trace_path(s1, pl, w0, &sg, 0, nullptr, out);
    CHECK(!r4.ok() && r4.has_error(TraceError::invalid_input));
    bump("a5_err_invalid_input");

    // 巻き数の溢れ（★ 飽和しない。INT64_MIN を先に反転しない）
    SoupFace big[6];
    std::int64_t dw_big[1] = {INT64_MAX};
    for (int f = 0; f < 6; ++f) { big[f] = f1[f]; big[f].dw = dw_big; }
    Soup sbig; sbig.faces = big; sbig.count = 6; sbig.dim = 1;
    auto r5 = trace_path(sbig, pl, w1, &sg, 1, nullptr, out);
    CHECK(!r5.ok() && r5.has_error(TraceError::winding_overflow));
    std::int64_t dw_min[1] = {INT64_MIN};
    for (int f = 0; f < 6; ++f) big[f].dw = dw_min;
    PathSegment sr = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(21), p000, p300);
    auto r6 = trace_path(sbig, pl, w0, &sr, 1, nullptr, out);  // σ=-1 で INT64_MIN を反転
    CHECK(!r6.ok() && r6.has_error(TraceError::winding_overflow));
    bump("a5_err_winding_overflow");

    // ★ 下側の加算溢れ（w_ref = INT64_MIN、σ=+1、Δw=-1）
    std::int64_t dw_m1[1] = {-1};
    for (int f = 0; f < 6; ++f) big[f].dw = dw_m1;
    const std::int64_t wmin[1] = {INT64_MIN};
    auto r7 = trace_path(sbig, pl, wmin, &sg, 1, nullptr, out);
    CHECK(!r7.ok() && r7.has_error(TraceError::winding_overflow));
    // ★ 限界ちょうどは成功する（INT64_MAX-1 に +1）
    const std::int64_t wnear[1] = {INT64_MAX - 1};
    std::int64_t dw_p1[1] = {1};
    for (int f = 0; f < 6; ++f) big[f].dw = dw_p1;
    auto r8 = trace_path(sbig, pl, wnear, &sg, 1, nullptr, out);
    CHECK(r8.ok() && r8.value() == TraceStatus::traced);
    if (r8.ok() && r8.value() == TraceStatus::traced) CHECK(wout[0] == INT64_MAX);
    // ★ 表面集約側の溢れ
    std::int64_t dw_big2[1] = {INT64_MAX};
    SoupFace bigs[6];
    for (int f = 0; f < 6; ++f) { bigs[f] = f1[f]; bigs[f].dw = dw_big2; }
    Soup sbig2; sbig2.faces = bigs; sbig2.count = 6; sbig2.dim = 1;
    PathSegment sf2 = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(24), p300, p200);
    auto r9 = trace_path(sbig2, pl, w1, &sf2, 1, &tgt, out);
    CHECK(!r9.ok() && r9.has_error(TraceError::winding_overflow));
    bump("a5_err_winding_overflow_more");
    // ★ 溢れの固定入力は外部から与えた人工的な参照 WNV であり、
    //   大域 PWN の正解例ではなく【局所算術の検査】である。

    // ★ 表面終点だが、終点を含む入力面が 1 枚も無い（対象と soup の整合不成立）
    SoupFace only_side[1] = {f1[2]};  // y=+2 の面だけ。(2,0,0) はこの面上に無い
    Soup sside; sside.faces = only_side; sside.count = 1; sside.dim = 1;
    auto r10 = trace_path(sside, pl, w0, &sf2, 1, &tgt, out);
    CHECK(!r10.ok() && r10.has_error(TraceError::invalid_input));
    bump("a5_err_no_reached_face");
  }

  // ---- 同一次元の相殺（前後とも 0 でも traced）-------------------------------
  {
    SoupFace canc[12];
    std::int64_t dw1[1] = {1};
    for (int f = 0; f < 6; ++f) {
      canc[f] = f1[f]; canc[f].dw = dw1;
      canc[6 + f] = f1[f]; canc[6 + f].support_index = 12 + f;  // 支持だけ反転
      canc[6 + f].dw = dw1; canc[6 + f].id = 400 + f;
    }
    Soup sc; sc.faces = canc; sc.count = 12; sc.dim = 1;
    PathSegment sg = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(24), p300, p200);
    auto r = trace_path(sc, pl, w0, &sg, 1, &tgt, out);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == TraceStatus::traced);  // ★ 相殺で 0 でも到達面はある
    if (r.value() == TraceStatus::traced) CHECK(wf[0] == 0 && wb[0] == 0);
    bump("a5_cancel_same_dim");
  }

  // ---- 固定入力の幾何を GMP で別経路照合する --------------------------------
  {
    // F1 の横断点 (2,0,0) を自分で作り、有理座標・区間内・面内を GMP で確かめる
    auto c = intersect_support_bounds(sp[0], sp[18], sp[19]);
    CHECK(c.ok());
    if (c.ok() && a5_denom_ok(c.value())) {
      std::array<Q, 3> rc = rational_of(c.value());
      const std::int64_t want[3] = {2, 0, 0};
      for (int i = 0; i < 3; ++i) {
        Q e; Z z = oracle::z_from_i64(want[i]);
        mpq_set_z(e.v, z.v); mpq_canonicalize(e.v);
        CHECK(mpq_cmp(rc[(size_t)i].v, e.v) == 0);
      }
      CHECK(side_of(plane_ref_of(sp[20]), c.value()) <= 0);  // 区間内（x<=3）
      CHECK(side_of(plane_ref_of(sp[21]), c.value()) <= 0);  // 区間内（x>=0）
      CHECK(side_of(plane_ref_of(sp[22]), c.value()) <= 0);
      CHECK(side_of(plane_ref_of(sp[23]), c.value()) > 0);   // F1'' の区間外
      for (int i = 0; i < 4; ++i)                            // 面内（厳密内部）
        CHECK(side_of(plane_ref_of(sp[bidx[0][i]]), c.value()) < 0);
      CHECK(side_of(plane_ref_of(sp[0]), c.value()) == 0);   // 支持平面の上
      bump("a5_gmp_crossing_point");
    }
    // F5 の辺接触点 (0,2,0): 境界 y=+2 の上（残差 0）
    auto ce = intersect_support_bounds(sp[30], sp[26], sp[19]);
    CHECK(ce.ok());
    if (ce.ok()) {
      CHECK(side_of(plane_ref_of(sp[2]), ce.value()) == 0);
      bump("a5_gmp_edge_touch_point");
    }
    // M1 のクリップ点 (0,0,2): 対象 support ＋ 非平行な線平面 ＋ 境界 z=+2
    auto cc = intersect_support_bounds(sp[30], ep[0], sp[4]);
    CHECK(cc.ok());
    if (cc.ok() && a5_denom_ok(cc.value())) {
      std::array<Q, 3> rq = rational_of(cc.value());
      const std::int64_t wq[3] = {0, 0, 2};
      for (int i = 0; i < 3; ++i) {
        Q e; Z z = oracle::z_from_i64(wq[i]);
        mpq_set_z(e.v, z.v); mpq_canonicalize(e.v);
        CHECK(mpq_cmp(rq[(size_t)i].v, e.v) == 0);
      }
      bump("a5_gmp_clip_point");
    }

    // ★ 固定入力ごとの対応（横断点・区間内外・面内外）を 1 件ずつ照合する
    const std::int64_t c200[3] = {2, 0, 0}, c020[3] = {0, 2, 0}, c030[3] = {0, 3, 0};
    const std::int64_t c210[3] = {2, 1, 0}, c002[3] = {0, 0, 2};
    // F1: 区間 [0,3] の内側・面の厳密内部
    a5_gmp_case(sp[0], sp, ep, L_y0, L_z0, a5_sref(20), a5_sref(21), bidx[0], c200, 1, -1,
                "a5_gmp_f1");
    // F1'': 区間 [3,4] の外側
    a5_gmp_case(sp[0], sp, ep, L_y0, L_z0, a5_sref(22), a5_sref(23), bidx[0], c200, 0, -1,
                "a5_gmp_f1_outside");
    // F2: 表面終点の点そのもの（区間 [2,3] の内側）
    a5_gmp_case(sp[0], sp, ep, L_y0, L_z0, a5_sref(20), a5_sref(24), bidx[0], c200, 1, -1,
                "a5_gmp_f2");
    // F2': 逆向きの制限（区間 [0,2]）でも同じ点が区間内
    a5_gmp_case(sp[0], sp, ep, L_y0, L_z0, a5_sref(21), a5_sref(25), bidx[0], c200, 1, -1,
                "a5_gmp_f2_back");
    // F5: 境界の上（辺接触）
    a5_gmp_case(sp[30], sp, ep, a5_sref(26), L_z0, a5_sref(28), a5_sref(29), bidx[0], c020, 1, 0,
                "a5_gmp_f5");
    // F5': 面の外
    a5_gmp_case(sp[30], sp, ep, a5_sref(27), L_z0, a5_sref(28), a5_sref(29), bidx[0], c030, 1, 1,
                "a5_gmp_f5_outside");
    // F6: 線が支持平面と平行 → 一意な交点が無い
    a5_gmp_case(sp[30], sp, ep, a5_sref(28), L_z0, a5_sref(31), a5_sref(35), bidx[0], nullptr, 0,
                0, "a5_gmp_f6_parallel", &p1m10, &p110, 0);
    // F6'/F6'': 線が支持平面に含まれる → 同じく一意でない（状態で切り分ける）
    // F6'（共面離隔）: 区間 y∈[3,4] は |y|<=2 の四角形と離隔
    PolygonBounds fb0;
    fb0.kind = bk; fb0.index = bidx[0]; fb0.edges = ep; fb0.supports = sp; fb0.count = 4;
    a5_gmp_case(sp[30], sp, ep, a5_sref(30), L_z0, a5_sref(33), a5_sref(34), bidx[0], nullptr, 0,
                0, "a5_gmp_f6_coplanar", &p030, &p040, 1, &fb0, -1);
    // F6''（共面の正長重複）: 区間 y∈[-3,3] は四角形を跨ぐ
    a5_gmp_case(sp[30], sp, ep, a5_sref(30), L_z0, a5_sref(27), a5_sref(41), bidx[0], nullptr, 0,
                0, "a5_gmp_f6_overlap", &p0m30, &p030, 1, &fb0, 1);
    // M1（共面の正長重複）／M1'（共面離隔）: 線は辺平面 2 枚
    a5_gmp_case(sp[30], sp, ep, a5_eref(2), a5_eref(0), a5_sref(36), a5_sref(37), bidx[0], nullptr,
                0, 0, "a5_gmp_m1_overlap", &p003, &p00m3, 1, &fb0, 1);
    a5_gmp_case(sp[30], sp, ep, a5_eref(2), a5_eref(0), a5_sref(38), a5_sref(39), bidx[0], nullptr,
                0, 0, "a5_gmp_m1_apart", &p005, &p006, 1, &fb0, -1);
    // ★ 非軸平行の退化 3 枚組（x+y=3 の面に、その面内の線）。
    //   余因子の第 1 項と第 2 項が打ち消して零になるので、符号の取り違えを検出できる。
    a5_gmp_case(sp[40], sp, ep, a5_sref(40), L_z0, a5_sref(31), a5_sref(32), bidx[0], nullptr, 0,
                0, "a5_gmp_tilted_degenerate", &p300, &p030, 1);
    // ★ 余因子の【第 3 項】まで含む退化 3 枚組（x+y+z=3 の面と、その面内の線 x=3）。
    //   第 2 項と第 3 項が打ち消して零になるので、その 2 項の符号の取り違えを検出できる。
    a5_gmp_case(sp[46], sp, ep, a5_sref(46), a5_sref(20), a5_sref(31), a5_sref(32), bidx[0],
                nullptr, 0, 0, "a5_gmp_tilted_degenerate2", &p300, &p31m1, 1);
    // F7 の区間 2: (2,1,0) で横断（面の厳密内部）
    a5_gmp_case(sp[0], sp, ep, a5_sref(31), L_z0, a5_sref(20), a5_sref(21), bidx[0], c210, 1, -1,
                "a5_gmp_f7");
    // 混合型の非共面横断: z=+2 面を (0,0,2) で（線は EE）
    a5_gmp_case(sp[4], sp, ep, a5_eref(2), a5_eref(0), a5_sref(36), a5_sref(42), bidx[4], c002, 1,
                -1, "a5_gmp_mixed_cross");
  }

  // ---- 対象（表面終点）の個別対照 -------------------------------------------
  {
    // (a) 最終点が対象の支持平面の【上に無い】→ 失敗（invalid_input）
    PathSegment off = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(21), p300, p000);
    auto ra = trace_path(s1, pl, w0, &off, 1, &tgt, out);
    CHECK(!ra.ok() && ra.has_error(TraceError::invalid_input));
    bump("a5_target_off_support");

    // (b) 最終点が対象の【境界の上】→ ineligible
    //     (2,2,0) は面 x=2 の上で、かつ境界 y=+2 の上。
    //     ★ 他の面との共面で先に止まらないよう、soup は対象の面だけにする
    VertexSlot p220, p320;
    if (!a5_point(2, 2, 0, &p220) || !a5_point(3, 2, 0, &p320)) return;
    SoupFace only_tgt[1] = {f1[0]};
    Soup sonly; sonly.faces = only_tgt; sonly.count = 1; sonly.dim = 1;
    PathSegment onb = mkseg(a5_sref(26), L_z0, a5_sref(20), a5_sref(24), p320, p220);
    auto rb = trace_path(sonly, pl, w0, &onb, 1, &tgt, out);
    CHECK(rb.ok() && rb.value() == TraceStatus::ineligible);
    bump("a5_target_on_boundary");

    // (c) 最終点が対象の支持平面の上だが【多角形の外】→ ineligible
    VertexSlot p230, p330;
    if (!a5_point(2, 3, 0, &p230) || !a5_point(3, 3, 0, &p330)) return;
    PathSegment outp = mkseg(a5_sref(27), L_z0, a5_sref(20), a5_sref(24), p330, p230);
    auto rc = trace_path(sonly, pl, w0, &outp, 1, &tgt, out);
    CHECK(rc.ok() && rc.value() == TraceStatus::ineligible);
    bump("a5_target_outside_polygon");

    // (d) 最終区間が【別の面と共面】のまま表面終点へ向かう → ineligible
    //   ★ 判別できる配置にする: 重なりが区間の【内部】だけに来て、
    //     終点はその面の多角形の【厳密な外】にあるようにする。
    //     こうしないと、表面終点の飛ばしを共面判定より前に戻す変異でも
    //     D の集約側（σ_f == 0 や境界上）で同じ ineligible になり、対照にならない。
    //   区間 (0,0,6)→(0,0,2)（線 x=0 ∩ y=0）。対象は箱の z=+2 面、終点 (0,0,2) は厳密内部。
    //   共面の相手は x=0 上の四角形 |y|<=2, 3<=z<=5（終点 z=2 はその外）。
    VertexSlot p002;
    if (!a5_point(0, 0, 2, &p002)) return;
    static int cop_idx[4];
    cop_idx[0] = 2; cop_idx[1] = 43; cop_idx[2] = 3; cop_idx[3] = 44;  // y+, z<=5, y-, z>=3
    SoupFace cq;
    cq.bounds.kind = bk; cq.bounds.index = cop_idx;
    cq.bounds.edges = ep; cq.bounds.supports = sp; cq.bounds.count = 4;
    cq.support_index = 30;  // x=0、法線 +x
    cq.dw = dw_one; cq.id = 700;
    SurfaceTarget tz;
    tz.support_index = 4; tz.bounds = f1[4].bounds;  // 箱の z=+2 面
    SoupFace two[2] = {f1[4], cq};
    Soup stwo; stwo.faces = two; stwo.count = 2; stwo.dim = 1;
    PathSegment cop = mkseg(a5_sref(30), L_y0, a5_sref(38), a5_sref(45), p006, p002);
    auto rd = trace_path(stwo, pl, w0, &cop, 1, &tz, out);
    CHECK(rd.ok() && rd.value() == TraceStatus::ineligible);  // ★ 共面の重なりを見逃さない
    bump("a5_target_coplanar_last");
  }

  // ---- A4 の有効葉から借用ビューで対象を組む（接続試験）----------------------
  {
    BspNode nodes[16];
    BoundKind abk[64];
    int abi[64];
    VertexSlot awv[12];
    signed char aws[12];
    BspArena ar;
    ar.nodes = nodes; ar.node_capacity = 16;
    ar.bound_kind = abk; ar.bound_index = abi; ar.bound_capacity = 64;
    ar.work_vertices = awv; ar.work_signs = aws; ar.work_capacity = 12;
    ar.max_depth = 8;
    for (int i = 0; i < 5; ++i) ar.branch_counts[i] = 0;
    ar.node_count = 0; ar.bound_count = 0;

    PolygonBounds tb = f1[0].bounds;           // 箱1 の x=+2 面
    PolygonBounds ob = f12[6].bounds;          // 箱2 の同じ面（同位置）
    CutPlaneRef orefs[4], osup;
    for (int i = 0; i < 4; ++i) {
      orefs[i].kind = BoundKind::support;
      orefs[i].index = bidx[0][i];
      orefs[i].index_neg = 12 + bidx[0][i];    // 反転は 12..17 に置いてある
    }
    osup.kind = BoundKind::support; osup.index = 6; osup.index_neg = 12;
    auto ir = bsp_init(&ar, tb);
    CHECK(ir.ok()); if (!ir.ok()) return;
    auto ins = bsp_insert_other_auto(&ar, sp[0], pl, tb, ob, osup, orefs, 1, 2);  // ID 1 < 2
    CHECK(ins.ok()); if (!ins.ok()) return;
    CHECK(ins.value() == CutDim::area);
    CHECK(ar.nodes[0].left < 0);        // 分割は起きない（同じ面）
    CHECK(ar.nodes[0].valid);           // ★ ID が小さい側は有効なまま
    // ★ 借用ビューで対象を組む（detail_a4 に依存しない）
    SurfaceTarget leaf_tgt;
    leaf_tgt.support_index = 0;
    leaf_tgt.bounds.kind = ar.bound_kind + ar.nodes[0].bounds_begin;
    leaf_tgt.bounds.index = ar.bound_index + ar.nodes[0].bounds_begin;
    leaf_tgt.bounds.edges = ep; leaf_tgt.bounds.supports = sp;
    leaf_tgt.bounds.count = ar.nodes[0].bounds_count;
    PathSegment sg = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(24), p300, p200);
    auto r = trace_path(s2, pl, w0, &sg, 1, &leaf_tgt, out);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == TraceStatus::traced);
    if (r.value() == TraceStatus::traced) {
      CHECK(wf[0] == 0 && wf[1] == 0 && wb[0] == 1 && wb[1] == 1);  // ★ 両寄与が残る
    }
    bump("a5_a4_leaf_target");

    // 逆向き（ID が大きい側）は無効印が付く ＝ 出力候補から除く側
    BspNode nodes2[16];
    BoundKind abk2[64];
    int abi2[64];
    VertexSlot awv2[12];
    signed char aws2[12];
    BspArena ar2;  // ★ 記憶域を共有しない（順序に依存する作りにしない）
    ar2.nodes = nodes2; ar2.node_capacity = 16;
    ar2.bound_kind = abk2; ar2.bound_index = abi2; ar2.bound_capacity = 64;
    ar2.work_vertices = awv2; ar2.work_signs = aws2; ar2.work_capacity = 12;
    ar2.max_depth = 8;
    ar2.node_count = 0; ar2.bound_count = 0;
    for (int i = 0; i < 5; ++i) ar2.branch_counts[i] = 0;
    auto ir2 = bsp_init(&ar2, tb);
    CHECK(ir2.ok()); if (!ir2.ok()) return;
    auto ins2 = bsp_insert_other_auto(&ar2, sp[0], pl, tb, ob, osup, orefs, 2, 1);  // ID 2 > 1
    CHECK(ins2.ok()); if (!ins2.ok()) return;
    CHECK(!ar2.nodes[0].valid);  // ★ こちらは無効（出力候補から除く）
    bump("a5_a4_leaf_invalid_side");
  }

  // ---- F8 の表面終点版（奇置換でも前後 WNV は同じ）---------------------------
  {
    auto a = intersect_support_bounds(sp[20], sp[18], sp[19]);
    auto b = intersect_support_bounds(sp[20], sp[19], sp[18]);
    CHECK(a.ok() && b.ok());
    if (a.ok() && b.ok()) {
      // ★ 表面版の端点も同じく照合する（分母の非零を【先に】確かめて打ち切る）
      if (!a5_denom_ok(a.value()) || !a5_denom_ok(b.value())) return;
      for (int k = 0; k < 2; ++k) {
        std::array<Q, 3> g = rational_of(k == 0 ? a.value() : b.value());
        const std::int64_t w300[3] = {3, 0, 0};
        for (int i = 0; i < 3; ++i) {
          Q e; Z z = oracle::z_from_i64(w300[i]);
          mpq_set_z(e.v, z.v); mpq_canonicalize(e.v);
          CHECK(mpq_cmp(g[(size_t)i].v, e.v) == 0);
        }
      }
      VertexSlot va, vb;
      va.assign(a.value()); vb.assign(b.value());
      PathSegment sa = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(24), va, p200);
      PathSegment sb = mkseg(L_y0, L_z0, a5_sref(20), a5_sref(24), vb, p200);
      auto r1 = trace_path(s1, pl, w0, &sa, 1, &tgt, out);
      CHECK(r1.ok() && r1.value() == TraceStatus::traced);
      if (r1.ok() && r1.value() == TraceStatus::traced) CHECK(wf[0] == 0 && wb[0] == 1);
      auto r2 = trace_path(s1, pl, w0, &sb, 1, &tgt, out);
      CHECK(r2.ok() && r2.value() == TraceStatus::traced);
      if (r2.ok() && r2.value() == TraceStatus::traced) CHECK(wf[0] == 0 && wb[0] == 1);
      bump("a5_negation_invariant_surface");
    }
  }

  // ---- 混合型の【非共面】横断（meet_with_support の混合経路）------------------
  {
    // 線 EE: 辺 x=0 ∩ 辺 y=0（z 軸）。z=+2 の面を (0,0,2) で横断する
    // ★ 下端は z>=0（索引 42）で縛る。x=0 の平面は z 軸を縛らないので使えない
    PathSegment ee = mkseg(a5_eref(2), a5_eref(0), a5_sref(36), a5_sref(42), p003, p000);
    auto r = trace_path(s1, pl, w0, &ee, 1, nullptr, out);
    CHECK(r.ok()); if (!r.ok()) return;
    CHECK(r.value() == TraceStatus::traced);
    if (r.value() == TraceStatus::traced) CHECK(wout[0] == 1);
    bump("a5_mixed_cross_ee");

    // 線 SE: support y=0 ∩ 辺 x=0（同じ z 軸）
    PathSegment se = mkseg(L_y0, a5_eref(2), a5_sref(36), a5_sref(42), p003, p000);
    auto r2 = trace_path(s1, pl, w0, &se, 1, nullptr, out);
    CHECK(r2.ok()); if (!r2.ok()) return;
    CHECK(r2.value() == TraceStatus::traced);
    if (r2.value() == TraceStatus::traced) CHECK(wout[0] == 1);
    // 線 ES: 引数の順を入れ替えても同じ
    PathSegment es = mkseg(a5_eref(2), L_y0, a5_sref(36), a5_sref(42), p003, p000);
    auto r3 = trace_path(s1, pl, w0, &es, 1, nullptr, out);
    CHECK(r3.ok() && r3.value() == TraceStatus::traced);
    if (r3.ok() && r3.value() == TraceStatus::traced) CHECK(wout[0] == 1);
    bump("a5_mixed_cross_se");
  }
}

// ---- main ---------------------------------------------------------------------

// ---- A5 残件 R1〜R6 の固定試験（SPEC 版0.12・草案 版5）------------------------
//
// ★ 期待値はすべて静的導出（手計算）。実行していない。
// ★ 生成層は既定構築できない SupportPlane を「原型で充填構築した連続配列」へ書く。
//   試験でも std::vector を原型で resize して同じ形にする（動的確保は試験側の話）。

// 補助: 整数の軸平面を積む（内部非正の向きを sign で選ぶ）
static bool g_push_axis(std::vector<SupportPlane>* v, int axis, std::int64_t value, int sign) {
  return a5_push_axis(v, axis, value, sign);
}

// 補助: 箱の 6 面を積み、Box を組む（面の索引は store 上の位置）
static bool g_make_box(std::vector<SupportPlane>* v, std::int64_t lo, std::int64_t hi, Box* out) {
  for (int a = 0; a < 3; ++a) { out->lo[a] = lo; out->hi[a] = hi; }
  for (int a = 0; a < 3; ++a) {
    if (!g_push_axis(v, a, hi, 1)) return false;   // X <= hi
    out->face[2 * a] = static_cast<int>(v->size()) - 1;
    if (!g_push_axis(v, a, lo, -1)) return false;  // X >= lo
    out->face[2 * a + 1] = static_cast<int>(v->size()) - 1;
  }
  return true;
}

// ---- FP 異常対照（草案 §14.4）------------------------------------------------
//
// ★ 丸め方向・FTZ/DAZ を実際に変えてプローブが【落ちる】ことを確かめる。
//   状態の変更は子プロセスの中だけで行い、親へ持ち越さない（終了で閉じる）。
//   アーキテクチャ固有の手段は試験側にだけ置き、対応しない環境では skip を返す。
//   ★ コードの用意までが今回の範囲で、実行は別途の許可を要する。
// ★ 終了値は【2 つの検出器を別々に運ぶ】。プロセスは終了値を 1 つしか返せないので、
//   「プローブが異常を検出した」と「製品の入口が異常環境を拒んだ」をビットで分ける。
//   1 値にまとめると、新しい番人が既存の番人の複製になり、増やした意味が消える。
enum : int {
  kFpChildBase = 10,       // +1: プローブが検出 / +2: 入口が拒んだ（10..13）
  kFpChildProbeBit = 1,
  kFpChildEntryBit = 2,
  kFpChildSkipped = 20,    // この環境では状態を変えられない
  kFpChildBadArg = 21
};

// 異常な環境のまま【製品の入口】fp_environment_ok を呼び、拒まれることを確かめる。
// ★ GenerationDiagnostics も CandidateBudget も既定初期化子を持たない素の集成体で、
//   fp_environment_ok は零初期化しない（するのは classify_leaf などの入口の diag_reset）。
//   ここで diag_reset を呼ばないと、下の比較はすべて不定値との比較になる。
// ★ 限定: fp_environment_ok は補助関数であって公開入口ではない。ここで確かめられるのは
//   「環境確認が異常を検出し、診断に記録し、失敗を返す」ところまでで、
//   classify_leaf などの公開入口まで異常が伝播することは確かめていない。
static bool a5g_fp_entry_rejects(int slot) {
  ember::GenerationDiagnostics diag;
  ember::diag_reset(&diag);
  ember::CandidateBudget b;
  b.interior_candidates = 1;
  b.reference_candidates = 1;
  b.path_candidates = 1;
  b.attempts_per_vertex = 1;
  b.seed = 1u;
  b.offset_limit = 1;
  b.use_fp_heuristic = true;
  b.trap_assurance = ember::FpTrapAssurance::caller_guarantees_non_trapping;
  Fallible<bool, GenerationError> fe = ember::detail_a5g::fp_environment_ok(b, &diag);
  if (fe.ok()) return false;
  if (!fe.has_error(GenerationError::unsupported_fp_environment)) return false;
  if (diag.fp_env_checks != 1) return false;
  if (!diag.has_last_error) return false;
  if (diag.last_error != GenerationError::unsupported_fp_environment) return false;
  // ★ 走った回数の形まで見る。最初の失敗で即 return するので、slot までが 1、以降は 0。
  for (int i = 0; i < kFpProbeCount; ++i) {
    const std::uint64_t runs = (i <= slot) ? 1u : 0u;
    const std::uint64_t fails = (i == slot) ? 1u : 0u;
    if (diag.probe_runs[i] != runs) return false;
    if (diag.probe_failures[i] != fails) return false;
  }
  return true;
}

static int a5g_fp_child(const char* mode) {
  if (mode == nullptr) return kFpChildBadArg;
  if (std::strcmp(mode, "round") == 0) {
    // ★ fesetround は標準 API だが【成功の保証は無い】。失敗したら skip として返し、
    //   「丸め方向を変えられる環境である」ことを申請側の前提として明示する。
    if (std::fesetround(FE_UPWARD) != 0) return kFpChildSkipped;
    if (std::fegetround() != FE_UPWARD) return kFpChildSkipped;  // 実際に変わったかも見る
    const bool probe_detected = !ember::detail_a5g::probe_rounding();
    const bool entry_detected = a5g_fp_entry_rejects(static_cast<int>(FpProbe::rounding));
    return kFpChildBase + (probe_detected ? kFpChildProbeBit : 0) +
           (entry_detected ? kFpChildEntryBit : 0);
  }
#if EMBER_TEST_HAS_MXCSR
  if (std::strcmp(mode, "ftz") == 0) {
    _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);
    const bool probe_detected = !ember::detail_a5g::probe_no_ftz();
    const bool entry_detected = a5g_fp_entry_rejects(static_cast<int>(FpProbe::ftz));
    return kFpChildBase + (probe_detected ? kFpChildProbeBit : 0) +
           (entry_detected ? kFpChildEntryBit : 0);
  }
  if (std::strcmp(mode, "daz") == 0) {
    // ★ DAZ は【入力】の非正規数を 0 にする機構。probe_no_ftz の入力は 0x1p-1022（最小
    //   正規数）と 0x1p-52 でどちらも非正規数ではないので、DAZ では落ちない。
    //   よって入口では ftz → daz の順に走り、daz のスロットで落ちる。
    _MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON);
    const bool probe_detected = !ember::detail_a5g::probe_no_daz();
    const bool entry_detected = a5g_fp_entry_rejects(static_cast<int>(FpProbe::daz));
    return kFpChildBase + (probe_detected ? kFpChildProbeBit : 0) +
           (entry_detected ? kFpChildEntryBit : 0);
  }
#else
  if (std::strcmp(mode, "ftz") == 0 || std::strcmp(mode, "daz") == 0) return kFpChildSkipped;
#endif
  return kFpChildBadArg;
}

// 親側: 子を起こして「異常を検出した」ことを確かめる。skip は検証済みに数えない。
static void a5g_fp_anomaly_checks(const char* self) {
  const char* flags[3] = {"--a5g-fp-round-child", "--a5g-fp-ftz-child", "--a5g-fp-daz-child"};
  // ★ どの対照が検出できて、どれが skip になったかを【個別に】残す。
  const char* detect_names[3] = {"a5g_fp_anomaly_round", "a5g_fp_anomaly_ftz",
                                 "a5g_fp_anomaly_daz"};
  const char* skip_names[3] = {"a5g_fp_anomaly_round_skipped_note",
                               "a5g_fp_anomaly_ftz_skipped_note",
                               "a5g_fp_anomaly_daz_skipped_note"};
  // ★ N2: 「製品の入口が拒んだ」側を、プローブの側とは別の番人で数える。
  const char* entry_names[3] = {"a5g_fp_entry_round", "a5g_fp_entry_ftz", "a5g_fp_entry_daz"};
  int detected = 0, skipped = 0;
  for (int i = 0; i < 3; ++i) {
    ChildResult r = run_child(self, flags[i], 10.0);
    if (r.infra_error != nullptr) { CHECK(false); continue; }
    CHECK(r.reaped);
    if (!r.reaped) continue;
    CHECK(WIFEXITED(r.wait_status));
    if (!WIFEXITED(r.wait_status)) continue;
    const int code = WEXITSTATUS(r.wait_status);
    const bool is_skip = (code == kFpChildSkipped);
    const bool known = is_skip || (code >= kFpChildBase && code <= kFpChildBase +
                                                               kFpChildProbeBit + kFpChildEntryBit);
    CHECK(known);
    if (!known) continue;
    if (is_skip) { ++skipped; bump(skip_names[i]); continue; }
    const int bits = code - kFpChildBase;
    const bool probe_detected = (bits & kFpChildProbeBit) != 0;
    const bool entry_detected = (bits & kFpChildEntryBit) != 0;
    CHECK(probe_detected);  // プローブが異常を見逃した
    CHECK(entry_detected);  // 製品の入口が異常環境を拒まなかった
    if (probe_detected) { ++detected; bump(detect_names[i]); }
    if (entry_detected) bump(entry_names[i]);
  }
  // ★ 「skip した対照」を検証済みに数えない。検出できた本数だけを数える。
  if (detected > 0) bump("a5g_fp_anomaly_detected");
  // ★ skip は「検証済み」に数えない。required[] にも載せない（環境によっては 0 になる）。
  if (skipped > 0) bump("a5g_fp_anomaly_skipped_note");
}

// ---- A6: 最小 Boolean 統合の固定試験 ----------------------------------------
//
// ★ 範囲は SPEC 版0.13 / 作業案版6。整数三角形スープ 2 個・総面数 32 以下・単一セル。
//   空間分割・fast-path・並列化は無い。論文の性能特性は何も主張しない。

using A6Tri = ember::TriangleInput;

// 箱 1 個を 12 三角形にする。★ 巡回順は固定（V5-D）:
//   面の順は -x, +x, -y, +y, -z, +z。各面の辞書順最小の頂点を 0 として外向き反時計回り、
//   三角形は 0-1-2 と 0-2-3。これで対角線まで決まる。
static void a6_box(std::int64_t x0, std::int64_t y0, std::int64_t z0, std::int64_t x1,
                   std::int64_t y1, std::int64_t z1, std::vector<A6Tri>* out) {
  const std::int64_t q[6][4][3] = {
      {{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}},  // -x
      {{x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}},  // +x
      {{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}},  // -y
      {{x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}},  // +y
      {{x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}},  // -z
      {{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}},  // +z
  };
  for (int f = 0; f < 6; ++f) {
    const int idx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (int t = 0; t < 2; ++t) {
      A6Tri tri;
      for (int k = 0; k < 3; ++k)
        for (int c = 0; c < 3; ++c) tri.v[k][c] = q[f][idx[t][k]][c];
      out->push_back(tri);
    }
  }
}

// ---- 独立判定器（V5-B）--------------------------------------------------------
//
// ★ 期待領域は「正面積で重ならない矩形片」と「各片の期待外向き」で持つ。
//   出力は片ごとに GMP の有理数で照合する。面積の一致だけでは位置の一致を言えないので、
//   包含・面積一致・対ごとの交差面積 0・期待外向き・巡回順の符号を組にする。
struct A6Region {
  std::int64_t n[3];  // 期待する外向き法線（整数。比例のみ照合）
  std::int64_t d;     // 期待平面 n.x + d = 0（★ 平面への所属を厳密に見る）
  int plane_id;       // ★ R3 以後は使っていない（C3 は支持平面の係数で判定する）
  std::vector<std::array<std::int64_t, 3>> quad;  // 期待外向きに対して反時計回り
};

// 2 倍面積ベクトルと法線の内積（＝ 2 * 面積 * |n|）。符号も大きさも厳密。
static void a6_measure(const std::vector<std::array<Q, 3>>& p, const std::int64_t n[3], Q* out) {
  Q acc;
  mpq_set_ui(acc.v, 0, 1);
  const std::size_t m = p.size();
  for (std::size_t i = 0; i < m; ++i) {
    const std::array<Q, 3>& u = p[i];
    const std::array<Q, 3>& v = p[(i + 1) % m];
    // cross(u, v) . n
    for (int c = 0; c < 3; ++c) {
      const int c1 = (c + 1) % 3, c2 = (c + 2) % 3;
      Q t1, t2, d;
      mpq_mul(t1.v, u[static_cast<std::size_t>(c1)].v, v[static_cast<std::size_t>(c2)].v);
      mpq_mul(t2.v, u[static_cast<std::size_t>(c2)].v, v[static_cast<std::size_t>(c1)].v);
      mpq_sub(d.v, t1.v, t2.v);
      Q nc;
      mpq_set_si(nc.v, static_cast<long>(n[c]), 1);
      mpq_mul(d.v, d.v, nc.v);
      mpq_add(acc.v, acc.v, d.v);
    }
  }
  mpq_set(out->v, acc.v);
}

static std::vector<std::array<Q, 3>> a6_rational_quad(const A6Region& r) {
  std::vector<std::array<Q, 3>> out;
  for (std::size_t i = 0; i < r.quad.size(); ++i) {
    std::array<Q, 3> p;
    for (int c = 0; c < 3; ++c)
      mpq_set_si(p[static_cast<std::size_t>(c)].v,
                 static_cast<long>(r.quad[i][static_cast<std::size_t>(c)]), 1);
    out.push_back(p);
  }
  return out;
}

// 平面 n.x + d <= 0 の半空間で凸多角形を切る（Sutherland-Hodgman。厳密）
static std::vector<std::array<Q, 3>> a6_clip_half(const std::vector<std::array<Q, 3>>& poly,
                                                  const Q hn[3], const Q& hd) {
  std::vector<std::array<Q, 3>> out;
  const std::size_t m = poly.size();
  if (m == 0) return out;
  std::vector<Q> s(m);
  for (std::size_t i = 0; i < m; ++i) {
    Q acc;
    mpq_set(acc.v, hd.v);
    for (int c = 0; c < 3; ++c) {
      Q t;
      mpq_mul(t.v, hn[c].v, poly[i][static_cast<std::size_t>(c)].v);
      mpq_add(acc.v, acc.v, t.v);
    }
    mpq_set(s[i].v, acc.v);
  }
  for (std::size_t i = 0; i < m; ++i) {
    const std::size_t j = (i + 1) % m;
    const int si = mpq_sgn(s[i].v), sj = mpq_sgn(s[j].v);
    if (si <= 0) out.push_back(poly[i]);
    if ((si < 0 && sj > 0) || (si > 0 && sj < 0)) {
      Q den, t;
      mpq_sub(den.v, s[i].v, s[j].v);
      mpq_div(t.v, s[i].v, den.v);  // 交点 = p_i + t (p_j - p_i)
      std::array<Q, 3> x;
      for (int c = 0; c < 3; ++c) {
        Q diff;
        mpq_sub(diff.v, poly[j][static_cast<std::size_t>(c)].v,
                poly[i][static_cast<std::size_t>(c)].v);
        mpq_mul(diff.v, diff.v, t.v);
        mpq_add(x[static_cast<std::size_t>(c)].v, poly[i][static_cast<std::size_t>(c)].v, diff.v);
      }
      out.push_back(x);
    }
  }
  return out;
}

// 凸多角形 poly を、凸多角形 by（法線 n、反時計回り）で切る
static std::vector<std::array<Q, 3>> a6_clip_poly(const std::vector<std::array<Q, 3>>& poly,
                                                  const std::vector<std::array<Q, 3>>& by,
                                                  const std::int64_t n[3]) {
  std::vector<std::array<Q, 3>> cur = poly;
  const std::size_t m = by.size();
  for (std::size_t i = 0; i < m && !cur.empty(); ++i) {
    const std::array<Q, 3>& p0 = by[i];
    const std::array<Q, 3>& p1 = by[(i + 1) % m];
    Q e[3], hn[3];
    for (int c = 0; c < 3; ++c) mpq_sub(e[c].v, p1[static_cast<std::size_t>(c)].v,
                                        p0[static_cast<std::size_t>(c)].v);
    // 外向き半空間の法線 = e × n（内部が非正になる向き）
    for (int c = 0; c < 3; ++c) {
      const int c1 = (c + 1) % 3, c2 = (c + 2) % 3;
      Q n1, n2, t1, t2;
      mpq_set_si(n1.v, static_cast<long>(n[c2]), 1);
      mpq_set_si(n2.v, static_cast<long>(n[c1]), 1);
      mpq_mul(t1.v, e[c1].v, n1.v);
      mpq_mul(t2.v, e[c2].v, n2.v);
      mpq_sub(hn[c].v, t1.v, t2.v);
    }
    Q hd;
    mpq_set_ui(hd.v, 0, 1);
    for (int c = 0; c < 3; ++c) {
      Q t;
      mpq_mul(t.v, hn[c].v, p0[static_cast<std::size_t>(c)].v);
      mpq_sub(hd.v, hd.v, t.v);
    }
    cur = a6_clip_half(cur, hn, hd);
  }
  return cur;
}

// 境界 1 枚の PlaneRef（support / edge のどちらでも取れる）
static oracle::PlaneRef a6_bound_ref(const ember::PlanePools& pools, BoundKind k, int idx) {
  if (k == BoundKind::edge) return plane_ref_of(pools.edges[idx]);
  return plane_ref_of(pools.supports[idx]);
}

// 出力 1 枚の頂点を有理数で取り出す。
// ★ R2: 製品の列挙結果を写すだけにしない。各頂点を【独立消去法】で解き直し、
//   残差 0 と、全境界の半空間が非正であることを GMP で照合する。
static bool a6_poly_points(const ember::OutputSoup& out, int i, const ember::PlanePools& pools,
                           std::vector<VertexSlot>* work, std::vector<std::array<Q, 3>>* pts) {
  const ember::OutputPolygon& op = out.polys[i];
  PolygonBounds pb;
  pb.kind = &out.bound_kind[op.bounds_begin];
  pb.index = &out.bound_index[op.bounds_begin];
  pb.edges = pools.edges;
  pb.supports = pools.supports;
  pb.count = op.bounds_count;
  if (static_cast<int>(work->size()) < op.bounds_count) return false;
  const oracle::PlaneRef sref = plane_ref_of(pools.supports[op.support_index]);
  Fallible<int, VertexEnumError> r =
      enumerate_vertices(pools.supports[op.support_index], pb, work->data(),
                         static_cast<int>(work->size()));
  if (!r.ok()) return false;
  pts->clear();
  for (int k = 0; k < r.value(); ++k) {
    const HomogeneousPoint& h = (*work)[static_cast<std::size_t>(k)].point();
    // 1) 支持平面と隣り合う 2 境界への残差が厳密に 0
    Z x1 = oracle::to_mpz(h.x1()), x2 = oracle::to_mpz(h.x2()), x3 = oracle::to_mpz(h.x3()),
      x4 = oracle::to_mpz(h.x4());
    if (mpz_sgn(x4.v) == 0) return false;
    const int j = (k + 1 == r.value()) ? 0 : k + 1;
    const oracle::PlaneRef b1 = a6_bound_ref(pools, pb.kind[k], pb.index[k]);
    const oracle::PlaneRef b2 = a6_bound_ref(pools, pb.kind[j], pb.index[j]);
    const oracle::PlaneRef* rs[3] = {&sref, &b1, &b2};
    for (int t = 0; t < 3; ++t)
      if (mpz_sgn(oracle::residual(*rs[t], x1, x2, x3, x4).v) != 0) return false;
    // 2) 独立消去法で解き直し、一致すること
    std::optional<std::array<Q, 3>> sol = oracle::solve_intersection(sref, b1, b2);
    if (!sol.has_value()) return false;
    std::array<Q, 3> got = rational_of(h);
    for (int c = 0; c < 3; ++c)
      if (mpq_cmp(got[static_cast<std::size_t>(c)].v, (*sol)[static_cast<std::size_t>(c)].v) != 0)
        return false;
    // 3) ★ 全境界の半空間が非正（符号だけを反転した欠陥は、これでなければ捕まらない）
    for (int t = 0; t < pb.count; ++t) {
      const oracle::PlaneRef bt = a6_bound_ref(pools, pb.kind[t], pb.index[t]);
      if (oracle::classify_ref(got, bt) > 0) return false;
    }
    pts->push_back(got);
  }
  return pts->size() >= 3;
}

// 同一の幾何平面かどうか（★ 索引ではなく係数で見る。全体の符号は無視する）
static bool a6_same_plane(const oracle::PlaneRef& p, const oracle::PlaneRef& q) {
  // p の (a,b,c,d) と q の (a,b,c,d) が比例するか（零成分の対応も見る）
  const Z* pc[4] = {&p.a, &p.b, &p.c, &p.d};
  const Z* qc[4] = {&q.a, &q.b, &q.c, &q.d};
  int base = -1;
  for (int i = 0; i < 4 && base < 0; ++i)
    if (mpz_sgn(pc[i]->v) != 0 && mpz_sgn(qc[i]->v) != 0) base = i;
  if (base < 0) return false;
  for (int i = 0; i < 4; ++i) {
    Z l, rr;
    mpz_mul(l.v, pc[i]->v, qc[base]->v);
    mpz_mul(rr.v, qc[i]->v, pc[base]->v);
    if (mpz_cmp(l.v, rr.v) != 0) return false;
  }
  return true;
}

// 法線が期待外向きと【正の比例】か（係数値の一致は求めない）
static bool a6_normal_positive(const SupportPlane& s, const std::int64_t n[3]) {
  oracle::PlaneRef pr = plane_ref_of(s);
  const Z* comp[3] = {&pr.a, &pr.b, &pr.c};
  bool seen = false;
  int sign = 0;
  for (int c = 0; c < 3; ++c) {
    const long want = static_cast<long>(n[c]);
    const int got = mpz_sgn(comp[c]->v);
    if (want == 0) {
      if (got != 0) return false;
      continue;
    }
    if (got == 0) return false;
    const int sc = (got > 0 ? 1 : -1) * (want > 0 ? 1 : -1);
    if (!seen) { sign = sc; seen = true; }
    else if (sign != sc) return false;
    // 大きさの比が全成分で同じことは、交差面積 0 と面積一致で間接に押さえる
  }
  return seen && sign > 0;
}

// ★ 判定器（V5-B の 1〜5）。期待にない支持平面を拒否し、包含・面積一致・
//   対ごとの交差面積 0・期待外向き・巡回順の符号を組で見る。
static bool a6_judge(const ember::OutputSoup& out, const ember::PlanePools& pools,
                     const std::vector<A6Region>& regions, std::vector<VertexSlot>* work) {
  const std::size_t rn = regions.size();
  std::vector<Q> acc(rn);
  for (std::size_t i = 0; i < rn; ++i) mpq_set_ui(acc[i].v, 0, 1);
  std::vector<std::vector<std::array<Q, 3>>> polys;
  std::vector<int> assign;
  for (int i = 0; i < out.poly_count; ++i) {
    std::vector<std::array<Q, 3>> pts;
    if (!a6_poly_points(out, i, pools, work, &pts)) return false;
    if (pts.size() < 3) return false;
    // ★ R3: 1 つの矩形片への完全包含を求めない。同じ幾何平面にある【全ての片】との
    //   交差面積を合算し、出力自身の面積と一致すること（過不足なく覆われること）を見る。
    Q own;
    bool have_own = false;
    Q sum;
    mpq_set_ui(sum.v, 0, 1);
    int first_r = -1;
    for (std::size_t r = 0; r < rn; ++r) {
      if (!a6_normal_positive(pools.supports[out.polys[i].support_index], regions[r].n)) continue;
      // ★ 期待平面への所属を厳密に見る（切り取りだけでは平行な別平面を弾けない）
      bool on_plane = true;
      for (std::size_t k = 0; k < pts.size() && on_plane; ++k) {
        Q acc2;
        mpq_set_si(acc2.v, static_cast<long>(regions[r].d), 1);
        for (int c = 0; c < 3; ++c) {
          Q nc, t;
          mpq_set_si(nc.v, static_cast<long>(regions[r].n[c]), 1);
          mpq_mul(t.v, nc.v, pts[k][static_cast<std::size_t>(c)].v);
          mpq_add(acc2.v, acc2.v, t.v);
        }
        if (mpq_sgn(acc2.v) != 0) on_plane = false;
      }
      if (!on_plane) continue;
      if (!have_own) {
        a6_measure(pts, regions[r].n, &own);
        if (mpq_sgn(own.v) <= 0) return false;  // C5: 巡回順の符号は期待法線基準で正
        have_own = true;
      }
      if (first_r < 0) first_r = static_cast<int>(r);
      std::vector<std::array<Q, 3>> quad = a6_rational_quad(regions[r]);
      std::vector<std::array<Q, 3>> cl = a6_clip_poly(pts, quad, regions[r].n);
      if (cl.size() < 3) continue;
      Q m1;
      a6_measure(cl, regions[r].n, &m1);
      if (mpq_sgn(m1.v) <= 0) continue;
      mpq_add(sum.v, sum.v, m1.v);        // 片ごとの被覆を合算
      mpq_add(acc[r].v, acc[r].v, m1.v);  // 片ごとの累積（C2 用）
    }
    // C1: 期待領域の片たちで、出力が過不足なく覆われている
    if (!have_own || first_r < 0) return false;
    if (mpq_cmp(sum.v, own.v) != 0) return false;
    polys.push_back(pts);
    assign.push_back(first_r);
  }
  // C2: 期待領域の面積が過不足なく覆われている
  for (std::size_t r = 0; r < rn; ++r) {
    std::vector<std::array<Q, 3>> quad = a6_rational_quad(regions[r]);
    Q want;
    a6_measure(quad, regions[r].n, &want);
    if (mpq_cmp(acc[r].v, want.v) != 0) return false;
  }
  // C3: 同一の幾何平面にある出力の全対で交差面積 0（共有辺・頂点は許す）
  for (std::size_t i = 0; i + 1 < polys.size(); ++i) {
    for (std::size_t j = i + 1; j < polys.size(); ++j) {
      // ★ R3: 手付けの plane_id ではなく、支持平面の【係数】で同一幾何平面を判定する
      //   （法線が反対のものも同じ平面として対象に含める）
      const oracle::PlaneRef pi = plane_ref_of(pools.supports[out.polys[i].support_index]);
      const oracle::PlaneRef pj = plane_ref_of(pools.supports[out.polys[j].support_index]);
      if (!a6_same_plane(pi, pj)) continue;
      const A6Region& ri = regions[static_cast<std::size_t>(assign[i])];
      const A6Region& rj = regions[static_cast<std::size_t>(assign[j])];
      // ★ 切る側（j）の半空間は、j の巡回に合った法線で作る（反対法線の組があるため）
      std::vector<std::array<Q, 3>> cl = a6_clip_poly(polys[i], polys[j], rj.n);
      if (cl.size() >= 3) {
        Q m;
        a6_measure(cl, ri.n, &m);
        if (mpq_sgn(m.v) != 0) return false;
      }
    }
  }
  return true;
}

// 巻き方向を反転した箱（★ 内部の巻き数が -1 になる。負の WNV の対照）
static void a6_box_inward(std::int64_t x0, std::int64_t y0, std::int64_t z0, std::int64_t x1,
                          std::int64_t y1, std::int64_t z1, std::vector<A6Tri>* out) {
  std::vector<A6Tri> tmp;
  a6_box(x0, y0, z0, x1, y1, z1, &tmp);
  for (std::size_t i = 0; i < tmp.size(); ++i) {
    A6Tri t = tmp[i];
    for (int c = 0; c < 3; ++c) {
      const std::int64_t v = t.v[1][c];
      t.v[1][c] = t.v[2][c];
      t.v[2][c] = v;
    }
    out->push_back(t);
  }
}

// 箱の 6 面を期待領域にする（★ 期待外向きは箱の外向き）
static void a6_box_regions(std::int64_t x0, std::int64_t y0, std::int64_t z0, std::int64_t x1,
                           std::int64_t y1, std::int64_t z1, int plane_base, bool invert,
                           std::vector<A6Region>* out) {
  const std::int64_t n[6][3] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0},
                                {0, 1, 0},  {0, 0, -1}, {0, 0, 1}};
  const std::int64_t off[6] = {x0, -x1, y0, -y1, z0, -z1};
  const std::int64_t q[6][4][3] = {
      {{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}},
      {{x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}},
      {{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}},
      {{x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}},
      {{x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}},
      {{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}},
  };
  for (int f = 0; f < 6; ++f) {
    A6Region r;
    const std::int64_t sgn = invert ? -1 : 1;
    for (int c = 0; c < 3; ++c) r.n[c] = sgn * n[f][c];
    r.d = sgn * off[f];  // n.x + d = 0
    r.plane_id = plane_base + f;
    for (int k = 0; k < 4; ++k) {
      // ★ 反転する側は巡回順も反転する（期待外向きに対して反時計回りを保つ）
      const int kk = invert ? (3 - k) : k;
      std::array<std::int64_t, 3> v = {q[f][kk][0], q[f][kk][1], q[f][kk][2]};
      r.quad.push_back(v);
    }
    out->push_back(r);
  }
}

// ---- ★ 第 2 段 U2/U3: 【立方体の 1 面 = 四角形 1 枚】の soup を組み直す ------------
//
// ★ 前提: boolean_build に a6_box の三角形を A・B とも 12 枚ずつ渡してある
//   （面順 0:-x 1:+x 2:-y 3:+y 4:-z 5:+z、各面 2 三角形）。
//   面 k の三角形は 2k / 2k+1 なので、支持平面は 4k / 4k+2、その反転は 4k+1 / 4k+3。
//
// ★★ これで U2/U3 が外した前提を【成功経路】で通す:
//   - 境界が 4 本（3 本ではない）／入力時点から support 境界（edge ではない）
//   - 支持索引が局所添字の 2 倍ではない（4k / 24+4k を使う）
//   - 反転参照が index + 1 ではない（★ 兄弟三角形の反転 index + 3 を使う）
//   - 元面 ID が局所添字と別（A = 50+2k、B = 100+2k）
//
// ★★ 境界の巡回順は【支持法線に対して正】でなければならない
//   （`polygon.hpp` は頂点 i を meet(S, 境界 i, 境界 i+1) で作るので、
//     境界の並びがそのまま頂点の巡回順になる）。
//   ★ 同じ軸の 2 面は支持法線が逆向きなので、**負側の面（k が偶数）は並びを反転する**。
// ★ slot_face が非 nullptr なら、soup の枠 i に【面符号 slot_face[i]（= 6*s2 + k）】を置く。
//   ★ 相手を挿入する順は o の昇順なので、**どの面を先に入れるか**を変えられる。
static void a6_make_quad_soup(ember::BooleanWork* w, const ember::PlanePools& p,
                              int want_sup[12], int want_bnd[12][4], int want_neg[12][4],
                              const int* slot_face = nullptr) {
  static const int tbl[3][4] = {{2, 4, 3, 5}, {4, 0, 5, 1}, {0, 2, 1, 3}};
  const int base[2] = {0, 12};   // ★ A / B の三角形の先頭
  for (int i = 0; i < 12; ++i) {
    {
      const int code = (slot_face != nullptr) ? slot_face[i] : i;
      const int s2 = code / 6;
      const int k = code % 6;
      const int t0 = base[s2] + 2 * k;     // ★ この面の 1 枚目の三角形
      const int axis = k / 2;
      want_sup[i] = 2 * t0;   // ★ = 4k（B は +24）。★ 既定の並びでは i = 0 以外 2i と違う
      for (int j = 0; j < 4; ++j) {
        const int jj = ((k % 2) == 0) ? (3 - j) : j;   // ★ 負側の面は巡回順を反転
        const int nb = base[s2] + 2 * tbl[axis][jj];   // 隣接面の 1 枚目の三角形
        const int bpos = 4 * i + j;
        want_bnd[i][j] = 2 * nb;               // 境界（そのまま。負側に多角形）
        want_neg[i][j] = 2 * (nb + 1) + 1;     // ★ 兄弟三角形の反転 ＝ index + 3
        w->face_kind[bpos] = BoundKind::support;
        w->face_index[bpos] = 2 * nb;
        w->face_edge_ref[bpos].kind = BoundKind::support;
        w->face_edge_ref[bpos].index = 2 * nb;
        w->face_edge_ref[bpos].index_neg = want_neg[i][j];
      }
      w->face_bound_begin[i] = 4 * i;
      w->face_bounds[i].kind = &w->face_kind[4 * i];
      w->face_bounds[i].index = &w->face_index[4 * i];
      w->face_bounds[i].edges = p.edges;
      w->face_bounds[i].supports = p.supports;
      w->face_bounds[i].count = 4;
      w->soup_faces[i].bounds = w->face_bounds[i];
      w->soup_faces[i].support_index = want_sup[i];
      w->soup_faces[i].dw = &w->face_dw[2 * t0];   // ★ A なら {1,0}、B なら {0,1}
      w->soup_faces[i].id = (s2 == 0) ? (50 + 2LL * k) : (100 + 2LL * k);
    }
  }
  w->face_bound_begin[12] = 48;   // ★ 番兵
}

// ★ 失敗の種別と段を、既存の BooleanError / BooleanFailure だけで印字する。
//   ★ 「幅が足りない」と断定しないための材料である（原因の特定にはならない）。
static void a6_print_failure(const char* tag, const Fallible<int, ember::BooleanError>& r,
                             const ember::BooleanFailure& f) {
  const char* kind = "ok";
  if (!r.ok()) {
    if (r.has_error(ember::BooleanError::invalid_input)) kind = "invalid_input";
    else if (r.has_error(ember::BooleanError::insufficient_capacity)) kind = "insufficient_capacity";
    else if (r.has_error(ember::BooleanError::arrangement_failed)) kind = "arrangement_failed";
    else if (r.has_error(ember::BooleanError::classification_failed)) kind = "classification_failed";
    else if (r.has_error(ember::BooleanError::exhausted_leaf)) kind = "exhausted_leaf";
    else if (r.has_error(ember::BooleanError::scan_mismatch)) kind = "scan_mismatch";
    else kind = "unknown";
  }
  std::printf("  [%s] err=%s stage=%d bsp=%s(%d) gen=%s(%d)\n", tag, kind,
              f.has_stage ? static_cast<int>(f.stage) : -1,
              f.has_bsp ? "y" : "n", f.has_bsp ? static_cast<int>(f.bsp) : -1,
              f.has_gen ? "y" : "n", f.has_gen ? static_cast<int>(f.gen) : -1);
}

// 呼出側所有の記憶域一式（★ 動的確保は試験側の器のみ。製品は確保しない）
struct A6Env {
  std::vector<SupportPlane> sup;
  std::vector<EdgePlane> edg;
  std::vector<BoundKind> fk, lk, bk;
  std::vector<int> fi, li, bi;
  std::vector<int> fbb;  // ★ 第 2 段 U2: 面ごとの境界の前置和（F + 1 要素）
  std::vector<CutPlaneRef> fer;
  std::vector<PolygonBounds> fb;
  std::vector<SoupFace> sf;
  std::vector<std::int64_t> fdw, wbuf;
  std::vector<BspNode> nodes;
  std::vector<VertexSlot> wv, pts, verts, jwork;
  std::vector<signed char> wsgn;
  std::vector<PathSegment> segs;
  std::vector<ember::OutputPolygon> opolys;
  std::vector<BoundKind> obk;
  std::vector<int> obi;
};

static void a6_setup(A6Env* e, const SupportPlane& sproto, const EdgePlane& eproto) {
  const int m = 3 * (kBoolMaxFaces - 1);          // 93
  const int leaves = 1 + m * (m + 1) / 2;          // 4372
  e->sup.assign(2 * kBoolMaxFaces + 6 + 200, sproto);
  e->edg.assign(6 * kBoolMaxFaces, eproto);
  e->fk.assign(3 * kBoolMaxFaces, BoundKind::support);
  e->fi.assign(3 * kBoolMaxFaces, 0);
  e->fer.assign(3 * kBoolMaxFaces, detail_a5g::support_ref(0));
  // ★ 第 2 段 U2: 前置和は F + 1 要素。旧配置（面あたり 3 本）で初期化しておく。
  e->fbb.assign(kBoolMaxFaces + 1, 0);
  for (int i = 0; i <= kBoolMaxFaces; ++i) e->fbb[static_cast<std::size_t>(i)] = 3 * i;
  e->fb.assign(kBoolMaxFaces, PolygonBounds());
  e->sf.assign(kBoolMaxFaces, SoupFace());
  e->fdw.assign(2 * kBoolMaxFaces, 0);
  e->lk.assign(3 + m, BoundKind::support);
  e->li.assign(3 + m, 0);
  e->nodes.assign(1 + 2 * (leaves - 1), BspNode());
  e->bk.assign(3 + (leaves - 1) * (m + 7), BoundKind::support);
  e->bi.assign(e->bk.size(), 0);
  e->wv.assign(3 + m, VertexSlot());
  e->wsgn.assign(3 + m, 0);
  e->pts.assign(16, VertexSlot());
  e->verts.assign(3 + m, VertexSlot());
  e->segs.assign(3, PathSegment());
  e->wbuf.assign(3 * kBoolDim, 0);
  e->jwork.assign(3 + m, VertexSlot());
  e->opolys.assign(4096, ember::OutputPolygon());
  e->obk.assign(65536, BoundKind::support);
  e->obi.assign(65536, 0);
}

static void a6_bind(A6Env* e, ember::PlanePools* pools, ember::BooleanWork* w,
                    ember::OutputSoup* out) {
  pools->supports = e->sup.data();
  pools->support_capacity = static_cast<int>(e->sup.size());
  pools->support_count = 0;
  pools->edges = e->edg.data();
  pools->edge_capacity = static_cast<int>(e->edg.size());
  pools->edge_count = 0;
  w->arena.nodes = e->nodes.data();
  w->arena.node_capacity = static_cast<int>(e->nodes.size());
  w->arena.node_count = 0;
  w->arena.bound_kind = e->bk.data();
  w->arena.bound_index = e->bi.data();
  w->arena.bound_capacity = static_cast<int>(e->bk.size());
  w->arena.bound_count = 0;
  w->arena.work_vertices = e->wv.data();
  w->arena.work_signs = e->wsgn.data();
  w->arena.work_capacity = static_cast<int>(e->wv.size());
  w->arena.max_depth = 3 * (kBoolMaxFaces - 1);  // ★ 論理上限。実スタックの安全性は未検証
  for (int i = 0; i < 5; ++i) w->arena.branch_counts[i] = 0;
  w->ws.points = e->pts.data();
  w->ws.point_capacity = static_cast<int>(e->pts.size());
  w->ws.vertices = e->verts.data();
  w->ws.vertex_capacity = static_cast<int>(e->verts.size());
  w->ws.segs = e->segs.data();
  w->ws.seg_capacity = static_cast<int>(e->segs.size());
  w->ws.w = e->wbuf.data();
  w->ws.w_capacity = static_cast<int>(e->wbuf.size());
  w->face_kind = e->fk.data();
  w->face_index = e->fi.data();
  w->face_edge_ref = e->fer.data();
  w->face_bound_begin = e->fbb.data();                         // ★ 第 2 段 U2
  w->bound_capacity = static_cast<int>(e->fk.size());          // ★ 第 2 段 U2
  w->face_bounds = e->fb.data();
  w->soup_faces = e->sf.data();
  w->face_dw = e->fdw.data();
  w->face_capacity = kBoolMaxFaces;
  w->leaf_kind = e->lk.data();
  w->leaf_index = e->li.data();
  w->leaf_capacity = static_cast<int>(e->lk.size());
  out->polys = e->opolys.data();
  out->poly_capacity = static_cast<int>(e->opolys.size());
  out->poly_count = 0;
  out->bound_kind = e->obk.data();
  out->bound_index = e->obi.data();
  out->bound_capacity = static_cast<int>(e->obk.size());
  out->bound_count = 0;
}

static CandidateBudget a6_budget() {  // ★ V5-C の採用値。全フィールド明示
  CandidateBudget b;
  b.interior_candidates = 64;
  b.reference_candidates = 1;  // ★ 使わなくても 1 以上が必須（budget_sane）
  b.path_candidates = 64;
  b.attempts_per_vertex = 2;
  b.seed = 12345u;
  b.offset_limit = 8;
  b.use_fp_heuristic = false;                              // ★ 最初の統合試験は FP 無効
  b.trap_assurance = FpTrapAssurance::not_assured;         // ★ FP 無効なら保証は不要
  return b;
}

// 二走査で 1 件回す。★ 第 1 走査は数えるだけ、第 2 走査で書き、件数一致で公開。
// ★ R1: 公開手順は API 側にある。
//   計数 → 呼出側が【数えた分だけ】確保 → 充填と最終化（件数照合と公開）。
static bool a6_run(A6Env* e, const ember::MeshInput& A, const ember::MeshInput& B,
                   ember::BoolOp op, ember::PlanePools* pools, ember::OutputSoup* out,
                   ember::BooleanDiagnostics* d2, int* out_count1) {
  ember::BooleanWork w;
  ember::BooleanDiagnostics d1;
  ember::BooleanFailure f1, f2;
  ember::boolean_diag_reset(&d1);
  ember::boolean_diag_reset(d2);
  ember::boolean_failure_reset(&f1);
  ember::boolean_failure_reset(&f2);
  a6_bind(e, pools, &w, out);
  const CandidateBudget b = a6_budget();
  Fallible<ember::BooleanCounts, ember::BooleanError> c =
      ember::boolean_count(A, B, op, b, pools, &w, &d1, &f1);
  if (!c.ok()) return false;
  *out_count1 = c.value().poly_count;
  // ★ 計数した分を確保し直す（固定の大きな枠で済ませない）。
  //   ★ 器の論理サイズは【計数値 + 1】、製品へ渡す容量は【計数値そのもの】である。
  //   +1 は、空出力でも data() が有効なポインタを返すようにするため。
  //   ★ 型変換と加算の安全性を先に確かめる。上界は【導出値】である：
  //     ★ 「他の 1 面あたり切断は最大 3 枚」は a6_bind の arena.max_depth = 3(F-1) および
  //       a6_setup の leaf 器 3 + m と同じ根拠（1 面の境界が辺 3 枚だから）。
  //     m = 3(F-1) = 93、葉 <= 1 + m(m+1)/2 = 4372、面は最大 F = 32 枚、
  //     葉あたりの境界 <= 3 + m = 96。よって
  //       多角形 <= 32 * 4372 = 139904、境界 <= 139904 * 96 = 13430784。
  //   これを超える値が返ったら、製品か導出のどちらかが壊れている。
  const int m_ub = 3 * (kBoolMaxFaces - 1);
  const int leaves_ub = 1 + m_ub * (m_ub + 1) / 2;
  const long long poly_ub = static_cast<long long>(kBoolMaxFaces) * leaves_ub;
  const long long bound_ub = poly_ub * (3 + m_ub);
  const int pc = c.value().poly_count;
  const int bc = c.value().bound_count;
  if (pc < 0 || bc < 0 || pc > poly_ub || bc > bound_ub) {
    // ★ 確保失敗と同じ形で返す（器はまだ有効だが、両件数 0・充填なしをそろえる）
    out->poly_count = 0;
    out->bound_count = 0;
    return false;
  }
  try {
    e->opolys.assign(static_cast<std::size_t>(pc) + 1, ember::OutputPolygon());
    e->obk.assign(static_cast<std::size_t>(bc) + 1, BoundKind::support);
    // ★ 書かれなかったスロットが素通りしないよう、無効な索引で埋める
    e->obi.assign(static_cast<std::size_t>(bc) + 1, -1);
  } catch (const std::length_error&) {
    // ★ 要求サイズが器の最大長を超えた場合（bad_alloc とは別の型で飛ぶ）
    out->polys = nullptr;
    out->bound_kind = nullptr;
    out->bound_index = nullptr;
    out->poly_capacity = 0;
    out->bound_capacity = 0;
    out->poly_count = 0;
    out->bound_count = 0;
    return false;
  } catch (const std::bad_alloc&) {
    // ★ 確保に失敗したら、充填を実施せずに失敗へ返す。
    //   両件数 0 に加えて容量も 0 にして、無効になった器へ誰も書けないようにする。
    out->polys = nullptr;
    out->bound_kind = nullptr;
    out->bound_index = nullptr;
    out->poly_capacity = 0;
    out->bound_capacity = 0;
    out->poly_count = 0;
    out->bound_count = 0;
    return false;
  }
  a6_bind(e, pools, &w, out);  // ★ 規定初期状態へ戻してから第 2 走査
  out->poly_capacity = c.value().poly_count;
  out->bound_capacity = c.value().bound_count;
  Fallible<ember::BooleanCounts, ember::BooleanError> r =
      ember::boolean_publish(A, B, op, b, c.value(), pools, &w, out, d2, &f2);
  return r.ok();
}

// 1 件を回して判定器へ通す
static bool a6_case(A6Env* e, const std::vector<A6Tri>& ta, const std::vector<A6Tri>& tb,
                    ember::BoolOp op, const std::vector<A6Region>& regions, int expect_polys,
                    ember::BooleanDiagnostics* diag) {
  ember::MeshInput A, B;
  A.tris = ta.empty() ? nullptr : ta.data();
  A.count = static_cast<int>(ta.size());
  B.tris = tb.empty() ? nullptr : tb.data();
  B.count = static_cast<int>(tb.size());
  ember::PlanePools pools;
  ember::OutputSoup out;
  int c1 = -1;
  if (!a6_run(e, A, B, op, &pools, &out, diag, &c1)) return false;
  if (expect_polys >= 0 && out.poly_count != expect_polys) return false;
  // ★ I4': 出力の境界が入力由来の平面だけで構成されている
  //   （A5 が補助領域へ積む平面は prefix 以降なので、前置の内に収まることで漏れを弾く）
  for (int i = 0; i < out.bound_count; ++i) {
    if (out.bound_kind[i] == BoundKind::support) {
      if (out.bound_index[i] < 0 || out.bound_index[i] >= pools.support_count) return false;
    } else {
      if (out.bound_index[i] < 0 || out.bound_index[i] >= pools.edge_count) return false;
    }
  }
  for (int i = 0; i < out.poly_count; ++i)
    if (out.polys[i].support_index < 0 || out.polys[i].support_index >= pools.support_count)
      return false;
  if (out.poly_count == 0) return regions.empty();
  return a6_judge(out, pools, regions, &e->jwork);
}

static void a6_boolean() {
  // 原型（★ 既定構築できない型の器を埋めるため）
  std::vector<SupportPlane> protos;
  bool okp = g_push_axis(&protos, 0, 0, 1);
  const P3 pa = {0, 0, 0}, pb = {8, 0, 0}, pc = {0, 8, 0};
  auto tpr = triangle_planes_from_points(qp(pa), qp(pb), qp(pc));
  CHECK(okp && tpr.ok());
  if (!okp || !tpr.ok()) return;
  A6Env env;
  a6_setup(&env, protos[0], tpr.value().edge(0));

  // ---- 空入力（F = 0 なら三演算とも成功の空出力）------------------------------
  {
    std::vector<A6Tri> ea, eb;
    std::vector<A6Region> none;
    ember::BooleanDiagnostics d;
    const ember::BoolOp ops[3] = {ember::BoolOp::unite, ember::BoolOp::intersect,
                                  ember::BoolOp::subtract};
    int ok = 0;
    for (int i = 0; i < 3; ++i)
      if (a6_case(&env, ea, eb, ops[i], none, 0, &d)) ++ok;
    CHECK(ok == 3);
    if (ok == 3) bump("a6_empty_input");
  }

  // ---- B1: 互いに素な 2 立方体 -------------------------------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(4, 4, 4, 6, 6, 6, &B);
    std::vector<A6Region> ru;
    a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &ru);
    a6_box_regions(4, 4, 4, 6, 6, 6, 6, false, &ru);
    ember::BooleanDiagnostics d;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, ru, 24, &d);
    CHECK(u);
    if (u) bump("a6_disjoint_union");
    CHECK(d.leaf_splits == 0);  // ★ 切断は 1 度も起きない
    // ★ F4: 同一メッシュ内にも一点接触はある（a6_box の三角形 0 と 4 は原点だけを共有する）。
    //   互いに素な 2 箱なら【異メッシュの接触は 0】で、【総数は正】になる。
    //   この組合せが「同一メッシュを除いている」ことの対照である。
    CHECK(d.contact_point > 0);
    CHECK(d.contact_point_cross == 0);
    if (u && d.leaf_splits == 0 && d.contact_point > 0 && d.contact_point_cross == 0)
      bump("a6_no_split_when_disjoint");

    std::vector<A6Region> none;
    ember::BooleanDiagnostics di;
    const bool it = a6_case(&env, A, B, ember::BoolOp::intersect, none, 0, &di);
    CHECK(it);
    if (it) bump("a6_empty_intersection");

    std::vector<A6Region> rs;
    a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &rs);
    ember::BooleanDiagnostics ds;
    const bool sb = a6_case(&env, A, B, ember::BoolOp::subtract, rs, 12, &ds);
    CHECK(sb);
    if (sb) bump("a6_difference_only_a");
  }

  // ---- B2: 面で接する（界面は (in,in) で除外される）---------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(2, 0, 0, 4, 2, 2, &B);
    std::vector<A6Region> r;
    a6_box_regions(0, 0, 0, 4, 2, 2, 0, false, &r);
    ember::BooleanDiagnostics d;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, r, -1, &d);
    CHECK(u);
    CHECK(d.dropped >= 2);  // 界面の 2 枚以上が捨てられている
    if (u && d.dropped >= 2) bump("a6_face_contact_dropped");
    CHECK(d.coplanar_area >= 1);
    if (d.coplanar_area >= 1) bump("a6_coplanar_area");
  }

  // ---- B3: 頂点で接する（C2 一点接触）-----------------------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(2, 2, 2, 4, 4, 4, &B);
    std::vector<A6Region> r;
    a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &r);
    a6_box_regions(2, 2, 2, 4, 4, 4, 6, false, &r);
    ember::BooleanDiagnostics d;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, r, 24, &d);
    CHECK(u);
    if (u) bump("a6_vertex_contact");
    // ★ R6: 総数には同一メッシュ内の接触も入るので、A/B 間だけを数えた値を見る
    CHECK(d.contact_point_cross >= 1);
    if (d.contact_point_cross >= 1) bump("a6_contact_point");
  }

  // ---- B4: 辺で接する -----------------------------------------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(2, 2, 0, 4, 4, 2, &B);
    std::vector<A6Region> r;
    a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &r);
    a6_box_regions(2, 2, 0, 4, 4, 2, 6, false, &r);
    ember::BooleanDiagnostics d;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, r, 24, &d);
    CHECK(u);
    if (u) bump("a6_edge_contact");
  }

  // ---- B5: 半分重なる（★ 本体。分割・向き反転を通す）--------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 4, 4, 4, &A);
    a6_box(2, 0, 0, 6, 4, 4, &B);

    std::vector<A6Region> ru;
    a6_box_regions(0, 0, 0, 6, 4, 4, 0, false, &ru);
    ember::BooleanDiagnostics du;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, ru, -1, &du);
    CHECK(u);
    CHECK(du.leaf_splits >= 1);  // ★ 切断が実際に起きている
    if (u && du.leaf_splits >= 1) bump("a6_half_overlap_union");

    std::vector<A6Region> ri;
    a6_box_regions(2, 0, 0, 4, 4, 4, 0, false, &ri);
    ember::BooleanDiagnostics di;
    const bool it = a6_case(&env, A, B, ember::BoolOp::intersect, ri, -1, &di);
    CHECK(it);
    if (it) bump("a6_half_overlap_intersect");

    std::vector<A6Region> rs;
    a6_box_regions(0, 0, 0, 2, 4, 4, 0, false, &rs);
    ember::BooleanDiagnostics ds;
    const bool sb = a6_case(&env, A, B, ember::BoolOp::subtract, rs, -1, &ds);
    CHECK(sb);
    CHECK(ds.flipped >= 1);  // ★ x=2 の面は +x 向きへ反転して出る
    if (sb && ds.flipped >= 1) bump("a6_orientation_flipped");
  }

  // ---- B6a: A ⊂ B ---------------------------------------------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(1, 1, 1, 2, 2, 2, &A);
    a6_box(0, 0, 0, 4, 4, 4, &B);
    std::vector<A6Region> ru, ri, none;
    a6_box_regions(0, 0, 0, 4, 4, 4, 0, false, &ru);
    a6_box_regions(1, 1, 1, 2, 2, 2, 0, false, &ri);
    ember::BooleanDiagnostics d;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, ru, 12, &d);
    const bool it = a6_case(&env, A, B, ember::BoolOp::intersect, ri, 12, &d);
    const bool sb = a6_case(&env, A, B, ember::BoolOp::subtract, none, 0, &d);
    CHECK(u && it && sb);
    if (u && it && sb) bump("a6_contained_a_in_b");
  }

  // ---- B6b: B ⊂ A（★ 差は空ではなく中空の殻）----------------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 4, 4, 4, &A);
    a6_box(1, 1, 1, 2, 2, 2, &B);
    std::vector<A6Region> ru, ri, rs;
    a6_box_regions(0, 0, 0, 4, 4, 4, 0, false, &ru);
    a6_box_regions(1, 1, 1, 2, 2, 2, 0, false, &ri);
    a6_box_regions(0, 0, 0, 4, 4, 4, 0, false, &rs);
    a6_box_regions(1, 1, 1, 2, 2, 2, 6, true, &rs);  // ★ 内側は反転した向きで残る
    ember::BooleanDiagnostics du, di, ds;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, ru, 12, &du);
    const bool it = a6_case(&env, A, B, ember::BoolOp::intersect, ri, 12, &di);
    const bool sb = a6_case(&env, A, B, ember::BoolOp::subtract, rs, 24, &ds);
    CHECK(u && it && sb);
    CHECK(ds.flipped == 12);  // 内側の 12 枚が反転して出る
    // ★ 内側の 12 枚は切られていないので、分割葉の反転は 0 でなければならない
    //   （flipped_split が「反転した葉」を全部数えていたら、ここで落ちる）
    CHECK(ds.flipped_split == 0);
    if (u && it && sb && ds.flipped == 12 && ds.flipped_split == 0)
      bump("a6_contained_b_in_a_shell");
  }

  // ---- B7: 葉の (wF, wB) を直値で確かめる（V5-D の指定）------------------------
  //
  // B5 の A の左面の三角形 ((0,0,0), (0,0,4), (0,4,4))。期待 (wF,wB) = ((0,0), (1,0))。
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 4, 4, 4, &A);
    a6_box(2, 0, 0, 6, 4, 4, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanWork w;
    a6_bind(&env, &pools, &w, &out);
    Box box;
    DefinedPoint ref;
    Fallible<int, ember::BooleanError> built = ember::boolean_build(MA, MB, &pools, &w, &box, &ref);
    CHECK(built.ok());
    if (built.ok()) {
      // 面 0 は A の -x 面の 1 枚目 ((0,0,0),(0,0,4),(0,4,4))
      w.ws.store.planes = pools.supports;
      w.ws.store.prefix_count = pools.support_count;
      w.ws.store.used = pools.support_count;
      w.ws.store.capacity = pools.support_capacity;
      PlaneArrays pl;
      pl.edges = pools.edges;
      pl.supports = pools.supports;
      Soup soup;
      soup.faces = w.soup_faces;
      soup.count = built.value();
      soup.dim = kBoolDim;
      std::int64_t wref[kBoolDim] = {0, 0};
      LocalContext ctx;
      ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
      ctx.w_ref = wref; ctx.dim = kBoolDim;
      LeafOutcome o;
      GenerationDiagnostics gd;
      std::int64_t wf[kBoolDim] = {9, 9}, wb[kBoolDim] = {9, 9};
      Fallible<Completion, GenerationError> r =
          classify_leaf(ctx, a6_budget(), 0, w.face_bounds[0], true, &w.ws, &o, wf, wb, nullptr,
                        nullptr, &gd);
      CHECK(r.ok());
      const bool pub = r.ok() && r.value() == Completion::classified && o.published;
      CHECK(pub);  // ★ published を見てから WNV を読む
      if (pub) {
        CHECK(wf[0] == 0 && wf[1] == 0);
        CHECK(wb[0] == 1 && wb[1] == 0);
        if (wf[0] == 0 && wf[1] == 0 && wb[0] == 1 && wb[1] == 0) bump("a6_leaf_wnv_expected");
      }
    }
  }

  // ---- I1 / I5': A と A の複製（冪等・どの ID が生き残ったか）---------------------
  //
  // ★ A ∪ A = A は【重複解消の唯一の検出器】である（面で接する対照では、解消しなくても
  //   選別で消えるので検出にならない）。
  // ★ 生き残った面の ID を直接見る（ID 順を逆にするだけでは最小・最大の取り違えを検出できない）。
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(0, 0, 0, 2, 2, 2, &B);
    std::vector<A6Region> r, none;
    a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &r);
    ember::BooleanDiagnostics du, di, ds;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, r, 12, &du);
    const bool it = a6_case(&env, A, B, ember::BoolOp::intersect, r, 12, &di);
    const bool sb = a6_case(&env, A, B, ember::BoolOp::subtract, none, 0, &ds);
    CHECK(u && it && sb);
    if (u && it && sb) bump("a6_idempotent");
    CHECK(du.invalid_excluded >= 12);  // ★ 重複した 12 枚が無効葉として除外されている
    if (du.invalid_excluded >= 12) bump("a6_invalid_excluded");
    CHECK(du.published >= 12);
    if (du.published >= 12) bump("a6_published");
    // ★ 生き残ったのは【小さい ID の側】（A の面 0..11、支持索引 0..23）
    {
      ember::MeshInput MA, MB;
      MA.tris = A.data(); MA.count = static_cast<int>(A.size());
      MB.tris = B.data(); MB.count = static_cast<int>(B.size());
      ember::PlanePools pools;
      ember::OutputSoup out;
      ember::BooleanDiagnostics d;
      int c1 = -1;
      const bool ran = a6_run(&env, MA, MB, ember::BoolOp::unite, &pools, &out, &d, &c1);
      CHECK(ran);
      bool min_id = ran && out.poly_count == 12;
      for (int i = 0; i < out.poly_count && min_id; ++i)
        if (out.polys[i].support_index >= 2 * 12) min_id = false;
      CHECK(min_id);
      if (min_id) bump("a6_min_id_survives");
    }
  }

  // ---- I2 / I3: 走査順への非依存と、決定的な直列化 -------------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 4, 4, 4, &A);
    a6_box(2, 0, 0, 6, 4, 4, &B);
    std::vector<A6Region> r;
    a6_box_regions(0, 0, 0, 6, 4, 4, 0, false, &r);
    ember::BooleanDiagnostics d1, d2;
    const bool ab = a6_case(&env, A, B, ember::BoolOp::unite, r, -1, &d1);
    const bool ba = a6_case(&env, B, A, ember::BoolOp::unite, r, -1, &d2);
    // ★ バイト一致にはならない（索引も生き残る側も変わる）。幾何の一致で見る。
    CHECK(ab && ba);
    if (ab && ba) bump("a6_order_independent");

    // ★ 決定性は【有効な論理出力の直列化】で比べる（ポインタや padding は比べない）
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    std::vector<int> ser[2];
    bool ran2 = true;
    for (int pass = 0; pass < 2; ++pass) {
      ember::PlanePools pools;
      ember::OutputSoup out;
      ember::BooleanDiagnostics d;
      int c1 = -1;
      if (!a6_run(&env, MA, MB, ember::BoolOp::unite, &pools, &out, &d, &c1)) { ran2 = false; break; }
      ser[pass].push_back(out.poly_count);
      ser[pass].push_back(out.bound_count);
      for (int i = 0; i < out.poly_count; ++i) {
        ser[pass].push_back(out.polys[i].support_index);
        ser[pass].push_back(out.polys[i].bounds_count);
        for (int k = 0; k < out.polys[i].bounds_count; ++k) {
          const int at = out.polys[i].bounds_begin + k;
          ser[pass].push_back(out.bound_kind[at] == BoundKind::edge ? 0 : 1);
          ser[pass].push_back(out.bound_index[at]);
        }
      }
    }
    CHECK(ran2);
    const bool same = ran2 && ser[0] == ser[1];
    CHECK(same);
    if (same) bump("a6_deterministic");
  }

  // ---- I6': 参照点が入力面の上に無いことを、別実装で確かめる ---------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 4, 4, 4, &A);
    a6_box(2, 0, 0, 6, 4, 4, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanWork w;
    a6_bind(&env, &pools, &w, &out);
    Box box;
    DefinedPoint ref;
    Fallible<int, ember::BooleanError> built = ember::boolean_build(MA, MB, &pools, &w, &box, &ref);
    CHECK(built.ok());
    if (built.ok()) {
      // ★ R4: 製品の classify ではなく、GMP の残差で別経路から確かめる
      bool off = ref.slot.written();
      if (off) {
        const HomogeneousPoint& h = ref.slot.point();
        Z x1 = oracle::to_mpz(h.x1()), x2 = oracle::to_mpz(h.x2()), x3 = oracle::to_mpz(h.x3()),
          x4 = oracle::to_mpz(h.x4());
        if (mpz_sgn(x4.v) == 0) off = false;
        for (int f = 0; f < built.value() && off; ++f) {
          const oracle::PlaneRef sr = plane_ref_of(pools.supports[2 * f]);
          if (mpz_sgn(oracle::residual(sr, x1, x2, x3, x4).v) == 0) off = false;
        }
      }
      CHECK(off);
      if (off) bump("a6_reference_off_surface");
    }
  }

  // ---- ★ 負の WNV の選別対照（indicator が非零判定であることを縛る）--------------
  //
  // 巻き方向を反転した箱は、内部の巻き数が -1 になる。非零判定なら内部は in なので
  // 12 枚が【反転して】出る。> 0 で判定していると 1 枚も出ない。
  {
    std::vector<A6Tri> A, B;
    a6_box_inward(0, 0, 0, 2, 2, 2, &A);
    std::vector<A6Region> r;
    a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &r);
    ember::BooleanDiagnostics d;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, r, 12, &d);
    CHECK(u);
    CHECK(d.flipped == 12);  // ★ すべて (in,out) で反転して出る
    if (u && d.flipped == 12) bump("a6_negative_winding");
  }

  // ---- R3 の正の対照: 複数の矩形片をまたぐ出力を受理する -----------------------
  //
  // ★ B1 の A の -x 面を 2 枚に割った期待領域を渡す。出力の三角形は両方の片にまたがるので、
  //   「1 つの片への完全包含」を求める作り方では落ちる。片ごとの交差面積の合算なら通る。
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(4, 4, 4, 6, 6, 6, &B);
    std::vector<A6Region> r;
    a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &r);
    a6_box_regions(4, 4, 4, 6, 6, 6, 6, false, &r);
    // 先頭（-x 面）を 2 枚へ割る
    A6Region lower = r[0], upper = r[0];
    lower.quad.clear(); upper.quad.clear();
    const std::int64_t q1[4][3] = {{0, 0, 0}, {0, 0, 1}, {0, 2, 1}, {0, 2, 0}};
    const std::int64_t q2[4][3] = {{0, 0, 1}, {0, 0, 2}, {0, 2, 2}, {0, 2, 1}};
    for (int k = 0; k < 4; ++k) {
      std::array<std::int64_t, 3> a1 = {q1[k][0], q1[k][1], q1[k][2]};
      std::array<std::int64_t, 3> a2 = {q2[k][0], q2[k][1], q2[k][2]};
      lower.quad.push_back(a1);
      upper.quad.push_back(a2);
    }
    r[0] = lower;
    r.push_back(upper);
    ember::BooleanDiagnostics d;
    const bool u = a6_case(&env, A, B, ember::BoolOp::unite, r, 24, &d);
    CHECK(u);
    if (u) bump("a6_judge_spans_pieces");
  }

  // ---- R4: 判定器自身の負の対照（ずれ・重複・向きの同時反転を拒否する）----------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(4, 4, 4, 6, 6, 6, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanDiagnostics d;
    int c1 = -1;
    const bool ran = a6_run(&env, MA, MB, ember::BoolOp::unite, &pools, &out, &d, &c1);
    CHECK(ran);
    if (ran) {
      std::vector<A6Region> good;
      a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &good);
      a6_box_regions(4, 4, 4, 6, 6, 6, 6, false, &good);
      // ★ 正の基準判定。番人条件にも入れる（負の対照だけでは「常に拒否」を見逃す）
      const bool accept_good = a6_judge(out, pools, good, &env.jwork);
      CHECK(accept_good);

      // (a) 期待面域を 1 だけずらす → 拒否されること
      std::vector<A6Region> shifted;
      a6_box_regions(1, 0, 0, 3, 2, 2, 0, false, &shifted);
      a6_box_regions(4, 4, 4, 6, 6, 6, 6, false, &shifted);
      const bool rej_shift = !a6_judge(out, pools, shifted, &env.jwork);
      CHECK(rej_shift);

      // (b) 同じ多角形を 1 枚【足す】→ 拒否（★ 総面積が増えるので C2 が落とす。
      //   C3 を単独で狙うのは、下の「置き換え」の対照の方である）
      std::vector<ember::OutputPolygon> dp(out.polys, out.polys + out.poly_count);
      std::vector<BoundKind> dk(out.bound_kind, out.bound_kind + out.bound_count);
      std::vector<int> di(out.bound_index, out.bound_index + out.bound_count);
      ember::OutputPolygon extra = dp[0];
      extra.bounds_begin = static_cast<int>(dk.size());
      for (int k = 0; k < dp[0].bounds_count; ++k) {
        dk.push_back(dk[static_cast<std::size_t>(dp[0].bounds_begin + k)]);
        di.push_back(di[static_cast<std::size_t>(dp[0].bounds_begin + k)]);
      }
      dp.push_back(extra);
      ember::OutputSoup dup;
      dup.polys = dp.data(); dup.poly_capacity = static_cast<int>(dp.size());
      dup.poly_count = static_cast<int>(dp.size());
      dup.bound_kind = dk.data(); dup.bound_index = di.data();
      dup.bound_capacity = static_cast<int>(dk.size());
      dup.bound_count = static_cast<int>(dk.size());
      const bool rej_dup = !a6_judge(dup, pools, good, &env.jwork);
      CHECK(rej_dup);

      // (c) 1 枚だけ法線と巡回順を同時に反転する → 拒否（C4 が期待外向きと合わない）
      std::vector<ember::OutputPolygon> fp(out.polys, out.polys + out.poly_count);
      std::vector<BoundKind> fk2(out.bound_kind, out.bound_kind + out.bound_count);
      std::vector<int> fi2(out.bound_index, out.bound_index + out.bound_count);
      fp[0].support_index = fp[0].support_index ^ 1;  // S <-> -S
      for (int k = 0; k < fp[0].bounds_count / 2; ++k) {
        const int x = fp[0].bounds_begin + k;
        const int y = fp[0].bounds_begin + fp[0].bounds_count - 1 - k;
        std::swap(fk2[static_cast<std::size_t>(x)], fk2[static_cast<std::size_t>(y)]);
        std::swap(fi2[static_cast<std::size_t>(x)], fi2[static_cast<std::size_t>(y)]);
      }
      ember::OutputSoup flp;
      flp.polys = fp.data(); flp.poly_capacity = static_cast<int>(fp.size());
      flp.poly_count = static_cast<int>(fp.size());
      flp.bound_kind = fk2.data(); flp.bound_index = fi2.data();
      flp.bound_capacity = static_cast<int>(fk2.size());
      flp.bound_count = static_cast<int>(fk2.size());
      const bool rej_flip = !a6_judge(flp, pools, good, &env.jwork);
      CHECK(rej_flip);

      if (accept_good && rej_shift && rej_dup && rej_flip)
        bump("a6_judge_negative_controls");
    }
  }

  // ---- R3/R4 の追加対照: はみ出しの拒否と、重なりの拒否（C1・C3 を個別に縛る）----
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(4, 4, 4, 6, 6, 6, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanDiagnostics d;
    int c1 = -1;
    const bool ran = a6_run(&env, MA, MB, ember::BoolOp::unite, &pools, &out, &d, &c1);
    CHECK(ran);
    if (ran) {
      // (d) ★ 同じ平面のまま期待片を小さくする → はみ出すので拒否（C1 の合算比較を縛る）
      std::vector<A6Region> small;
      a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &small);
      a6_box_regions(4, 4, 4, 6, 6, 6, 6, false, &small);
      small[0].quad.clear();
      const std::int64_t half[4][3] = {{0, 0, 0}, {0, 0, 1}, {0, 2, 1}, {0, 2, 0}};
      for (int k = 0; k < 4; ++k) {
        std::array<std::int64_t, 3> v = {half[k][0], half[k][1], half[k][2]};
        small[0].quad.push_back(v);
      }
      const bool rej_over = !a6_judge(out, pools, small, &env.jwork);
      CHECK(rej_over);

      // (e) ★ 同じ面の 2 枚のうち 1 枚を、もう 1 枚の複製で置き換える
      //   面積の総和は変わらないので C2 は通る。重なるので C3 だけが拒否できる。
      // ★ F1: 支持索引の等値では選べない（入力三角形ごとに別の S を置くため）。
      //   判定器と同じ a6_same_plane で【同一の幾何平面】の 2 枚を選び、
      //   面積が等しいことも確かめてから置き換える（C1/C2 を保ち、C3 だけが拒否できる）。
      int i0 = -1, i1 = -1;
      for (int i = 0; i < out.poly_count && i1 < 0; ++i) {
        const oracle::PlaneRef pi = plane_ref_of(pools.supports[out.polys[i].support_index]);
        // ★ 桁溢れで黙って別の法線にならないよう、i ごとに 1 度だけ範囲を確かめる
        if (!mpz_fits_slong_p(pi.a.v) || !mpz_fits_slong_p(pi.b.v) || !mpz_fits_slong_p(pi.c.v))
          continue;
        std::int64_t nn[3] = {mpz_get_si(pi.a.v), mpz_get_si(pi.b.v), mpz_get_si(pi.c.v)};
        // ★ i にしか依存しない量は、ここで 1 度だけ求める（j ごとに数え直さない）
        std::vector<std::array<Q, 3>> qi;
        if (!a6_poly_points(out, i, pools, &env.jwork, &qi)) continue;
        Q mi;
        a6_measure(qi, nn, &mi);
        if (mpq_sgn(mi.v) <= 0) continue;  // ★ 正の基準を満たさない i は捨てる
        for (int j = i + 1; j < out.poly_count && i1 < 0; ++j) {
          const oracle::PlaneRef pj = plane_ref_of(pools.supports[out.polys[j].support_index]);
          if (!a6_same_plane(pi, pj)) continue;
          std::vector<std::array<Q, 3>> qj;
          if (!a6_poly_points(out, j, pools, &env.jwork, &qj)) continue;
          Q mj;
          a6_measure(qj, nn, &mj);
          // ★ 同一平面・等面積・どちらも正（正の基準）であることを確かめてから選ぶ
          if (mpq_sgn(mj.v) <= 0) continue;
          if (mpq_cmp(mi.v, mj.v) != 0) continue;
          i0 = i;
          i1 = j;
        }
      }
      CHECK(i0 >= 0 && i1 > i0);
      bool rej_overlap = false;
      if (i0 >= 0 && i1 > i0) {
        std::vector<ember::OutputPolygon> op(out.polys, out.polys + out.poly_count);
        op[static_cast<std::size_t>(i1)] = op[static_cast<std::size_t>(i0)];
        ember::OutputSoup ov = out;
        ov.polys = op.data();
        std::vector<A6Region> good2;
        a6_box_regions(0, 0, 0, 2, 2, 2, 0, false, &good2);
        a6_box_regions(4, 4, 4, 6, 6, 6, 6, false, &good2);
        rej_overlap = !a6_judge(ov, pools, good2, &env.jwork);
      }
      CHECK(rej_overlap);
      if (rej_over && rej_overlap) bump("a6_judge_coverage_controls");
    }
  }

  // ---- U1/U3: 呼出側が組んだ ctx が、包みの組立てと一致する ----------------------
  //
  // ★★ これは【第 1 段の回帰試験ではない】。U1 の後、boolean_execute は cell_execute を
  //   呼ぶだけなので、両者を比べても【同じ関数を自分自身と比べている】ことになる。
  //   ★ 第 1 段の回帰を守っているのは、既存の A6 固定試験の方である。
  //   ★ ここで検出できるのは「試験側（＝将来のセル駆動層）の ctx 組立てが包みとずれている」ことだけ。
  // ★ fill 走査まで回して、出力の【全要素】（支持索引・境界の種別と索引）を突き合わせる。
  //   count 走査だけだと、向きの反転と境界の巡回順反転が 1 行も実行されない。
  {
    std::vector<A6Tri> A, B;
    // ★ 配置は a6_flipped_split と同じ（A を貫く角柱を引く）。★ 理由: この配置は
    //   flipped_split >= 1 が【既存の固定試験で実測済み】なので、診断の突き合わせが
    //   「0 == 0」にならない。★ 番人の無い比較は何も言っていない（CLAUDE.md）。
    a6_box(0, 0, 0, 4, 4, 4, &A);
    a6_box(1, 1, -1, 3, 3, 5, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());

    // ★ 器を先に作り直してから束ねる。★ a6_run は毎回 opolys/obk/obi を
    //   「直前の出力ちょうど + 1」まで【縮める】（a6_run の assign）ので、
    //   前のケースの残りに依存すると、この配置では容量不足で必ず落ちる。
    env.opolys.assign(4096, ember::OutputPolygon());
    env.obk.assign(65536, BoundKind::support);
    env.obi.assign(65536, -1);

    // (1) 旧入口
    ember::PlanePools p1; ember::OutputSoup o1; ember::BooleanWork w1;
    ember::BooleanDiagnostics d1; ember::BooleanFailure f1;
    a6_bind(&env, &p1, &w1, &o1);
    Fallible<int, ember::BooleanError> r1 = ember::boolean_execute(
        MA, MB, ember::BoolOp::subtract, ember::BooleanPass::count, a6_budget(),
        &p1, &w1, &o1, &d1, &f1);
    const bool old_ok = r1.ok() && o1.poly_count > 0;
    CHECK(old_ok);
    const int old_poly = o1.poly_count, old_bound = o1.bound_count;
    const long long old_cross = d1.contact_point_cross, old_fsplit = d1.flipped_split;
    // ★ 番人: 比べる量が実際に発火していること。★ contact_point_cross はこの配置では
    //   発火しない（面接触も点接触も無い）ので、下に【別の配置】の対照を置く。
    CHECK(old_fsplit >= 1);

    // (2) 一般葉入口。★ 同じ材料を boolean_build で組み直してから渡す
    ember::PlanePools p2; ember::OutputSoup o2; ember::BooleanWork w2;
    ember::BooleanDiagnostics d2; ember::BooleanFailure f2;
    a6_bind(&env, &p2, &w2, &o2);
    ember::Box box2; ember::DefinedPoint ref2;
    Fallible<int, ember::BooleanError> built =
        ember::boolean_build(MA, MB, &p2, &w2, &box2, &ref2);
    const bool built_ok = built.ok() && built.value() == MA.count + MB.count;
    CHECK(built_ok);
    if (old_ok && built_ok) {
      w2.ws.store.planes = p2.supports;
      w2.ws.store.prefix_count = p2.support_count;
      w2.ws.store.used = p2.support_count;
      w2.ws.store.capacity = p2.support_capacity;
      ember::PlaneArrays pl2; pl2.edges = p2.edges; pl2.supports = p2.supports;
      ember::Soup sp2; sp2.faces = w2.soup_faces; sp2.count = built.value(); sp2.dim = kBoolDim;
      std::int64_t wref2[kBoolDim] = {0, 0};
      ember::LocalContext c2;
      c2.soup = sp2; c2.pl = pl2; c2.box = box2; c2.reference = ref2;
      c2.w_ref = wref2; c2.dim = kBoolDim;
      o2.poly_count = 0; o2.bound_count = 0;   // ★ 追記入口なので呼出側が 0 にする
      ember::boolean_diag_reset(&d2);
      ember::boolean_failure_reset(&f2);   // ★ 契約 (14): 失敗器も呼出側が戻す
      Fallible<int, ember::BooleanError> r2 = ember::cell_execute(
          c2, MA.count, static_cast<long long>(MA.count + MB.count), ember::BoolOp::subtract,
          ember::BooleanPass::count, a6_budget(), &p2, &w2, &o2, &d2, &f2);
      const bool same = r2.ok() && o2.poly_count == old_poly && o2.bound_count == old_bound &&
                        d2.contact_point_cross == old_cross && d2.flipped_split == old_fsplit;
      CHECK(same);
      // ★ fill 走査で【全要素】を比べる（向きの反転と巡回順の反転を実際に通す）
      bool deep = false;
      if (same) {
        ember::PlanePools p3; ember::OutputSoup o3; ember::BooleanWork w3;
        ember::BooleanDiagnostics d3; ember::BooleanFailure f3;
        a6_bind(&env, &p3, &w3, &o3);
        ember::BooleanCounts want; want.poly_count = old_poly; want.bound_count = old_bound;
        Fallible<ember::BooleanCounts, ember::BooleanError> r3 = ember::boolean_publish(
            MA, MB, ember::BoolOp::subtract, a6_budget(), want, &p3, &w3, &o3, &d3, &f3);
        std::vector<int> si(static_cast<std::size_t>(old_poly), 0);
        std::vector<int> sbb(static_cast<std::size_t>(old_poly), 0);
        std::vector<int> sbc(static_cast<std::size_t>(old_poly), 0);
        std::vector<int> bi2(static_cast<std::size_t>(old_bound), 0);
        std::vector<BoundKind> bk2(static_cast<std::size_t>(old_bound), BoundKind::support);
        if (r3.ok()) {
          for (int i = 0; i < old_poly; ++i) {
            si[static_cast<std::size_t>(i)] = o3.polys[i].support_index;
            sbb[static_cast<std::size_t>(i)] = o3.polys[i].bounds_begin;
            sbc[static_cast<std::size_t>(i)] = o3.polys[i].bounds_count;
          }
          for (int i = 0; i < old_bound; ++i) {
            bi2[static_cast<std::size_t>(i)] = o3.bound_index[i];
            bk2[static_cast<std::size_t>(i)] = o3.bound_kind[i];
          }
        }
        // ★★ 毒を入れる。★ o3（boolean_publish）と o4（cell_execute）は【同じ器】
        //   （どちらも a6_bind で env.opolys / env.obk / env.obi を指す）なので、
        //   このままでは o3 が書いた値が残り、**充填の書込みを丸ごと削っても**
        //   件数の加算だけで一致してしまう（＝ 比較が何も言っていない）。
        //   ★ 期待値の【反対】を置くので、書かれなかったスロットは必ず一致しない。
        //   ★ assign は実体を作り直してポインタを失効させるので、大きさを変えずに塗る。
        if (r3.ok()) {
          for (int i = 0; i < old_poly; ++i) {
            env.opolys[static_cast<std::size_t>(i)].support_index = -1;
            env.opolys[static_cast<std::size_t>(i)].bounds_begin = -1;
            env.opolys[static_cast<std::size_t>(i)].bounds_count = -1;
          }
          for (int i = 0; i < old_bound; ++i) {
            env.obi[static_cast<std::size_t>(i)] = -1;
            env.obk[static_cast<std::size_t>(i)] =
                (bk2[static_cast<std::size_t>(i)] == BoundKind::support) ? BoundKind::edge
                                                                        : BoundKind::support;
          }
        }
        // ★ 同じ材料を組み直して cell_execute の fill 走査を回す
        ember::PlanePools p4; ember::OutputSoup o4; ember::BooleanWork w4;
        ember::BooleanDiagnostics d4; ember::BooleanFailure f4;
        a6_bind(&env, &p4, &w4, &o4);
        ember::Box b4; ember::DefinedPoint rf4;
        Fallible<int, ember::BooleanError> bt4 = ember::boolean_build(MA, MB, &p4, &w4, &b4, &rf4);
        if (r3.ok() && bt4.ok()) {
          w4.ws.store.planes = p4.supports;
          w4.ws.store.prefix_count = p4.support_count;
          w4.ws.store.used = p4.support_count;
          w4.ws.store.capacity = p4.support_capacity;
          ember::PlaneArrays pl4; pl4.edges = p4.edges; pl4.supports = p4.supports;
          ember::Soup sp4; sp4.faces = w4.soup_faces; sp4.count = bt4.value(); sp4.dim = kBoolDim;
          std::int64_t wr4[kBoolDim] = {0, 0};
          ember::LocalContext c4;
          c4.soup = sp4; c4.pl = pl4; c4.box = b4; c4.reference = rf4;
          c4.w_ref = wr4; c4.dim = kBoolDim;
          o4.poly_count = 0; o4.bound_count = 0;
          ember::boolean_diag_reset(&d4);
          ember::boolean_failure_reset(&f4);
          Fallible<int, ember::BooleanError> r4 = ember::cell_execute(
              c4, MA.count, static_cast<long long>(MA.count + MB.count), ember::BoolOp::subtract,
              ember::BooleanPass::fill, a6_budget(), &p4, &w4, &o4, &d4, &f4);
          deep = r4.ok() && o4.poly_count == old_poly && o4.bound_count == old_bound;
          for (int i = 0; deep && i < old_poly; ++i)
            deep = (o4.polys[i].support_index == si[static_cast<std::size_t>(i)] &&
                    o4.polys[i].bounds_begin == sbb[static_cast<std::size_t>(i)] &&
                    o4.polys[i].bounds_count == sbc[static_cast<std::size_t>(i)]);
          for (int i = 0; deep && i < old_bound; ++i)
            deep = (o4.bound_index[i] == bi2[static_cast<std::size_t>(i)] &&
                    o4.bound_kind[i] == bk2[static_cast<std::size_t>(i)]);
        }
        CHECK(deep);
      }
      if (same && deep && old_fsplit >= 1) bump("a6_cell_execute_compat");
    }
  }

  // ---- U3: contact_point_cross の所属判定（id < faces_a）を実際に通す対照 --------
  //
  // ★ U3 で (t < a.count) を (faces[t].id < faces_a) へ置き換えた行は、
  //   一点接触が起きる配置でしか通らない。上の互換対照では 0 == 0 になってしまう。
  // ★ 配置は a6_contact_point（B3）と同じ。★ そちらで cross >= 1 が実測済み。
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(2, 2, 2, 4, 4, 4, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    env.opolys.assign(4096, ember::OutputPolygon());
    env.obk.assign(65536, BoundKind::support);
    env.obi.assign(65536, -1);
    ember::PlanePools p5; ember::OutputSoup o5; ember::BooleanWork w5;
    ember::BooleanDiagnostics d5; ember::BooleanFailure f5;
    a6_bind(&env, &p5, &w5, &o5);
    ember::boolean_diag_reset(&d5);
    Fallible<int, ember::BooleanError> r5 = ember::boolean_execute(
        MA, MB, ember::BoolOp::unite, ember::BooleanPass::count, a6_budget(),
        &p5, &w5, &o5, &d5, &f5);
    const bool ok5 = r5.ok();
    CHECK(ok5);
    CHECK(d5.contact_point_cross >= 1);  // ★ 番人: 所属判定の行を実際に通している
    const long long cross5 = d5.contact_point_cross;
    const int poly5 = o5.poly_count, bound5 = o5.bound_count;

    ember::PlanePools p6; ember::OutputSoup o6; ember::BooleanWork w6;
    ember::BooleanDiagnostics d6t; ember::BooleanFailure f6;
    a6_bind(&env, &p6, &w6, &o6);
    ember::Box bx6; ember::DefinedPoint rf6;
    Fallible<int, ember::BooleanError> bt6 = ember::boolean_build(MA, MB, &p6, &w6, &bx6, &rf6);
    bool cross_same = false;
    if (ok5 && bt6.ok()) {
      w6.ws.store.planes = p6.supports;
      w6.ws.store.prefix_count = p6.support_count;
      w6.ws.store.used = p6.support_count;
      w6.ws.store.capacity = p6.support_capacity;
      ember::PlaneArrays pl6; pl6.edges = p6.edges; pl6.supports = p6.supports;
      ember::Soup sp6; sp6.faces = w6.soup_faces; sp6.count = bt6.value(); sp6.dim = kBoolDim;
      std::int64_t wr6[kBoolDim] = {0, 0};
      ember::LocalContext c6;
      c6.soup = sp6; c6.pl = pl6; c6.box = bx6; c6.reference = rf6;
      c6.w_ref = wr6; c6.dim = kBoolDim;
      // ★★ 所属判定（A 由来か）を【局所添字と分離】する。
      //   boolean_build は id = 局所添字を入れるので、そのままでは
      //   「id < faces_a」を「t < faces_a」へ戻す変異を検出できない。
      //   → A を 50 + 2i、B を 100 + 2i、faces_a = 100、faces_total = 200 にする。
      //   ★ 所属（A か B か）は保つ。★ 一意性も保つ（偶数の等差列）。
      for (int i = 0; i < bt6.value(); ++i)
        w6.soup_faces[i].id = (i < MA.count) ? (50 + 2LL * i) : (100 + 2LL * (i - MA.count));
      o6.poly_count = 0; o6.bound_count = 0;
      ember::boolean_diag_reset(&d6t);
      ember::boolean_failure_reset(&f6);
      Fallible<int, ember::BooleanError> r6 = ember::cell_execute(
          c6, 100, 200, ember::BoolOp::unite,
          ember::BooleanPass::count, a6_budget(), &p6, &w6, &o6, &d6t, &f6);
      cross_same = r6.ok() && d6t.contact_point_cross == cross5 &&
                   o6.poly_count == poly5 && o6.bound_count == bound5;
    }
    CHECK(cross_same);
    if (ok5 && cross5 >= 1 && cross_same) bump("a6_cell_contact_owner");
  }

  // ---- U1〜U3: ★【一般の葉】の成功対照（4 辺・入力時点の support 境界・非連続の反転参照）--
  //
  // ★★ ここまでの新しい対照は、すべて boolean_build 由来の【三角形】だった。
  //   拒否の対照は一般葉の成功対照ではない。U2/U3 で外した前提を実際に通す。
  //
  // 配置: A = [0,8]^3 の中に B = [2,6]^3 が【厳密に入っている】。演算は subtract。
  //   ★ この配置では【切断が起きない】。理由は「平面が交わらない」からでは【ない】
  //     （平面どうしは交わる。例: B の y=2 は A の x=0 の平面と交わる）。
  //     (a) 相手の平面を入れるとき、交線は【相手の多角形の境界でクリップ】される
  //         （bsp.hpp の非共平面枝）ので、範囲外なら空になる。
  //     (b) 辺で接するだけの隣接面は crossing にならないので葉を作らない（bsp.hpp）。
  //     期待は「A の 6 面はそのまま・B の 6 面は反転」＝ 12 枚・48 境界。
  //   ★ これで「入力時点から support 境界を持つ面が反転して出ても flipped_split は増えない」
  //     という、U3 で書き換えた計数条件の対照になる（旧定義なら 6 になってしまう）。
  //
  // 面の作り方: boolean_build に三角形として渡して平面を積ませ、そのうえで
  //   【四角形 1 枚 = 立方体の 1 面】の soup を組み直す。
  //   - 立方体の面 k の三角形は 2k / 2k+1（a6_box の並び）。支持平面は 4k / 4k+2。
  //   - 四角形の支持索引は 4k を使う ⇒ 局所添字 i に対して 2i とは【一致しない】。
  //   - 境界は隣接 4 面の支持平面（そのまま。多角形は負側にある）。
  //   - 反転参照は【兄弟三角形の反転】4k+3 を使う ⇒ index + 1 では【ない】。
  //   - 元面 ID は A = 50 + 2k、B = 100 + 2k（k は立方体の面番号 0..5）。
  //     faces_a = 100 / faces_total = 200。★ 局所添字 i（0..11）とは別物である。
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 8, 8, 8, &A);
    a6_box(2, 2, 2, 6, 6, 6, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    env.opolys.assign(4096, ember::OutputPolygon());
    env.obk.assign(65536, BoundKind::support);
    env.obi.assign(65536, -1);
    ember::PlanePools p; ember::OutputSoup o; ember::BooleanWork w;
    ember::BooleanDiagnostics d; ember::BooleanFailure f;
    a6_bind(&env, &p, &w, &o);
    ember::Box bx; ember::DefinedPoint rf;
    Fallible<int, ember::BooleanError> built = ember::boolean_build(MA, MB, &p, &w, &bx, &rf);
    CHECK(built.ok() && built.value() == 24);
    if (built.ok() && built.value() == 24) {
      int want_sup[12] = {0};
      int want_bnd[12][4] = {{0}};
      int want_neg[12][4] = {{0}};
      a6_make_quad_soup(&w, p, want_sup, want_bnd, want_neg);

      w.ws.store.planes = p.supports;
      w.ws.store.prefix_count = p.support_count;
      w.ws.store.used = p.support_count;
      w.ws.store.capacity = p.support_capacity;
      ember::PlaneArrays pl; pl.edges = p.edges; pl.supports = p.supports;
      ember::Soup sp; sp.faces = w.soup_faces; sp.count = 12; sp.dim = kBoolDim;
      std::int64_t wr[kBoolDim] = {0, 0};
      ember::LocalContext c;
      c.soup = sp; c.pl = pl; c.box = bx; c.reference = rf; c.w_ref = wr; c.dim = kBoolDim;

      // (1) count 走査
      o.poly_count = 0; o.bound_count = 0;
      ember::boolean_diag_reset(&d);
      ember::boolean_failure_reset(&f);
      Fallible<int, ember::BooleanError> rc = ember::cell_execute(
          c, 100, 200, ember::BoolOp::subtract, ember::BooleanPass::count, a6_budget(),
          &p, &w, &o, &d, &f);
      const bool cok = rc.ok() && o.poly_count == 12 && o.bound_count == 48;
      CHECK(cok);
      if (!cok) {
        std::printf("  [general leaf] count: poly=%d bound=%d\n", o.poly_count, o.bound_count);
        a6_print_failure("general leaf count", rc, f);
      }
      // ★ 番人: 反転が実際に起きていること（起きなければ下の対照が何も言わない）
      const bool flip_seen = d.flipped == 6 && d.kept == 6 && d.dropped == 0;
      CHECK(flip_seen);
      // ★★ 入力時点の support 境界だけでは flipped_split は増えない（U3 の計数条件）
      const bool nosplit = d.flipped_split == 0;
      CHECK(nosplit);
      if (!nosplit) std::printf("  [general leaf] flipped_split=%lld\n",
                                static_cast<long long>(d.flipped_split));

      // (2) fill 走査。★ 既存の追記を壊さないことも同時に見る
      bool deep = false;
      if (cok) {
        for (int i = 0; i < 2; ++i) {
          env.opolys[static_cast<std::size_t>(i)].support_index = 777 + i;
          env.opolys[static_cast<std::size_t>(i)].bounds_begin = 100 + i;
          env.opolys[static_cast<std::size_t>(i)].bounds_count = 9;
        }
        for (int i = 0; i < 5; ++i) {
          env.obi[static_cast<std::size_t>(i)] = 555 + i;
          env.obk[static_cast<std::size_t>(i)] = BoundKind::edge;
        }
        o.poly_count = 2; o.bound_count = 5;   // ★ 非空の追記
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        Fallible<int, ember::BooleanError> rf2 = ember::cell_execute(
            c, 100, 200, ember::BoolOp::subtract, ember::BooleanPass::fill, a6_budget(),
            &p, &w, &o, &d, &f);
        deep = rf2.ok() && rf2.value() == 14 && o.poly_count == 14 && o.bound_count == 53;
        // ★ 既存の 2 枚・5 本が保たれていること
        for (int i = 0; deep && i < 2; ++i)
          deep = (o.polys[i].support_index == 777 + i && o.polys[i].bounds_begin == 100 + i &&
                  o.polys[i].bounds_count == 9);
        for (int i = 0; deep && i < 5; ++i)
          deep = (o.bound_index[i] == 555 + i && o.bound_kind[i] == BoundKind::edge);
        // ★ 追記された 12 枚: 支持索引・境界区間・境界の集合・種別
        for (int i = 0; deep && i < 12; ++i) {
          const ember::OutputPolygon& q = o.polys[2 + i];
          const bool flipped = (q.support_index % 2) != 0;
          const int own = flipped ? (q.support_index - 1) : q.support_index;
          // 支持索引は入力のどれかに一致し、A なら非反転・B なら反転であること
          const bool is_b = (i >= 6);
          if (own != want_sup[i] || flipped != is_b) { deep = false; break; }
          if (q.bounds_count != 4) { deep = false; break; }
          if (q.bounds_begin != (i == 0 ? 5 : o.polys[2 + i - 1].bounds_begin + 4)) {
            deep = false; break;
          }
          // 境界の集合が入力の 4 本と一致すること（★ 巡回順は反転し得るので集合で見る）
          bool used[4] = {false, false, false, false};
          for (int j = 0; j < 4; ++j) {
            if (o.bound_kind[q.bounds_begin + j] != BoundKind::support) { deep = false; break; }
            bool hit = false;
            for (int k = 0; k < 4; ++k)
              if (!used[k] && o.bound_index[q.bounds_begin + j] == want_bnd[i][k]) {
                used[k] = true; hit = true; break;
              }
            if (!hit) { deep = false; break; }
          }
        }
        CHECK(deep);
        if (!deep) {
          std::printf("  [general leaf] fill: poly=%d bound=%d\n", o.poly_count, o.bound_count);
          a6_print_failure("general leaf fill", rf2, f);
        }
      }
      // (3) ★★ 独立判定（V5-B）に掛ける。★ 【体積は測っていない】。
      //   見るのは「期待平面への所属・期待外向き・巡回順の符号・面積による被覆・
      //   片どうしの重複 0」である（a6_judge の実体）。★ 体積判定と書かない。
      //   ★ 巡回順の取り違えは、集合の比較では検出できない。ここが本当の検査である。
      bool judged = false;
      if (cok) {
        std::vector<A6Region> reg;
        a6_box_regions(0, 0, 0, 8, 8, 8, 0, false, &reg);   // A の 6 面（外向き）
        a6_box_regions(2, 2, 2, 6, 6, 6, 6, true, &reg);    // B の 6 面（★ 反転）
        o.poly_count = 0; o.bound_count = 0;                // ★ 判定用にゼロから詰め直す
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        Fallible<int, ember::BooleanError> rj = ember::cell_execute(
            c, 100, 200, ember::BoolOp::subtract, ember::BooleanPass::fill, a6_budget(),
            &p, &w, &o, &d, &f);
        judged = rj.ok() && o.poly_count == 12 && a6_judge(o, p, reg, &env.jwork);
        CHECK(judged);
        if (!judged) {
          std::printf("  [general leaf] judge: poly=%d\n", o.poly_count);
          a6_print_failure("general leaf judge", rj, f);
        }
      }

      // ★★ 番人: 狙った【入力の特性】が実際に成立していること。
      //   ★ 成功しただけでは、一般葉の前提を通したことにならない。
      bool shape = true;
      int nonmatch = 0, nonplus1 = 0;
      // ★ 集計は打ち切らずに最後まで回す（途中で止めると印字が部分集計になる）
      for (int i = 0; i < 12; ++i) {
        if (w.soup_faces[i].bounds.count != 4) shape = false;   // ★ 4 辺
        if (want_sup[i] != 2 * i) ++nonmatch;                   // ★ 支持索引 != 2i
        for (int j = 0; j < 4; ++j) {
          const ember::CutPlaneRef& r = w.face_edge_ref[4 * i + j];
          if (r.kind != BoundKind::support) shape = false;       // ★ 入力時点の support 境界
          if (r.index_neg != r.index + 1) ++nonplus1;            // ★ 反転参照が +1 でない
        }
      }
      shape = shape && nonmatch == 11 && nonplus1 == 48;
      CHECK(shape);
      if (!shape) std::printf("  [general leaf] shape: nonmatch=%d nonplus1=%d\n",
                              nonmatch, nonplus1);
      if (cok && flip_seen && nosplit && deep && shape && judged)
        bump("a6_cell_general_leaf");
    }
  }

  // ---- U2: ★ 指定した【反転参照索引】が、実際の分割で正側の境界として使われる ---------
  //
  // ★★ 内包 2 箱の対照（上）では、境界の反転参照を使う経路を【通らない】。
  //   `bsp_insert_other` の非共平面枝は相手の【支持平面】を使い、
  //   境界の反転参照列を使うのは【共平面枝】だけである（bsp.hpp）。
  //   ★ さらに「同じ平面の別の索引」を指定しても、幾何だけを見れば区別できない。
  //     **索引そのものを照合する。**
  //
  // 配置: A = [0,8]x[0,8]x[0,4] の上に B = [2,6]x[2,6]x[4,8] を載せる。
  //   A の +z 面（8x8）と B の -z 面（4x4）が【共平面】で、B の 4 辺が A の面を切る。
  //
  // ★★ 2 つの仕掛けが要る（どちらも「静的に辿って分かった」ことである）:
  //  (1) **順序**: 相手は o の昇順に入る。B の側面（非共平面）は、閉半空間クリップのため
  //      z=4 に接するだけでも【正長の線分として残り】、同じ平面を先に節へ入れてしまう。
  //      そうなると共平面枝の線分は s0=s1=0 で分割せず、指定した反転索引が書かれない。
  //      → soup の並びを変えて、**B の -z 面を B の側面より前**に置く。
  //  (2) **別索引**: B の -z 面の境界に、同じ平面の【複製】をプールへ積んで使う。
  //      複製 S_j の直後に -S_j を置く（＝ S_j + 1 が正しい反転平面になる）。
  //      指定する反転索引 N_j は【さらに別の場所】へ積んだ -S_j である。
  //      ★ これで「+1 へ戻す誤り」は幾何では区別できず、**索引でだけ**露出する。
  //      ★ S_j / S_j+1 / N_j はこの面の境界以外どこからも参照されない。
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 8, 8, 4, &A);
    a6_box(2, 2, 4, 6, 6, 8, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    env.opolys.assign(4096, ember::OutputPolygon());
    env.obk.assign(65536, BoundKind::support);
    env.obi.assign(65536, -1);
    ember::PlanePools p; ember::OutputSoup o; ember::BooleanWork w;
    ember::BooleanDiagnostics d; ember::BooleanFailure f;
    a6_bind(&env, &p, &w, &o);
    ember::Box bx; ember::DefinedPoint rf;
    Fallible<int, ember::BooleanError> built = ember::boolean_build(MA, MB, &p, &w, &bx, &rf);
    CHECK(built.ok() && built.value() == 24);
    if (built.ok() && built.value() == 24) {
      // ★ 枠 5 = A の +z 面、枠 6 = B の -z 面（★ B の側面より前）
      static const int slot_face[12] = {0, 1, 2, 3, 4, 5, 10, 6, 7, 8, 9, 11};
      int want_sup[12] = {0};
      int want_bnd[12][4] = {{0}};
      int want_neg[12][4] = {{0}};
      a6_make_quad_soup(&w, p, want_sup, want_bnd, want_neg, slot_face);

      // ★ 枠 6（B の -z 面）の境界を【複製した平面】へ差し替える
      int Sd[4] = {0, 0, 0, 0}, Nd[4] = {0, 0, 0, 0};
      int cnt = p.support_count;
      // ★ 複製 12 枚ぶん、A5 の補助枠（kAuxReserve = 200 相当）を食う。
      //   ★ 余白が減るので、将来 A5 の消費が増えたらここを思い出すこと。
      const bool room = (cnt + 12) <= p.support_capacity;
      CHECK(room);
      if (room) {
        for (int j = 0; j < 4; ++j) {
          const int src = w.face_index[4 * 6 + j];
          env.sup[static_cast<std::size_t>(cnt)] = p.supports[src];              // S_j
          Sd[j] = cnt; ++cnt;
          env.sup[static_cast<std::size_t>(cnt)] =
              ember::negate_plane(p.supports[src]);                              // S_j + 1
          ++cnt;
        }
        for (int j = 0; j < 4; ++j) {
          env.sup[static_cast<std::size_t>(cnt)] =
              ember::negate_plane(env.sup[static_cast<std::size_t>(Sd[j])]);      // N_j
          Nd[j] = cnt; ++cnt;
        }
        p.support_count = cnt;
        for (int j = 0; j < 4; ++j) {
          w.face_index[4 * 6 + j] = Sd[j];
          w.face_edge_ref[4 * 6 + j].index = Sd[j];
          w.face_edge_ref[4 * 6 + j].index_neg = Nd[j];
        }
      }

      w.ws.store.planes = p.supports;
      w.ws.store.prefix_count = p.support_count;   // ★ 複製を積んだ【後】の件数
      w.ws.store.used = p.support_count;
      w.ws.store.capacity = p.support_capacity;
      ember::PlaneArrays pl; pl.edges = p.edges; pl.supports = p.supports;
      ember::Soup sp; sp.faces = w.soup_faces; sp.count = 12; sp.dim = kBoolDim;
      std::int64_t wr[kBoolDim] = {0, 0};
      ember::LocalContext c;
      c.soup = sp; c.pl = pl; c.box = bx; c.reference = rf; c.w_ref = wr; c.dim = kBoolDim;

      o.poly_count = 0; o.bound_count = 0;
      ember::boolean_diag_reset(&d);
      ember::boolean_failure_reset(&f);
      Fallible<int, ember::BooleanError> rc = ember::cell_execute(
          c, 100, 200, ember::BoolOp::unite, ember::BooleanPass::count, a6_budget(),
          &p, &w, &o, &d, &f);
      const int want_poly = o.poly_count, want_bound = o.bound_count;
      const bool cok = room && rc.ok() && want_poly > 0;
      CHECK(cok);
      if (!cok) a6_print_failure("edge ref count", rc, f);
      // ★ 番人（★ room が偽のときは soup が未改変なので、成立しても意味が無い）
      //   1: 共平面の経路を実際に通っていること
      //   2: 実際に切断が起きていること（分割が無ければ反転参照は書かれない）
      const bool cop = room && d.coplanar_area >= 1;
      const bool split_seen = room && d.leaf_splits >= 1;
      CHECK(cop);
      CHECK(split_seen);
      if (!cop || !split_seen)
        std::printf("  [edge ref] room=%d coplanar_area=%lld leaf_splits=%lld poly=%d\n",
                    room ? 1 : 0, static_cast<long long>(d.coplanar_area),
                    static_cast<long long>(d.leaf_splits), want_poly);
      // ★ 並べ替えた soup でも、狙った入力の特性が保たれていること
      bool shape = true;
      for (int i = 0; i < 12; ++i) {
        if ((want_sup[i] % 2) != 0) shape = false;             // ★ 支持は偶数
        for (int j = 0; j < 4; ++j)
          if (i != 6 && want_neg[i][j] != want_bnd[i][j] + 3) shape = false;  // ★ +1 ではない
      }
      for (int j = 0; j < 4; ++j)
        if (Nd[j] == Sd[j] + 1) shape = false;                  // ★ 枠 6 も +1 ではない
      CHECK(shape);

      bool used_ok = false;
      if (cok) {
        o.poly_count = 0; o.bound_count = 0;
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        Fallible<int, ember::BooleanError> rfl = ember::cell_execute(
            c, 100, 200, ember::BoolOp::unite, ember::BooleanPass::fill, a6_budget(),
            &p, &w, &o, &d, &f);
        int hit_neg = 0, hit_plus1 = 0;
        if (rfl.ok() && o.poly_count == want_poly && o.bound_count == want_bound) {
          for (int b = 0; b < o.bound_count; ++b) {
            if (o.bound_kind[b] != BoundKind::support) continue;
            const int idx = o.bound_index[b];
            for (int j = 0; j < 4; ++j) {
              if (idx == Nd[j]) ++hit_neg;        // ★ 指定した反転索引が使われた
              if (idx == Sd[j] + 1) ++hit_plus1;  // ★ +1 へ戻した誤り（同じ平面・別索引）
            }
          }
          // ★ 期待は【指定した索引の集合 N の出現合計が 4】であること［導出］。
          //   ★ 各 N_j が 1 回ずつであることは見ていない（集合への一致を合算している）。
          //   ★ `>= 1` だと「4 本のうち 1 本だけ正しい」変異を見逃すので等号にする。
          //   ★ 外れたら印字した数から入る（期待の導出を疑う余地も残す）。
          used_ok = (hit_neg == 4 && hit_plus1 == 0);
        }
        CHECK(used_ok);
        if (!used_ok) {
          std::printf("  [edge ref] fill: poly=%d bound=%d hit_neg=%d hit_plus1=%d\n",
                      o.poly_count, o.bound_count, hit_neg, hit_plus1);
          a6_print_failure("edge ref fill", rfl, f);
        }
      }
      // ★★ この対照が【検出しないもの】:
      //   - 負側と正側の索引を【入れ替える】変異（N_j は負側に書かれるので数は合う）。
      //     ★ 側の取り違えは、向き・被覆を見る独立判定の側が受け持つ。
      //   - 共平面【以外】の経路の索引（この対照は共平面枝だけを見る）。
      if (cok && cop && split_seen && shape && used_ok) bump("a6_cell_edge_ref_used");
    }
  }

  // ---- U3: 追記の【累計上限】を、小さい非空入力の count 走査で実際に踏む ------------
  //
  // ★ 1 セルでゼロから数える限り到達しないが、【追記入口】なので開始件数は呼出側が持つ。
  //   巨大な確保もセル木も要らない: 開始件数を上限の際に置けばよい。
  // ★ 失敗の段は output（材料の不備 ＝ build ではない）。加算前の件数が保たれること。
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(4, 4, 4, 6, 6, 6, &B);   // ★ 互いに素（確実に成功し、出力が正になる配置）
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    env.opolys.assign(4096, ember::OutputPolygon());
    env.obk.assign(65536, BoundKind::support);
    env.obi.assign(65536, -1);
    ember::PlanePools p; ember::OutputSoup o; ember::BooleanWork w;
    ember::BooleanDiagnostics d; ember::BooleanFailure f;
    a6_bind(&env, &p, &w, &o);
    ember::Box bx; ember::DefinedPoint rf;
    Fallible<int, ember::BooleanError> built = ember::boolean_build(MA, MB, &p, &w, &bx, &rf);
    CHECK(built.ok());
    if (built.ok()) {
      w.ws.store.planes = p.supports;
      w.ws.store.prefix_count = p.support_count;
      w.ws.store.used = p.support_count;
      w.ws.store.capacity = p.support_capacity;
      ember::PlaneArrays pl; pl.edges = p.edges; pl.supports = p.supports;
      ember::Soup sp; sp.faces = w.soup_faces; sp.count = built.value(); sp.dim = kBoolDim;
      std::int64_t wr[kBoolDim] = {0, 0};
      ember::LocalContext c;
      c.soup = sp; c.pl = pl; c.box = bx; c.reference = rf; c.w_ref = wr; c.dim = kBoolDim;
      const long long ftot = static_cast<long long>(built.value());
      const auto run = [&](int p0, int b0) {
        o.poly_count = p0; o.bound_count = b0;
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        return ember::cell_execute(c, MA.count, ftot, ember::BoolOp::unite,
                                   ember::BooleanPass::count, a6_budget(), &p, &w, &o, &d, &f);
      };
      // ★ 失敗の段まで見る（入口契約の build 段の判定を流用しない）
      const auto over = [&](const Fallible<int, ember::BooleanError>& r) {
        return !r.ok() && r.has_error(ember::BooleanError::insufficient_capacity) &&
               f.has_stage && f.stage == ember::BooleanStage::output;
      };
      bool all = true;
      const auto note = [&](bool ok_) { all = all && ok_; return ok_; };
      // ★ 番人: 同じ入力がゼロ開始では成功し、出力が正であること
      {
        Fallible<int, ember::BooleanError> r = run(0, 0);
        const bool v = r.ok() && o.poly_count > 0 && o.bound_count > 0;
        CHECK(v); note(v);
      }
      // (p1) 多角形の累計が上限
      {
        Fallible<int, ember::BooleanError> r = run(2147483647, 0);
        const bool v = over(r) && o.poly_count == 2147483647 && o.bound_count == 0;
        CHECK(v); note(v);
      }
      // (p2) 境界の累計が上限（★ 葉の境界は 3 本以上なので、残り 2 では必ず溢れる）
      {
        Fallible<int, ember::BooleanError> r = run(0, 2147483645);
        const bool v = over(r) && o.poly_count == 0 && o.bound_count == 2147483645;
        CHECK(v); note(v);
      }
      if (all) bump("a6_cell_append_limits");
    }
  }

  // ---- U1/U3: 一般葉入口の【入口契約】が破れていれば invalid_input で拒否する ----
  //
  // ★ 索引の意味が違うと、失敗せずに幾何が壊れる。だから入口で落とす。
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(4, 4, 4, 6, 6, 6, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    env.opolys.assign(4096, ember::OutputPolygon());
    env.obk.assign(65536, BoundKind::support);
    env.obi.assign(65536, -1);
    ember::PlanePools p; ember::OutputSoup o; ember::BooleanWork w;
    ember::BooleanDiagnostics d; ember::BooleanFailure f;
    a6_bind(&env, &p, &w, &o);
    ember::Box bx; ember::DefinedPoint rf;
    Fallible<int, ember::BooleanError> built = ember::boolean_build(MA, MB, &p, &w, &bx, &rf);
    CHECK(built.ok());
    if (built.ok()) {
      w.ws.store.planes = p.supports;
      w.ws.store.prefix_count = p.support_count;
      w.ws.store.used = p.support_count;
      w.ws.store.capacity = p.support_capacity;
      ember::PlaneArrays pl; pl.edges = p.edges; pl.supports = p.supports;
      ember::Soup sp; sp.faces = w.soup_faces; sp.count = built.value(); sp.dim = kBoolDim;
      std::int64_t wr[kBoolDim] = {0, 0};
      ember::LocalContext c;
      c.soup = sp; c.pl = pl; c.box = bx; c.reference = rf; c.w_ref = wr; c.dim = kBoolDim;

      // ★ faces_total は【大域の総面数】。この試験は 1 セル＝全面なので sp.count と同値になる。
      const long long ftot = static_cast<long long>(sp.count);
      const auto call_ft = [&](const ember::LocalContext& cc, int fa, long long ft) {
        o.poly_count = 0; o.bound_count = 0;
        // ★ 契約 (14): diag / fail を戻すのは呼出側である。
        //   ★ cell_execute は戻さないので、ここで戻さないと【不定値を加算する】。
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        return ember::cell_execute(cc, fa, ft, ember::BoolOp::unite, ember::BooleanPass::count,
                                   a6_budget(), &p, &w, &o, &d, &f);
      };
      const auto call = [&](const ember::LocalContext& cc, int fa) { return call_ft(cc, fa, ftot); };
      // ★ 契約違反は invalid_input で、しかも段は build（＝ 材料の不備）であること。
      //   ★ 段まで見ないと「別の理由で落ちた」を見逃す。
      const auto bad = [&](const Fallible<int, ember::BooleanError>& r) {
        return !r.ok() && r.has_error(ember::BooleanError::invalid_input) && f.has_stage &&
               f.stage == ember::BooleanStage::build;
      };
      const auto cap = [&](const Fallible<int, ember::BooleanError>& r) {
        return !r.ok() && r.has_error(ember::BooleanError::insufficient_capacity) && f.has_stage &&
               f.stage == ember::BooleanStage::build;
      };
      bool all = true;
      // ★★ 下の各検出器に付けた「削っても緑のまま」「単独の検出器になっている」という注は、
      //   すべて【導出】である（発火順をコードで辿った結果）。★ 変異は【流していない】。
      //   ★ ビルド・試験が承認されたら、実際に変異を流して確かめること。
      // ★ この試験主体の CHECK は【文マクロ】である（値を持たない）。
      //   ★ 判定を先に取ってから CHECK を文として呼ぶ（test_tool.cpp の式マクロと形が違う）。
      const auto note = [&](bool ok_) { all = all && ok_; return ok_; };
      // (a) 正の基準: 契約を満たせば成功する
      { const bool v = call(c, MA.count).ok(); CHECK(v); note(v); }
      // (b) dim != 2（★ 多入力への読み替えを拒む）
      { ember::LocalContext x = c; x.dim = 3; const bool v = bad(call(x, MA.count)); CHECK(v); note(v); }
      // (c) faces_a が範囲外（★ 上限は【大域の総面数】であって、セルの面片数ではない）
      { const bool v = bad(call(c, -1)); CHECK(v); note(v); }
      { const bool v = bad(call_ft(c, sp.count + 1, ftot)); CHECK(v); note(v); }
      // (c3) faces_total が faces_a を下回る
      //   ★ これは【冗長な対照】である。この検査を外しても、続く id の範囲検査が
      //     同じ invalid_input を返す。(c) の 2 本目が単独の検出器になっている［導出］。
      { const bool v = bad(call_ft(c, MA.count, static_cast<long long>(MA.count) - 1));
        CHECK(v); note(v); }
      // (d) support_index が奇数（★ 反転が +1 にある、という契約が崩れる）
      {
        const int keep = w.soup_faces[0].support_index;
        w.soup_faces[0].support_index = keep + 1;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.soup_faces[0].support_index = keep;
      }
      // (d0) support_index が【負】（★ 範囲外読みへ進む形。奇数の対照では殺せない）
      {
        const int keep = w.soup_faces[0].support_index;
        w.soup_faces[0].support_index = -2;   // ★ 偶数なので (d) では落ちない
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.soup_faces[0].support_index = keep;
      }
      // (d2) support_index の反転がプールの外
      {
        const int keep = w.soup_faces[0].support_index;
        // ★ 【偶数】にしておく。奇数だと (d) の検査で落ちてしまい、範囲の検査を殺せない。
        w.soup_faces[0].support_index = p.support_count + (p.support_count % 2);
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.soup_faces[0].support_index = keep;
      }
      // (e) 前置和と境界数が合わない
      //   ★【末尾の番兵】を動かす。★ 途中を動かすと、後続の面で反転参照列の
      //     【内容照合】が先に発火し、本数の検査を製品から削っても緑のままになる。
      //     末尾なら後続が無いので、本数の検査だけが発火する。
      {
        const int keep = w.face_bound_begin[sp.count];
        w.face_bound_begin[sp.count] = keep + 1;   // ★ 最後の面だけ 4 本になる
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.face_bound_begin[sp.count] = keep;
      }
      // (e2) 前置和が境界配列の外
      //   ★ 前置和は正しいまま【容量の側】を 1 つ縮める。★ 前置和をずらすと、
      //     容量の検査を削ったときに配列外を読む（＝ 緑赤がメモリ内容次第になる）。
      {
        const int keep = w.bound_capacity;
        w.bound_capacity = 3 * sp.count - 1;   // ★ 最後の面の終端だけが外に出る
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.bound_capacity = keep;
      }
      // (e4) 反転参照列の中身が、その面の境界とずれている（★ 本数だけでは検出できない）
      {
        const int keep = w.face_edge_ref[0].index;
        w.face_edge_ref[0].index = keep + 2;   // ★ 別の辺平面を指す（範囲内のまま）
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.face_edge_ref[0].index = keep;
      }
      // (e7) 反転参照列の【種別】が、その面の境界とずれている
      {
        const BoundKind keep = w.face_edge_ref[0].kind;
        w.face_edge_ref[0].kind = BoundKind::support;   // ★ 実際の境界は edge
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.face_edge_ref[0].kind = keep;
      }
      // (e5) 反転参照列の反転索引がプールの外
      {
        const int keep = w.face_edge_ref[0].index_neg;
        w.face_edge_ref[0].index_neg = p.edge_count;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.face_edge_ref[0].index_neg = keep;
      }
      // (e6) 反転参照列の配列が無い
      {
        ember::CutPlaneRef* keep = w.face_edge_ref;
        w.face_edge_ref = nullptr;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.face_edge_ref = keep;
      }
      // (f) 元面 ID が範囲外（★ 上限は faces_total）
      {
        const long long keep = w.soup_faces[0].id;
        w.soup_faces[0].id = ftot;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.soup_faces[0].id = keep;
      }
      // (f2) ★ 元面 ID が【重複】する（bsp.hpp:596 の t_id > other_id が壊れる）
      {
        const long long keep = w.soup_faces[1].id;
        w.soup_faces[1].id = w.soup_faces[0].id;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.soup_faces[1].id = keep;
      }
      // (g) 境界が 3 本未満
      //   ★【最後の面】を 2 本にする。番兵を 1 つ詰めれば本数は整合するので、
      //     本数の検査でも内容照合でもなく「3 本未満」の検査だけが発火する。
      //     ★ この検査を削ると bsp_init が arrangement_failed を返す（invalid_input ではない）ので、
      //       bad() が偽になって試験が赤くなる ＝ 単独の検出器になっている［導出］。
      {
        const int last = sp.count - 1;
        const int keep = w.soup_faces[last].bounds.count;
        const int ks = w.face_bound_begin[sp.count];
        w.soup_faces[last].bounds.count = 2;
        w.face_bound_begin[sp.count] = ks - 1;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.soup_faces[last].bounds.count = keep;
        w.face_bound_begin[sp.count] = ks;
      }
      // (h) 面数が作業域の上限を超える（★ 容量不足であることまで見る）
      {
        const int keep = w.face_capacity;
        w.face_capacity = sp.count - 1;
        const bool v = cap(call(c, MA.count)); CHECK(v); note(v);
        w.face_capacity = keep;
      }
      // (i) 前置和の配列が無い
      {
        int* keep = w.face_bound_begin;
        w.face_bound_begin = nullptr;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.face_bound_begin = keep;
      }
      // (j) 契約 (11): ctx の平面配列が pools と別物（★ 索引の意味がずれる）
      {
        std::vector<SupportPlane> other(static_cast<std::size_t>(p.support_capacity),
                                        env.sup[0]);
        ember::LocalContext x = c;
        x.pl.supports = other.data();
        // ★ 平面ストアも一緒に移す。★ そうしないと、契約 (11) の検査を製品から削ったとき、
        //   後ろにある契約 (10)（ストアが ctx.pl.supports を指すこと）が代わりに発火し、
        //   この検出器が死ぬ（＝ 削っても緑のまま）。
        SupportPlane* keep = w.ws.store.planes;
        w.ws.store.planes = other.data();
        const bool v = bad(call(x, MA.count)); CHECK(v); note(v);
        w.ws.store.planes = keep;
      }
      // (k) 契約 (10): 平面ストアが ctx.pl.supports を指していない
      {
        SupportPlane* keep = w.ws.store.planes;
        w.ws.store.planes = nullptr;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.ws.store.planes = keep;
      }
      // (k2) 平面ストアの使用数が容量を超えている
      {
        const int keep = w.ws.store.used;
        w.ws.store.used = w.ws.store.capacity + 1;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.ws.store.used = keep;
      }
      // (n) boolean_build の【演算前】の境界容量検査（★ cell_execute ではなく組立て側）
      //   ★ 3 * total 本ぶんの境界が要る。容量を 1 つ減らせばそこだけが発火する。
      {
        const int keep = w.bound_capacity;
        w.bound_capacity = 3 * sp.count - 1;
        ember::Box bx2; ember::DefinedPoint rf2;
        Fallible<int, ember::BooleanError> rb = ember::boolean_build(MA, MB, &p, &w, &bx2, &rf2);
        const bool v = !rb.ok() && rb.has_error(ember::BooleanError::insufficient_capacity);
        CHECK(v); note(v);
        w.bound_capacity = keep;
      }
      // ---- ★ R2: 固定前置（巻戻し先）と追記開始状態の対照 ------------------------
      // (q1) 巻戻し先が不変前置とずれている（★ 入力の支持平面が補助平面に上書きされ得る）
      {
        const int kp = w.ws.store.prefix_count, ku = w.ws.store.used;
        w.ws.store.prefix_count = p.support_count - 1;
        w.ws.store.used = p.support_count - 1;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.ws.store.prefix_count = kp; w.ws.store.used = ku;
      }
      // (q2) 同じ配列なのに store だけが過大な容量を主張する（★ 配列の外へ書く）
      {
        const int kc = w.ws.store.capacity;
        w.ws.store.capacity = p.support_capacity + 1;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        w.ws.store.capacity = kc;
      }
      // (q3) 箱の面が不変前置の外（★ 巻戻し後に無効になる索引）
      {
        ember::LocalContext x = c;
        x.box.face[0] = p.support_count;
        const bool v = bad(call(x, MA.count)); CHECK(v); note(v);
      }
      // (q4) 参照点の定義平面が不変前置の外
      {
        ember::LocalContext x = c;
        x.reference.def[0] = p.support_count;
        const bool v = bad(call(x, MA.count)); CHECK(v); note(v);
      }
      // (q5) 契約 (15): 辺プールの件数が容量を超えている（★ 索引の算術より先に見る）
      {
        const int kc = p.edge_capacity;
        p.edge_capacity = p.edge_count - 1;
        const bool v = bad(call(c, MA.count)); CHECK(v); note(v);
        p.edge_capacity = kc;
      }
      // (q6) 契約 (16): 追記の開始件数が負（★ 空セルの早期 return より前に落ちること）
      {
        ember::LocalContext x = c;
        x.soup.count = 0;   // ★ 空セルでも落ちる ＝ 検査が早期 return より前にある証拠
        o.poly_count = -1; o.bound_count = 0;
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        Fallible<int, ember::BooleanError> r = ember::cell_execute(
            x, MA.count, ftot, ember::BoolOp::unite, ember::BooleanPass::count, a6_budget(),
            &p, &w, &o, &d, &f);
        const bool v = bad(r); CHECK(v); note(v);
        o.poly_count = 0; o.bound_count = 0;
      }
      // (q7) 契約 (16): fill 走査の開始件数が容量を超えている
      //   ★ count 走査は容量 0 でも数えるので、この関係を count へ強制しないこと
      {
        o.poly_count = o.poly_capacity + 1; o.bound_count = 0;
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        Fallible<int, ember::BooleanError> rfill = ember::cell_execute(
            c, MA.count, ftot, ember::BoolOp::unite, ember::BooleanPass::fill, a6_budget(),
            &p, &w, &o, &d, &f);
        const bool v1 = bad(rfill);
        // ★ 同じ開始件数でも count 走査は入口で落ちない（★ 対照）
        o.poly_count = o.poly_capacity + 1; o.bound_count = 0;
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        Fallible<int, ember::BooleanError> rcnt = ember::cell_execute(
            c, MA.count, ftot, ember::BoolOp::unite, ember::BooleanPass::count, a6_budget(),
            &p, &w, &o, &d, &f);
        const bool v2 = rcnt.ok();
        const bool v = v1 && v2; CHECK(v); note(v);
        o.poly_count = 0; o.bound_count = 0;
      }
      // (q8) 契約 (16): fill 走査の開始【境界数】が容量を超えている
      {
        o.poly_count = 0; o.bound_count = o.bound_capacity + 1;
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        Fallible<int, ember::BooleanError> r = ember::cell_execute(
            c, MA.count, ftot, ember::BoolOp::unite, ember::BooleanPass::fill, a6_budget(),
            &p, &w, &o, &d, &f);
        const bool v = bad(r); CHECK(v); note(v);
        o.poly_count = 0; o.bound_count = 0;
      }
      // (q9) 契約 (16): 追記の開始【境界数】が負
      {
        ember::LocalContext x = c;
        x.soup.count = 0;
        o.poly_count = 0; o.bound_count = -1;
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        Fallible<int, ember::BooleanError> r = ember::cell_execute(
            x, MA.count, ftot, ember::BoolOp::unite, ember::BooleanPass::count, a6_budget(),
            &p, &w, &o, &d, &f);
        const bool v = bad(r); CHECK(v); note(v);
        o.poly_count = 0; o.bound_count = 0;
      }
      // ★★ ここまでで【単独の検出器を作れなかった】枝:
      //   契約 (15) の support 側 3 項（契約 (10) の store 容量検査と同じ誤りを返すため）、
      //   `poly_capacity < 0` / `bound_capacity < 0`（負容量は他の検査が先に拾う）、
      //   `b1 < b0` と前置和が負（外すと配列外読みになるので検出器に適さない）。
      //   ★ 「多重防護」であって「検査されている」ではない。docs/IMPL.md に一覧を置く。
      // (m) 契約 (13): ctx.w_ref が無い
      {
        ember::LocalContext x = c;
        x.w_ref = nullptr;
        const bool v = bad(call(x, MA.count)); CHECK(v); note(v);
      }
      // (l) 空のセルは【累計】を返す（★ 0 を返すとセルをまたいだ集計が壊れる）
      {
        ember::LocalContext x = c;
        x.soup.count = 0;
        o.poly_count = 7; o.bound_count = 21;   // ★ 追記の途中を模す
        ember::boolean_diag_reset(&d);
        ember::boolean_failure_reset(&f);
        Fallible<int, ember::BooleanError> r = ember::cell_execute(
            x, MA.count, ftot, ember::BoolOp::unite, ember::BooleanPass::count, a6_budget(),
            &p, &w, &o, &d, &f);
        const bool v = r.ok() && r.value() == 7 && o.poly_count == 7 && o.bound_count == 21;
        CHECK(v); note(v);
      }
      if (all) bump("a6_cell_entry_contract");
    }
  }

  // ---- R1: 件数がずれたら scan_mismatch で未公開に終わる ------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(4, 4, 4, 6, 6, 6, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanWork w;
    ember::BooleanDiagnostics d;
    ember::BooleanFailure f;
    // ★ 器を先に作り直してから束ねる（束ねた後に assign するとポインタが無効になる）
    env.opolys.assign(64, ember::OutputPolygon());
    env.obk.assign(256, BoundKind::support);
    env.obi.assign(256, -1);
    a6_bind(&env, &pools, &w, &out);
    // ★ 容量は器の大きさそのもの（64 / 256）。直前のケースの残りに依存させない
    const bool cap_bound = (out.poly_capacity == 64 && out.bound_capacity == 256);
    CHECK(cap_bound);
    // ★ わざと 1 件多い期待を渡す（容量は足りているので事前検査は通る）
    ember::BooleanCounts wrong;
    wrong.poly_count = 25;
    wrong.bound_count = 75;
    Fallible<ember::BooleanCounts, ember::BooleanError> r = ember::boolean_publish(
        MA, MB, ember::BoolOp::unite, a6_budget(), wrong, &pools, &w, &out, &d, &f);
    CHECK(!r.ok());
    const bool mism = !r.ok() && r.has_error(ember::BooleanError::scan_mismatch) &&
                      out.poly_count == 0 && out.bound_count == 0 && f.has_stage &&
                      f.stage == ember::BooleanStage::finalize;
    CHECK(mism);
    if (cap_bound && mism) bump("a6_scan_mismatch");
    // ★ 縮めた器はこのブロック内に閉じる（次の対照へ小さい容量を持ち越さない）
    env.opolys.assign(4096, ember::OutputPolygon());
    env.obk.assign(65536, BoundKind::support);
    env.obi.assign(65536, -1);
  }

  // ---- R5: A5 側の失敗原因（GenerationError）が保たれる -------------------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(4, 4, 4, 6, 6, 6, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanWork w;
    ember::BooleanDiagnostics d;
    ember::BooleanFailure f;
    a6_bind(&env, &pools, &w, &out);
    w.ws.point_capacity = 0;  // ★ A5 の入口が insufficient_capacity で落ちる
    Fallible<int, ember::BooleanError> r =
        ember::boolean_execute(MA, MB, ember::BoolOp::unite, ember::BooleanPass::count,
                               a6_budget(), &pools, &w, &out, &d, &f);
    CHECK(!r.ok());
    const bool cf = !r.ok() && r.has_error(ember::BooleanError::classification_failed) &&
                    f.has_gen && f.gen == GenerationError::insufficient_capacity && f.has_stage &&
                    f.stage == ember::BooleanStage::classification;
    CHECK(cf);
    if (cf) bump("a6_fail_generation_cause");
  }

  // ---- R5: BspError::bound_capacity で全体が失敗し、元の原因が残る -------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 4, 4, 4, &A);
    a6_box(2, 0, 0, 6, 4, 4, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanWork w;
    ember::BooleanDiagnostics d;
    ember::BooleanFailure f;
    a6_bind(&env, &pools, &w, &out);
    w.arena.bound_capacity = 4;  // ★ 境界列が足りない（出力容量とは別の失敗）
    Fallible<int, ember::BooleanError> r =
        ember::boolean_execute(MA, MB, ember::BoolOp::unite, ember::BooleanPass::count,
                               a6_budget(), &pools, &w, &out, &d, &f);
    CHECK(!r.ok());
    const bool ar = !r.ok() && r.has_error(ember::BooleanError::arrangement_failed);
    CHECK(ar);
    // ★ 元の原因（BspError）が保持されている
    CHECK(f.has_bsp && f.bsp == BspError::bound_capacity);
    CHECK(f.has_stage && f.stage == ember::BooleanStage::arrangement);
    if (ar && f.has_bsp && f.bsp == BspError::bound_capacity && f.has_stage &&
        f.stage == ember::BooleanStage::arrangement)
      bump("a6_fail_bound_capacity");
  }

  // ---- R6: 分割された葉が反転して出ること ---------------------------------------
  //
  // A = [0,4]^3 から、貫通する角柱 B = [1,3]x[1,3]x[-1,5] を引く。
  // B の側面は A の z=0 / z=4 で切られ、その中の葉が (in,out) で反転して出る。
  // ★ ここは【機構の被覆】だけを見る（幾何の期待値は置かない）。
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 4, 4, 4, &A);
    a6_box(1, 1, -1, 3, 3, 5, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanDiagnostics d;
    int c1 = -1;
    const bool ran = a6_run(&env, MA, MB, ember::BoolOp::subtract, &pools, &out, &d, &c1);
    CHECK(ran);
    CHECK(d.flipped_split >= 1);  // ★ 分割された葉が反転して出ている
    // 反転した分割葉の巡回順が、その支持法線に対して正であること
    // ★ F2: 診断だけが正で【検査 0 枚】を通さないよう、実際に検査し終えた枚数を数える。
    //   公開出力で「支持索引が奇数（反転）」かつ「support 境界を持つ（分割）」枚数は、
    //   製品側の flipped_split の加算条件そのものなので、一致しなければならない。
    bool ok_orient = ran;
    std::int64_t n_flip_split = 0;
    for (int i = 0; i < out.poly_count && ok_orient; ++i) {
      if ((out.polys[i].support_index & 1) == 0) continue;  // 反転していない
      bool has_support = false;
      for (int k = 0; k < out.polys[i].bounds_count; ++k)
        if (out.bound_kind[out.polys[i].bounds_begin + k] == BoundKind::support)
          has_support = true;
      if (!has_support) continue;
      std::vector<std::array<Q, 3>> pts;
      if (!a6_poly_points(out, i, pools, &env.jwork, &pts)) { ok_orient = false; break; }
      const oracle::PlaneRef pr = plane_ref_of(pools.supports[out.polys[i].support_index]);
      // ★ 桁溢れで黙って別の法線にならないよう、範囲を確かめてから落とす
      if (!mpz_fits_slong_p(pr.a.v) || !mpz_fits_slong_p(pr.b.v) || !mpz_fits_slong_p(pr.c.v)) {
        ok_orient = false;
        break;
      }
      std::int64_t n[3] = {mpz_get_si(pr.a.v), mpz_get_si(pr.b.v), mpz_get_si(pr.c.v)};
      Q m;
      a6_measure(pts, n, &m);
      if (mpq_sgn(m.v) <= 0) { ok_orient = false; break; }
      n_flip_split += 1;  // ★ ここまで通った枚数だけを数える
    }
    CHECK(ok_orient);
    const bool flip_split_ok = ran && ok_orient && n_flip_split > 0 &&
                               n_flip_split == d.flipped_split;
    CHECK(flip_split_ok);
    if (flip_split_ok) bump("a6_flipped_split");
  }

  // ---- 負の対照 1: 出力の容量が足りなければ未公開のまま失敗する ----------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 2, 2, 2, &A);
    a6_box(4, 4, 4, 6, 6, 6, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanWork w;
    a6_bind(&env, &pools, &w, &out);
    // ★ 直前のケースが器を縮めている可能性があるので、両方の容量を明示で置く
    //   （1 枚（境界 3 枚）は書けて、2 枚目で落ちる形に固定する）
    out.poly_capacity = 1;
    out.bound_capacity = 3;
    ember::BooleanDiagnostics d;
    ember::BooleanFailure f;
    Fallible<int, ember::BooleanError> r =
        ember::boolean_execute(MA, MB, ember::BoolOp::unite, ember::BooleanPass::fill, a6_budget(),
                               &pools, &w, &out, &d, &f);
    CHECK(!r.ok());
    const bool cap = !r.ok() && r.has_error(ember::BooleanError::insufficient_capacity);
    CHECK(cap);
    // ★ 先行書込みの痕跡が残っていること（低水準の入口は巻き戻さない）
    CHECK(out.poly_count == 1);
    const bool low_stage = f.has_stage && f.stage == ember::BooleanStage::output;
    CHECK(low_stage);
    // ★ 公開手順を通すと、同じ入力で【未公開】で終わる（部分出力を読ませない）
    // ★ 事前検査を通る期待件数にして、【充填して 1 枚書いた後】に落ちる経路を通す
    //   （24/72 だと事前検査で止まり、巻き戻しの経路が 1 度も通らない）
    ember::BooleanCounts want;
    want.poly_count = 1;
    want.bound_count = 3;
    ember::OutputSoup out2;
    ember::BooleanWork w2;
    ember::BooleanDiagnostics d2b;
    ember::BooleanFailure f2b;
    ember::boolean_diag_reset(&d2b);
    ember::boolean_failure_reset(&f2b);
    // ★ F3: 器を作り直してから束ね、【この呼出しの前】に識別可能な印を置く。
    //   前の走査が残した値を「この呼出しが書いた」と読み違えないため。
    env.opolys.assign(4, ember::OutputPolygon());
    env.obk.assign(16, BoundKind::support);
    env.obi.assign(16, -1);
    a6_bind(&env, &pools, &w2, &out2);
    out2.poly_capacity = 1;
    out2.bound_capacity = 3;
    env.opolys[static_cast<std::size_t>(0)].support_index = -999;
    env.opolys[static_cast<std::size_t>(0)].bounds_begin = -999;
    env.opolys[static_cast<std::size_t>(0)].bounds_count = -999;
    for (int k = 0; k < 3; ++k) env.obi[static_cast<std::size_t>(k)] = -777;
    Fallible<ember::BooleanCounts, ember::BooleanError> rp = ember::boolean_publish(
        MA, MB, ember::BoolOp::unite, a6_budget(), want, &pools, &w2, &out2, &d2b, &f2b);
    CHECK(!rp.ok());
    // ★ 充填で 1 枚書いた後に容量不足で落ちる。段階は output で、
    //   失敗分岐が両件数を 0 へ戻す（finalize ではない）
    //   （★ 失敗理由・段階・両件数 0 を 1 つの真偽値にまとめ、CHECK と番人でそろえる）
    const bool unpub = !rp.ok() && rp.has_error(ember::BooleanError::insufficient_capacity) &&
                       f2b.has_stage && f2b.stage == ember::BooleanStage::output &&
                       out2.poly_count == 0 && out2.bound_count == 0;
    CHECK(unpub);
    // ★ この呼出し自身の【先行書込み】が残っていること（件数だけが 0 に戻る）
    //   ★ 器への参照は内側スコープに閉じる（下の assign で無効になるため）
    bool wrote_before_fail = false;
    {
      const ember::OutputPolygon& p0 = env.opolys[static_cast<std::size_t>(0)];
      wrote_before_fail =
          p0.support_index >= 0 && p0.bounds_begin == 0 && p0.bounds_count == 3 &&
          env.obi[static_cast<std::size_t>(0)] != -777 &&
          env.obi[static_cast<std::size_t>(1)] != -777 &&
          env.obi[static_cast<std::size_t>(2)] != -777;
    }
    CHECK(wrote_before_fail);
    if (cap && low_stage && out.poly_count == 1 && unpub && wrote_before_fail)
      bump("a6_fail_capacity");
    // ★ 縮めた器はこのブロック内に閉じる（次の対照へ小さい容量を持ち越さない）。
    //   ★ 索引は -1（無効値）で埋める。0 は有効な索引なので番兵にならない。
    env.opolys.assign(4096, ember::OutputPolygon());
    env.obk.assign(65536, BoundKind::support);
    env.obi.assign(65536, -1);
  }

  // ---- 負の対照 2: 予算を絞ると exhausted になり、全体が失敗する ---------------
  {
    std::vector<A6Tri> A, B;
    a6_box(0, 0, 0, 4, 4, 4, &A);
    a6_box(2, 0, 0, 6, 4, 4, &B);
    ember::MeshInput MA, MB;
    MA.tris = A.data(); MA.count = static_cast<int>(A.size());
    MB.tris = B.data(); MB.count = static_cast<int>(B.size());
    ember::PlanePools pools;
    ember::OutputSoup out;
    ember::BooleanWork w;
    a6_bind(&env, &pools, &w, &out);
    // ★ 直前のケースの器の残りサイズに依存させない（両方の容量を明示で置く）。
    //   ★ ここは exhausted で落ちる想定だが、容量不足に化けて別の失敗になるのを防ぐ。
    out.poly_capacity = static_cast<int>(env.opolys.size());
    out.bound_capacity = static_cast<int>(env.obk.size());
    CandidateBudget tight = a6_budget();
    tight.interior_candidates = 1;
    tight.attempts_per_vertex = 1;
    tight.path_candidates = 1;
    ember::BooleanDiagnostics d;
    ember::BooleanFailure f;
    Fallible<int, ember::BooleanError> r =
        ember::boolean_execute(MA, MB, ember::BoolOp::unite, ember::BooleanPass::fill, tight,
                               &pools, &w, &out, &d, &f);
    // ★ 予算 1 では段 1 の内点が 1 個・経路 1 本しか試せず、軸経路は分母が大きすぎて
    //   not_representable になる。したがって exhausted で全体が失敗する（導出）。
    //   ★ 別の失敗（classification_failed など）に落ちたら、それは発見として落とす。
    CHECK(!r.ok());
    const bool ex = !r.ok() && r.has_error(ember::BooleanError::exhausted_leaf);
    CHECK(ex);
    const bool low_stage2 = f.has_stage && f.stage == ember::BooleanStage::classification;
    CHECK(low_stage2);
    // ★ 公開手順でも【未公開】で終わる
    ember::BooleanCounts want2;
    want2.poly_count = 0;
    want2.bound_count = 0;
    ember::OutputSoup out3;
    ember::BooleanWork w3;
    ember::BooleanDiagnostics d3;
    ember::BooleanFailure f3;
    ember::boolean_diag_reset(&d3);
    ember::boolean_failure_reset(&f3);
    a6_bind(&env, &pools, &w3, &out3);
    out3.poly_capacity = static_cast<int>(env.opolys.size());
    out3.bound_capacity = static_cast<int>(env.obk.size());
    Fallible<ember::BooleanCounts, ember::BooleanError> rp2 = ember::boolean_publish(
        MA, MB, ember::BoolOp::unite, tight, want2, &pools, &w3, &out3, &d3, &f3);
    CHECK(!rp2.ok());
    // ★ F3: 公開呼出し【自身】の失敗理由・段階・両件数 0 を 1 つにまとめる
    const bool unpub2 = !rp2.ok() && rp2.has_error(ember::BooleanError::exhausted_leaf) &&
                        f3.has_stage && f3.stage == ember::BooleanStage::classification &&
                        out3.poly_count == 0 && out3.bound_count == 0;
    CHECK(unpub2);
    if (ex && low_stage2 && unpub2) bump("a6_fail_exhausted");
  }
}

static void a5_generate() {
  namespace dg = detail_a5g;

  // ---- T1: 補助平面の製品入口（範囲 → 零法線の順）-----------------------------
  {
    const BoundedInt<56> N = Entry::normal_limit_n();
    const BoundedInt<83> D = Entry::plane_offset_limit_d();
    const BoundedInt<56> zero56;
    // 1. ちょうど N と D は通る
    {
      auto r = Entry::make_plane(N, zero56, zero56, D);
      CHECK(r.ok());
      if (r.ok()) bump("a5g_entry_range");
    }
    // 2. N+1 は範囲外
    {
      BoundedInt<1> one;
      CHECK(BoundedInt<1>::try_from_i64(1, one));
      const BoundedInt<57> np1 = add(N, one);
      auto r = Entry::make_plane(np1, BoundedInt<57>(), BoundedInt<57>(), D);
      CHECK(!r.ok());
      if (!r.ok()) CHECK(r.has_error(PlaneEntryError::out_of_range));
    }
    // 3. D+1 は範囲外
    {
      BoundedInt<1> one;
      CHECK(BoundedInt<1>::try_from_i64(1, one));
      const BoundedInt<84> dp1 = add(D, one);
      auto r = Entry::make_plane(N, zero56, zero56, dp1);
      CHECK(!r.ok());
      if (!r.ok()) CHECK(r.has_error(PlaneEntryError::out_of_range));
    }
    // 4. 零法線 ＋ D+1 は【範囲が優先】
    {
      BoundedInt<1> one;
      CHECK(BoundedInt<1>::try_from_i64(1, one));
      const BoundedInt<84> dp1 = add(D, one);
      auto r = Entry::make_plane(zero56, zero56, zero56, dp1);
      CHECK(!r.ok());
      if (!r.ok()) CHECK(r.has_error(PlaneEntryError::out_of_range));
    }
    // 5. 零法線（範囲は満たす）は degenerate_plane
    {
      auto r = Entry::make_plane(zero56, zero56, zero56, D);
      CHECK(!r.ok());
      if (!r.ok()) {
        CHECK(r.has_error(PlaneEntryError::degenerate_plane));
        bump("a5g_entry_zero_normal");
      }
    }
    // 6. 高位肢が非零の範囲外値（縮小で黙って切り捨てられないこと）
    {
      BoundedInt<110> big;
      CHECK(BoundedInt<110>::try_from_i64(static_cast<std::int64_t>(1) << 60, big));
      auto r = Entry::make_plane(big, BoundedInt<110>(), BoundedInt<110>(), D);
      CHECK(!r.ok());
      if (!r.ok()) {
        CHECK(r.has_error(PlaneEntryError::out_of_range));
        bump("a5g_entry_high_limb");
      }
    }
  }

  // ---- T-FP / P3: 整数 → binary64 の自前変換と最終整数丸め ---------------------
  {
    const std::int64_t two53 = static_cast<std::int64_t>(1) << 53;
    struct Case { std::int64_t in; double want; };
    const Case cases[6] = {{two53 + 1, 9007199254740992.0},      // 同点 → 偶数側（2^53）
                           {two53 + 3, 9007199254740996.0},      // 同点 → 偶数側（2^53+4）
                           {two53, 9007199254740992.0},
                           {-(two53 + 1), -9007199254740992.0},
                           {12345, 12345.0},
                           {0, 0.0}};
    bool conv_ok = true;
    for (int i = 0; i < 6; ++i) {
      BoundedInt<196> v;
      const bool made = BoundedInt<196>::try_from_i64(cases[i].in, v);
      CHECK(made);
      const double got = made ? dg::int_to_double(v) : 0.0;
      CHECK(made && got == cases[i].want);
      if (!made || got != cases[i].want) conv_ok = false;
    }
    if (conv_ok) bump("a5g_conv_tie_even");  // ★ 一致したときだけ数える
    // 厳密に表せる大きい値（2^100）も往復する
    {
      BoundedInt<98> a;
      CHECK(BoundedInt<98>::try_from_i64(static_cast<std::int64_t>(1) << 50, a));
      const BoundedInt<196> b = mul(a, a);  // ★ mul の幅は A+C。98+98=196 でちょうど収まる
      const double got = dg::int_to_double(b);
      double want = 1.0;
      for (int i = 0; i < 100; ++i) want = want * 2.0;
      CHECK(got == want);
      if (got == want) bump("a5g_conv_exact");
    }
    // 最終整数丸め: 同点は 0 から遠ざける
    {
      std::int64_t out = 0;
      const double xs[6] = {0.5, -0.5, 2.5, -2.5, 62.0 / 9.0, 7.0 / 9.0};
      const std::int64_t want[6] = {1, -1, 3, -3, 7, 1};
      bool round_ok = true;
      for (int i = 0; i < 6; ++i) {
        const bool ok = dg::round_away_from_zero(xs[i], &out);
        CHECK(ok);
        CHECK(ok && out == want[i]);
        if (!ok || out != want[i]) round_ok = false;
      }
      if (round_ok) bump("a5g_round_away");
      // 範囲外・非有限は整数化しない
      // ★ C4 の検出器: 丸めてから範囲を見る（丸め前で弾く実装なら V+0.25 を落とす）
      {
        const double v = static_cast<double>(kCoordLimitV);
        std::int64_t got = 0;
        const bool in_ok = dg::round_away_from_zero(v + 0.25, &got);
        CHECK(in_ok);
        CHECK(in_ok && got == kCoordLimitV);
        std::int64_t got2 = 0;
        const bool out_ok = dg::round_away_from_zero(v + 0.75, &got2);
        CHECK(!out_ok);  // 丸めると V+1 になり範囲外
        std::int64_t got3 = 0;
        const bool neg_ok = dg::round_away_from_zero(-v - 0.25, &got3);
        CHECK(neg_ok && got3 == -kCoordLimitV);
        if (in_ok && got == kCoordLimitV && !out_ok && neg_ok) bump("a5g_round_after_rounding");
      }
      const bool r1 = dg::round_away_from_zero(static_cast<double>(kCoordLimitV) + 1.0, &out);
      const bool r2 = dg::round_away_from_zero(std::numeric_limits<double>::quiet_NaN(), &out);
      const bool r3 = dg::round_away_from_zero(std::numeric_limits<double>::infinity(), &out);
      CHECK(!r1 && !r2 && !r3);
      if (!r1 && !r2 && !r3) bump("a5g_round_range");
    }
  }

  // ---- T3: 台形の面積重心（頂点平均との取り違えを検出する）---------------------
  {
    std::vector<SupportPlane> v;
    v.reserve(16);
    bool ok = true;
    // 支持: z = 0（法線 +z）
    ok = ok && g_push_axis(&v, 2, 0, 1);
    // 境界（巡回順）: y >= 0 → x + 8y <= 20 → y <= 2 → x >= 0
    ok = ok && g_push_axis(&v, 1, 0, -1);
    if (ok) {  // x + 8y - 20 <= 0 を 3 点から作る
      const P3 a{20, 0, 0}, b{4, 2, 0}, c{20, 0, 1};
      ok = a5_push_plane3(&v, a, b, c);
    }
    ok = ok && g_push_axis(&v, 1, 2, 1);
    ok = ok && g_push_axis(&v, 0, 0, -1);
    CHECK(ok);
    if (ok) {
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx[4] = {1, 2, 3, 4};
      PolygonBounds pb;
      pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = v.data(); pb.count = 4;
      VertexSlot verts[8];
      Fallible<int, VertexEnumError> vr = enumerate_vertices(v[0], pb, verts, 8);
      CHECK(vr.ok());
      if (vr.ok()) {
        CHECK(vr.value() == 4);
        // 斜辺の向きが内部非正であることを、既知の内点 (1,1,0) で確かめる
        VertexSlot inside;
        CHECK(a5_point(1, 1, 0, &inside));
        if (inside.written())
          for (int i = 0; i < 4; ++i) CHECK(classify(inside.point(), v[bidx[i]]) < 0);
        const int axis = detail_a5g::main_axis_of(v[0]);
        CHECK(axis == 2);  // 法線 +z
        double c3[3];
        CHECK(detail_a5g::centroid_candidate(verts, vr.value(), axis, c3));
        std::int64_t r3[3] = {0, 0, 0};
        for (int i = 0; i < 3; ++i) CHECK(detail_a5g::round_away_from_zero(c3[i], &r3[i]));
        // ★ 面積重心 (62/9, 7/9) → (7,1)。頂点平均は (6,1) なので、取り違えを検出する。
        CHECK(r3[0] == 7 && r3[1] == 1 && r3[2] == 0);
        if (r3[0] == 7 && r3[1] == 1) bump("a5g_centroid_trapezoid");
      }
    }
  }

  // ---- T2: 拡大・オフセットした平面（点が元の半空間の厳密内部へ入る）-----------
  {
    std::vector<SupportPlane> v;
    v.reserve(16);
    bool ok = g_push_axis(&v, 0, 0, -1);  // -x <= 0（内部は x >= 0）
    ok = ok && g_push_axis(&v, 1, 0, 1);  // y = 0
    ok = ok && g_push_axis(&v, 2, 0, 1);  // z = 0
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      v.resize(static_cast<std::size_t>(prefix) + 8, v[0]);
      Workspace ws;
      ws.store.planes = v.data();
      ws.store.prefix_count = prefix;
      ws.store.used = prefix;
      ws.store.capacity = static_cast<int>(v.size());
      ws.points = nullptr; ws.point_capacity = 0;
      ws.vertices = nullptr; ws.vertex_capacity = 0;
      ws.segs = nullptr; ws.seg_capacity = 0;
      ws.w = nullptr; ws.w_capacity = 0;
      int k_used = -1;
      const int at = detail_a5g::push_scaled_offset_max_k(&ws, v[0], 1, &k_used);
      CHECK(at >= 0);
      CHECK(k_used == 54);  // |n| = 1 なので 2^54 <= N < 2^55
      if (at >= 0) {
        VertexSlot slot;
        CHECK(detail_a5g::make_point(&ws, at, 1, 2, &slot));
        if (slot.written()) {
          // 点 (1/2^54, 0, 0) は元の半空間の【厳密内部】
          CHECK(classify(slot.point(), v[0]) < 0);
          CHECK(classify(slot.point(), ws.store.planes[at]) == 0);
          bump("a5g_scaled_offset");
        }
      }
    }
  }

  // ---- T4-G: 単位正方形の葉を、生成した内点と置換経路で分類する -----------------
  //
  // 丸め重心 (0.5,0.5) は 0 から遠ざける規則で (1,1) ＝ 角なので棄却され、
  // 代替内点（境界 2 枚を 2^54 倍して +1）が採られる。h = 2^-54。
  // 経路は r=(x=0,y=0,z=1) → s=(2^54x-1, 2^54y-1, z=0)。最終区間だけが表面終点。
  {
    std::vector<SupportPlane> v;
    v.reserve(32);
    Box box;
    bool ok = true;
    ok = ok && g_push_axis(&v, 2, 0, 1);   // 0: z=0（法線 +z）＝葉の支持
    ok = ok && g_push_axis(&v, 0, 0, -1);  // 1: x>=0
    ok = ok && g_push_axis(&v, 1, 0, -1);  // 2: y>=0
    ok = ok && g_push_axis(&v, 0, 1, 1);   // 3: x<=1
    ok = ok && g_push_axis(&v, 1, 1, 1);   // 4: y<=1
    ok = ok && g_make_box(&v, -2, 2, &box);
    ok = ok && g_push_axis(&v, 0, 0, 1);   // 11: x=0
    ok = ok && g_push_axis(&v, 1, 0, 1);   // 12: y=0
    ok = ok && g_push_axis(&v, 2, 1, 1);   // 13: z=1
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      v.resize(static_cast<std::size_t>(prefix) + 160, v[0]);
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx[4] = {1, 2, 3, 4};  // 巡回順: x>=0 → y>=0 → x<=1 → y<=1
      PolygonBounds pb;
      pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = planes; pb.count = 4;
      std::int64_t dw[1] = {1};
      SoupFace face;
      face.bounds = pb; face.support_index = 0; face.dw = dw; face.id = 1;
      Soup soup;
      soup.faces = &face; soup.count = 1; soup.dim = 1;
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      Fallible<HomogeneousPoint, IntersectError> ri =
          intersect_3_planes(planes[11], planes[12], planes[13]);
      CHECK(ri.ok());
      if (ri.ok()) {
        DefinedPoint ref;
        ref.slot.assign(ri.value());
        ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
        std::int64_t wref[1] = {0};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 1;
        VertexSlot pts[16];
        VertexSlot verts[8];
        PathSegment segs[3];
        std::int64_t wbuf[3] = {0, 0, 0};
        Workspace ws;
        ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = pts; ws.point_capacity = 16;
        ws.vertices = verts; ws.vertex_capacity = 8;
        ws.segs = segs; ws.seg_capacity = 3;
        ws.w = wbuf; ws.w_capacity = 3;
        CandidateBudget b;
        b.interior_candidates = 8; b.reference_candidates = 4; b.path_candidates = 40;
        b.attempts_per_vertex = 2; b.seed = 12345u; b.offset_limit = 8; b.use_fp_heuristic = true;
        b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;
        GenerationDiagnostics diag;
        LeafOutcome outcome;
        std::int64_t wf[1] = {0}, wb[1] = {0};
        Fallible<Completion, GenerationError> r =
            classify_leaf(ctx, b, 0, pb, true, &ws, &outcome, wf, wb, nullptr, nullptr, &diag);
        CHECK(r.ok());
        const bool ok_pub = r.ok() && r.value() == Completion::classified && outcome.published;
        CHECK(ok_pub);  // ★ exhausted も ok() なので、状態と公開で先に分岐する
        if (ok_pub) {
          CHECK(wf[0] == 0);
          CHECK(wb[0] == 1);
          if (wf[0] == 0 && wb[0] == 1) bump("a5g_leaf_classified");
        }
        // 丸め候補は角で棄却され、代替内点が採られた（両方を別々に数える）
        CHECK(diag.has_rounded_candidate);
        if (diag.has_rounded_candidate) {
          CHECK(diag.rounded[0] == 1 && diag.rounded[1] == 1 && diag.rounded[2] == 0);
        }
        CHECK(diag.heuristic_candidates == 1);
        CHECK(diag.alternative_tries >= 1);
        CHECK(diag.interior_accepted == 1);
        CHECK(diag.rejections[static_cast<int>(RejectReason::interior_outside)] >= 1);
        CHECK(!diag.overflowed);
        if (diag.interior_accepted == 1 && diag.alternative_tries >= 1)
          bump("a5g_interior_alternative");
        // 軸経路は対象点の分母が 2^108 なので作れない（置換へ落ちたことを確かめる）
        // ★ ちょうど 1 件（軸経路の 1 回だけ）。内点の生成では表現範囲外は起きない配置である。
        CHECK(diag.rejections[static_cast<int>(RejectReason::not_representable)] == 1);
        if (diag.rejections[static_cast<int>(RejectReason::not_representable)] == 1)
          bump("a5g_axis_path_unavailable");

        // ---- N1: 環境確認とプローブの【走った回数そのもの】を見る -----------------
        //
        // ★ `>= 1` では「2 回走らせる」変異を検出できないので、回数を直に置く。
        //   fp_environment_ok は interior_point の段 0 でだけ呼ばれ（generate.hpp:752-756）、
        //   InteriorSearch は classify_leaf の中で 1 つだけ作られて内点を再探索しても
        //   作り直さない（generate.hpp:1284 は :1288 の while の外）ので、1 呼出しにつき 1 回。
        // ★ 正常環境では 4 つのプローブが全部走り切り、どれも落ちない。
        {
          bool runs_ok = (diag.fp_env_checks == 1);
          CHECK(diag.fp_env_checks == 1);
          for (int i = 0; i < kFpProbeCount; ++i) {
            CHECK(diag.probe_runs[i] == 1);
            CHECK(diag.probe_failures[i] == 0);
            if (diag.probe_runs[i] != 1 || diag.probe_failures[i] != 0) runs_ok = false;
          }
          if (runs_ok) bump("a5g_fp_probe_runs_positive");
        }

        // ---- N3: 診断ペイロードの【期待値】を置く（一致比較とは別の検出器）-------
        //
        // ★ 一致比較（T-DIAG）は「両方が同じように間違っていれば通る」。入力から手で
        //   決まる値を直に書く。導出は次のとおり。
        //   - main_axis: 葉の支持は planes[0] ＝ z=0（法線 +z）。main_axis_of は絶対値
        //     最大の成分を返すので 2。記録は interior_point の入口で無条件（:750-751）。
        //   - alternative_tries: 丸め候補 (1,1) は角で棄却され、段 1 の頂点 0（x>=0 と
        //     y>=0）の試行 0 で採られる。よってちょうど 1 回。
        //   - last_offset_i: 試行 0 のオフセットは (1,1) 固定（:815-816）。記録は 1 枚目の
        //     off0 なので 1。★ 乱数列には依存しない。
        //   - last_k: push_scaled_offset_max_k は k=54 から降順（:491）。1 枚目は x>=0 で
        //     係数 ±1・定数 0 なので、2^54 倍しても |a| = 2^54 <= N、|d| = 1 <= D。k=54 が通る。
        //     push_scaled_offset は k > 54 を拒む（:459）ので 54 が上限。
        {
          CHECK(diag.has_main_axis);
          CHECK(diag.has_last_scale);
          CHECK(diag.alternative_tries == 1);
          const bool payload_ok = diag.has_main_axis && diag.main_axis == 2 &&
                                  diag.has_last_scale && diag.last_k == 54 &&
                                  diag.last_offset_i == 1 && diag.alternative_tries == 1;
          // ★ CHECK は停止しないので、有効フラグが偽のときに値の比較へ進ませない。
          CHECK(diag.has_main_axis && diag.main_axis == 2);
          CHECK(diag.has_last_scale && diag.last_k == 54);
          CHECK(diag.has_last_scale && diag.last_offset_i == 1);
          if (payload_ok) bump("a5g_diag_payload_expected");
        }

        // ---- T-DIAG: 代替内点を採る経路でも、診断 null / 非 null で一致する ------
        {
          LeafOutcome o4;
          BudgetState bs4, bs4n;
          std::int64_t f4[1] = {9}, k4[1] = {9}, f4n[1] = {9}, k4n[1] = {9};
          Workspace ws4 = ws;
          ws4.store.used = prefix;
          GenerationDiagnostics d4;
          VertexSlot ip4, ip4n, ip4c;  // ★ 採用した内点（製品の出口。診断とは別）
          Fallible<Completion, GenerationError> r4 =
              classify_leaf(ctx, b, 0, pb, true, &ws4, &o4, f4, k4, &bs4, &ip4, &d4);
          Workspace ws4n = ws;
          ws4n.store.used = prefix;
          LeafOutcome o4n;
          Fallible<Completion, GenerationError> r4n =
              classify_leaf(ctx, b, 0, pb, true, &ws4n, &o4n, f4n, k4n, &bs4n, &ip4n, nullptr);
          CHECK(r4.ok() && r4n.ok());
          const bool same4 = r4.ok() && r4n.ok() && r4.value() == r4n.value() &&
                             r4.value() == Completion::classified && o4.published && o4n.published;
          CHECK(same4);
          // ★ 採用候補の同一性も見る（診断の取れる 2 回を比べ、同じ候補が選ばれることを確かめる）
          Workspace ws4c = ws;
          ws4c.store.used = prefix;
          LeafOutcome o4c;
          BudgetState bs4c;
          GenerationDiagnostics d4c;
          std::int64_t f4c[1] = {9}, k4c[1] = {9};
          Fallible<Completion, GenerationError> r4c =
              classify_leaf(ctx, b, 0, pb, true, &ws4c, &o4c, f4c, k4c, &bs4c, &ip4c, &d4c);
          CHECK(r4c.ok());
          if (same4 && r4c.ok() && r4c.value() == Completion::classified && o4c.published) {
            CHECK(f4[0] == f4n[0] && k4[0] == k4n[0]);
            CHECK(f4[0] == f4c[0] && k4[0] == k4c[0]);
            CHECK(bs4.interior_left == bs4n.interior_left);
            CHECK(bs4.path_left == bs4n.path_left);
            CHECK(bs4.interior_left == bs4c.interior_left);
            CHECK(bs4.path_left == bs4c.path_left);
            // 代替内点を採った経路であることと、採用候補の一致
            // ★ main_axis は支持平面だけで決まるので候補の識別力は無い。k/i も「最後に構築できた
            //   候補」の値である。この配置では採択時に即 return するので一致するが、
            //   識別力を補うために【計数そのもの】も全部そろえて比べる。
            CHECK(d4.alternative_tries >= 1 && d4.interior_accepted == 1);
            CHECK(d4c.alternative_tries >= 1 && d4c.interior_accepted == 1);
            bool same_counts = d4.heuristic_candidates == d4c.heuristic_candidates &&
                               d4.alternative_tries == d4c.alternative_tries &&
                               d4.interior_accepted == d4c.interior_accepted &&
                               d4.path_candidates == d4c.path_candidates &&
                               d4.trace_calls == d4c.trace_calls &&
                               d4.published == d4c.published &&
                               d4.valid_checks == d4c.valid_checks &&
                               d4.invalid_excluded == d4c.invalid_excluded;
            for (int ri = 0; ri < kRejectReasonCount; ++ri)
              if (d4.rejections[ri] != d4c.rejections[ri]) same_counts = false;
            CHECK(same_counts);
            const bool same_candidate =
                same_counts && d4.has_last_scale && d4c.has_last_scale &&
                d4.last_k == d4c.last_k && d4.last_offset_i == d4c.last_offset_i &&
                d4.has_main_axis && d4.main_axis == d4c.main_axis &&
                d4.has_rounded_candidate && d4c.has_rounded_candidate &&
                d4.rounded[0] == d4c.rounded[0] && d4.rounded[1] == d4c.rounded[1] &&
                d4.rounded[2] == d4c.rounded[2];
            CHECK(same_candidate);
            // ★ 採用した内点そのものを、診断 null の呼出しと比べる（診断を介さない比較）
            CHECK(ip4.written() && ip4n.written() && ip4c.written());
            const bool same_point =
                ip4.written() && ip4n.written() && ip4c.written() &&
                detail_a5g::point_equal(ip4.point(), ip4n.point()) &&
                detail_a5g::point_equal(ip4.point(), ip4c.point());
            CHECK(same_point);
            // ★ 採用内点そのものを GMP の有理数で照合する（製品の述語を再実行しない別経路）。
            //   代替内点は (2^-54, 2^-54, 0) である。丸め候補 (1,1,0) とは値が違う。
            bool is_alt = false;
            if (ip4.written() && a5_denom_ok(ip4.point())) {
              std::array<Q, 3> got_ip = rational_of(ip4.point());
              Q e0, e1, e2;
              Z num1, den54;
              mpz_set_ui(num1.v, 1);
              mpz_ui_pow_ui(den54.v, 2, 54);
              mpq_set_num(e0.v, num1.v); mpq_set_den(e0.v, den54.v); mpq_canonicalize(e0.v);
              mpq_set(e1.v, e0.v);
              mpq_set_ui(e2.v, 0, 1);
              is_alt = mpq_cmp(got_ip[0].v, e0.v) == 0 && mpq_cmp(got_ip[1].v, e1.v) == 0 &&
                       mpq_cmp(got_ip[2].v, e2.v) == 0;
            }
            CHECK(is_alt);
            if (f4[0] == f4n[0] && bs4.path_left == bs4n.path_left &&
                d4.alternative_tries >= 1 && same_candidate && same_point && is_alt)
              bump("a5g_diag_alternative_match");
          }
        }

        // ---- T10-R の芯: 予算 1 では軸経路だけで尽き、exhausted になる -----------
        {
          CandidateBudget b1 = b;
          b1.path_candidates = 1;
          GenerationDiagnostics d1;
          LeafOutcome o1;
          std::int64_t f1[1] = {9}, k1[1] = {9};
          Workspace ws1 = ws;
          ws1.store.used = prefix;
          VertexSlot ip1;  // ★ 未公開なら書かれないこと
          Fallible<Completion, GenerationError> r1 =
              classify_leaf(ctx, b1, 0, pb, true, &ws1, &o1, f1, k1, nullptr, &ip1, &d1);
          CHECK(r1.ok());
          CHECK(!ip1.written());  // 公開しなかったので採用内点も書かない
          if (r1.ok()) {
            CHECK(r1.value() == Completion::exhausted);
            CHECK(!o1.published);
            CHECK(f1[0] == 9 && k1[0] == 9);  // 未公開の出力は書き換えられていない
            if (r1.value() == Completion::exhausted && !o1.published) bump("a5g_exhausted");
            // ---- N4(a): exhausted の【根拠】を名指しで確かめる ---------------------
            //
            // ★ 製品は Completion::exhausted を返す直前に無条件で budget_exhausted を
            //   記録する（generate.hpp:1398, 1457, 1569, 1733）。立たずに exhausted が
            //   返る壊れ方は、この名指しが無いと検出できない。
            // ★ 「interior_outside が立たない」は足さない。この配置では丸め候補 (1,1) が
            //   角で棄却されて立つ（同じケースの上の CHECK が >= 1 を確かめている）。
            CHECK(d1.rejections[static_cast<int>(RejectReason::budget_exhausted)] >= 1);
            CHECK(d1.has_last_rejection);
            if (r1.value() == Completion::exhausted &&
                d1.rejections[static_cast<int>(RejectReason::budget_exhausted)] >= 1)
              bump("a5g_reject_budget_exhausted");
          }
        }

        // ---- 浮動小数点を明示的に無効化した経路（プローブも走らない）-------------
        {
          CandidateBudget b2 = b;
          b2.use_fp_heuristic = false;
          GenerationDiagnostics d2;
          LeafOutcome o2;
          std::int64_t f2[1] = {0}, k2[1] = {0};
          Workspace ws2 = ws;
          ws2.store.used = prefix;
          Fallible<Completion, GenerationError> r2 =
              classify_leaf(ctx, b2, 0, pb, true, &ws2, &o2, f2, k2, nullptr, nullptr, &d2);
          CHECK(r2.ok());
          if (r2.ok()) {
            CHECK(r2.value() == Completion::classified);
            CHECK(o2.published);
            CHECK(f2[0] == 0 && k2[0] == 1);  // 整数経路だけでも同じ厳密な答え
            CHECK(d2.fp_env_checks == 0);
            CHECK(d2.heuristic_candidates == 0);
            for (int i = 0; i < kFpProbeCount; ++i) CHECK(d2.probe_runs[i] == 0);
            if (d2.fp_env_checks == 0 && o2.published) bump("a5g_fp_disabled");
          }
        }

        // ---- 非トラップの明示保証が無ければ、算術プローブの前に止まる -------------
        {
          CandidateBudget b3 = b;
          b3.trap_assurance = FpTrapAssurance::not_assured;
          GenerationDiagnostics d3;
          LeafOutcome o3;
          BudgetState bs3;
          std::int64_t f3[1] = {0}, k3[1] = {0};
          Workspace ws3 = ws;
          ws3.store.used = prefix;
          Fallible<Completion, GenerationError> r3 =
              classify_leaf(ctx, b3, 0, pb, true, &ws3, &o3, f3, k3, &bs3, nullptr, &d3);
          CHECK(!r3.ok());
          if (!r3.ok()) {
            CHECK(r3.has_error(GenerationError::unsupported_fp_environment));
            CHECK(d3.has_last_error);
            CHECK(!o3.published);
            CHECK(d3.fp_env_checks == 1);  // 環境確認へは到達している
            for (int i = 0; i < kFpProbeCount; ++i) CHECK(d3.probe_runs[i] == 0);
            // 診断 null でも同じ失敗になる（早期失敗の対照）
            Workspace ws3n = ws;
            ws3n.store.used = prefix;
            LeafOutcome o3n;
            BudgetState bs3n;
            std::int64_t f3n[1] = {0}, k3n[1] = {0};
            Fallible<Completion, GenerationError> r3n =
                classify_leaf(ctx, b3, 0, pb, true, &ws3n, &o3n, f3n, k3n, &bs3n, nullptr, nullptr);
            CHECK(!r3n.ok());
            CHECK(!r3n.ok() && r3n.has_error(GenerationError::unsupported_fp_environment));
            CHECK(!o3n.published);
            // ★ 消費前の早期失敗なので、予算は満額のままでよい
            // ★ 両側で 3 つの予算がそろって満額であること（消費前の早期失敗）
            const bool full_both =
                bs3.interior_left == b3.interior_candidates &&
                bs3.path_left == b3.path_candidates &&
                bs3.reference_left == b3.reference_candidates &&
                bs3n.interior_left == b3.interior_candidates &&
                bs3n.path_left == b3.path_candidates &&
                bs3n.reference_left == b3.reference_candidates;
            CHECK(full_both);
            if (full_both) bump("a5g_fp_env_missing_assurance");
          }
        }
      }
    }
  }

  // ---- N4(b)(c): 置換経路の棄却理由を【その理由で立つように作った入力】で名指しする ----
  //
  // 葉は T4-G と同じ単位正方形（z=0）。★ 違うのは参照点だけである。
  //   参照点を (3,3,0)（定義 = x=3, y=3, z=0）に置く。z=0 は葉の支持と【幾何的に同一】。
  // 目標点の定義は {葉の支持(0), 拡大 x 平面, 拡大 y 平面}（generate.hpp:854-856）。
  // これで 36 通りの置換のうち、【最初の 2 通り】で両方が立つ:
  //   - pr=0, ps=0（r={11,12,13}, s={0,拡大x,拡大y}）: P1 = make_point(s0, r1, r2)
  //     = (z=0, y=3, z=0)。★ planes[0] と planes[13] は同じ z=0 の別実体なので、
  //     三平面が 2 枚しかないのと同じで交点が一意でない → non_unique（:905）。
  //   - pr=0, ps=3（order_s={1,2,0} → s={拡大x, 拡大y, 0}）: P1 = (2^-54, 3, 0)、
  //     P2 = make_point(拡大x, 拡大y, z=0) ＝【目標点そのもの】。k=2 の区間が
  //     point_equal(P2, tgt) で零長になる → degenerate_segment（:921）。
  // ★ どちらも「参照点の定義に葉の支持と幾何的に同じ平面を入れた」ことが効いている。
  // ★ 「たまたま非零だった既存ケースに >= 1 を足す」のではなく、この 2 つが立つように
  //   参照点を選んでいる。配置を変えれば検出器も消える（それが分かるように書く）。
  {
    std::vector<SupportPlane> v;
    v.reserve(32);
    Box box;
    bool ok = true;
    ok = ok && g_push_axis(&v, 2, 0, 1);   // 0: z=0（法線 +z）＝葉の支持
    ok = ok && g_push_axis(&v, 0, 0, -1);  // 1: x>=0
    ok = ok && g_push_axis(&v, 1, 0, -1);  // 2: y>=0
    ok = ok && g_push_axis(&v, 0, 1, 1);   // 3: x<=1
    ok = ok && g_push_axis(&v, 1, 1, 1);   // 4: y<=1
    ok = ok && g_make_box(&v, -8, 8, &box); // 5..10
    ok = ok && g_push_axis(&v, 0, 3, 1);   // 11: x=3
    ok = ok && g_push_axis(&v, 1, 3, 1);   // 12: y=3
    ok = ok && g_push_axis(&v, 2, 0, 1);   // 13: z=0（別実体。幾何的には 0 と同じ）
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      v.resize(static_cast<std::size_t>(prefix) + 160, v[0]);
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx[4] = {1, 2, 3, 4};
      PolygonBounds pb;
      pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = planes; pb.count = 4;
      std::int64_t dw[1] = {1};
      SoupFace face;
      face.bounds = pb; face.support_index = 0; face.dw = dw; face.id = 1;
      Soup soup;
      soup.faces = &face; soup.count = 1; soup.dim = 1;
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      Fallible<HomogeneousPoint, IntersectError> ri =
          intersect_3_planes(planes[11], planes[12], planes[13]);  // (3,3,0)
      CHECK(ri.ok());
      if (ri.ok()) {
        DefinedPoint ref;
        ref.slot.assign(ri.value());
        ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
        std::int64_t wref[1] = {0};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 1;
        VertexSlot pts[16];
        VertexSlot verts[8];
        PathSegment segs[3];
        std::int64_t wbuf[3] = {0, 0, 0};
        Workspace ws;
        ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = pts; ws.point_capacity = 16;
        ws.vertices = verts; ws.vertex_capacity = 8;
        ws.segs = segs; ws.seg_capacity = 3;
        ws.w = wbuf; ws.w_capacity = 3;
        CandidateBudget b;
        b.interior_candidates = 8; b.reference_candidates = 4; b.path_candidates = 40;
        b.attempts_per_vertex = 2; b.seed = 12345u; b.offset_limit = 8; b.use_fp_heuristic = true;
        b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;
        GenerationDiagnostics diag;
        LeafOutcome outcome;
        std::int64_t wf[1] = {0}, wb[1] = {0};
        Fallible<Completion, GenerationError> r =
            classify_leaf(ctx, b, 0, pb, true, &ws, &outcome, wf, wb, nullptr, nullptr, &diag);
        // ★ 公開できるかどうかは問わない（参照点が葉の支持平面の上にあるので、
        //   すべての経路が不適格になり exhausted で終わることもある）。
        //   ここで見るのは【棄却理由の名指し】である。
        CHECK(r.ok());
        if (r.ok()) {
          const std::uint64_t nu = diag.rejections[static_cast<int>(RejectReason::non_unique)];
          const std::uint64_t ds =
              diag.rejections[static_cast<int>(RejectReason::degenerate_segment)];
          CHECK(nu >= 1);
          CHECK(ds >= 1);
          CHECK(diag.has_last_rejection);
          if (nu >= 1) bump("a5g_reject_non_unique");
          if (ds >= 1) bump("a5g_reject_degenerate_segment");
        }
      }
    }
  }

  // ---- N6: 葉の境界が edge の場合（辺の昇格経路を実際に通す）--------------------
  //
  // ★ これまでの生成層の試験は葉の境界がすべて support で、push_promoted_edge
  //   （generate.hpp:451-455）・内点 段 1 の辺側（:825-828）・classify_bound の辺側
  //   （:518-520）が 1 度も走っていなかった。A4 を組む必要はなく、公開入口へ辺境界を
  //   直接渡せる。
  // ★ 昇格経路を【必ず】通す条件を固定する: use_fp_heuristic = false にして段 0 を
  //   空にする（generate.hpp:752-760 の FP 区画が丸ごと飛ぶ）。すると内点を作れるのは
  //   段 1 だけになり、境界が全部 edge なので昇格を通らずには 1 点も作れない。
  //   したがって interior_accepted >= 1 は「辺の昇格が走った」ことの証拠になる。
  // ★ 幅: 三角形の座標を 20 までに抑える。辺の係数は B27（|ne| <= 2V）に収まり、
  //   2^k 倍は push_scaled_offset_max_k が N に収まる k まで下げる（k = 54 ではない）。
  {
    const P3 A = {0, 0, 0}, B = {20, 0, 0}, C = {0, 20, 0};
    auto tpr = triangle_planes_from_points(qp(A), qp(B), qp(C));
    CHECK(tpr.ok());
    if (tpr.ok()) {
      const TrianglePlanes& tp = tpr.value();
      const EdgePlane edges[3] = {tp.edge(0), tp.edge(1), tp.edge(2)};  // (A,B) (B,C) (C,A)
      std::vector<SupportPlane> v;
      v.reserve(32);
      Box box;
      bool ok = true;
      v.push_back(tp.support());             // 0: 葉の支持（三角形と同じ平面・同じ向き）
      ok = ok && g_make_box(&v, -64, 64, &box);  // 1..6
      ok = ok && g_push_axis(&v, 0, 40, 1);  // 7: x=40
      ok = ok && g_push_axis(&v, 1, 40, 1);  // 8: y=40
      ok = ok && g_push_axis(&v, 2, 8, 1);   // 9: z=8
      CHECK(ok);
      if (ok) {
        const int prefix = static_cast<int>(v.size());
        v.resize(static_cast<std::size_t>(prefix) + 160, v[0]);
        SupportPlane* planes = v.data();
        const BoundKind bk[3] = {BoundKind::edge, BoundKind::edge, BoundKind::edge};
        int bidx[3] = {0, 1, 2};
        PolygonBounds pb;
        pb.kind = bk; pb.index = bidx; pb.edges = edges; pb.supports = planes; pb.count = 3;
        std::int64_t dw[1] = {1};
        SoupFace face;
        face.bounds = pb; face.support_index = 0; face.dw = dw; face.id = 1;
        Soup soup;
        soup.faces = &face; soup.count = 1; soup.dim = 1;
        PlaneArrays pl;
        pl.edges = edges; pl.supports = planes;
        Fallible<HomogeneousPoint, IntersectError> ri =
            intersect_3_planes(planes[7], planes[8], planes[9]);  // (40,40,8)
        CHECK(ri.ok());
        if (ri.ok()) {
          DefinedPoint ref;
          ref.slot.assign(ri.value());
          ref.def[0] = 7; ref.def[1] = 8; ref.def[2] = 9;
          std::int64_t wref[1] = {0};
          LocalContext ctx;
          ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
          ctx.w_ref = wref; ctx.dim = 1;
          VertexSlot pts[16];
          VertexSlot verts[8];
          PathSegment segs[3];
          std::int64_t wbuf[3] = {0, 0, 0};
          Workspace ws;
          ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
          ws.store.capacity = static_cast<int>(v.size());
          ws.points = pts; ws.point_capacity = 16;
          ws.vertices = verts; ws.vertex_capacity = 8;
          ws.segs = segs; ws.seg_capacity = 3;
          ws.w = wbuf; ws.w_capacity = 3;
          CandidateBudget b;
          b.interior_candidates = 8; b.reference_candidates = 4; b.path_candidates = 40;
          b.attempts_per_vertex = 2; b.seed = 7u; b.offset_limit = 8;
          b.use_fp_heuristic = false;  // ★ 段 0 を空にして、段 1（昇格）だけを通す
          b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;
          GenerationDiagnostics diag;
          LeafOutcome outcome;
          std::int64_t wf[1] = {9}, wb[1] = {9};
          VertexSlot ipe;
          Fallible<Completion, GenerationError> r =
              classify_leaf(ctx, b, 0, pb, true, &ws, &outcome, wf, wb, nullptr, &ipe, &diag);
          // ★ r.ok() だけでは足りない。exhausted（内点はできたが公開に至らない）でも
          //   ok() は真になるので、【昇格から公開まで】を完了条件にする。
          // ★ wf==0 / wb==1 の導出:
          //   - 軸経路は作れない。内点の分母が 160000*2^100 ~ 2^117 で、
          //     push_axis_plane_through の法線が Entry::make_plane の上限 N ~ 2^55 を超える
          //     （generate.hpp:1038-1044 で not_representable）。よって置換経路に落ちる。
          //   - 置換は pr=0, ps=5（order_s={2,1,0}）で初めて通る。それ以前の並びは
          //     P1/P2 の三平面に z=0 と z=8 または 2 枚の y 平面が入って non_unique。
          //   - 最終区間の始点 P2 は z=8 の上にあるので、支持 z=0 に対する分類が +1。
          //     trace.hpp の表面終点処理は sigma_ref > 0 なら D(=dw=+1) を wb 側へ入れる。
          //   - 区間 0・1 は始終点とも z=8 で支持平面と平行、最終区間は s_end==0 で
          //     二重計上を避けて飛ばす。よって u は参照 WNV のまま 0。
          //   → wf = 0、wb = 0 + 1 = 1。
          // ★ 公開に至る限りこの値以外にならない: s 側に支持平面 0（z=0）が入る並びでは
          //   P2.z=0 となり sigma_ref==0 で ineligible になり、公開されない。
          const bool pub_ok =
              r.ok() && r.value() == Completion::classified && outcome.published && ipe.written();
          CHECK(r.ok());
          if (r.ok()) {  // ★ 落ちたときに原因を切り分けられるよう、個別にも並べる
            CHECK(r.value() == Completion::classified);
            CHECK(outcome.published);
            CHECK(ipe.written());
          }
          CHECK(pub_ok);
          if (pub_ok) {
            // 段 0 が空だったこと（FP の計装が 1 つも動いていない）
            CHECK(diag.fp_env_checks == 0);
            CHECK(diag.heuristic_candidates == 0);
            for (int i = 0; i < kFpProbeCount; ++i) CHECK(diag.probe_runs[i] == 0);
            // 段 1 が走り、辺の昇格を通って内点ができたこと
            CHECK(diag.alternative_tries >= 1);
            CHECK(diag.interior_accepted >= 1);
            CHECK(diag.has_main_axis);
            CHECK(diag.has_main_axis && diag.main_axis == 2);  // 支持は z=0（法線 +z）
            // ★ bump の条件は CHECK と【同じ】にする。片方だけ弱いと、
            //   「番人が発火した＝その機構が働いた」という読み方が成立しなくなる。
            // 公開した前後 WNV（この配置の期待値）
            CHECK(wf[0] == 0);
            CHECK(wb[0] == 1);
            bool promoted = pub_ok && wf[0] == 0 && wb[0] == 1 &&
                            diag.fp_env_checks == 0 && diag.heuristic_candidates == 0 &&
                            diag.alternative_tries >= 1 && diag.interior_accepted >= 1 &&
                            diag.has_main_axis && diag.main_axis == 2;
            for (int i = 0; i < kFpProbeCount; ++i)
              if (diag.probe_runs[i] != 0) promoted = false;
            if (promoted) bump("a5g_edge_bound_promoted");
          }
        }
      }
    }
  }

  // ---- D1: 同頂点の第 2 試行へ到達することと、その予算消費 ----------------------
  //
  // ★ 葉は【有効な凸多角形】で、境界は実際の辺の巡回列である（SPEC 版0.12 §190 の契約）。
  //   領域: {0 <= x <= 1, 0 <= y <= h}、h = 2^-54。葉の支持は z=0。
  //   隣接交点は (1,0) / (1,h) / (0,h) / (0,0) の 4 頂点で、すべて全半空間の内にある。
  //
  // ★ 第 1 候補が棄却される理由は【等式】である（近似の大小比較ではない）。
  //   下辺 y>=0 は係数 (0,-1,0) なので push_scaled_offset_max_k は k=54 を選ぶ
  //   （2^54 <= N = 8V^2 < 2^55）。拡大後の半空間は y >= offset * 2^-54 になる。
  //   - 試行 0（offset は (1,1) 固定）: 候補は (1-h, h)。y = h は【上辺の上】なので
  //     classify が 0 を返し、is_strict_interior は偽 → interior_outside。
  //   - 試行 1（種 12345・offset_limit=8 の LCG から offset = 5, 4）: 候補は (1-4h, 5h)。
  //     y = 5h > h なので【領域の外】 → interior_outside。
  //   ★ 頂点 1（右辺と上辺）は別の理由で落ちる。2 枚目の基底が上辺 (0, 2^54, 0, -1) なので
  //     |2^54 * 2^k| <= N から k=54..1 はすべて失敗し、k=0 が選ばれる。拡大後は y <= 0 で、
  //     候補は (1-h, 0)。今度は【下辺の上】に載って棄却される（理由コードは同じ interior_outside）。
  //     頂点 2 は (h, 0) で下辺上、頂点 3 は (h, h) で上辺上。
  //   ★ したがってどの頂点でも棄却され、段 1 は成功せず exhausted になる。
  //
  // ★ 最大 k は定数項の制約にも依る（push_scaled_offset は |d*2^k + offset| <= D も見る）。
  //   この配置では d が 0 か -1 なので効かないが、「係数だけで決まる」わけではない。
  //
  // ★ 検出器: attempts_per_vertex だけを変えて呼び、last_offset_i で識別する。
  //   計数は同じ値になるので、【試行 0 のオフセットが (1,1) 固定】であることを使う。
  {
    std::vector<SupportPlane> v;
    v.reserve(32);
    Box box;
    bool ok = true;
    ok = ok && g_push_axis(&v, 2, 0, 1);   // 0: z=0（法線 +z）＝葉の支持
    ok = ok && g_push_axis(&v, 1, 0, -1);  // 1: 境界 0 ＝ 下辺 y>=0
    ok = ok && g_push_axis(&v, 0, 1, 1);   // 2: 境界 1 ＝ 右辺 x<=1
    // 3: 境界 2 ＝ 上辺 y <= 2^-54（2^54 * y - 1 <= 0）。★ 既存の入口で作る
    {
      BoundedInt<56> zero56, cy;
      const bool okc = BoundedInt<56>::try_from_i64(static_cast<std::int64_t>(1) << 54, cy);
      BoundedInt<84> dm1;
      const bool okd = BoundedInt<84>::try_from_i64(-1, dm1);
      CHECK(okc && okd);
      ok = ok && okc && okd;
      if (ok) {
        Fallible<SupportPlane, PlaneEntryError> top =
            Entry::make_plane(zero56, cy, zero56, dm1);
        CHECK(top.ok());
        if (top.ok()) v.push_back(top.value());
        else ok = false;
      }
    }
    ok = ok && g_push_axis(&v, 0, 0, -1);  // 4: 境界 3 ＝ 左辺 x>=0
    ok = ok && g_make_box(&v, -2, 2, &box);  // 5..10
    ok = ok && g_push_axis(&v, 0, 0, 1);   // 11: x=0
    ok = ok && g_push_axis(&v, 1, 0, 1);   // 12: y=0
    ok = ok && g_push_axis(&v, 2, 1, 1);   // 13: z=1
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      SupportPlane proto = v[0];  // ★ 充填構築の原型（自己参照の resize を避ける）
      v.resize(static_cast<std::size_t>(prefix) + 160, proto);
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx[4] = {1, 2, 3, 4};  // 巡回順: 下辺 → 右辺 → 上辺 → 左辺
      PolygonBounds pb;
      pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = planes; pb.count = 4;
      std::int64_t dw[1] = {1};
      SoupFace face;
      face.bounds = pb; face.support_index = 0; face.dw = dw; face.id = 1;
      Soup soup;
      soup.faces = &face; soup.count = 1; soup.dim = 1;
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      // ★ 契約の確認を試験でも行う（手計算だけで済ませない）。
      //   列挙器が見るのは【交点の一意性】だけなので、「隣接交点が全半空間の内にある」は
      //   locate_in_bounds で別に確かめる（非正なら内か境界上）。
      bool verts_ok = true;
      {
        VertexSlot probe[4];
        Fallible<int, VertexEnumError> vr = enumerate_vertices(planes[0], pb, probe, 4);
        CHECK(vr.ok());
        verts_ok = vr.ok() && vr.value() == 4;
        CHECK(verts_ok);
        if (verts_ok) {
          for (int i = 0; i < 4; ++i) {
            CHECK(probe[i].written());
            const int loc = probe[i].written()
                                ? detail_a5g::locate_in_bounds(probe[i].point(), pl, pb)
                                : 1;
            CHECK(loc <= 0);
            if (!probe[i].written() || loc > 0) verts_ok = false;
          }
        }
        CHECK(verts_ok);
      }
      Fallible<HomogeneousPoint, IntersectError> ri =
          intersect_3_planes(planes[11], planes[12], planes[13]);  // (0,0,1)
      CHECK(ri.ok());
      if (verts_ok && ri.ok()) {
        DefinedPoint ref;
        ref.slot.assign(ri.value());
        ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
        std::int64_t wref[1] = {0};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 1;
        VertexSlot pts[16];
        VertexSlot verts[8];
        PathSegment segs[3];
        std::int64_t wbuf[3] = {0, 0, 0};
        Workspace ws;
        ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = pts; ws.point_capacity = 16;
        ws.vertices = verts; ws.vertex_capacity = 8;
        ws.segs = segs; ws.seg_capacity = 3;
        ws.w = wbuf; ws.w_capacity = 3;
        CandidateBudget base;
        base.interior_candidates = 2; base.reference_candidates = 4; base.path_candidates = 40;
        base.attempts_per_vertex = 1; base.seed = 12345u; base.offset_limit = 8;
        base.use_fp_heuristic = false;  // ★ 段 0 を空にする（丸め候補を混ぜない）
        base.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;

        // 3 通りを同じ手順で回す。tries は消費する内点候補の数、off は最後の試行のオフセット。
        struct D1Case { int attempts; int interior; int tries; std::int64_t off; };
        const D1Case cases[3] = {
            {1, 2, 2, 1},  // A: 頂点 0・試行 0 → 頂点 1・試行 0（どちらも offset 1）
            {2, 2, 2, 5},  // B: 頂点 0・試行 0 → ★ 頂点 0・試行 1（offset 5）
            {2, 3, 3, 1},  // C: 予算 3。頂点 0 の 2 回 ＋ 頂点 1・試行 0（最後は offset 1 へ戻る）
        };
        int d1_ok = 0;
        for (int ci = 0; ci < 3; ++ci) {
          CandidateBudget b = base;
          b.attempts_per_vertex = cases[ci].attempts;
          b.interior_candidates = cases[ci].interior;
          GenerationDiagnostics d;
          LeafOutcome o;
          BudgetState bs;
          std::int64_t wf[1] = {9}, wb[1] = {9};
          VertexSlot ip;
          Workspace wsi = ws;
          wsi.store.used = prefix;
          Fallible<Completion, GenerationError> r =
              classify_leaf(ctx, b, 0, pb, true, &wsi, &o, wf, wb, &bs, &ip, &d);
          CHECK(r.ok());
          if (!r.ok()) continue;
          // 内点が 1 つも採れず、予算を使い切って終わる
          CHECK(r.value() == Completion::exhausted);
          CHECK(!o.published);
          CHECK(!ip.written());          // 未公開なら採用内点は書かれない
          CHECK(wf[0] == 9 && wb[0] == 9);
          // 段 0 は空（FP の計装が 1 つも動いていない）
          CHECK(d.fp_env_checks == 0);
          CHECK(d.heuristic_candidates == 0);
          bool probes_zero = true;
          for (int i = 0; i < kFpProbeCount; ++i)
            if (d.probe_runs[i] != 0) probes_zero = false;
          CHECK(probes_zero);
          // 段 1 は走ったが、どの候補も厳密内部に入らなかった
          CHECK(d.alternative_tries == static_cast<std::uint64_t>(cases[ci].tries));
          CHECK(d.rejections[static_cast<int>(RejectReason::interior_outside)] ==
                static_cast<std::uint64_t>(cases[ci].tries));
          CHECK(d.interior_accepted == 0);
          CHECK(d.rejections[static_cast<int>(RejectReason::budget_exhausted)] >= 1);
          // ★ 内点が採れていないので、経路の段へは 1 度も進んでいない（間接ではなく直接見る）
          CHECK(d.path_candidates == 0);
          CHECK(d.trace_calls == 0);
          CHECK(bs.path_left == b.path_candidates);
          // ★ 平面は作れている（has_last_scale が偽だと last_offset_i が前回値のまま残り、
          //   識別子が死ぬ。ここを明示で検査する）
          // ★ CHECK は停止しないので、有効フラグが偽のときに値の比較へ進ませない。
          //   零初期化はされるが、「未設定の 0」と「設定された 0」を混ぜて読まない。
          CHECK(d.has_last_scale);
          CHECK(d.has_last_scale && d.last_offset_i == cases[ci].off);
          // ★ 予算の消費（残りは 0）
          CHECK(bs.interior_left == 0);
          CHECK(d.has_main_axis);
          CHECK(d.has_main_axis && d.main_axis == 2);
          const bool case_ok =
              r.value() == Completion::exhausted && !o.published && !ip.written() &&
              wf[0] == 9 && wb[0] == 9 && d.fp_env_checks == 0 &&
              d.heuristic_candidates == 0 && probes_zero &&
              d.alternative_tries == static_cast<std::uint64_t>(cases[ci].tries) &&
              d.rejections[static_cast<int>(RejectReason::interior_outside)] ==
                  static_cast<std::uint64_t>(cases[ci].tries) &&
              d.interior_accepted == 0 && d.has_last_scale &&
              d.last_offset_i == cases[ci].off && bs.interior_left == 0 &&
              d.has_main_axis && d.main_axis == 2 &&
              d.rejections[static_cast<int>(RejectReason::budget_exhausted)] >= 1 &&
              d.path_candidates == 0 && d.trace_calls == 0 &&
              bs.path_left == b.path_candidates;
          if (case_ok) ++d1_ok;
        }
        // ★ 3 通りそろって初めて発火する。B だけが last_offset_i != 1 になり、
        //   それは【同じ頂点の第 2 試行】でしか起こらない。
        CHECK(d1_ok == 3);
        if (d1_ok == 3) bump("a5g_interior_second_attempt");
      }
    }
  }

  // ---- T12-G: A4 の有効葉／無効葉を、同じ入口へ渡して分類する -------------------
  //
  // 重複 2 箱の x=2 面。参照 (3,0,0)・wref=(0,0)。内点は丸め重心 (2,0,0) で採れ、
  // 軸経路 1 区間 (3,0,0)→(2,0,0) が通る。期待は wf=(0,0)・wb=(1,1)。
  {
    std::vector<SupportPlane> v;
    v.reserve(32);
    Box box;
    bool ok = true;
    ok = ok && g_push_axis(&v, 0, 2, 1);   // 0: x=2（法線 +x）＝対象の支持
    ok = ok && g_push_axis(&v, 1, -2, -1); // 1: y>=-2
    ok = ok && g_push_axis(&v, 2, -2, -1); // 2: z>=-2
    ok = ok && g_push_axis(&v, 1, 2, 1);   // 3: y<=2
    ok = ok && g_push_axis(&v, 2, 2, 1);   // 4: z<=2
    ok = ok && g_make_box(&v, -4, 4, &box);
    ok = ok && g_push_axis(&v, 0, 3, 1);   // 11: x=3
    ok = ok && g_push_axis(&v, 1, 0, 1);   // 12: y=0
    ok = ok && g_push_axis(&v, 2, 0, 1);   // 13: z=0
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      v.resize(static_cast<std::size_t>(prefix) + 160, v[0]);
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx[4] = {1, 2, 3, 4};
      PolygonBounds pb;
      pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = planes; pb.count = 4;
      std::int64_t dwa[2] = {1, 0};
      std::int64_t dwb[2] = {0, 1};
      SoupFace faces[2];
      faces[0].bounds = pb; faces[0].support_index = 0; faces[0].dw = dwa; faces[0].id = 100;
      faces[1].bounds = pb; faces[1].support_index = 0; faces[1].dw = dwb; faces[1].id = 200;
      Soup soup;
      soup.faces = faces; soup.count = 2; soup.dim = 2;
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      Fallible<HomogeneousPoint, IntersectError> ri =
          intersect_3_planes(planes[11], planes[12], planes[13]);
      CHECK(ri.ok());
      if (ri.ok()) {
        DefinedPoint ref;
        ref.slot.assign(ri.value());
        ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
        std::int64_t wref[2] = {0, 0};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 2;
        VertexSlot pts[16];
        VertexSlot verts[8];
        PathSegment segs[3];
        std::int64_t wbuf[6] = {0, 0, 0, 0, 0, 0};
        Workspace ws;
        ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = pts; ws.point_capacity = 16;
        ws.vertices = verts; ws.vertex_capacity = 8;
        ws.segs = segs; ws.seg_capacity = 3;
        ws.w = wbuf; ws.w_capacity = 6;
        CandidateBudget b;
        b.interior_candidates = 8; b.reference_candidates = 4; b.path_candidates = 40;
        b.attempts_per_vertex = 2; b.seed = 7u; b.offset_limit = 8; b.use_fp_heuristic = true;
        b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;

        // (a) 有効葉
        GenerationDiagnostics diag;
        LeafOutcome outcome;
        BudgetState bstate;
        std::int64_t wf[2] = {9, 9}, wb2[2] = {9, 9};
        Fallible<Completion, GenerationError> r =
            classify_leaf(ctx, b, 0, pb, true, &ws, &outcome, wf, wb2, &bstate, nullptr, &diag);
        CHECK(r.ok());
        const bool ok_pub2 = r.ok() && r.value() == Completion::classified && outcome.published;
        CHECK(ok_pub2);
        if (ok_pub2) {
          CHECK(wf[0] == 0 && wf[1] == 0);
          CHECK(wb2[0] == 1 && wb2[1] == 1);
          if (wf[0] == 0 && wb2[0] == 1 && wb2[1] == 1) bump("a5g_leaf_two_faces");
        }
        CHECK(diag.valid_checks == 1);
        CHECK(diag.invalid_excluded == 0);
        CHECK(diag.published == 1);
        CHECK(diag.trace_calls == 1);
        CHECK(diag.path_candidates == 1);  // ★ 軸経路が 1 本目で通る
        CHECK(diag.heuristic_candidates == 1);
        CHECK(diag.interior_accepted == 1);
        if (diag.path_candidates == 1 && diag.trace_calls == 1) bump("a5g_leaf_axis_path");

        // (b) 無効葉: 本番の valid 判定へ到達して除外される（呼出しは省かない）
        GenerationDiagnostics di;
        LeafOutcome oi;
        std::int64_t fi[2] = {9, 9}, ki[2] = {9, 9};
        Workspace wsi = ws;
        wsi.store.used = prefix;
        Fallible<Completion, GenerationError> rinv =
            classify_leaf(ctx, b, 0, pb, false, &wsi, &oi, fi, ki, nullptr, nullptr, &di);
        CHECK(rinv.ok());
        if (rinv.ok()) {
          CHECK(rinv.value() == Completion::classified);
          CHECK(!oi.published);
          CHECK(fi[0] == 9 && fi[1] == 9 && ki[0] == 9 && ki[1] == 9);
        }
        CHECK(di.valid_checks == 1);
        CHECK(di.invalid_excluded == 1);
        CHECK(di.published == 0);
        CHECK(di.trace_calls == 0);
        CHECK(di.heuristic_candidates == 0);
        if (di.valid_checks == 1 && di.invalid_excluded == 1 && di.trace_calls == 0)
          bump("a5g_leaf_invalid");

        // (c) T-DIAG: 診断 null / 非 null で、完了状態も出力も一致する
        LeafOutcome on;
        std::int64_t fn[2] = {9, 9}, kn[2] = {9, 9};
        Workspace wsn = ws;
        wsn.store.used = prefix;
        BudgetState bstate_n;
        Fallible<Completion, GenerationError> rn =
            classify_leaf(ctx, b, 0, pb, true, &wsn, &on, fn, kn, &bstate_n, nullptr, nullptr);
        CHECK(rn.ok());
        if (rn.ok() && r.ok()) {
          CHECK(rn.value() == r.value());
          CHECK(on.published == outcome.published);
          const bool both_pub = on.published && outcome.published;
          CHECK(both_pub);
          if (both_pub) {
            CHECK(fn[0] == wf[0] && fn[1] == wf[1]);
            CHECK(kn[0] == wb2[0] && kn[1] == wb2[1]);
          }
          // ★ 予算の残りは診断とは独立に比べる（作業域の used ではなく本番の予算状態）
          CHECK(bstate_n.interior_left == bstate.interior_left);
          CHECK(bstate_n.path_left == bstate.path_left);
          CHECK(bstate.path_left == b.path_candidates - 1);  // 軸経路 1 本で成功
          CHECK(bstate.interior_left == b.interior_candidates - 1);
          if (rn.value() == r.value() && bstate_n.path_left == bstate.path_left &&
              bstate.path_left == b.path_candidates - 1)
            bump("a5g_diag_null_match");
        }
      }
    }
  }

  // ---- T7 / T6: 箱の中の経路は不変、箱の外へ出る折線は棄却 ----------------------
  {
    std::vector<SupportPlane> v;
    v.reserve(32);
    Box box;
    bool ok = g_make_box(&v, -2, 2, &box);   // 0..5
    ok = ok && g_push_axis(&v, 0, 0, 1);     // 6: x=0
    ok = ok && g_push_axis(&v, 1, 0, 1);     // 7: y=0
    ok = ok && g_push_axis(&v, 2, 0, 1);     // 8: z=0
    ok = ok && g_push_axis(&v, 0, 1, 1);     // 9: x=1
    ok = ok && g_push_axis(&v, 1, 1, 1);     // 10: y=1
    ok = ok && g_push_axis(&v, 2, 1, 1);     // 11: z=1
    ok = ok && g_push_axis(&v, 0, 3, 1);     // 12: x=3
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      v.resize(static_cast<std::size_t>(prefix) + 64, v[0]);
      SupportPlane* planes = v.data();
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      VertexSlot pts[16];
      PathSegment segs[3];
      std::int64_t wbuf[3] = {0, 0, 0};
      std::int64_t wref[1] = {0};
      Workspace ws;
      ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
      ws.store.capacity = static_cast<int>(v.size());
      ws.points = pts; ws.point_capacity = 16;
      ws.vertices = nullptr; ws.vertex_capacity = 0;
      ws.segs = segs; ws.seg_capacity = 3;
      ws.w = wbuf; ws.w_capacity = 3;
      Soup empty_soup;
      empty_soup.faces = nullptr; empty_soup.count = 0; empty_soup.dim = 1;

      Fallible<HomogeneousPoint, IntersectError> p000 =
          intersect_3_planes(planes[6], planes[7], planes[8]);
      Fallible<HomogeneousPoint, IntersectError> p111 =
          intersect_3_planes(planes[9], planes[10], planes[11]);
      Fallible<HomogeneousPoint, IntersectError> p300 =
          intersect_3_planes(planes[12], planes[7], planes[8]);
      Fallible<HomogeneousPoint, IntersectError> p310 =
          intersect_3_planes(planes[12], planes[10], planes[8]);
      Fallible<HomogeneousPoint, IntersectError> p010 =
          intersect_3_planes(planes[6], planes[10], planes[8]);
      CHECK(p000.ok() && p111.ok() && p300.ok() && p310.ok() && p010.ok());
      if (p000.ok() && p111.ok() && p300.ok() && p310.ok() && p010.ok()) {
        DefinedPoint a, bpt;
        a.slot.assign(p000.value()); a.def[0] = 6; a.def[1] = 7; a.def[2] = 8;
        bpt.slot.assign(p111.value()); bpt.def[0] = 9; bpt.def[1] = 10; bpt.def[2] = 11;
        LocalContext ctx;
        ctx.soup = empty_soup; ctx.pl = pl; ctx.box = box; ctx.reference = a;
        ctx.w_ref = wref; ctx.dim = 1;
        // T7: (0,0,0) → (1,0,0) → (1,1,0) → (1,1,1) は全折点が箱内
        int seg_count = 0;
        GenerationDiagnostics d7;
        diag_reset(&d7);
        CHECK(detail_a5g::build_axis_path(&ws, a, bpt, &d7, &seg_count));
        CHECK(seg_count == 3);
        if (seg_count == 3) {
          const bool kept = detail_a5g::clip_path_to_box(ctx, &ws, seg_count, p000.value(),
                                                         p111.value(), &d7);
          CHECK(kept);
          if (kept) {
            CHECK(detail_a5g::point_equal(ws.segs[0].start.point(), p000.value()));
            CHECK(detail_a5g::point_equal(ws.segs[2].end.point(), p111.value()));
            // 中間の折点も見る（軸の入れ替え順を変える変異を検出する）
            Fallible<HomogeneousPoint, IntersectError> p100 =
                intersect_3_planes(planes[9], planes[7], planes[8]);
            Fallible<HomogeneousPoint, IntersectError> p110 =
                intersect_3_planes(planes[9], planes[10], planes[8]);
            CHECK(p100.ok() && p110.ok());
            if (p100.ok() && p110.ok()) {
              CHECK(detail_a5g::point_equal(ws.segs[0].end.point(), p100.value()));
              CHECK(detail_a5g::point_equal(ws.segs[1].end.point(), p110.value()));
            }
            bump("a5g_clip_inside");
          }
        }
        // T6: (0,0,0) → (3,0,0) → (3,1,0) → (0,1,0)（R4 単体への注入。R3 は作らない折線）
        ws.store.used = prefix;
        GenerationDiagnostics d6;
        diag_reset(&d6);
        const int l0a = detail_a5g::orient_limit(&ws, 6, p000.value(), p300.value());
        const int l0b = detail_a5g::orient_limit(&ws, 12, p300.value(), p000.value());
        const int l1a = detail_a5g::orient_limit(&ws, 7, p300.value(), p310.value());
        const int l1b = detail_a5g::orient_limit(&ws, 10, p310.value(), p300.value());
        const int l2a = detail_a5g::orient_limit(&ws, 12, p310.value(), p010.value());
        const int l2b = detail_a5g::orient_limit(&ws, 6, p010.value(), p310.value());
        CHECK(l0a >= 0 && l0b >= 0 && l1a >= 0 && l1b >= 0 && l2a >= 0 && l2b >= 0);
        if (l0a >= 0 && l0b >= 0 && l1a >= 0 && l1b >= 0 && l2a >= 0 && l2b >= 0) {
          ws.segs[0].line_a = detail_a5g::support_ref(7);
          ws.segs[0].line_b = detail_a5g::support_ref(8);
          ws.segs[0].limit_a = detail_a5g::support_ref(l0a);
          ws.segs[0].limit_b = detail_a5g::support_ref(l0b);
          ws.segs[0].start.assign(p000.value());
          ws.segs[0].end.assign(p300.value());
          ws.segs[1].line_a = detail_a5g::support_ref(12);
          ws.segs[1].line_b = detail_a5g::support_ref(8);
          ws.segs[1].limit_a = detail_a5g::support_ref(l1a);
          ws.segs[1].limit_b = detail_a5g::support_ref(l1b);
          ws.segs[1].start.assign(p300.value());
          ws.segs[1].end.assign(p310.value());
          ws.segs[2].line_a = detail_a5g::support_ref(10);
          ws.segs[2].line_b = detail_a5g::support_ref(8);
          ws.segs[2].limit_a = detail_a5g::support_ref(l2a);
          ws.segs[2].limit_b = detail_a5g::support_ref(l2b);
          ws.segs[2].start.assign(p310.value());
          ws.segs[2].end.assign(p010.value());
          const bool kept = detail_a5g::clip_path_to_box(ctx, &ws, 3, p000.value(),
                                                         p010.value(), &d6);
          CHECK(!kept);  // 箱で切ると連結でなくなる → 棄却
          CHECK(d6.rejections[static_cast<int>(RejectReason::box_disconnect)] >= 1);
          if (!kept && d6.rejections[static_cast<int>(RejectReason::box_disconnect)] >= 1)
            bump("a5g_clip_disconnect");
        }
      }
    }
  }

  // ---- T8 / T9: 子箱への参照点更新（親 soup と親 WNV で伝播する）----------------
  {
    std::vector<SupportPlane> v;
    v.reserve(48);
    Box parent;
    bool ok = true;
    ok = ok && g_push_axis(&v, 0, -1, -1);  // 0: 面 A の支持（法線 -x、x = -1）
    ok = ok && g_push_axis(&v, 1, -2, -1);  // 1: y>=-2
    ok = ok && g_push_axis(&v, 2, -2, -1);  // 2: z>=-2
    ok = ok && g_push_axis(&v, 1, 2, 1);    // 3: y<=2
    ok = ok && g_push_axis(&v, 2, 2, 1);    // 4: z<=2
    ok = ok && g_make_box(&v, -4, 4, &parent);  // 5..10
    ok = ok && g_push_axis(&v, 0, -3, 1);   // 11: x=-3
    ok = ok && g_push_axis(&v, 1, 0, 1);    // 12: y=0
    ok = ok && g_push_axis(&v, 2, 0, 1);    // 13: z=0
    // 子箱 [0,4] x [-4,4]^2 の 6 面
    ok = ok && g_push_axis(&v, 0, 4, 1);    // 14: x<=4
    ok = ok && g_push_axis(&v, 0, 0, -1);   // 15: x>=0
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      SupportPlane proto = v[0];  // ★ 充填構築の原型（自己参照の resize を避ける）
      v.resize(static_cast<std::size_t>(prefix) + 160, proto);
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx[4] = {1, 2, 3, 4};
      PolygonBounds pb;
      pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = planes; pb.count = 4;
      std::int64_t dw[1] = {1};
      SoupFace face;
      face.bounds = pb; face.support_index = 0; face.dw = dw; face.id = 1;
      Soup soup;
      soup.faces = &face; soup.count = 1; soup.dim = 1;
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      Fallible<HomogeneousPoint, IntersectError> ri =
          intersect_3_planes(planes[11], planes[12], planes[13]);
      CHECK(ri.ok());
      if (ri.ok()) {
        DefinedPoint ref;
        ref.slot.assign(ri.value());
        ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
        // ★ wref を 0 以外にする。0 だと「維持」と「零で上書き」を区別できない。
        std::int64_t wref[1] = {5};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = parent; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 1;
        VertexSlot pts[16];
        PathSegment segs[3];
        std::int64_t wbuf[3] = {0, 0, 0};
        Workspace ws;
        ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = pts; ws.point_capacity = 16;
        ws.vertices = nullptr; ws.vertex_capacity = 0;
        ws.segs = segs; ws.seg_capacity = 3;
        ws.w = wbuf; ws.w_capacity = 3;
        CandidateBudget b;
        b.interior_candidates = 4; b.reference_candidates = 4; b.path_candidates = 40;
        b.attempts_per_vertex = 2; b.seed = 99u; b.offset_limit = 8; b.use_fp_heuristic = false;
        b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;

        // (a) 子箱 [0,4] x [-4,4]^2: 参照 (-3,0,0) は外なので射影候補 (0,0,0) になる。
        //     親 soup の面 A（x=-1、|y|,|z|<=2、Δw=1）を横断するので WNV は 0 → 1。
        Box child;
        child.lo[0] = 0; child.hi[0] = 4;
        child.lo[1] = -4; child.hi[1] = 4;
        child.lo[2] = -4; child.hi[2] = 4;
        child.face[0] = 14; child.face[1] = 15;
        child.face[2] = parent.face[2]; child.face[3] = parent.face[3];
        child.face[4] = parent.face[4]; child.face[5] = parent.face[5];
        GenerationDiagnostics diag;
        std::int64_t nw[1] = {9};
        SupportPlane defs_np[3] = {proto, proto, proto};  // ★ 呼出側所有（値を受け取る）
        ReferenceResult np;
        np.defs = defs_np; np.w = nw;
        BudgetState bs;
        Fallible<Completion, GenerationError> r =
            update_reference(ctx, child, b, &ws, &np, &bs, &diag);
        CHECK(r.ok());
        const bool ok_prop = r.ok() && r.value() == Completion::propagated;
        CHECK(ok_prop);
        if (ok_prop) {
          CHECK(nw[0] == 6);  // ★ 親 soup なら wref(5) + 1（子 soup だけなら 5 のまま）
          CHECK(np.point.written());
          if (np.point.written()) {
            CHECK(detail_a5g::locate_in_box(np.point.point(), ws.store, child) <= 0);
            // ★ 返ってきた定義三平面は【値】。親 scratch を【別の平面で上書き】しても使える
            //   （索引を返す実装ならここで残差が 0 でなくなる）。
            const int saved_used = ws.store.used;
            // ★ C2-2: 成功でも候補の一時枠は回収されている（値所有なので残す必要がない）
            CHECK(saved_used == prefix);
            if (saved_used == prefix) bump("a5g_reference_scratch_reclaimed");
            for (int i = prefix; i < prefix + 8 && i < ws.store.capacity; ++i)
              planes[i] = planes[1];  // y>=-2 の平面で塗り潰す
            ws.store.used = prefix;
            for (int i = 0; i < 3; ++i) CHECK(classify(np.point.point(), np.defs[i]) == 0);
            ws.store.used = saved_used;
          }
          CHECK(diag.published == 1);
          // ★ 返却（点・定義三平面の値・WNV）が診断 null でも一致する
          Workspace wsn2 = ws;
          wsn2.store.used = prefix;
          SupportPlane defs_nn[3] = {proto, proto, proto};
          std::int64_t nwn[1] = {9};
          ReferenceResult npn;
          npn.defs = defs_nn; npn.w = nwn;
          BudgetState bsn2;
          Fallible<Completion, GenerationError> rn2 =
              update_reference(ctx, child, b, &wsn2, &npn, &bsn2, nullptr);
          const bool same_ref = rn2.ok() && rn2.value() == Completion::propagated &&
                                npn.point.written() && np.point.written();
          CHECK(same_ref);
          if (same_ref) {
            CHECK(nwn[0] == nw[0]);
            CHECK(detail_a5g::point_equal(npn.point.point(), np.point.point()));
            for (int i = 0; i < 3; ++i) {
              CHECK(classify(npn.point.point(), npn.defs[i]) == 0);
              // ★ 係数そのものを比べる（同じ点を含む別の平面を返す変異を検出する）
              CHECK(compare(np.defs[i].a(), npn.defs[i].a()) == 0);
              CHECK(compare(np.defs[i].b(), npn.defs[i].b()) == 0);
              CHECK(compare(np.defs[i].c(), npn.defs[i].c()) == 0);
              CHECK(compare(np.defs[i].d(), npn.defs[i].d()) == 0);
            }
            CHECK(bsn2.reference_left == bs.reference_left);
            CHECK(bsn2.path_left == bs.path_left);
            if (nwn[0] == nw[0] && bsn2.path_left == bs.path_left)
              bump("a5g_diag_reference_match");
          }
          if (nw[0] == 6 && diag.published == 1) bump("a5g_reference_projected");
        }

        // (b) 子箱 [-4,0] x [-4,4]^2: 参照はそのまま維持され、WNV も変わらない
        Workspace ws2 = ws;
        ws2.store.used = prefix;
        Box child2 = child;
        child2.lo[0] = -4; child2.hi[0] = 0;
        const int face_x_le0 = detail_a5g::push_axis_plane(&ws2, 0, 0, 1);
        CHECK(face_x_le0 >= 0);
        child2.face[0] = face_x_le0;
        child2.face[1] = parent.face[1];
        GenerationDiagnostics d2;
        std::int64_t nw2[1] = {9};
        SupportPlane defs_np2[3] = {proto, proto, proto};
        ReferenceResult np2;
        np2.defs = defs_np2; np2.w = nw2;
        BudgetState bs2;
        Fallible<Completion, GenerationError> r2 =
            (face_x_le0 >= 0) ? update_reference(ctx, child2, b, &ws2, &np2, &bs2, &d2)
                              : Fallible<Completion, GenerationError>::failure(
                                    GenerationError::invalid_input);
        CHECK(r2.ok());
        if (r2.ok()) {
          CHECK(r2.value() == Completion::propagated);
          CHECK(nw2[0] == 5);  // 維持なので wref がそのまま出る（零クリアではない）
          CHECK(d2.trace_calls == 0);
          CHECK(d2.published == 1);  // ★ 維持も「公開した」と数える
          if (nw2[0] == 5 && d2.trace_calls == 0 && d2.published == 1)
            bump("a5g_reference_kept");
        }

        // (c) D-6/D-7: 射影先が入力面の上なら棄却し、整数候補列へ進む
        {
          Workspace ws3 = ws;
          ws3.store.used = prefix;
          Box child3 = child;
          child3.lo[0] = -1;
          const int f_lo = detail_a5g::push_axis_plane(&ws3, 0, -1, -1);  // x >= -1
          CHECK(f_lo >= 0);
          if (f_lo >= 0) {
            child3.face[1] = f_lo;
            GenerationDiagnostics d3;
            std::int64_t nw3[1] = {9};
            SupportPlane defs_np3[3] = {proto, proto, proto};
            ReferenceResult np3;
            np3.defs = defs_np3; np3.w = nw3;
            BudgetState bs3;
            Fallible<Completion, GenerationError> r3 =
                update_reference(ctx, child3, b, &ws3, &np3, &bs3, &d3);
            CHECK(r3.ok());
            if (r3.ok()) {
              // 射影候補 (-1,0,0) は面 A（x=-1、|y|,|z|<=2）の上なので棄却される
              CHECK(d3.rejections[static_cast<int>(RejectReason::surface_reference)] >= 1);
              if (r3.value() == Completion::propagated) {
                CHECK(np3.point.written());
                if (np3.point.written()) {
                  CHECK(detail_a5g::locate_in_box(np3.point.point(), ws3.store, child3) <= 0);
                  CHECK(!detail_a5g::on_input_face(ctx, np3.point.point()));
                  CHECK(nw3[0] != 9);  // 伝播した値が書かれている
                }
                CHECK(d3.trace_calls >= 1);
                CHECK(bs3.reference_left < b.reference_candidates);  // 予算を消費している
              }
              if (d3.rejections[static_cast<int>(RejectReason::surface_reference)] >= 1)
                bump("a5g_reference_surface_rejected");
            }
          }
        }

        // (d) D-11: 入口の失敗（零厚の箱は invalid_input、作業域不足は insufficient_capacity）
        {
          Workspace ws4 = ws;
          ws4.store.used = prefix;
          Box bad = child;
          bad.lo[0] = 1; bad.hi[0] = 1;  // 零厚
          GenerationDiagnostics d4;
          std::int64_t nw4[1] = {9};
          SupportPlane defs_np4[3] = {proto, proto, proto};
          ReferenceResult np4;
          np4.defs = defs_np4; np4.w = nw4;
          Fallible<Completion, GenerationError> r4 =
              update_reference(ctx, bad, b, &ws4, &np4, nullptr, &d4);
          CHECK(!r4.ok());
          if (!r4.ok()) CHECK(r4.has_error(GenerationError::invalid_input));

          Workspace ws5 = ws;
          ws5.store.used = prefix;
          ws5.point_capacity = 4;  // 16 未満
          GenerationDiagnostics d5;
          std::int64_t nw5[1] = {9};
          SupportPlane defs_np5[3] = {proto, proto, proto};
          ReferenceResult np5;
          np5.defs = defs_np5; np5.w = nw5;
          Fallible<Completion, GenerationError> r5 =
              update_reference(ctx, child, b, &ws5, &np5, nullptr, &d5);
          CHECK(!r5.ok());
          if (!r5.ok()) CHECK(r5.has_error(GenerationError::insufficient_capacity));
          if (!r4.ok() && !r5.ok() && r4.has_error(GenerationError::invalid_input) &&
              r5.has_error(GenerationError::insufficient_capacity))
            bump("a5g_entry_failures");
        }
      }
    }
  }

  // ---- 追加の対照（独立レビューの指摘 D-1〜D-3・D-6〜D-11）---------------------

  // D-2: 入口の【負側】の範囲検査（正側だけでは、負側の比較を消す変異を検出できない）
  {
    const BoundedInt<56> N = Entry::normal_limit_n();
    const BoundedInt<83> D = Entry::plane_offset_limit_d();
    BoundedInt<1> one;
    CHECK(BoundedInt<1>::try_from_i64(1, one));
    const BoundedInt<57> nm1 = neg(add(N, one));   // -(N+1)
    const BoundedInt<84> dm1 = neg(add(D, one));   // -(D+1)
    bool neg_ok = true;
    {
      auto r = Entry::make_plane(nm1, BoundedInt<57>(), BoundedInt<57>(), D);
      CHECK(!r.ok());
      if (r.ok() || !r.has_error(PlaneEntryError::out_of_range)) neg_ok = false;
    }
    {
      auto r = Entry::make_plane(N, BoundedInt<56>(), BoundedInt<56>(), dm1);
      CHECK(!r.ok());
      if (r.ok() || !r.has_error(PlaneEntryError::out_of_range)) neg_ok = false;
    }
    {  // -N と -D ちょうどは通る
      auto r = Entry::make_plane(neg(N), BoundedInt<56>(), BoundedInt<56>(), neg(D));
      CHECK(r.ok());
      if (!r.ok()) neg_ok = false;
    }
    if (neg_ok) bump("a5g_entry_negative_range");
  }

  // D-3: 変換の【桁繰上がり】と【捨てビットの端数】を踏む
  {
    const std::int64_t two53 = static_cast<std::int64_t>(1) << 53;
    const std::int64_t two54 = static_cast<std::int64_t>(1) << 54;
    // 2^54-1: drop=1、仮数 2^53-1（奇）、half=1、rest なし → 繰上げて 2^54
    // 2^54+3: drop=2、half=1、rest=1 → 繰上げて 2^54+4
    // 2^54+1: drop=2、half=0 → 切り捨てて 2^54
    // -(2^54-1): 絶対値が繰上がる負の入力
    struct Case { std::int64_t in; double want; };
    const Case cases[4] = {{two54 - 1, 18014398509481984.0},
                           {two54 + 3, 18014398509481988.0},
                           {two54 + 1, 18014398509481984.0},
                           {-(two54 - 1), -18014398509481984.0}};
    bool ok = true;
    for (int i = 0; i < 4; ++i) {
      BoundedInt<196> v;
      const bool made = BoundedInt<196>::try_from_i64(cases[i].in, v);
      CHECK(made);
      const double got = made ? detail_a5g::int_to_double(v) : 0.0;
      CHECK(made && got == cases[i].want);
      if (!made || got != cases[i].want) ok = false;
    }
    CHECK(two53 > 0);  // 未使用変数の警告避けではなく、定数の健全性
    if (ok) bump("a5g_conv_carry_sticky");
  }

  // D-9: 主軸の同点は x,y,z 順（法線 (1,1,0) は x を選ぶ）
  {
    std::vector<SupportPlane> v;
    v.reserve(4);
    const P3 a{0, 0, 0}, b{0, 0, 1}, c{1, -1, 0};  // 法線は (1,1,0) 方向
    const bool made = a5_push_plane3(&v, a, b, c);
    CHECK(made);
    if (made) {
      const int axis = detail_a5g::main_axis_of(v[0]);
      CHECK(axis == 0);
      // 実際に |a| == |b| であることも見る（配置の取り違えを検出する）
      const NormalComp na = (v[0].a().sign() < 0) ? neg(v[0].a()) : v[0].a();
      const NormalComp nb = (v[0].b().sign() < 0) ? neg(v[0].b()) : v[0].b();
      CHECK(compare(na, nb) == 0);
      if (axis == 0 && compare(na, nb) == 0) bump("a5g_main_axis_tie");
    }
  }

  // D-8: 最大 k は【範囲】で決まる（|n| = 2 なら 2^53 まで）
  {
    std::vector<SupportPlane> v;
    v.reserve(8);
    const P3 a{0, 0, 0}, b{0, 1, 0}, c{0, 0, 1};
    bool made = a5_push_plane3(&v, a, b, c);  // 法線 (1,0,0)、d=0
    const P3 a2{0, 0, 0}, b2{0, 2, 0}, c2{0, 0, 1};
    made = made && a5_push_plane3(&v, a2, b2, c2);  // 法線 (2,0,0)、d=0
    CHECK(made);
    if (made) {
      const int prefix = static_cast<int>(v.size());
      SupportPlane proto = v[0];
      v.resize(static_cast<std::size_t>(prefix) + 8, proto);
      Workspace ws;
      ws.store.planes = v.data(); ws.store.prefix_count = prefix; ws.store.used = prefix;
      ws.store.capacity = static_cast<int>(v.size());
      ws.points = nullptr; ws.point_capacity = 0;
      ws.vertices = nullptr; ws.vertex_capacity = 0;
      ws.segs = nullptr; ws.seg_capacity = 0;
      ws.w = nullptr; ws.w_capacity = 0;
      int k1 = -1, k2 = -1;
      const int at1 = detail_a5g::push_scaled_offset_max_k(&ws, ws.store.planes[0], 1, &k1);
      const int at2 = detail_a5g::push_scaled_offset_max_k(&ws, ws.store.planes[1], 1, &k2);
      CHECK(at1 >= 0 && at2 >= 0);
      CHECK(k1 == 54);  // |n| = 1
      CHECK(k2 == 53);  // |n| = 2 なので 1 つ小さい
      if (k1 == 54 && k2 == 53) bump("a5g_scale_limit_by_range");
    }
  }

  // ---- D-1: 切り詰めで【連結が切れる】経路（端点は保たれるが中間で食い違う）-----
  //
  // (0,0,0) → (3,3,0) → (0,1,0)。箱 [-2,2]^3 で切ると
  // 区間 0 の終点は (2,2,0)、区間 1 の始点は (3/2,2,0) になり、連結が切れる。
  // ★ 端点（始点・終点）は保たれるので、【連結の検査そのもの】が効いていないと通ってしまう。
  {
    std::vector<SupportPlane> v;
    v.reserve(24);
    Box box;
    bool ok = g_make_box(&v, -2, 2, &box);        // 0..5
    ok = ok && g_push_axis(&v, 2, 0, 1);          // 6: z=0
    ok = ok && g_push_axis(&v, 0, 0, 1);          // 7: x=0
    ok = ok && g_push_axis(&v, 0, 3, 1);          // 8: x=3
    if (ok) {                                     // 9: x-y=0
      const P3 a{0, 0, 0}, b{1, 1, 0}, c{0, 0, 1};
      ok = a5_push_plane3(&v, a, b, c);
    }
    if (ok) {                                     // 10: 2x-3y+3=0
      const P3 a{0, 1, 0}, b{3, 3, 0}, c{0, 1, 1};
      ok = a5_push_plane3(&v, a, b, c);
    }
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      SupportPlane proto = v[0];
      v.resize(static_cast<std::size_t>(prefix) + 32, proto);
      SupportPlane* planes = v.data();
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      VertexSlot pts[16];
      PathSegment segs[3];
      std::int64_t wbuf[3] = {0, 0, 0};
      std::int64_t wref[1] = {0};
      Workspace ws;
      ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
      ws.store.capacity = static_cast<int>(v.size());
      ws.points = pts; ws.point_capacity = 16;
      ws.vertices = nullptr; ws.vertex_capacity = 0;
      ws.segs = segs; ws.seg_capacity = 3;
      ws.w = wbuf; ws.w_capacity = 3;
      Soup empty_soup;
      empty_soup.faces = nullptr; empty_soup.count = 0; empty_soup.dim = 1;
      Fallible<HomogeneousPoint, IntersectError> q0 =
          intersect_3_planes(planes[7], planes[9], planes[6]);   // x=0 ∩ x-y=0 ∩ z=0 → (0,0,0)
      Fallible<HomogeneousPoint, IntersectError> q1 =
          intersect_3_planes(planes[8], planes[9], planes[6]);   // x=3 ∩ x-y=0 ∩ z=0 → (3,3,0)
      Fallible<HomogeneousPoint, IntersectError> q2 =
          intersect_3_planes(planes[7], planes[10], planes[6]);  // x=0 ∩ 2x-3y+3=0 ∩ z=0 → (0,1,0)
      CHECK(q0.ok() && q1.ok() && q2.ok());
      if (q0.ok() && q1.ok() && q2.ok()) {
        DefinedPoint dummy;
        dummy.slot.assign(q0.value());
        dummy.def[0] = 7; dummy.def[1] = 9; dummy.def[2] = 6;
        LocalContext ctx;
        ctx.soup = empty_soup; ctx.pl = pl; ctx.box = box; ctx.reference = dummy;
        ctx.w_ref = wref; ctx.dim = 1;
        const int la0 = detail_a5g::orient_limit(&ws, 7, q0.value(), q1.value());
        const int lb0 = detail_a5g::orient_limit(&ws, 8, q1.value(), q0.value());
        const int la1 = detail_a5g::orient_limit(&ws, 8, q1.value(), q2.value());
        const int lb1 = detail_a5g::orient_limit(&ws, 7, q2.value(), q1.value());
        CHECK(la0 >= 0 && lb0 >= 0 && la1 >= 0 && lb1 >= 0);
        if (la0 >= 0 && lb0 >= 0 && la1 >= 0 && lb1 >= 0) {
          ws.segs[0].line_a = detail_a5g::support_ref(9);
          ws.segs[0].line_b = detail_a5g::support_ref(6);
          ws.segs[0].limit_a = detail_a5g::support_ref(la0);
          ws.segs[0].limit_b = detail_a5g::support_ref(lb0);
          ws.segs[0].start.assign(q0.value());
          ws.segs[0].end.assign(q1.value());
          ws.segs[1].line_a = detail_a5g::support_ref(10);
          ws.segs[1].line_b = detail_a5g::support_ref(6);
          ws.segs[1].limit_a = detail_a5g::support_ref(la1);
          ws.segs[1].limit_b = detail_a5g::support_ref(lb1);
          ws.segs[1].start.assign(q1.value());
          ws.segs[1].end.assign(q2.value());
          GenerationDiagnostics dc;
          diag_reset(&dc);
          const bool kept =
              detail_a5g::clip_path_to_box(ctx, &ws, 2, q0.value(), q2.value(), &dc);
          CHECK(!kept);
          CHECK(dc.rejections[static_cast<int>(RejectReason::box_disconnect)] >= 1);
          // ★ 端点は両方とも保たれている（＝落ちたのは連結の検査である）
          const bool ends_kept =
              detail_a5g::point_equal(ws.segs[0].start.point(), q0.value()) &&
              detail_a5g::point_equal(ws.segs[1].end.point(), q2.value());
          // 切り詰め自体は起きている（区間 0 の終点が (3,3,0) から動いた）
          const bool clipped = !detail_a5g::point_equal(ws.segs[0].end.point(), q1.value());
          CHECK(ends_kept);
          CHECK(clipped);
          if (!kept && ends_kept && clipped &&
              dc.rejections[static_cast<int>(RejectReason::box_disconnect)] >= 1)
            bump("a5g_clip_chain_break");  // ★ 端点保存＋切り詰め発生を条件に含める
        }
      }
    }
  }

  // ---- T10-R: 規定の 2 候補を【本番の評価・予算・公開】へ注入する ---------------
  //
  // 親箱 [-4,4]^3、非表面参照 (-3,0,0)、wref=0、終点 (3,0,0)。
  // 面 A: 法線 -x・x=-1・|y|,|z|<=2・Δw=1／面 B: 法線 -x・x=1・0<=y<=2・|z|<=2・Δw=1。
  // 候補 1（直進）は面 A の内部を通って out.w=1 になった【後】、面 B の辺 y=0 で ineligible。
  // 候補 2（迂回）は両面から外れて no_crossing。★ 部分結果を次候補の参照へ持ち込むと 1 になる。
  {
    std::vector<SupportPlane> v;
    v.reserve(40);
    Box box;
    bool ok = true;
    ok = ok && g_push_axis(&v, 0, -1, -1);  // 0: 面 A の支持（-x-1<=0）
    ok = ok && g_push_axis(&v, 1, -2, -1);  // 1: y>=-2
    ok = ok && g_push_axis(&v, 2, -2, -1);  // 2: z>=-2
    ok = ok && g_push_axis(&v, 1, 2, 1);    // 3: y<=2
    ok = ok && g_push_axis(&v, 2, 2, 1);    // 4: z<=2
    ok = ok && g_push_axis(&v, 0, 1, -1);   // 5: 面 B の支持（-x+1<=0）
    ok = ok && g_push_axis(&v, 1, 0, -1);   // 6: y>=0
    ok = ok && g_make_box(&v, -4, 4, &box); // 7..12
    ok = ok && g_push_axis(&v, 0, -3, 1);   // 13: x=-3
    ok = ok && g_push_axis(&v, 0, 3, 1);    // 14: x=3
    ok = ok && g_push_axis(&v, 1, 0, 1);    // 15: y=0
    ok = ok && g_push_axis(&v, 2, 0, 1);    // 16: z=0
    ok = ok && g_push_axis(&v, 1, -3, 1);   // 17: y=-3
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      SupportPlane proto = v[0];
      v.resize(static_cast<std::size_t>(prefix) + 160, proto);
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx_a[4] = {1, 2, 3, 4};  // |y|,|z| <= 2
      int bidx_b[4] = {6, 2, 3, 4};  // 0 <= y <= 2、|z| <= 2
      PolygonBounds pa;
      pa.kind = bk; pa.index = bidx_a; pa.edges = nullptr; pa.supports = planes; pa.count = 4;
      PolygonBounds pbb;
      pbb.kind = bk; pbb.index = bidx_b; pbb.edges = nullptr; pbb.supports = planes; pbb.count = 4;
      std::int64_t dw[1] = {1};
      SoupFace faces[2];
      faces[0].bounds = pa; faces[0].support_index = 0; faces[0].dw = dw; faces[0].id = 1;
      faces[1].bounds = pbb; faces[1].support_index = 5; faces[1].dw = dw; faces[1].id = 2;
      Soup soup;
      soup.faces = faces; soup.count = 2; soup.dim = 1;  // ★ 走査順は A → B
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      Fallible<HomogeneousPoint, IntersectError> pm300 =
          intersect_3_planes(planes[13], planes[15], planes[16]);  // (-3,0,0)
      Fallible<HomogeneousPoint, IntersectError> p300 =
          intersect_3_planes(planes[14], planes[15], planes[16]);  // (3,0,0)
      Fallible<HomogeneousPoint, IntersectError> pm3m3 =
          intersect_3_planes(planes[13], planes[17], planes[16]);  // (-3,-3,0)
      Fallible<HomogeneousPoint, IntersectError> p3m3 =
          intersect_3_planes(planes[14], planes[17], planes[16]);  // (3,-3,0)
      CHECK(pm300.ok() && p300.ok() && pm3m3.ok() && p3m3.ok());
      if (pm300.ok() && p300.ok() && pm3m3.ok() && p3m3.ok()) {
        DefinedPoint ref;
        ref.slot.assign(pm300.value());
        ref.def[0] = 13; ref.def[1] = 15; ref.def[2] = 16;
        std::int64_t wref[1] = {0};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 1;
        VertexSlot pts[16];
        PathSegment segs[3];
        PathSegment c1[1];
        PathSegment c2[3];
        std::int64_t wbuf[3] = {0, 0, 0};
        Workspace ws;
        ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = pts; ws.point_capacity = 16;
        ws.vertices = nullptr; ws.vertex_capacity = 0;
        ws.segs = segs; ws.seg_capacity = 3;
        ws.w = wbuf; ws.w_capacity = 3;

        // 候補 1: (-3,0,0) → (3,0,0)
        const int a0 = detail_a5g::orient_limit(&ws, 13, pm300.value(), p300.value());
        const int a1 = detail_a5g::orient_limit(&ws, 14, p300.value(), pm300.value());
        // 候補 2: (-3,0,0) → (-3,-3,0) → (3,-3,0) → (3,0,0)
        const int b0 = detail_a5g::orient_limit(&ws, 15, pm300.value(), pm3m3.value());
        const int b1 = detail_a5g::orient_limit(&ws, 17, pm3m3.value(), pm300.value());
        const int b2 = detail_a5g::orient_limit(&ws, 13, pm3m3.value(), p3m3.value());
        const int b3 = detail_a5g::orient_limit(&ws, 14, p3m3.value(), pm3m3.value());
        const int b4 = detail_a5g::orient_limit(&ws, 17, p3m3.value(), p300.value());
        const int b5 = detail_a5g::orient_limit(&ws, 15, p300.value(), p3m3.value());
        CHECK(a0 >= 0 && a1 >= 0 && b0 >= 0 && b1 >= 0 && b2 >= 0 && b3 >= 0 && b4 >= 0 && b5 >= 0);
        if (a0 >= 0 && a1 >= 0 && b0 >= 0 && b1 >= 0 && b2 >= 0 && b3 >= 0 && b4 >= 0 && b5 >= 0) {
          c1[0].line_a = detail_a5g::support_ref(15);
          c1[0].line_b = detail_a5g::support_ref(16);
          c1[0].limit_a = detail_a5g::support_ref(a0);
          c1[0].limit_b = detail_a5g::support_ref(a1);
          c1[0].start.assign(pm300.value());
          c1[0].end.assign(p300.value());
          c2[0].line_a = detail_a5g::support_ref(13);
          c2[0].line_b = detail_a5g::support_ref(16);
          c2[0].limit_a = detail_a5g::support_ref(b0);
          c2[0].limit_b = detail_a5g::support_ref(b1);
          c2[0].start.assign(pm300.value());
          c2[0].end.assign(pm3m3.value());
          c2[1].line_a = detail_a5g::support_ref(17);
          c2[1].line_b = detail_a5g::support_ref(16);
          c2[1].limit_a = detail_a5g::support_ref(b2);
          c2[1].limit_b = detail_a5g::support_ref(b3);
          c2[1].start.assign(pm3m3.value());
          c2[1].end.assign(p3m3.value());
          c2[2].line_a = detail_a5g::support_ref(14);
          c2[2].line_b = detail_a5g::support_ref(16);
          c2[2].limit_a = detail_a5g::support_ref(b4);
          c2[2].limit_b = detail_a5g::support_ref(b5);
          c2[2].start.assign(p3m3.value());
          c2[2].end.assign(p300.value());
          InjectedPath paths[2];
          paths[0].segs = c1; paths[0].seg_count = 1;
          paths[1].segs = c2; paths[1].seg_count = 3;

          CandidateBudget b;
          b.interior_candidates = 4; b.reference_candidates = 4; b.path_candidates = 2;
          b.attempts_per_vertex = 2; b.seed = 3u; b.offset_limit = 8;
          b.use_fp_heuristic = false;
          b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;

          // 予算 2: 候補 1 は不適格、候補 2 が成功して WNV = 0
          GenerationDiagnostics d2;
          BudgetState s2;
          std::int64_t w2[1] = {9};
          bool pub2 = false;
          Fallible<Completion, GenerationError> r2 =
              propagate_with_paths(ctx, b, paths, 2, &ws, w2, &pub2, &s2, &d2);
          CHECK(r2.ok());
          const bool ok_inj = r2.ok() && r2.value() == Completion::propagated && pub2;
          CHECK(ok_inj);
          if (ok_inj) {
            CHECK(w2[0] == 0);          // ★ 部分寄与 1 を引き継いでいない
            CHECK(wref[0] == 0);        // ★ 入力の wref は書き換えられていない
            CHECK(d2.path_candidates == 2);
            CHECK(d2.trace_calls == 2);
            CHECK(d2.rejections[static_cast<int>(RejectReason::trace_ineligible)] == 1);
            CHECK(d2.published == 1);
            CHECK(s2.path_left == 0);
            if (w2[0] == 0 && pub2 && d2.published == 1) bump("a5g_inject_two_candidates");
          }

          // 予算 1: 候補 1 だけで尽きる → exhausted、出力は未公開
          CandidateBudget b1 = b;
          b1.path_candidates = 1;
          GenerationDiagnostics d1;
          BudgetState s1;
          std::int64_t w1[1] = {9};
          bool pub1 = true;
          Fallible<Completion, GenerationError> r1 =
              propagate_with_paths(ctx, b1, paths, 2, &ws, w1, &pub1, &s1, &d1);
          CHECK(r1.ok());
          if (r1.ok()) {
            CHECK(r1.value() == Completion::exhausted);
            CHECK(!pub1);
            CHECK(w1[0] == 9);  // 未公開の出力は書かれない
            CHECK(d1.path_candidates == 1);
            CHECK(d1.trace_calls == 1);
            CHECK(d1.rejections[static_cast<int>(RejectReason::trace_ineligible)] == 1);
            CHECK(d1.published == 0);
            CHECK(s1.path_left == 0);
            // 診断 null でも同じ（予算 1 の側でも比べる）
            BudgetState s1n;
            std::int64_t w1n[1] = {9};
            bool pub1n = true;
            Fallible<Completion, GenerationError> r1n =
                propagate_with_paths(ctx, b1, paths, 2, &ws, w1n, &pub1n, &s1n, nullptr);
            CHECK(r1n.ok());
            if (r1n.ok()) {
              CHECK(r1n.value() == r1.value());
              CHECK(pub1n == pub1);
              CHECK(w1n[0] == w1[0]);
              CHECK(s1n.path_left == s1.path_left);
            }
            if (r1.value() == Completion::exhausted && !pub1 && r1n.ok() &&
                s1n.path_left == s1.path_left)
              bump("a5g_inject_exhausted");
            // ★ 予算を【消費した後】の失敗でも、残予算が返ることを見る
            //   （1 本目は不適格で 1 消費、2 本目を不正形にして失敗させる）
            InjectedPath bad[2];
            bad[0].segs = c1; bad[0].seg_count = 1;
            bad[1].segs = c2; bad[1].seg_count = 0;  // 不正形
            GenerationDiagnostics db;
            BudgetState sb;
            std::int64_t wb3[1] = {9};
            bool pubb = true;
            Fallible<Completion, GenerationError> rb =
                propagate_with_paths(ctx, b, bad, 2, &ws, wb3, &pubb, &sb, &db);
            CHECK(!rb.ok());
            if (!rb.ok()) {
              CHECK(rb.has_error(GenerationError::invalid_input));
              CHECK(!pubb);
              CHECK(wb3[0] == 9);
              // ★ 満額（2）ではなく、1 本消費した後の値が返る
              CHECK(sb.path_left == b.path_candidates - 1);
              CHECK(db.has_last_error);
              if (sb.path_left == b.path_candidates - 1 && rb.has_error(GenerationError::invalid_input))
                bump("a5g_budget_after_consume");
            }

            // ---- N5: 核が拒む形を注入して internal_inconsistency を確かめる --------
            //
            // ★ propagate_with_paths は呼出側の PathSegment をそのまま核へ渡す。
            //   線の 2 枚を【平行】にすると trace.hpp:234 が TraceError::degenerate_line を
            //   返し、map_trace_error（generate.hpp:1177-1182）が internal_inconsistency へ落とす。
            //   平面 15 は y=0、17 は y=-3 で、法線が同じ向き＝平行である。
            // ★ 予算は【消費した後】に失敗する（consume_path_candidate は evaluate_path の
            //   前にある。generate.hpp:1439-1443）ので、残りは満額ではなく 1 本ぶん減る。
            PathSegment deg[1];
            deg[0].line_a = detail_a5g::support_ref(15);
            deg[0].line_b = detail_a5g::support_ref(17);  // ★ 15 と平行
            deg[0].limit_a = detail_a5g::support_ref(a0);
            deg[0].limit_b = detail_a5g::support_ref(a1);
            deg[0].start.assign(pm300.value());
            deg[0].end.assign(p300.value());
            InjectedPath degp[1];
            degp[0].segs = deg; degp[0].seg_count = 1;
            GenerationDiagnostics dd;
            BudgetState sd;
            std::int64_t wd[1] = {9};
            bool pubd = true;
            Fallible<Completion, GenerationError> rd =
                propagate_with_paths(ctx, b, degp, 1, &ws, wd, &pubd, &sd, &dd);
            CHECK(!rd.ok());
            if (!rd.ok()) {
              CHECK(rd.has_error(GenerationError::internal_inconsistency));
              CHECK(!pubd);
              CHECK(wd[0] == 9);  // 未公開の出力は書かれない
              CHECK(sd.path_left == b.path_candidates - 1);  // ★ 1 件消費してから失敗する
              CHECK(dd.path_candidates == 1);
              CHECK(dd.trace_calls == 1);
              CHECK(dd.published == 0);
              CHECK(dd.has_last_error);
              CHECK(dd.has_last_error && dd.last_error == GenerationError::internal_inconsistency);
              if (rd.has_error(GenerationError::internal_inconsistency) &&
                  sd.path_left == b.path_candidates - 1 && dd.trace_calls == 1)
                bump("a5g_err_internal_inconsistency");
            }
          }

          // T-DIAG: 診断 null でも完了状態・公開・出力・予算の残りが一致する
          BudgetState sn;
          std::int64_t wn[1] = {9};
          bool pubn = false;
          Fallible<Completion, GenerationError> rn =
              propagate_with_paths(ctx, b, paths, 2, &ws, wn, &pubn, &sn, nullptr);
          CHECK(rn.ok());
          const bool nn_ok = rn.ok() && r2.ok() && rn.value() == r2.value() &&
                             rn.value() == Completion::propagated && pubn && pub2;
          CHECK(nn_ok);  // ★ 完了状態と公開で先に分岐してから成功出力を比べる
          if (nn_ok) {
            CHECK(wn[0] == w2[0]);
            CHECK(sn.path_left == s2.path_left);
            if (wn[0] == w2[0] && sn.path_left == s2.path_left) bump("a5g_diag_budget_match");
          }
        }
      }
    }
  }

  // ---- 診断の飽和と有効フラグ（§15.1-4・§14.5）---------------------------------
  {
    GenerationDiagnostics d;
    diag_reset(&d);
    CHECK(!d.overflowed);
    CHECK(!d.has_last_error);
    CHECK(!d.has_last_rejection);
    // 上限の直前から注入する（探索制御には使わない量である）
    d.trace_calls = UINT64_MAX - 1;
    detail_a5g::bump(&d, &d.trace_calls);
    CHECK(d.trace_calls == UINT64_MAX);
    CHECK(!d.overflowed);
    detail_a5g::bump(&d, &d.trace_calls);
    CHECK(d.trace_calls == UINT64_MAX);  // 巻き戻らない
    CHECK(d.overflowed);
    // 有効フラグ: 実際の棄却・失敗で立ち、値が読める
    detail_a5g::note_reject(&d, RejectReason::box_disconnect);
    CHECK(d.has_last_rejection);
    CHECK(d.last_rejection == RejectReason::box_disconnect);
    detail_a5g::note_error(&d, GenerationError::winding_overflow);
    CHECK(d.has_last_error);
    CHECK(d.last_error == GenerationError::winding_overflow);
    if (d.overflowed && d.has_last_rejection && d.has_last_error) bump("a5g_diag_saturation");
  }

  // ---- FP プローブの期待値（§14.4）---------------------------------------------
  {
    // 準拠環境では 3 本とも真。★ 期待値そのものと比べているかを、同じ式で確かめる。
    volatile double x1 = 0x1p-1022, y1 = 0x1p-52;
    volatile double d1 = 0x1p-1074, s1 = 0x1p1023;
    volatile double x2 = 0x1.0000002p0, c2 = 0x1.0000004p0;
    CHECK((x1 * y1) == 0x1p-1074);
    CHECK((d1 * s1) == 0x1p-51);
    CHECK((x2 * x2 - c2) == 0.0);
    CHECK(detail_a5g::probe_no_ftz());
    CHECK(detail_a5g::probe_no_daz());
    CHECK(detail_a5g::probe_no_single_rounding());
    CHECK(detail_a5g::probe_rounding());
    if (detail_a5g::probe_no_ftz() && detail_a5g::probe_no_daz() &&
        detail_a5g::probe_no_single_rounding() && detail_a5g::probe_rounding())
      bump("a5g_fp_probes_expected");
  }

  // ---- T11: 大きい係数の交点を GMP の有理数で独立に照合する（§9・§13.3）--------
  //
  // p = (N,1,0,0)、q = (0,N,1,0)、r = (1,0,N,-D) の交点は
  // 分母 N^3+1、分子 (D, -ND, N^2 D)。★ 製品の classify どうしではなく、別経路で見る。
  {
    const BoundedInt<56> N = Entry::normal_limit_n();
    const BoundedInt<83> D = Entry::plane_offset_limit_d();
    BoundedInt<56> one56, zero56;
    CHECK(BoundedInt<56>::try_from_i64(1, one56));
    const BoundedInt<83> zero83;
    Fallible<SupportPlane, PlaneEntryError> rp =
        Entry::make_plane(N, one56, zero56, zero83);
    Fallible<SupportPlane, PlaneEntryError> rq =
        Entry::make_plane(zero56, N, one56, zero83);
    Fallible<SupportPlane, PlaneEntryError> rr =
        Entry::make_plane(one56, zero56, N, neg(D));
    CHECK(rp.ok() && rq.ok() && rr.ok());
    if (rp.ok() && rq.ok() && rr.ok()) {
      Fallible<HomogeneousPoint, IntersectError> hi =
          intersect_3_planes(rp.value(), rq.value(), rr.value());
      CHECK(hi.ok());
      if (hi.ok()) {
        Z zn = oracle::to_mpz(N);
        Z zd = oracle::to_mpz(D);
        Z den, t;
        mpz_mul(t.v, zn.v, zn.v);          // N^2
        mpz_mul(den.v, t.v, zn.v);         // N^3
        mpz_add_ui(den.v, den.v, 1);       // N^3 + 1
        Z nx, ny, nz;
        mpz_set(nx.v, zd.v);               // D
        mpz_mul(ny.v, zn.v, zd.v);         // ND
        mpz_neg(ny.v, ny.v);               // -ND
        mpz_mul(nz.v, t.v, zd.v);          // N^2 D
        if (!a5_denom_ok(hi.value())) return;  // ★ 有理化より前に分母の非零を確かめる
        std::array<Q, 3> got = rational_of(hi.value());
        const Z* num[3] = {&nx, &ny, &nz};
        bool all = true;
        for (int i = 0; i < 3; ++i) {
          Q e;
          mpq_set_num(e.v, num[i]->v);
          mpq_set_den(e.v, den.v);
          mpq_canonicalize(e.v);
          CHECK(mpq_cmp(got[static_cast<std::size_t>(i)].v, e.v) == 0);
          if (mpq_cmp(got[static_cast<std::size_t>(i)].v, e.v) != 0) all = false;
        }
        // p と q を入れ替えると 4 成分すべての符号が反転する
        Fallible<HomogeneousPoint, IntersectError> hs =
            intersect_3_planes(rq.value(), rp.value(), rr.value());
        CHECK(hs.ok());
        if (!hs.ok()) return;  // ★ 失敗したら value() を読まない（CHECK は停止しない）
        {
          Z a1 = oracle::to_mpz(hi.value().x1()), b1 = oracle::to_mpz(hs.value().x1());
          Z a2 = oracle::to_mpz(hi.value().x2()), b2 = oracle::to_mpz(hs.value().x2());
          Z a3 = oracle::to_mpz(hi.value().x3()), b3 = oracle::to_mpz(hs.value().x3());
          Z a4 = oracle::to_mpz(hi.value().x4()), b4 = oracle::to_mpz(hs.value().x4());
          Z n1, n2, n3, n4;
          mpz_neg(n1.v, a1.v); mpz_neg(n2.v, a2.v); mpz_neg(n3.v, a3.v); mpz_neg(n4.v, a4.v);
          const bool flipped = mpz_cmp(n1.v, b1.v) == 0 && mpz_cmp(n2.v, b2.v) == 0 &&
                               mpz_cmp(n3.v, b3.v) == 0 && mpz_cmp(n4.v, b4.v) == 0;
          CHECK(flipped);
          if (!flipped) all = false;
          // 負の分母でも有理座標は一致する（符号の扱いを見る）
          if (!a5_denom_ok(hs.value())) return;  // ★ ここでも有理化の前に保護する
          std::array<Q, 3> got2 = rational_of(hs.value());
          for (int i = 0; i < 3; ++i) {
            CHECK(mpq_cmp(got[static_cast<std::size_t>(i)].v,
                          got2[static_cast<std::size_t>(i)].v) == 0);
            if (mpq_cmp(got[static_cast<std::size_t>(i)].v,
                        got2[static_cast<std::size_t>(i)].v) != 0)
              all = false;
          }
        }
        // ★ 大係数の点を、製品の交差積比較（B364、compare で B365）へ通す
        BoundedInt<1> one1;
        CHECK(BoundedInt<1>::try_from_i64(1, one1));
        Fallible<SupportPlane, PlaneEntryError> rr3 =
            Entry::make_plane(one56, zero56, N, add(neg(D), one1));  // d = -D+1 の別平面
        CHECK(rr3.ok());
        if (rr3.ok()) {
          Fallible<HomogeneousPoint, IntersectError> h2 =
              intersect_3_planes(rp.value(), rq.value(), rr3.value());
          CHECK(h2.ok());
          if (h2.ok()) {
            // ★ 別点も GMP で独立に照合する（分子は D-1 側。分母保護を先に置く）
            if (!a5_denom_ok(h2.value())) return;
            Z zd1;
            mpz_sub_ui(zd1.v, zd.v, 1);  // D - 1
            Z m1, m2, m3;
            mpz_set(m1.v, zd1.v);
            mpz_mul(m2.v, zn.v, zd1.v);
            mpz_neg(m2.v, m2.v);
            mpz_mul(m3.v, t.v, zd1.v);
            std::array<Q, 3> got3 = rational_of(h2.value());
            const Z* num3[3] = {&m1, &m2, &m3};
            for (int i = 0; i < 3; ++i) {
              Q e;
              mpq_set_num(e.v, num3[i]->v);
              mpq_set_den(e.v, den.v);
              mpq_canonicalize(e.v);
              CHECK(mpq_cmp(got3[static_cast<std::size_t>(i)].v, e.v) == 0);
              if (mpq_cmp(got3[static_cast<std::size_t>(i)].v, e.v) != 0) all = false;
            }
            // 同じ点どうしは一致、別の点とは不一致（分母が違っても交差積で判定できる）
            CHECK(detail_a5g::point_equal(hi.value(), hi.value()));
            CHECK(!detail_a5g::point_equal(hi.value(), h2.value()));
            CHECK(detail_a5g::coord_equal(hi.value(), hi.value(), 0));
            CHECK(!detail_a5g::coord_equal(hi.value(), h2.value(), 0));
            // 符号反転した同じ点は、交差積では一致する
            CHECK(detail_a5g::point_equal(hi.value(), hs.value()));
            if (!detail_a5g::point_equal(hi.value(), h2.value()) &&
                detail_a5g::point_equal(hi.value(), hs.value()))
              bump("a5g_cross_product_compare");
          } else {
            all = false;
          }
        }
        if (all) bump("a5g_gmp_large_intersection");
      }
    }
  }

  // ---- T1 の広幅経路: B110/B139 の受理と、高位肢が非零の拒否、最大 k 不存在 -----
  {
    const BoundedInt<56> N = Entry::normal_limit_n();
    const BoundedInt<83> D = Entry::plane_offset_limit_d();
    bool wide_ok = true;
    // (a) B110/B139 の値として N・D ちょうどを渡す（型は広いまま）
    {
      const BoundedInt<110> nx = N;   // 拡大変換
      const BoundedInt<110> z110;
      const BoundedInt<139> d139 = D;
      auto r = Entry::make_plane(nx, z110, z110, d139);
      CHECK(r.ok());
      if (!r.ok()) wide_ok = false;
    }
    // (b) 高位肢が非零（2^64）を渡すと拒否される（下位 64 ビットだけ見る実装を落とす）
    {
      BoundedInt<70> big;
      const std::uint64_t raw[2] = {0u, 1u};  // 2^64
      CHECK(BoundedInt<70>::try_from_limbs(raw, 2, big));
      const BoundedInt<70> z70;
      auto r = Entry::make_plane(big, z70, z70, D);
      CHECK(!r.ok());
      if (r.ok() || !r.has_error(PlaneEntryError::out_of_range)) wide_ok = false;
    }
    // (c) d = D では、どの k でも |2^k D + i| > D なので最大 k が存在しない
    {
      std::vector<SupportPlane> v;
      v.reserve(4);
      // 法線 (1,0,0)、d = D の平面を検査付き入口で作る
      BoundedInt<56> one56, zero56;
      CHECK(BoundedInt<56>::try_from_i64(1, one56));
      auto rp = Entry::make_plane(one56, zero56, zero56, D);
      CHECK(rp.ok());
      if (rp.ok()) {
        v.push_back(rp.value());
        const int prefix = static_cast<int>(v.size());
        SupportPlane proto = v[0];
        v.resize(static_cast<std::size_t>(prefix) + 8, proto);
        Workspace ws;
        ws.store.planes = v.data(); ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = nullptr; ws.point_capacity = 0;
        ws.vertices = nullptr; ws.vertex_capacity = 0;
        ws.segs = nullptr; ws.seg_capacity = 0;
        ws.w = nullptr; ws.w_capacity = 0;
        int k = -1;
        const int at = detail_a5g::push_scaled_offset_max_k(&ws, ws.store.planes[0], 1, &k);
        CHECK(at < 0);  // ★ k が 1 つも無い
        if (at >= 0) wide_ok = false;
        // 一方 d = -D なら k = 0 で入る（非対称であることを確かめる）
        auto rm = Entry::make_plane(one56, zero56, zero56, neg(D));
        CHECK(rm.ok());
        if (rm.ok()) {
          const int at2 = detail_a5g::push_scaled_offset(&ws, rm.value(), 0, 1);
          CHECK(at2 >= 0);
          if (at2 < 0) wide_ok = false;
          // (d) 広い i（D そのもの）も指定注入で受けられる
          const int at3 = detail_a5g::push_scaled_offset_wide(&ws, rm.value(), 0, D);
          CHECK(at3 >= 0);  // -D + D = 0 は |d| <= D
          if (at3 < 0) wide_ok = false;
        } else {
          wide_ok = false;
        }
      } else {
        wide_ok = false;
      }
    }
    if (wide_ok) bump("a5g_entry_wide_paths");
  }

  // ---- C2 / C3 の検出器: 総補助枠の不足と、FP 試行の予算消費 -------------------
  {
    std::vector<SupportPlane> v;
    v.reserve(24);
    Box box;
    bool ok = true;
    ok = ok && g_push_axis(&v, 2, 0, 1);   // 0: z=0（葉の支持）
    ok = ok && g_push_axis(&v, 0, 0, -1);  // 1: x>=0
    ok = ok && g_push_axis(&v, 1, 0, -1);  // 2: y>=0
    ok = ok && g_push_axis(&v, 0, 1, 1);   // 3: x<=1
    ok = ok && g_push_axis(&v, 1, 1, 1);   // 4: y<=1
    ok = ok && g_make_box(&v, -2, 2, &box);
    ok = ok && g_push_axis(&v, 0, 0, 1);   // 11: x=0
    ok = ok && g_push_axis(&v, 1, 0, 1);   // 12: y=0
    ok = ok && g_push_axis(&v, 2, 1, 1);   // 13: z=1
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      SupportPlane proto = v[0];
      v.resize(static_cast<std::size_t>(prefix) + 64, proto);  // ★ 128 に満たない総補助枠
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx[4] = {1, 2, 3, 4};
      PolygonBounds pb;
      pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = planes; pb.count = 4;
      std::int64_t dw[1] = {1};
      SoupFace face;
      face.bounds = pb; face.support_index = 0; face.dw = dw; face.id = 1;
      Soup soup;
      soup.faces = &face; soup.count = 1; soup.dim = 1;
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      Fallible<HomogeneousPoint, IntersectError> ri =
          intersect_3_planes(planes[11], planes[12], planes[13]);
      CHECK(ri.ok());
      if (ri.ok()) {
        DefinedPoint ref;
        ref.slot.assign(ri.value());
        ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
        std::int64_t wref[1] = {0};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 1;
        VertexSlot pts[16];
        VertexSlot verts[8];
        PathSegment segs[3];
        std::int64_t wbuf[3] = {0, 0, 0};
        Workspace ws;
        ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = pts; ws.point_capacity = 16;
        ws.vertices = verts; ws.vertex_capacity = 8;
        ws.segs = segs; ws.seg_capacity = 3;
        ws.w = wbuf; ws.w_capacity = 3;
        CandidateBudget b;
        b.interior_candidates = 8; b.reference_candidates = 4; b.path_candidates = 40;
        b.attempts_per_vertex = 2; b.seed = 5u; b.offset_limit = 8;
        b.use_fp_heuristic = false;
        b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;
        GenerationDiagnostics d;
        LeafOutcome o;
        std::int64_t wf[1] = {9}, wb[1] = {9};
        // C2: 総補助枠が 128 に満たないので、計算の前に容量不足で返る
        Fallible<Completion, GenerationError> r =
            classify_leaf(ctx, b, 0, pb, true, &ws, &o, wf, wb, nullptr, nullptr, &d);
        CHECK(!r.ok());
        if (!r.ok()) {
          CHECK(r.has_error(GenerationError::insufficient_capacity));
          CHECK(!o.published);
          CHECK(wf[0] == 9 && wb[0] == 9);
          CHECK(d.valid_checks == 0);  // 容量検査は valid 判定より前
          if (r.has_error(GenerationError::insufficient_capacity)) bump("a5g_capacity_total");
        }
      }
    }
  }

  // C3: FP 候補の早期棄却でも予算を消費する（内点予算 1 で尽きる）
  {
    std::vector<SupportPlane> v;
    v.reserve(24);
    Box box;
    bool ok = true;
    ok = ok && g_push_axis(&v, 2, 0, 1);
    ok = ok && g_push_axis(&v, 0, 0, -1);
    ok = ok && g_push_axis(&v, 1, 0, -1);
    ok = ok && g_push_axis(&v, 0, 1, 1);
    ok = ok && g_push_axis(&v, 1, 1, 1);
    ok = ok && g_make_box(&v, -2, 2, &box);
    ok = ok && g_push_axis(&v, 0, 0, 1);
    ok = ok && g_push_axis(&v, 1, 0, 1);
    ok = ok && g_push_axis(&v, 2, 1, 1);
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      SupportPlane proto = v[0];
      v.resize(static_cast<std::size_t>(prefix) + 160, proto);
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx[4] = {1, 2, 3, 4};
      PolygonBounds pb;
      pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = planes; pb.count = 4;
      std::int64_t dw[1] = {1};
      SoupFace face;
      face.bounds = pb; face.support_index = 0; face.dw = dw; face.id = 1;
      Soup soup;
      soup.faces = &face; soup.count = 1; soup.dim = 1;
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      Fallible<HomogeneousPoint, IntersectError> ri =
          intersect_3_planes(planes[11], planes[12], planes[13]);
      CHECK(ri.ok());
      if (ri.ok()) {
        DefinedPoint ref;
        ref.slot.assign(ri.value());
        ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
        std::int64_t wref[1] = {0};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 1;
        VertexSlot pts[16];
        VertexSlot verts[8];
        PathSegment segs[3];
        std::int64_t wbuf[3] = {0, 0, 0};
        Workspace ws;
        ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = pts; ws.point_capacity = 16;
        ws.vertices = verts; ws.vertex_capacity = 8;
        ws.segs = segs; ws.seg_capacity = 3;
        ws.w = wbuf; ws.w_capacity = 3;
        CandidateBudget b;
        b.interior_candidates = 1;  // ★ FP の 1 件だけ
        b.reference_candidates = 4; b.path_candidates = 40;
        b.attempts_per_vertex = 2; b.seed = 11u; b.offset_limit = 8;
        b.use_fp_heuristic = true;
        b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;
        GenerationDiagnostics d;
        LeafOutcome o;
        BudgetState bs;
        std::int64_t wf[1] = {9}, wb[1] = {9};
        Fallible<Completion, GenerationError> r =
            classify_leaf(ctx, b, 0, pb, true, &ws, &o, wf, wb, &bs, nullptr, &d);
        CHECK(r.ok());
        if (r.ok()) {
          // 丸め重心 (1,1) は角で棄却され、予算 1 を使い切る → 代替へ進めない
          CHECK(r.value() == Completion::exhausted);
          CHECK(!o.published);
          CHECK(wf[0] == 9 && wb[0] == 9);
          CHECK(d.heuristic_candidates == 1);
          CHECK(d.alternative_tries == 0);  // ★ 消費していなければここが 1 以上になる
          CHECK(d.interior_accepted == 0);
          CHECK(bs.interior_left == 0);
          if (r.value() == Completion::exhausted && d.alternative_tries == 0 &&
              bs.interior_left == 0)
            bump("a5g_fp_consumes_budget");
        }
      }
    }
  }

  // ---- C2 の検出器 2 種（残件2）------------------------------------------------
  //
  // (a) 総枠 128 の【一部を使用中】でも正常に進める（旧 capacity-used>=128 なら拒否される）
  // (b) 総枠は足りるが【この呼出しに要る一時枠】が無いときは、計算前に容量不足
  {
    std::vector<SupportPlane> v;
    v.reserve(32);
    Box box;
    bool ok = true;
    ok = ok && g_push_axis(&v, 2, 0, 1);   // 0: z=0（葉の支持）
    ok = ok && g_push_axis(&v, 0, 0, -1);  // 1: x>=0
    ok = ok && g_push_axis(&v, 1, 0, -1);  // 2: y>=0
    ok = ok && g_push_axis(&v, 0, 1, 1);   // 3: x<=1
    ok = ok && g_push_axis(&v, 1, 1, 1);   // 4: y<=1
    ok = ok && g_make_box(&v, -2, 2, &box);
    ok = ok && g_push_axis(&v, 0, 0, 1);   // 11: x=0
    ok = ok && g_push_axis(&v, 1, 0, 1);   // 12: y=0
    ok = ok && g_push_axis(&v, 2, 1, 1);   // 13: z=1
    CHECK(ok);
    if (ok) {
      const int prefix = static_cast<int>(v.size());
      SupportPlane proto = v[0];
      v.resize(static_cast<std::size_t>(prefix) + 160, proto);
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx[4] = {1, 2, 3, 4};
      PolygonBounds pb;
      pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = planes; pb.count = 4;
      std::int64_t dw[1] = {1};
      SoupFace face;
      face.bounds = pb; face.support_index = 0; face.dw = dw; face.id = 1;
      Soup soup;
      soup.faces = &face; soup.count = 1; soup.dim = 1;
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      Fallible<HomogeneousPoint, IntersectError> ri =
          intersect_3_planes(planes[11], planes[12], planes[13]);
      CHECK(ri.ok());
      if (ri.ok()) {
        DefinedPoint ref;
        ref.slot.assign(ri.value());
        ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
        std::int64_t wref[1] = {0};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 1;
        VertexSlot pts[16];
        VertexSlot verts[8];
        PathSegment segs[3];
        std::int64_t wbuf[3] = {0, 0, 0};
        CandidateBudget b;
        b.interior_candidates = 8; b.reference_candidates = 4; b.path_candidates = 40;
        b.attempts_per_vertex = 2; b.seed = 21u; b.offset_limit = 8;
        b.use_fp_heuristic = false;
        b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;

        // (a) 総枠 160 のうち 100 枚を使用中（残り 60）。★ 旧「追加の空き 128」なら落ちる。
        {
          Workspace ws;
          ws.store.planes = planes; ws.store.prefix_count = prefix;
          ws.store.used = prefix + 100;
          ws.store.capacity = static_cast<int>(v.size());
          ws.points = pts; ws.point_capacity = 16;
          ws.vertices = verts; ws.vertex_capacity = 8;
          ws.segs = segs; ws.seg_capacity = 3;
          ws.w = wbuf; ws.w_capacity = 3;
          GenerationDiagnostics d;
          LeafOutcome o;
          std::int64_t wf[1] = {9}, wb[1] = {9};
          Fallible<Completion, GenerationError> r =
              classify_leaf(ctx, b, 0, pb, true, &ws, &o, wf, wb, nullptr, nullptr, &d);
          CHECK(r.ok());
          const bool pub = r.ok() && r.value() == Completion::classified && o.published;
          CHECK(pub);
          if (pub) {
            CHECK(wf[0] == 0 && wb[0] == 1);
            if (wf[0] == 0 && wb[0] == 1) bump("a5g_capacity_partial_used");
          }
        }
        // (b) 総枠は 160 だが、残りが一時枠（32）に満たない
        {
          Workspace ws;
          ws.store.planes = planes; ws.store.prefix_count = prefix;
          ws.store.used = static_cast<int>(v.size()) - 5;  // 残り 5 枚
          ws.store.capacity = static_cast<int>(v.size());
          ws.points = pts; ws.point_capacity = 16;
          ws.vertices = verts; ws.vertex_capacity = 8;
          ws.segs = segs; ws.seg_capacity = 3;
          ws.w = wbuf; ws.w_capacity = 3;
          GenerationDiagnostics d;
          LeafOutcome o;
          std::int64_t wf[1] = {9}, wb[1] = {9};
          Fallible<Completion, GenerationError> r =
              classify_leaf(ctx, b, 0, pb, true, &ws, &o, wf, wb, nullptr, nullptr, &d);
          CHECK(!r.ok());
          if (!r.ok()) {
            CHECK(r.has_error(GenerationError::insufficient_capacity));
            CHECK(!o.published);
            CHECK(wf[0] == 9 && wb[0] == 9);
            // ★ この行が実質の識別子である。一時枠の検査を消すと本計算へ進み valid_checks が 1 になる。
            CHECK(d.valid_checks == 0);
            if (r.has_error(GenerationError::insufficient_capacity) && d.valid_checks == 0)
              bump("a5g_capacity_scratch_short");
          }
        }
      }
    }
  }

  // ---- C3 の検出器: 丸め候補が【できる前】に棄却されても予算を消費する ----------
  //
  // 一辺 2^-54 の正方形を (V,V) の隅に置く。4 頂点の binary64 近似はすべて等しくなるので、
  // fan の面積は厳密に 0 になり、**丸め候補を作る前に**棄却される（零近似面積）。
  {
    // 2^54・V - 1（= 2^54・(V - 2^-54)）を作る
    BoundedInt<55> pow54;
    CHECK(BoundedInt<55>::try_from_i64(static_cast<std::int64_t>(1) << 54, pow54));
    Coord vcoord;
    CHECK(Coord::try_from_i64(kCoordLimitV, vcoord));
    const BoundedInt<81> big = mul(pow54, vcoord);       // 2^54 V
    BoundedInt<1> one1;
    CHECK(BoundedInt<1>::try_from_i64(1, one1));
    const BoundedInt<82> lo_d = sub(big, one1);          // 2^54 V - 1
    BoundedInt<110> npos, nneg, zero110;
    CHECK(BoundedInt<110>::try_from_i64(static_cast<std::int64_t>(1) << 54, npos));
    nneg = neg(npos);
    BoundedInt<110> one110;
    CHECK(BoundedInt<110>::try_from_i64(1, one110));
    BoundedInt<82> minus_v;
    CHECK(BoundedInt<82>::try_from_i64(-kCoordLimitV, minus_v));
    // 境界（巡回順）: x >= V-2^-54 → y >= V-2^-54 → x <= V → y <= V
    Fallible<SupportPlane, PlaneEntryError> b0 =
        Entry::make_plane(nneg, zero110, zero110, lo_d);
    Fallible<SupportPlane, PlaneEntryError> b1 =
        Entry::make_plane(zero110, nneg, zero110, lo_d);
    Fallible<SupportPlane, PlaneEntryError> b2 =
        Entry::make_plane(one110, zero110, zero110, minus_v);
    Fallible<SupportPlane, PlaneEntryError> b3 =
        Entry::make_plane(zero110, one110, zero110, minus_v);
    CHECK(b0.ok() && b1.ok() && b2.ok() && b3.ok());
    if (b0.ok() && b1.ok() && b2.ok() && b3.ok()) {
      std::vector<SupportPlane> v;
      v.reserve(32);
      Box box;
      bool ok = g_push_axis(&v, 2, 0, 1);  // 0: z=0（支持）
      CHECK(ok);
      if (ok) {
        v.push_back(b0.value());  // 1
        v.push_back(b1.value());  // 2
        v.push_back(b2.value());  // 3
        v.push_back(b3.value());  // 4
        ok = g_make_box(&v, -kCoordLimitV, kCoordLimitV, &box);  // 5..10
        ok = ok && g_push_axis(&v, 0, 0, 1);   // 11: x=0
        ok = ok && g_push_axis(&v, 1, 0, 1);   // 12: y=0
        ok = ok && g_push_axis(&v, 2, 1, 1);   // 13: z=1
        CHECK(ok);
        if (ok) {
          const int prefix = static_cast<int>(v.size());
          SupportPlane proto = v[0];
          v.resize(static_cast<std::size_t>(prefix) + 160, proto);
          SupportPlane* planes = v.data();
          const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                                   BoundKind::support};
          int bidx[4] = {1, 2, 3, 4};
          PolygonBounds pb;
          pb.kind = bk; pb.index = bidx; pb.edges = nullptr; pb.supports = planes; pb.count = 4;
          std::int64_t dw[1] = {1};
          SoupFace face;
          face.bounds = pb; face.support_index = 0; face.dw = dw; face.id = 1;
          Soup soup;
          soup.faces = &face; soup.count = 1; soup.dim = 1;
          PlaneArrays pl;
          pl.edges = nullptr; pl.supports = planes;
          Fallible<HomogeneousPoint, IntersectError> ri =
              intersect_3_planes(planes[11], planes[12], planes[13]);
          CHECK(ri.ok());
          if (ri.ok()) {
            DefinedPoint ref;
            ref.slot.assign(ri.value());
            ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
            std::int64_t wref[1] = {0};
            LocalContext ctx;
            ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
            ctx.w_ref = wref; ctx.dim = 1;
            VertexSlot pts[16];
            VertexSlot verts[8];
            PathSegment segs[3];
            std::int64_t wbuf[3] = {0, 0, 0};
            Workspace ws;
            ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
            ws.store.capacity = static_cast<int>(v.size());
            ws.points = pts; ws.point_capacity = 16;
            ws.vertices = verts; ws.vertex_capacity = 8;
            ws.segs = segs; ws.seg_capacity = 3;
            ws.w = wbuf; ws.w_capacity = 3;
            CandidateBudget b;
            b.interior_candidates = 1;  // ★ FP の 1 件だけ
            b.reference_candidates = 4; b.path_candidates = 40;
            b.attempts_per_vertex = 2; b.seed = 31u; b.offset_limit = 8;
            b.use_fp_heuristic = true;
            b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;
            GenerationDiagnostics d;
            LeafOutcome o;
            BudgetState bs;
            std::int64_t wf[1] = {9}, wb[1] = {9};
            Fallible<Completion, GenerationError> r =
                classify_leaf(ctx, b, 0, pb, true, &ws, &o, wf, wb, &bs, nullptr, &d);
            CHECK(r.ok());
            if (r.ok()) {
              // ★ 丸め候補は作られていない（零近似面積で棄却）。それでも予算は消費する。
              CHECK(!d.has_rounded_candidate);
              CHECK(d.heuristic_candidates == 1);
              CHECK(d.alternative_tries == 0);
              CHECK(bs.interior_left == 0);
              CHECK(r.value() == Completion::exhausted);
              CHECK(!o.published);
              if (!d.has_rounded_candidate && d.heuristic_candidates == 1 &&
                  d.alternative_tries == 0 && r.value() == Completion::exhausted)
                bump("a5g_fp_zero_area_consumes");
            }
          }
        }
      }
    }
  }

  // ---- 次の内点へ進む第 2 反復（C3 の到達対照）--------------------------------
  //
  // 葉は z=0 の [0,2]^2、参照は (0,0,1)、箱は [-4,4]^3。
  // 面 B（2z-1=0、0<=x<=1・0<=y<=2、Δw=(0,1)）を置くと:
  //   内点候補 1（丸め重心 (1,1,0)）への経路は、最終区間が B の辺 x=1 を通るので ineligible。
  //   内点候補 2（代替内点 (2^-54, 2^-54, 0)）への経路は B の内部を通るので成立する。
  // ★ 「経路が尽きたら次の内点へ進む」が無いと exhausted になる。
  {
    std::vector<SupportPlane> v;
    v.reserve(32);
    Box box;
    bool ok = true;
    ok = ok && g_push_axis(&v, 2, 0, 1);   // 0: z=0（葉の支持、法線 +z）
    ok = ok && g_push_axis(&v, 0, 0, -1);  // 1: x>=0
    ok = ok && g_push_axis(&v, 1, 0, -1);  // 2: y>=0
    ok = ok && g_push_axis(&v, 0, 2, 1);   // 3: x<=2
    ok = ok && g_push_axis(&v, 1, 2, 1);   // 4: y<=2
    ok = ok && g_make_box(&v, -4, 4, &box);  // 5..10
    ok = ok && g_push_axis(&v, 0, 0, 1);   // 11: x=0
    ok = ok && g_push_axis(&v, 1, 0, 1);   // 12: y=0
    ok = ok && g_push_axis(&v, 2, 1, 1);   // 13: z=1
    ok = ok && g_push_axis(&v, 0, 1, 1);   // 14: x<=1（面 B の境界）
    CHECK(ok);
    // 面 B の支持: 2z - 1 = 0
    BoundedInt<56> zero56, two56;
    CHECK(BoundedInt<56>::try_from_i64(2, two56));
    BoundedInt<83> minus_one;
    CHECK(BoundedInt<83>::try_from_i64(-1, minus_one));
    Fallible<SupportPlane, PlaneEntryError> bsup =
        Entry::make_plane(zero56, zero56, two56, minus_one);
    CHECK(bsup.ok());
    if (ok && bsup.ok()) {
      v.push_back(bsup.value());  // 15: 2z-1=0
      const int prefix = static_cast<int>(v.size());
      SupportPlane proto = v[0];
      v.resize(static_cast<std::size_t>(prefix) + 160, proto);
      SupportPlane* planes = v.data();
      const BoundKind bk[4] = {BoundKind::support, BoundKind::support, BoundKind::support,
                               BoundKind::support};
      int bidx_leaf[4] = {1, 2, 3, 4};   // x>=0 → y>=0 → x<=2 → y<=2
      int bidx_b[4] = {1, 2, 14, 4};     // x>=0 → y>=0 → x<=1 → y<=2
      PolygonBounds pb_leaf;
      pb_leaf.kind = bk; pb_leaf.index = bidx_leaf; pb_leaf.edges = nullptr;
      pb_leaf.supports = planes; pb_leaf.count = 4;
      PolygonBounds pb_b;
      pb_b.kind = bk; pb_b.index = bidx_b; pb_b.edges = nullptr;
      pb_b.supports = planes; pb_b.count = 4;
      std::int64_t dw_leaf[2] = {1, 0};
      std::int64_t dw_b[2] = {0, 1};
      SoupFace faces[2];
      faces[0].bounds = pb_leaf; faces[0].support_index = 0; faces[0].dw = dw_leaf; faces[0].id = 1;
      faces[1].bounds = pb_b; faces[1].support_index = 15; faces[1].dw = dw_b; faces[1].id = 2;
      Soup soup;
      soup.faces = faces; soup.count = 2; soup.dim = 2;
      PlaneArrays pl;
      pl.edges = nullptr; pl.supports = planes;
      Fallible<HomogeneousPoint, IntersectError> ri =
          intersect_3_planes(planes[11], planes[12], planes[13]);
      CHECK(ri.ok());
      if (ri.ok()) {
        DefinedPoint ref;
        ref.slot.assign(ri.value());
        ref.def[0] = 11; ref.def[1] = 12; ref.def[2] = 13;
        std::int64_t wref[2] = {0, 0};
        LocalContext ctx;
        ctx.soup = soup; ctx.pl = pl; ctx.box = box; ctx.reference = ref;
        ctx.w_ref = wref; ctx.dim = 2;
        VertexSlot pts[16];
        VertexSlot verts[8];
        PathSegment segs[3];
        std::int64_t wbuf[6] = {0, 0, 0, 0, 0, 0};
        Workspace ws;
        ws.store.planes = planes; ws.store.prefix_count = prefix; ws.store.used = prefix;
        ws.store.capacity = static_cast<int>(v.size());
        ws.points = pts; ws.point_capacity = 16;
        ws.vertices = verts; ws.vertex_capacity = 8;
        ws.segs = segs; ws.seg_capacity = 3;
        ws.w = wbuf; ws.w_capacity = 6;
        CandidateBudget b;
        b.interior_candidates = 4;   // ★ 2 個目の内点まで進める
        b.reference_candidates = 4;
        b.path_candidates = 60;      // 候補 1 の 36 順列ぶんを含む
        b.attempts_per_vertex = 2; b.seed = 41u; b.offset_limit = 8;
        b.use_fp_heuristic = true;
        b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;
        GenerationDiagnostics d;
        LeafOutcome o;
        BudgetState bs;
        std::int64_t wf[2] = {9, 9}, wb[2] = {9, 9};
        Fallible<Completion, GenerationError> r =
            classify_leaf(ctx, b, 0, pb_leaf, true, &ws, &o, wf, wb, &bs, nullptr, &d);
        CHECK(r.ok());
        const bool pub = r.ok() && r.value() == Completion::classified && o.published;
        CHECK(pub);
        if (pub) {
          // 候補 2 の経路は面 B を厳密内部で横断する（σ=+1）。最終点は葉の上。
          CHECK(wf[0] == 0 && wf[1] == 1);
          CHECK(wb[0] == 1 && wb[1] == 1);
          // ★ 1 個目の内点では経路が尽き、2 個目で成功したことを計数で見る
          CHECK(d.heuristic_candidates == 1);
          CHECK(d.alternative_tries >= 1);
          CHECK(d.interior_accepted == 2);  // 候補 1 も内点としては採択されている
          CHECK(d.rejections[static_cast<int>(RejectReason::trace_ineligible)] >= 1);
          CHECK(bs.interior_left <= b.interior_candidates - 2);
          if (wf[1] == 1 && wb[0] == 1 && d.interior_accepted == 2 &&
              d.rejections[static_cast<int>(RejectReason::trace_ineligible)] >= 1)
            bump("a5g_next_interior_retry");
        }
      }
    }
  }
}

int main(int argc, char** argv) {
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-abort-child") == 0) return ea12_abort_child();
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-ok-child") == 0) return ea12_ok_child();
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-other-abort-child") == 0)
    return ea12_other_abort_child();
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-hang-child") == 0) return ea12_hang_child();
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-halfclose-child") == 0)
    return ea12_halfclose_child();
  if (argc >= 2 && std::strcmp(argv[1], "--a5g-fp-round-child") == 0) return a5g_fp_child("round");
  if (argc >= 2 && std::strcmp(argv[1], "--a5g-fp-ftz-child") == 0) return a5g_fp_child("ftz");
  if (argc >= 2 && std::strcmp(argv[1], "--a5g-fp-daz-child") == 0) return a5g_fp_child("daz");

  ea01();
  ea02();
  ea03();
  ea04();
  ea05_to_10();
  ea11();
  randomized_differential(3000);
  a1_edge_planes();
  a2_polygons();
  a3_split();
  a4_bsp();
  a4_coplanar();
  a4_more();
  a5_trace();
  a5_generate();
  a5g_fp_anomaly_checks(argv[0]);
  a6_boolean();
  ea12_result_type_checks();
  ea12_process_checks(argv[0]);

  const char* required[] = {
      "ea01_case_carry_chain",   "ea01_case_borrow_chain",
      "ea01_case_mul_carrymid",  "ea01_case_high_limb_only",
      "try_from_i64_boundary_case",
      "point_out_of_range",      "plane_out_of_range",
      "plane_offset_negative_out_of_range",
      "degenerate_points",       "zero_normal_plane",
      "parallel_true",           "parallel_false",
      "denominator_positive",    "denominator_negative",
      "no_unique_intersection",  "classify_zero",
      "noninteger_intersection", "cancellation_small_det",
      "eval_exact_zero",         "ea11_case_r4_fixed",
      "ea11_case_helper_edge",
      // 結果型（RR-3）
      "result_type_plane_from_points", "result_type_point_entry",
      "result_type_plane_entry_oor",   "result_type_plane_entry_degenerate",
      "result_type_error_reason_swap", "result_type_intersect",
      // 子プロセス検査（RR-2）
      "ea12_abort_confirmed",          "ea12_other_abort_distinguished",
      "ea12_hang_child_timed_out",     "ea12_halfclose_child",
      "ea12_launch_failure_detected",  "ea12_clock_failure_initial_bounded",
      "ea12_clock_failure_midway_bounded",
      // A1: 辺平面（SPEC 版0.6 §A1）
      "a1_axis_x", "a1_axis_y", "a1_axis_z",
      "a1_tie_smallest_index", "a1_degenerate_failure",
      "a1_sign_zero", "a1_sign_negative", "a1_sign_positive",
      "a1_case_vertices", "a1_case_interior_integer", "a1_case_cyclic",
      "a1_case_reversed", "a1_case_limits", "a1_case_sliver",
      // A2: 凸多角形と頂点列挙（SPEC 版0.7 §A2）
      "a2_order_edge_edge", "a2_order_edge_support",
      "a2_order_support_edge", "a2_order_support_support",
      "a2_case_triangle", "a2_case_square_mixed",
      "a2_vertex_all_bounds_nonpositive",
      "a2_insufficient_capacity", "a2_too_few_bounds",
      "a2_no_unique_intersection_midway",
      "a2_pair_unique_confirmed", "a2_pair_singular_confirmed",
      // A3: 分類と切断（SPEC 版0.8 §A3）
      "a3_kind_inside", "a3_kind_outside", "a3_kind_crossing",
      "a3_kind_coplanar", "a3_touching_negative", "a3_touching_positive",
      "a3_case_no_drop", "a3_case_zero_vertex", "a3_cyclic_order",
      "a3_order_preserved", "a3_side_nonpositive",
      "a3_insufficient_capacity", "a3_insufficient_capacity_positive",
      "a3_recall_after_capacity", "a3_info_valid_cleared",
      "a3_insufficient_workspace", "a3_too_few_bounds", "a3_no_unique_intersection",
      "a3_negate_plane",
      // A4: 葉の局所 BSP（SPEC 版0.9 §A4）
      "a4_c3_segment", "a4_c1_none", "a4_c2_point",
      "a4_split_two_leaves", "a4_leaf_nonpositive",
      "a4_c4_area", "a4_c4_invalidated", "a4_c4_id_order", "a4_c4_full_containment",
      "a4_branch_both_zero", "a4_branch_one_side", "a4_capacity_failure",
      "a4_auto_entry", "a4_branch_right_only", "a4_branch_opposite",
      "a4_untouched_leaf_unchanged", "a4_touching_edge_c3", "a4_zero_vertex_crossing",
      "a4_reverse_containment", "a4_coplanar_empty", "a4_invalid_inherited",
      "a4_dedup_one_side", "a4_midway_capacity_failure", "a4_known_leaf_vertices",
      "a4_branch_left_only", "a4_known_all_leaves", "a4_coplanar_shared_edge",
      "a4_bound_sequence_split", "a4_bound_sequence_support_cut", "a4_bound_sequence_reverse",
      "a4_branch_delta_per_insert", "a4_ref_negation_consistent", "a4_no_split_counts_unchanged",
      "a5_fixture_built", "a5_mixed_parallel_predicate", "a5_cross_front_to_back",
      "a5_cross_back_to_front", "a5_outside_interval", "a5_endpoint_front", "a5_endpoint_back",
      "a5_aggregate_multi_face", "a5_negative_winding", "a5_edge_touch", "a5_miss",
      "a5_parallel_apart", "a5_coplanar_apart", "a5_coplanar_overlap", "a5_multi_segment",
      "a5_point_on_polygon", "a5_negation_invariant", "a5_mixed_plane_path",
      "a5_mixed_coplanar_apart", "a5_err_unsupported_triple", "a5_err_degenerate_line",
      "a5_err_capacity", "a5_err_invalid_input", "a5_err_winding_overflow",
      "a5_err_degenerate_line_ee", "a5_err_winding_overflow_more", "a5_err_no_reached_face",
      "a5_cancel_same_dim", "a5_mixed_cross_ee", "a5_mixed_cross_se",
      "a5_gmp_crossing_point", "a5_gmp_edge_touch_point", "a5_gmp_clip_point",
      "a5_a4_leaf_target", "a5_a4_leaf_invalid_side", "a5_negation_invariant_surface",
      "a5_gmp_f1", "a5_gmp_f1_outside", "a5_gmp_f2", "a5_gmp_f5", "a5_gmp_f5_outside",
      "a5_gmp_f6_parallel", "a5_gmp_f6_coplanar", "a5_gmp_f7", "a5_gmp_mixed_cross",
      "a5_target_off_support", "a5_target_on_boundary", "a5_target_outside_polygon",
      "a5_target_coplanar_last", "a5_gmp_f2_back", "a5_gmp_endpoint",
      "a5_gmp_tilted_degenerate", "a5_gmp_tilted_degenerate2",
      "a5_gmp_f6_overlap", "a5_gmp_m1_overlap", "a5_gmp_m1_apart", "a5_gmp_overlap_checked",
      "a4_work_capacity_failure", "a4_node_capacity_failure", "a4_depth_limit_failure",
      // A5 残件 R1〜R6（SPEC 版0.12）
      "a5g_axis_path_unavailable", "a5g_centroid_trapezoid", "a5g_clip_disconnect",
      "a5g_clip_inside", "a5g_conv_exact", "a5g_conv_tie_even", "a5g_diag_null_match",
      "a5g_entry_high_limb", "a5g_entry_range", "a5g_entry_zero_normal", "a5g_exhausted",
      "a5g_fp_disabled", "a5g_fp_env_missing_assurance", "a5g_interior_alternative",
      "a5g_leaf_axis_path", "a5g_leaf_classified", "a5g_leaf_invalid", "a5g_leaf_two_faces",
      "a5g_reference_kept", "a5g_reference_projected", "a5g_round_away", "a5g_round_range",
      "a5g_scaled_offset",
      "a5g_clip_chain_break", "a5g_conv_carry_sticky", "a5g_entry_failures", "a5g_entry_negative_range", "a5g_main_axis_tie", "a5g_reference_surface_rejected", "a5g_scale_limit_by_range",
      "a5g_diag_budget_match", "a5g_diag_saturation", "a5g_fp_probes_expected", "a5g_inject_exhausted", "a5g_inject_two_candidates",
      "a5g_entry_wide_paths", "a5g_gmp_large_intersection",
      "a5g_capacity_total", "a5g_fp_consumes_budget", "a5g_round_after_rounding",
      "a5g_capacity_partial_used", "a5g_capacity_scratch_short", "a5g_cross_product_compare", "a5g_fp_zero_area_consumes",
      "a5g_reference_scratch_reclaimed",
      "a5g_next_interior_retry",
      "a5g_fp_anomaly_detected",
      "a5g_diag_alternative_match", "a5g_diag_reference_match",
      "a5g_budget_after_consume",
      // ★ 丸め方向の対照はどの環境でも成立する（fesetround は標準）。
      //   FTZ/DAZ は x86 でしか状態を変えられないので必須にしない（skip は数えない）。
      "a5g_fp_anomaly_round",
      // ★ N1〜N6 で足した番人（必須 8）。任意の 2 件（a5g_fp_entry_ftz / _daz）は
      //   x86 でしか状態を変えられないので、ここには載せない。
      "a5g_fp_probe_runs_positive", "a5g_fp_entry_round", "a5g_diag_payload_expected",
      "a5g_reject_budget_exhausted", "a5g_reject_non_unique", "a5g_reject_degenerate_segment",
      "a5g_err_internal_inconsistency", "a5g_edge_bound_promoted",
      // ★ D1: 同頂点の第 2 試行への到達と、その予算消費（予算 2／3 の 3 通りをまとめて見る）
      "a5g_interior_second_attempt",
      // ★ A6: 最小 Boolean 統合（SPEC 版0.13 / 作業案版6）
      "a6_empty_input", "a6_disjoint_union", "a6_no_split_when_disjoint",
      "a6_empty_intersection", "a6_difference_only_a", "a6_face_contact_dropped",
      "a6_coplanar_area", "a6_vertex_contact", "a6_edge_contact",
      "a6_half_overlap_union", "a6_half_overlap_intersect", "a6_orientation_flipped",
      "a6_contained_a_in_b", "a6_contained_b_in_a_shell", "a6_leaf_wnv_expected",
      "a6_fail_capacity", "a6_fail_exhausted", "a6_contact_point",
      "a6_idempotent", "a6_invalid_excluded", "a6_published", "a6_min_id_survives",
      "a6_order_independent", "a6_deterministic", "a6_reference_off_surface",
      "a6_negative_winding", "a6_judge_spans_pieces", "a6_judge_negative_controls",
      "a6_fail_bound_capacity", "a6_flipped_split", "a6_judge_coverage_controls",
      "a6_scan_mismatch", "a6_fail_generation_cause",
      "a6_cell_execute_compat", "a6_cell_contact_owner", "a6_cell_entry_contract",
      "a6_cell_general_leaf", "a6_cell_edge_ref_used", "a6_cell_append_limits",
  };
  std::printf("---- 経路の発火件数（*_case は固定ケースの実行回数）と到達幅 ----\n");
  for (const auto& kv : g_count) std::printf("%-32s %ld\n", kv.first.c_str(), kv.second);
  // ★ 名簿そのものが縮んでいないこと。★ 名簿を空にすればこのループは 0 周し、
  //   「発火 0 なら落ちる」はずの門が【無検査のまま緑】になる。名簿の長さも門にする。
  {
    const std::size_t required_n = sizeof(required) / sizeof(required[0]);
    if (required_n < 271) {
      ++g_failures;
      std::printf("ROSTER FAIL: required の件数 %zu < 271\n", required_n);
    }
  }
  for (const char* name : required)
    if (g_count[name] <= 0) {
      ++g_failures;
      std::printf("SENTINEL FAIL: %s == 0\n", name);
    }
  // 到達幅の妥当性（ARITHMETIC_BOUNDS §10.2 区分 2 の上限を超えず、固定例で到達している）
  CHECK(g_count["max_bits_numerator"] <= 195);
  CHECK(g_count["max_bits_denominator"] <= 168);
  CHECK(g_count["max_bits_classify_dot"] <= 252);
  CHECK(g_count["max_bits_numerator"] >= 195);
  CHECK(g_count["max_bits_classify_dot"] >= 252);
  // A1 の幅（SPEC 版0.6 §A1の幅と受入範囲）。保守的上界への到達は要求しない。
  CHECK(g_count["max_bits_edge_normal"] <= 27);
  CHECK(g_count["max_bits_edge_offset"] <= 54);
  CHECK(g_count["max_bits_edge_eval"] <= 55);
  // A2 の返却幅（SPEC 版0.7 §A2）。保守的上界への到達は要求しない。
  CHECK(g_count["max_bits_a2_numerator"] <= 196);
  CHECK(g_count["max_bits_a2_denominator"] <= 168);

  std::printf("failures = %d\n", g_failures);
  return g_failures == 0 ? 0 : 1;
}
