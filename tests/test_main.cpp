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
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "ember/geometry.hpp"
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

// ---- main ---------------------------------------------------------------------

int main(int argc, char** argv) {
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-abort-child") == 0) return ea12_abort_child();
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-ok-child") == 0) return ea12_ok_child();
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-other-abort-child") == 0)
    return ea12_other_abort_child();
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-hang-child") == 0) return ea12_hang_child();
  if (argc >= 2 && std::strcmp(argv[1], "--ea12-halfclose-child") == 0)
    return ea12_halfclose_child();

  ea01();
  ea02();
  ea03();
  ea04();
  ea05_to_10();
  ea11();
  randomized_differential(3000);
  ea12_result_type_checks();
  ea12_process_checks(argv[0]);

  const char* required[] = {
      "ea01_case_carry_chain",   "ea01_case_borrow_chain",
      "ea01_case_mul_carrymid",  "ea01_case_high_limb_only",
      "try_from_i64_boundary_case",
      "point_out_of_range",      "plane_out_of_range",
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
  };
  std::printf("---- 経路の発火件数（*_case は固定ケースの実行回数）と到達幅 ----\n");
  for (const auto& kv : g_count) std::printf("%-32s %ld\n", kv.first.c_str(), kv.second);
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

  std::printf("failures = %d\n", g_failures);
  return g_failures == 0 ? 0 : 1;
}
