#ifndef EMBER_CUDA_EXACT_CUH
#define EMBER_CUDA_EXACT_CUH

// ---- EMBER Stage 2 CUDA Exact Multi-Limb Arithmetic & Geometry Kernels --------------
//
// ★ Strict exactness contract:
//   - Compiled with nvcc --fmad=false so IEEE-754 binary64 FP filters have zero FMA
//     contraction and mathematically sound error bounds (matching CPU -ffp-contract=off).
//   - Every binary64 FP filter uses >200x safety margin (1e-12 vs <5e-15 worst-case error)
//     and falls through to exact signed two's-complement multi-limb integer arithmetic
//     (DevInt<N> using native 64x64->128 __umul64hi on device).
//   - Zero dynamic allocation, zero recursion, zero approximation in geometric predicates.

#include <cmath>
#include <cstdint>

#include "ember/gpu_buffers.hpp"

#ifndef EMBER_HD
#ifdef __CUDACC__
#define EMBER_HD __host__ __device__
#else
#define EMBER_HD
#endif
#endif

namespace ember_cuda {

// ---- Exact 64x64 -> 128 unsigned multiply (native PTX mul.hi.u64 on GPU) ------------

EMBER_HD inline void u64_mul_wide(std::uint64_t a, std::uint64_t b, std::uint64_t* lo,
                                  std::uint64_t* hi) {
  *lo = a * b;
#ifdef __CUDA_ARCH__
  *hi = __umul64hi(a, b);
#else
  const std::uint64_t a0 = a & 0xffffffffULL;
  const std::uint64_t a1 = a >> 32;
  const std::uint64_t b0 = b & 0xffffffffULL;
  const std::uint64_t b1 = b >> 32;
  const std::uint64_t p00 = a0 * b0;
  const std::uint64_t p01 = a0 * b1;
  const std::uint64_t p10 = a1 * b0;
  const std::uint64_t p11 = a1 * b1;
  const std::uint64_t mid = (p00 >> 32) + (p01 & 0xffffffffULL) + (p10 & 0xffffffffULL);
  *hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
#endif
}

// ---- Fixed-width signed two's-complement N-limb integer (64*N bits) -----------------

template <int N>
struct DevInt {
  static_assert(N >= 1 && N <= 6, "DevInt supports 1..6 limbs");
  std::uint64_t w[N];

  EMBER_HD static DevInt<N> zero() {
    DevInt<N> r;
    for (int i = 0; i < N; ++i) r.w[i] = 0ULL;
    return r;
  }

  EMBER_HD static DevInt<N> from_i64(std::int64_t v) {
    DevInt<N> r;
    r.w[0] = static_cast<std::uint64_t>(v);
    const std::uint64_t ext = (v < 0) ? ~0ULL : 0ULL;
    for (int i = 1; i < N; ++i) r.w[i] = ext;
    return r;
  }

  EMBER_HD static DevInt<N> from_limbs2(std::uint64_t lo, std::uint64_t hi) {
    DevInt<N> r;
    r.w[0] = lo;
    if (N >= 2) r.w[1] = hi;
    const std::uint64_t ext = ((hi >> 63) != 0ULL) ? ~0ULL : 0ULL;
    for (int i = 2; i < N; ++i) r.w[i] = ext;
    return r;
  }

  EMBER_HD bool is_neg() const { return (w[N - 1] >> 63) != 0ULL; }

  EMBER_HD bool is_zero() const {
    std::uint64_t acc = 0ULL;
    for (int i = 0; i < N; ++i) acc |= w[i];
    return acc == 0ULL;
  }

  EMBER_HD int sign() const {
    if (is_neg()) return -1;
    return is_zero() ? 0 : 1;
  }

  template <int M>
  EMBER_HD DevInt<M> widen() const {
    static_assert(M >= N, "DevInt::widen requires M >= N");
    DevInt<M> r;
    for (int i = 0; i < N; ++i) r.w[i] = w[i];
    const std::uint64_t ext = is_neg() ? ~0ULL : 0ULL;
    for (int i = N; i < M; ++i) r.w[i] = ext;
    return r;
  }

  EMBER_HD DevInt<N> neg() const {
    DevInt<N> r;
    std::uint64_t carry = 1ULL;
    for (int i = 0; i < N; ++i) {
      const std::uint64_t inv = ~w[i];
      const std::uint64_t s = inv + carry;
      carry = (s < inv) ? 1ULL : 0ULL;
      r.w[i] = s;
    }
    return r;
  }
};

template <int N>
EMBER_HD inline DevInt<N> dev_add(const DevInt<N>& a, const DevInt<N>& b) {
  DevInt<N> r;
  std::uint64_t carry = 0ULL;
  for (int i = 0; i < N; ++i) {
    const std::uint64_t s1 = a.w[i] + b.w[i];
    const std::uint64_t c1 = (s1 < a.w[i]) ? 1ULL : 0ULL;
    const std::uint64_t s2 = s1 + carry;
    const std::uint64_t c2 = (s2 < s1) ? 1ULL : 0ULL;
    r.w[i] = s2;
    carry = c1 + c2;
  }
  return r;
}

template <int N>
EMBER_HD inline DevInt<N> dev_sub(const DevInt<N>& a, const DevInt<N>& b) {
  DevInt<N> r;
  std::uint64_t borrow = 0ULL;
  for (int i = 0; i < N; ++i) {
    const std::uint64_t d1 = a.w[i] - b.w[i];
    const std::uint64_t b1 = (a.w[i] < b.w[i]) ? 1ULL : 0ULL;
    const std::uint64_t d2 = d1 - borrow;
    const std::uint64_t b2 = (d1 < borrow) ? 1ULL : 0ULL;
    r.w[i] = d2;
    borrow = b1 + b2;
  }
  return r;
}

// Exact signed multiplication into OutN limbs (caller guarantees exact product fits in signed OutN limbs).
template <int OutN, int NA, int NB>
EMBER_HD inline DevInt<OutN> dev_mul(const DevInt<NA>& a, const DevInt<NB>& b) {
  const bool na = a.is_neg();
  const bool nb = b.is_neg();
  const DevInt<NA> ma = na ? a.neg() : a;
  const DevInt<NB> mb = nb ? b.neg() : b;

  int ka = NA;
  while (ka > 0 && ma.w[ka - 1] == 0ULL) --ka;
  int kb = NB;
  while (kb > 0 && mb.w[kb - 1] == 0ULL) --kb;

  DevInt<OutN> r = DevInt<OutN>::zero();
  if (ka == 0 || kb == 0) return r;

  for (int i = 0; i < ka; ++i) {
    const std::uint64_t ai = ma.w[i];
    if (ai == 0ULL) continue;
    std::uint64_t carry = 0ULL;
    for (int j = 0; j < kb && (i + j) < OutN; ++j) {
      std::uint64_t plo = 0ULL, phi = 0ULL;
      u64_mul_wide(ai, mb.w[j], &plo, &phi);
      const int idx = i + j;
      const std::uint64_t s1 = r.w[idx] + plo;
      const std::uint64_t c1 = (s1 < r.w[idx]) ? 1ULL : 0ULL;
      const std::uint64_t s2 = s1 + carry;
      const std::uint64_t c2 = (s2 < s1) ? 1ULL : 0ULL;
      r.w[idx] = s2;
      carry = phi + c1 + c2;
    }
    int k = i + kb;
    while (carry != 0ULL && k < OutN) {
      const std::uint64_t s = r.w[k] + carry;
      carry = (s < r.w[k]) ? 1ULL : 0ULL;
      r.w[k] = s;
      ++k;
    }
  }
  return (na != nb) ? r.neg() : r;
}

// Fast signed int64 * int64 -> DevInt<2>
EMBER_HD inline DevInt<2> dev_mul_i64(std::int64_t a, std::int64_t b) {
  if (a == 0 || b == 0) return DevInt<2>::zero();
  const bool neg = (a < 0) != (b < 0);
  const std::uint64_t ua =
      (a < 0) ? (0ULL - static_cast<std::uint64_t>(a)) : static_cast<std::uint64_t>(a);
  const std::uint64_t ub =
      (b < 0) ? (0ULL - static_cast<std::uint64_t>(b)) : static_cast<std::uint64_t>(b);
  DevInt<2> r;
  u64_mul_wide(ua, ub, &r.w[0], &r.w[1]);
  return neg ? r.neg() : r;
}

// Fast DevInt<N> * int64 -> DevInt<OutN>
template <int OutN, int NA>
EMBER_HD inline DevInt<OutN> dev_mul_i64_wide(const DevInt<NA>& a, std::int64_t b) {
  if (b == 0) return DevInt<OutN>::zero();
  if (b == 1) return a.template widen<OutN>();
  if (b == -1) return a.template widen<OutN>().neg();
  const DevInt<1> bi = DevInt<1>::from_i64(b);
  return dev_mul<OutN>(a, bi);
}

// Non-cancelling top-2-limb conversion to binary64 (relative error < 5e-16, exact sign).
template <int N>
EMBER_HD inline double dev_to_double(const DevInt<N>& v) {
  if (N == 1) {
    return static_cast<double>(static_cast<std::int64_t>(v.w[0]));
  }
  const bool is_neg = v.is_neg();
  const std::uint64_t ext = is_neg ? ~0ULL : 0ULL;
  int top = N - 1;
  while (top > 0 && v.w[top] == ext && (((v.w[top - 1] >> 63) != 0ULL) == is_neg)) {
    --top;
  }
  if (top == 0) {
    return static_cast<double>(static_cast<std::int64_t>(v.w[0]));
  }
  const double kPow64 = 18446744073709551616.0;  // 2^64 (exact in binary64)
  double acc = static_cast<double>(static_cast<std::int64_t>(v.w[top])) * kPow64 +
               static_cast<double>(v.w[top - 1]);
  for (int i = top - 2; i >= 0; --i) {
    acc *= kPow64;
  }
  return acc;
}

EMBER_HD inline double dev_dabs(double x) { return (x < 0.0) ? -x : x; }

// ---- Homogeneous Point & Plane Helpers ----------------------------------------------

struct DevHomoPoint {
  DevInt<4> x;  // B <= 196 < 255
  DevInt<4> y;  // B <= 196 < 255
  DevInt<4> z;  // B <= 196 < 255
  DevInt<3> w;  // B <= 168 < 191, always != 0
};

EMBER_HD inline DevHomoPoint dev_point_from_i64(std::int64_t px, std::int64_t py, std::int64_t pz) {
  DevHomoPoint h;
  h.x = DevInt<4>::from_i64(px);
  h.y = DevInt<4>::from_i64(py);
  h.z = DevInt<4>::from_i64(pz);
  h.w = DevInt<3>::from_i64(1);
  return h;
}

// Generic plane coefficients (works for both GpuSupportPlane and GpuEdgePlane)
struct DevPlaneCoeff {
  std::int64_t a, b, c;
  DevInt<2> d;
};

EMBER_HD inline DevPlaneCoeff dev_load_plane(std::uint8_t kind, std::int32_t idx,
                                             const ember::GpuSupportPlane* sups,
                                             const ember::GpuEdgePlane* edges) {
  DevPlaneCoeff p;
  if (kind == 0) {  // BoundKind::edge == 0
    const ember::GpuEdgePlane& e = edges[idx];
    p.a = static_cast<std::int64_t>(e.a);
    p.b = static_cast<std::int64_t>(e.b);
    p.c = static_cast<std::int64_t>(e.c);
    p.d = DevInt<2>::from_i64(e.d);
  } else {
    const ember::GpuSupportPlane& s = sups[idx];
    p.a = s.a;
    p.b = s.b;
    p.c = s.c;
    p.d = DevInt<2>::from_limbs2(s.d_lo, s.d_hi);
  }
  return p;
}

// Exact signed Cramer intersection of 3 planes (s is support; q2, q3 are support or edge).
// Matches ember::intersect_support_bounds / intersect_3_planes bit-for-bit.
EMBER_HD inline bool dev_intersect_3(const ember::GpuSupportPlane& s, std::uint8_t k2,
                                     std::int32_t i2, std::uint8_t k3, std::int32_t i3,
                                     const ember::GpuSupportPlane* sups,
                                     const ember::GpuEdgePlane* edges, DevHomoPoint* out) {
  const DevPlaneCoeff q2 = dev_load_plane(k2, i2, sups, edges);
  const DevPlaneCoeff q3 = dev_load_plane(k3, i3, sups, edges);
  const DevInt<2> sd = DevInt<2>::from_limbs2(s.d_lo, s.d_hi);

  // 2x2 minors (B <= 111 < 127, fits in signed DevInt<2>)
  const DevInt<2> bc23 = dev_sub(dev_mul_i64(q2.b, q3.c), dev_mul_i64(q3.b, q2.c));
  const DevInt<2> bc13 = dev_sub(dev_mul_i64(s.b, q3.c), dev_mul_i64(q3.b, s.c));
  const DevInt<2> bc12 = dev_sub(dev_mul_i64(s.b, q2.c), dev_mul_i64(q2.b, s.c));

  // Denom w = s.a*bc23 - q2.a*bc13 + q3.a*bc12 (B <= 168 < 191, fits in signed DevInt<3>)
  const DevInt<3> w = dev_add(
      dev_sub(dev_mul_i64_wide<3>(bc23, s.a), dev_mul_i64_wide<3>(bc13, q2.a)),
      dev_mul_i64_wide<3>(bc12, q3.a));
  if (w.is_zero()) return false;

  const DevInt<2> ac23 = dev_sub(dev_mul_i64(q2.a, q3.c), dev_mul_i64(q3.a, q2.c));
  const DevInt<2> ac13 = dev_sub(dev_mul_i64(s.a, q3.c), dev_mul_i64(q3.a, s.c));
  const DevInt<2> ac12 = dev_sub(dev_mul_i64(s.a, q2.c), dev_mul_i64(q2.a, s.c));

  const DevInt<2> ab23 = dev_sub(dev_mul_i64(q2.a, q3.b), dev_mul_i64(q3.a, q2.b));
  const DevInt<2> ab13 = dev_sub(dev_mul_i64(s.a, q3.b), dev_mul_i64(q3.a, s.b));
  const DevInt<2> ab12 = dev_sub(dev_mul_i64(s.a, q2.b), dev_mul_i64(q2.a, s.b));

  // Numerators (B <= 196 < 255, fits in signed DevInt<4>)
  out->x = dev_sub(dev_sub(dev_mul<4>(q2.d, bc13), dev_mul<4>(sd, bc23)), dev_mul<4>(q3.d, bc12));
  out->y = dev_add(dev_sub(dev_mul<4>(sd, ac23), dev_mul<4>(q2.d, ac13)), dev_mul<4>(q3.d, ac12));
  out->z = dev_sub(dev_sub(dev_mul<4>(q2.d, ab13), dev_mul<4>(sd, ab23)), dev_mul<4>(q3.d, ab12));
  out->w = w;
  return true;
}

// ---- Exact Classification (2-Stage: Axis/FP Filter + DevInt<5> Exact Fallback) ------

EMBER_HD inline int dev_classify_axis(const DevInt<4>& x_axis, std::int64_t nv,
                                      const DevInt<3>& w, const DevInt<2>& d) {
  if (d.is_zero()) {
    const int sx = x_axis.sign();
    if (sx == 0) return 0;
    return ((nv > 0) ? sx : -sx) * w.sign();
  }
  const double dw = dev_to_double(w);
  if (dw != 0.0) {
    const double p1 = dev_to_double(x_axis) * static_cast<double>(nv);
    const double p4 = dw * dev_to_double(d);
    const double val = p1 + p4;
    const double err = (dev_dabs(p1) + dev_dabs(p4)) * 1e-12;
    if (val > err) return (dw > 0.0) ? 1 : -1;
    if (val < -err) return (dw > 0.0) ? -1 : 1;
  }
  const DevInt<5> t1 = dev_mul_i64_wide<5>(x_axis, nv);
  const DevInt<5> t4 = dev_mul<5>(w, d);
  const DevInt<5> tot = dev_add(t1, t4);
  return tot.sign() * w.sign();
}

EMBER_HD inline int dev_classify_support(const DevHomoPoint& h, const ember::GpuSupportPlane& s) {
  const DevInt<2> sd = DevInt<2>::from_limbs2(s.d_lo, s.d_hi);
  if (s.b == 0 && s.c == 0) return dev_classify_axis(h.x, s.a, h.w, sd);
  if (s.a == 0 && s.c == 0) return dev_classify_axis(h.y, s.b, h.w, sd);
  if (s.a == 0 && s.b == 0) return dev_classify_axis(h.z, s.c, h.w, sd);

  // Stage 1: IEEE-754 binary64 FP filter (--fmad=false, >200x safety margin)
  const double dw = dev_to_double(h.w);
  if (dw != 0.0) {
    const double p1 = dev_to_double(h.x) * static_cast<double>(s.a);
    const double p2 = dev_to_double(h.y) * static_cast<double>(s.b);
    const double p3 = dev_to_double(h.z) * static_cast<double>(s.c);
    const double p4 = dw * dev_to_double(sd);
    const double val = (p1 + p2) + (p3 + p4);
    const double mag = dev_dabs(p1) + dev_dabs(p2) + dev_dabs(p3) + dev_dabs(p4);
    const double err = mag * 1e-12;
    if (val > err) return (dw > 0.0) ? 1 : -1;
    if (val < -err) return (dw > 0.0) ? -1 : 1;
  }

  // Stage 2: Exact 320-bit DevInt<5> evaluation (B <= 254 < 319)
  const DevInt<5> t1 = dev_mul_i64_wide<5>(h.x, s.a);
  const DevInt<5> t2 = dev_mul_i64_wide<5>(h.y, s.b);
  const DevInt<5> t3 = dev_mul_i64_wide<5>(h.z, s.c);
  const DevInt<5> t4 = dev_mul<5>(h.w, sd);
  const DevInt<5> tot = dev_add(dev_add(t1, t2), dev_add(t3, t4));
  return tot.sign() * h.w.sign();
}

EMBER_HD inline int dev_classify_edge(const DevHomoPoint& h, const ember::GpuEdgePlane& e) {
  const int ax = e.axis;
  const int i1 = (ax == 0) ? 1 : 0;
  const int i2 = (ax == 2) ? 1 : 2;
  const DevInt<4>& c1 = (i1 == 0) ? h.x : ((i1 == 1) ? h.y : h.z);
  const DevInt<4>& c2 = (i2 == 0) ? h.x : ((i2 == 1) ? h.y : h.z);
  const std::int64_t n1 = static_cast<std::int64_t>((i1 == 0) ? e.a : ((i1 == 1) ? e.b : e.c));
  const std::int64_t n2 = static_cast<std::int64_t>((i2 == 0) ? e.a : ((i2 == 1) ? e.b : e.c));

  const double dw = dev_to_double(h.w);
  if (dw != 0.0) {
    const double p1 = dev_to_double(c1) * static_cast<double>(n1);
    const double p2 = dev_to_double(c2) * static_cast<double>(n2);
    const double p4 = dw * static_cast<double>(e.d);
    const double val = (p1 + p2) + p4;
    const double mag = dev_dabs(p1) + dev_dabs(p2) + dev_dabs(p4);
    const double err = mag * 1e-12;
    if (val > err) return (dw > 0.0) ? 1 : -1;
    if (val < -err) return (dw > 0.0) ? -1 : 1;
  }

  // Exact 256-bit DevInt<4> evaluation (B <= 225 < 255)
  const DevInt<4> t1 = dev_mul_i64_wide<4>(c1, n1);
  const DevInt<4> t2 = dev_mul_i64_wide<4>(c2, n2);
  const DevInt<4> t4 = dev_mul_i64_wide<4>(h.w, e.d);
  const DevInt<4> tot = dev_add(dev_add(t1, t2), t4);
  return tot.sign() * h.w.sign();
}

EMBER_HD inline int dev_classify_any(const DevHomoPoint& h, std::uint8_t kind, std::int32_t idx,
                                     const ember::GpuSupportPlane* sups,
                                     const ember::GpuEdgePlane* edges) {
  return (kind == 0) ? dev_classify_edge(h, edges[idx]) : dev_classify_support(h, sups[idx]);
}

template <int N>
EMBER_HD inline DevInt<N> dev_shl_small(const DevInt<N>& a, int shift) {
  if (shift <= 0 || shift >= 64) return a;
  DevInt<N> r;
  r.w[0] = a.w[0] << shift;
  for (int i = 1; i < N; ++i) {
    r.w[i] = (a.w[i] << shift) | (a.w[i - 1] >> (64 - shift));
  }
  return r;
}

EMBER_HD inline DevHomoPoint dev_point_from_scaled(std::int64_t px, std::int64_t py,
                                                   std::int64_t pz, int shift) {
  DevHomoPoint h;
  h.x = DevInt<4>::from_i64(px);
  h.y = DevInt<4>::from_i64(py);
  h.z = DevInt<4>::from_i64(pz);
  h.w = DevInt<3>::from_i64(static_cast<std::int64_t>(1) << shift);
  return h;
}

// Fast exact evaluation of support plane at scaled point (px/2^shift, py/2^shift, pz/2^shift)
// (0 <= shift <= 16, |p| < 2^(26+shift) < 2^43 => products < 2^98 << 2^127, exact in DevInt<2>).
EMBER_HD inline int dev_classify_support_scaled(std::int64_t px, std::int64_t py, std::int64_t pz,
                                                int shift, const ember::GpuSupportPlane& s) {
  const DevInt<2> sd = dev_shl_small(DevInt<2>::from_limbs2(s.d_lo, s.d_hi), shift);
  const DevInt<2> t1 = dev_mul_i64(s.a, px);
  const DevInt<2> t2 = dev_mul_i64(s.b, py);
  const DevInt<2> t3 = dev_mul_i64(s.c, pz);
  const DevInt<2> tot = dev_add(dev_add(dev_add(t1, t2), t3), sd);
  return tot.sign();
}

// Exact rational intersection of axis-aligned line X_{i1}=q1/2^shift, X_{i2}=q2/2^shift with plane s.
// Exact for 0 <= shift <= 16 and |q1|,|q2| < 2^(26+shift): all intermediates fit in DevInt<2>.
EMBER_HD inline bool dev_intersect_axis_line_plane_scaled(const ember::GpuSupportPlane& s,
                                                          int axis_k, int i1, std::int64_t q1,
                                                          int i2, std::int64_t q2, int shift,
                                                          DevHomoPoint* out) {
  const std::int64_t n[3] = {s.a, s.b, s.c};
  const std::int64_t nk = n[axis_k];
  if (nk == 0) return false;
  const DevInt<2> sd_sh = dev_shl_small(DevInt<2>::from_limbs2(s.d_lo, s.d_hi), shift);
  const DevInt<2> sum = dev_add(dev_add(dev_mul_i64(n[i1], q1), dev_mul_i64(n[i2], q2)), sd_sh);
  const DevInt<2> xk = sum.neg();
  const DevInt<2> x1 = dev_mul_i64(q1, nk);
  const DevInt<2> x2 = dev_mul_i64(q2, nk);
  const DevInt<2> w2 = dev_shl_small(DevInt<2>::from_i64(nk), shift);

  DevInt<4> coords[3];
  coords[axis_k] = xk.widen<4>();
  coords[i1] = x1.widen<4>();
  coords[i2] = x2.widen<4>();
  out->x = coords[0];
  out->y = coords[1];
  out->z = coords[2];
  out->w = w2.widen<3>();
  return true;
}

// Fast exact evaluation of support plane at an integer point (x, y, z) (B <= 84 < 127)
EMBER_HD inline int dev_classify_support_i64(std::int64_t px, std::int64_t py, std::int64_t pz,
                                             const ember::GpuSupportPlane& s) {
  const DevInt<2> sd = DevInt<2>::from_limbs2(s.d_lo, s.d_hi);
  const DevInt<2> t1 = dev_mul_i64(s.a, px);
  const DevInt<2> t2 = dev_mul_i64(s.b, py);
  const DevInt<2> t3 = dev_mul_i64(s.c, pz);
  const DevInt<2> tot = dev_add(dev_add(dev_add(t1, t2), t3), sd);
  return tot.sign();
}

// Fast exact 2-limb rational point on support plane s at fixed integer coords X_{i1}=r1, X_{i2}=r2.
// Caller guarantees n[axis_k] != 0. Exact identity: s.a*X + s.b*Y + s.c*Z + s.d*W == 0.
EMBER_HD inline bool dev_intersect_axis_line_plane(const ember::GpuSupportPlane& s, int axis_k,
                                                   int i1, std::int64_t r1, int i2, std::int64_t r2,
                                                   DevHomoPoint* out) {
  const std::int64_t n[3] = {s.a, s.b, s.c};
  const std::int64_t nk = n[axis_k];
  if (nk == 0) return false;
  const DevInt<2> sd = DevInt<2>::from_limbs2(s.d_lo, s.d_hi);
  const DevInt<2> sum = dev_add(dev_add(dev_mul_i64(n[i1], r1), dev_mul_i64(n[i2], r2)), sd);
  const DevInt<2> xk = sum.neg();
  const DevInt<2> x1 = dev_mul_i64(r1, nk);
  const DevInt<2> x2 = dev_mul_i64(r2, nk);

  DevInt<4> coords[3];
  coords[axis_k] = xk.widen<4>();
  coords[i1] = x1.widen<4>();
  coords[i2] = x2.widen<4>();
  out->x = coords[0];
  out->y = coords[1];
  out->z = coords[2];
  out->w = DevInt<3>::from_i64(nk);
  return true;
}

// Conservative integer GpuAabb of a homogeneous point via binary64 + safety margin (zero false disjointness).
EMBER_HD inline ember::GpuAabb dev_point_aabb(const DevHomoPoint& h) {
  ember::GpuAabb b;
  b.bounded = 0;
  b.pad = 0;
  for (int i = 0; i < 3; ++i) {
    b.lo[i] = 0;
    b.hi[i] = 0;
  }
  const double dw = dev_to_double(h.w);
  if (dw == 0.0 || !isfinite(dw)) return b;
  const double inv_w = 1.0 / dw;
  if (!isfinite(inv_w)) return b;
  const double vals[3] = {dev_to_double(h.x) * inv_w, dev_to_double(h.y) * inv_w,
                          dev_to_double(h.z) * inv_w};
  const double kMaxCoord = 1.0e14;
  for (int i = 0; i < 3; ++i) {
    if (!isfinite(vals[i]) || dev_dabs(vals[i]) > kMaxCoord) return b;
    const double pad = 2.0 + dev_dabs(vals[i]) * 1e-11;
    b.lo[i] = static_cast<std::int64_t>(floor(vals[i] - pad));
    b.hi[i] = static_cast<std::int64_t>(ceil(vals[i] + pad));
  }
  b.bounded = 1;
  return b;
}

EMBER_HD inline ember::GpuAabb dev_aabb_union(const ember::GpuAabb& a, const ember::GpuAabb& b) {
  ember::GpuAabb r;
  r.pad = 0;
  if (!a.bounded || !b.bounded) {
    r.bounded = 0;
    for (int i = 0; i < 3; ++i) {
      r.lo[i] = 0;
      r.hi[i] = 0;
    }
    return r;
  }
  r.bounded = 1;
  for (int i = 0; i < 3; ++i) {
    r.lo[i] = (a.lo[i] < b.lo[i]) ? a.lo[i] : b.lo[i];
    r.hi[i] = (a.hi[i] > b.hi[i]) ? a.hi[i] : b.hi[i];
  }
  return r;
}

// ---- Exact Triangle Plane Builder (bit-identical to CPU triangle_planes_from_points) -

EMBER_HD inline bool dev_triangle_planes(const std::int64_t v[3][3],
                                         ember::GpuSupportPlane* out_sup,
                                         ember::GpuSupportPlane* out_sup_neg,
                                         ember::GpuEdgePlane out_edges[3],
                                         ember::GpuEdgePlane out_edges_neg[3],
                                         ember::GpuAabb* out_aabb) {
  const std::int64_t kLimit = (static_cast<std::int64_t>(1) << 26) - 1;  // kCoordLimitV = 2^26 - 1 (matches Entry::make_point)
  for (int k = 0; k < 3; ++k) {
    for (int c = 0; c < 3; ++c) {
      if (v[k][c] > kLimit || v[k][c] < -kLimit) return false;
    }
  }
  const std::int64_t e1x = v[1][0] - v[0][0];
  const std::int64_t e1y = v[1][1] - v[0][1];
  const std::int64_t e1z = v[1][2] - v[0][2];
  const std::int64_t e2x = v[2][0] - v[0][0];
  const std::int64_t e2y = v[2][1] - v[0][1];
  const std::int64_t e2z = v[2][2] - v[0][2];

  // Cross product components (B <= 55, fits in signed int64_t cleanly)
  const std::int64_t nx = e1y * e2z - e1z * e2y;
  const std::int64_t ny = e1z * e2x - e1x * e2z;
  const std::int64_t nz = e1x * e2y - e1y * e2x;
  if (nx == 0 && ny == 0 && nz == 0) return false;

  // Offset d = -(nx*p0x + ny*p0y + nz*p0z) (B <= 83, exact 2-limb DevInt<2>)
  const DevInt<2> dot =
      dev_add(dev_add(dev_mul_i64(nx, v[0][0]), dev_mul_i64(ny, v[0][1])), dev_mul_i64(nz, v[0][2]));
  const DevInt<2> d = dot.neg();
  const DevInt<2> dn = dot;  // -d

  out_sup->a = nx;
  out_sup->b = ny;
  out_sup->c = nz;
  out_sup->d_lo = d.w[0];
  out_sup->d_hi = d.w[1];

  out_sup_neg->a = -nx;
  out_sup_neg->b = -ny;
  out_sup_neg->c = -nz;
  out_sup_neg->d_lo = dn.w[0];
  out_sup_neg->d_hi = dn.w[1];

  // Dominant axis k (strictly greater => tie-break x < y < z)
  const std::int64_t n[3] = {nx, ny, nz};
  std::int64_t an[3] = {nx < 0 ? -nx : nx, ny < 0 ? -ny : ny, nz < 0 ? -nz : nz};
  int k = 0;
  if (an[1] > an[k]) k = 1;
  if (an[2] > an[k]) k = 2;
  const bool negate_cross = (n[k] > 0);
  const int i1 = (k == 0) ? 1 : 0;
  const int i2 = (k == 2) ? 1 : 2;

  for (int t = 0; t < 3; ++t) {
    const int tn = (t + 1 == 3) ? 0 : (t + 1);
    const std::int64_t ex = v[tn][0] - v[t][0];
    const std::int64_t ey = v[tn][1] - v[t][1];
    const std::int64_t ez = v[tn][2] - v[t][2];
    std::int64_t c0 = 0, c1 = 0, c2 = 0;
    if (k == 0) {
      c1 = -ez;
      c2 = ey;
    } else if (k == 1) {
      c0 = ez;
      c2 = -ex;
    } else {
      c0 = -ey;
      c1 = ex;
    }
    if (negate_cross) {
      c0 = -c0;
      c1 = -c1;
      c2 = -c2;
    }
    const std::int64_t nc[3] = {c0, c1, c2};
    const std::int64_t de = -(nc[i1] * v[t][i1] + nc[i2] * v[t][i2]);
    out_edges[t].a = static_cast<std::int32_t>(c0);
    out_edges[t].b = static_cast<std::int32_t>(c1);
    out_edges[t].c = static_cast<std::int32_t>(c2);
    out_edges[t].axis = k;
    out_edges[t].d = de;

    out_edges_neg[t].a = static_cast<std::int32_t>(-c0);
    out_edges_neg[t].b = static_cast<std::int32_t>(-c1);
    out_edges_neg[t].c = static_cast<std::int32_t>(-c2);
    out_edges_neg[t].axis = k;
    out_edges_neg[t].d = -de;
  }

  if (out_aabb != nullptr) {
    out_aabb->bounded = 1;
    out_aabb->pad = 0;
    for (int c = 0; c < 3; ++c) {
      std::int64_t lo = v[0][c], hi = v[0][c];
      if (v[1][c] < lo) lo = v[1][c];
      if (v[1][c] > hi) hi = v[1][c];
      if (v[2][c] < lo) lo = v[2][c];
      if (v[2][c] > hi) hi = v[2][c];
      out_aabb->lo[c] = lo;
      out_aabb->hi[c] = hi;
    }
  }
  return true;
}

}  // namespace ember_cuda

#endif  // EMBER_CUDA_EXACT_CUH
