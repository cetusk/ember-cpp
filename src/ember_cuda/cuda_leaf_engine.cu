#include "ember_cuda/cuda_backend.hpp"
#include "ember_cuda/cuda_exact.cuh"

#include <cuda_runtime.h>

#include <climits>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace ember_cuda {

static_assert(static_cast<std::uint8_t>(ember::BoundKind::edge) == 0 &&
                  static_cast<std::uint8_t>(ember::BoundKind::support) == 1,
              "CUDA kernels assume BoundKind::edge==0, BoundKind::support==1");

namespace {

constexpr int kGpuMaxVerts = 12;
constexpr int kGpuMaxSubPolys = 12;

struct DevPoly {
  std::uint8_t kind[kGpuMaxVerts];
  std::int32_t idx[kGpuMaxVerts];
  int count;
};

struct DevSeg {
  DevHomoPoint a;
  DevHomoPoint b;
  int state;  // 0 = empty, 1 = point, 2 = segment
};

struct DevLeafView {
  const ember::GpuSupportPlane* supports;
  const ember::GpuEdgePlane* edges;
  const ember::GpuFragMeta* frags;
  const ember::GpuAabb* frag_aabbs;
  const std::uint8_t* bound_kind;
  const std::int32_t* bound_index;
  const ember::GpuLeafTask* leaves;
  const std::uint8_t* leaf_mode;
  const std::int64_t* multi_w_ref;    // non-null when MAX_DIM == 8 (leaf_count * 8)
  const std::int64_t* multi_frag_dw;  // non-null when MAX_DIM == 8 (frag_count * 8)
  int leaf_count;
  int frag_count;
};

template <typename T>
struct DeviceBuf {
  T* ptr = nullptr;
  DeviceBuf() = default;
  ~DeviceBuf() {
    if (ptr != nullptr) cudaFree(ptr);
  }
  DeviceBuf(const DeviceBuf&) = delete;
  DeviceBuf& operator=(const DeviceBuf&) = delete;
  cudaError_t alloc(std::size_t n) {
    if (n == 0) return cudaSuccess;
    return cudaMalloc(reinterpret_cast<void**>(&ptr), n * sizeof(T));
  }
};

struct CudaEventGuard {
  cudaEvent_t ev = nullptr;
  bool valid = false;
  CudaEventGuard() { valid = (cudaEventCreate(&ev) == cudaSuccess); }
  ~CudaEventGuard() {
    if (valid) cudaEventDestroy(ev);
  }
  CudaEventGuard(const CudaEventGuard&) = delete;
  CudaEventGuard& operator=(const CudaEventGuard&) = delete;
};

bool check_cuda(cudaError_t err, const char* what, std::string* err_msg) {
  if (err == cudaSuccess) return true;
  if (err_msg != nullptr) {
    *err_msg = std::string(what) + ": " + cudaGetErrorString(err);
  }
  return false;
}

__device__ inline bool dev_add_checked(std::int64_t a, std::int64_t b, std::int64_t* out) {
  if (b > 0 && a > LLONG_MAX - b) return false;
  if (b < 0 && a < LLONG_MIN - b) return false;
  *out = a + b;
  return true;
}

__device__ inline bool dev_neg_checked(std::int64_t a, std::int64_t* out) {
  if (a == LLONG_MIN) return false;
  *out = -a;
  return true;
}

template <int MAX_DIM>
__device__ inline bool dev_indicator(const std::int64_t w[MAX_DIM], int dim, int op_code,
                                     std::uint64_t custom_mask) {
  if (MAX_DIM == 2) {
    const bool a = (w[0] != 0);
    const bool b = (w[1] != 0);
    if (op_code == 0) return a || b;   // unite
    if (op_code == 1) return a && b;   // intersect
    return a && !b;                    // subtract
  }
  if (op_code == 0) {  // unite
    for (int k = 0; k < dim; ++k)
      if (w[k] != 0) return true;
    return false;
  }
  if (op_code == 1) {  // intersect
    for (int k = 0; k < dim; ++k)
      if (w[k] == 0) return false;
    return true;
  }
  if (op_code == 2) {  // subtract_all
    if (w[0] == 0) return false;
    for (int k = 1; k < dim; ++k)
      if (w[k] != 0) return false;
    return true;
  }
  if (op_code == 3) {  // xor_parity
    int parity = 0;
    for (int k = 0; k < dim; ++k)
      if (w[k] != 0) parity ^= 1;
    return parity != 0;
  }
  if (op_code == 4 && dim >= 2 && dim <= 6) {  // custom_mask
    unsigned bits = 0u;
    for (int k = 0; k < dim; ++k) {
      if (w[k] != 0) bits |= (1u << static_cast<unsigned>(k));
    }
    return ((custom_mask >> bits) & 1ULL) != 0ULL;
  }
  return false;
}

__device__ inline int dev_locate_in_poly_raw(const DevHomoPoint& h, const std::uint8_t* bk,
                                             const std::int32_t* bi, int count,
                                             const ember::GpuSupportPlane* sups,
                                             const ember::GpuEdgePlane* edges) {
  bool on_b = false;
  for (int i = 0; i < count; ++i) {
    const int c = dev_classify_any(h, bk[i], bi[i], sups, edges);
    if (c > 0) return 1;
    if (c == 0) on_b = true;
  }
  return on_b ? 0 : -1;
}

__device__ inline bool dev_enumerate_verts(const ember::GpuSupportPlane& s,
                                           const std::uint8_t* bk, const std::int32_t* bi,
                                           int count, const ember::GpuSupportPlane* sups,
                                           const ember::GpuEdgePlane* edges,
                                           DevHomoPoint* out_verts) {
  if (count < 3 || count > kGpuMaxVerts) return false;
  for (int i = 0; i < count; ++i) {
    const int j = (i + 1 == count) ? 0 : (i + 1);
    if (!dev_intersect_3(s, bk[i], bi[i], bk[j], bi[j], sups, edges, &out_verts[i])) {
      return false;
    }
  }
  return true;
}

__device__ inline bool dev_clip_seg_by_bound(DevSeg* seg, const ember::GpuSupportPlane& S,
                                             std::uint8_t cut_kind, std::int32_t cut_idx,
                                             std::uint8_t bk, std::int32_t bi,
                                             const ember::GpuSupportPlane* sups,
                                             const ember::GpuEdgePlane* edges) {
  if (seg->state == 0) return true;
  const int s0 = dev_classify_any(seg->a, bk, bi, sups, edges);
  if (seg->state == 1) {
    if (s0 > 0) seg->state = 0;
    return true;
  }
  const int s1 = dev_classify_any(seg->b, bk, bi, sups, edges);
  if (s0 > 0 && s1 > 0) {
    seg->state = 0;
    return true;
  }
  if (s0 <= 0 && s1 <= 0) return true;

  const bool a_out = (s0 > 0);
  const int in_s = a_out ? s1 : s0;
  if (in_s == 0) {
    if (a_out) seg->a = seg->b;
    seg->state = 1;
    return true;
  }
  DevHomoPoint m;
  if (!dev_intersect_3(S, cut_kind, cut_idx, bk, bi, sups, edges, &m)) return false;
  if (a_out) seg->a = m;
  else seg->b = m;
  return true;
}

__device__ inline bool dev_clip_seg_to_poly(DevSeg* seg, const ember::GpuSupportPlane& S,
                                            std::uint8_t cut_kind, std::int32_t cut_idx,
                                            const std::uint8_t* bk, const std::int32_t* bi,
                                            int count, const ember::GpuSupportPlane* sups,
                                            const ember::GpuEdgePlane* edges) {
  for (int i = 0; i < count && seg->state != 0; ++i) {
    if (!dev_clip_seg_by_bound(seg, S, cut_kind, cut_idx, bk[i], bi[i], sups, edges)) {
      return false;
    }
  }
  return true;
}

// Exact polygon split matching src/ember/split.hpp:154-191 verbatim.
// Returns: 0 = error/overflow, 1 = no split (kept in-place), 2 = split into out_neg & out_pos.
__device__ inline int dev_split_poly_by_support(const DevPoly& in, const ember::GpuSupportPlane& S,
                                                std::int32_t cut_sup_idx,
                                                const ember::GpuSupportPlane* sups,
                                                const ember::GpuEdgePlane* edges, DevPoly* out_neg,
                                                DevPoly* out_pos) {
  const int n = in.count;
  if (n < 3 || n > kGpuMaxVerts) return 0;
  DevHomoPoint verts[kGpuMaxVerts];
  if (!dev_enumerate_verts(S, in.kind, in.idx, n, sups, edges, verts)) return 0;

  const ember::GpuSupportPlane& cut = sups[cut_sup_idx];
  signed char signs[kGpuMaxVerts];
  int cnt_neg = 0, cnt_pos = 0;
  for (int i = 0; i < n; ++i) {
    const int s = dev_classify_support(verts[i], cut);
    signs[i] = static_cast<signed char>(s < 0 ? -1 : (s > 0 ? 1 : 0));
    if (s < 0) ++cnt_neg;
    else if (s > 0) ++cnt_pos;
  }
  if (cnt_neg == 0 || cnt_pos == 0) return 1;  // does not straddle cut plane

  // Count required bounds on each side first
  int need_neg = 1, need_pos = 1;
  for (int i = 0; i < n; ++i) {
    const int prev = (i == 0) ? (n - 1) : (i - 1);
    const int a = signs[prev];
    const int b = signs[i];
    if (a < 0 || b < 0) ++need_neg;
    if (a > 0 || b > 0) ++need_pos;
  }
  if (need_neg > kGpuMaxVerts || need_pos > kGpuMaxVerts) return 0;

  for (int pass = 0; pass < 2; ++pass) {
    const bool neg_side = (pass == 0);
    DevPoly* dst = neg_side ? out_neg : out_pos;
    const std::int32_t c_idx = neg_side ? cut_sup_idx : (cut_sup_idx ^ 1);
    int start = -1;
    for (int i = 0; i < n && start < 0; ++i) {
      const int prev = (i == 0) ? (n - 1) : (i - 1);
      const int a = signs[prev];
      const int b = signs[i];
      const bool keep = neg_side ? (a < 0 || b < 0) : (a > 0 || b > 0);
      if (keep) start = i;
    }
    int cursor = (start < 0) ? 0 : start;
    int w = 0;
    for (int k = 0; k < n; ++k) {
      const int i = cursor;
      ++cursor;
      if (cursor == n) cursor = 0;
      const int prev = (i == 0) ? (n - 1) : (i - 1);
      const int a = signs[prev];
      const int b = signs[i];
      const bool keep = neg_side ? (a < 0 || b < 0) : (a > 0 || b > 0);
      if (!keep) continue;
      if (w >= kGpuMaxVerts) return 0;
      dst->kind[w] = in.kind[i];
      dst->idx[w] = in.idx[i];
      ++w;
      const bool exit_edge = neg_side ? (b >= 0) : (b <= 0);
      if (exit_edge) {
        if (w >= kGpuMaxVerts) return 0;
        dst->kind[w] = 1;  // BoundKind::support
        dst->idx[w] = c_idx;
        ++w;
      }
    }
    dst->count = w;
  }
  return 2;
}

// Extract exact integer reference point if all 3 leaf.ref_planes are unit axis-aligned.
__device__ inline bool dev_extract_axis_ref(const ember::GpuLeafTask& leaf,
                                            const ember::GpuSupportPlane* sups,
                                            std::int64_t ref_xyz[3]) {
  int mask = 0;
  for (int p = 0; p < 3; ++p) {
    const ember::GpuSupportPlane& rp = leaf.ref_planes[p];
    const int nz_a = (rp.a != 0) ? 1 : 0;
    const int nz_b = (rp.b != 0) ? 1 : 0;
    const int nz_c = (rp.c != 0) ? 1 : 0;
    if (nz_a + nz_b + nz_c != 1) return false;
    int axis = (nz_a != 0) ? 0 : ((nz_b != 0) ? 1 : 2);
    const std::int64_t nv = (axis == 0) ? rp.a : ((axis == 1) ? rp.b : rp.c);
    if (nv != 1 && nv != -1) return false;
    // Check d fits cleanly in signed int64_t
    const bool neg_d = (rp.d_lo >> 63) != 0ULL;
    const std::uint64_t expected_hi = neg_d ? ~0ULL : 0ULL;
    if (rp.d_hi != expected_hi) return false;
    const std::int64_t dv = static_cast<std::int64_t>(rp.d_lo);
    if (dv == LLONG_MIN) return false;
    const std::int64_t coord = (nv == 1) ? -dv : dv;
    const std::int64_t kMaxV = (static_cast<std::int64_t>(1) << 26);
    if (coord > kMaxV || coord < -kMaxV) return false;
    ref_xyz[axis] = coord;
    mask |= (1 << axis);
  }
  if (mask != 7) return false;
  // Verify ref lies inside closed leaf.box
  for (int f = 0; f < 6; ++f) {
    if (dev_classify_support_i64(ref_xyz[0], ref_xyz[1], ref_xyz[2], sups[leaf.box_face[f]]) > 0) {
      return false;
    }
  }
  return true;
}

// Trace a single axis-aligned segment (start -> end) along axis `var_axis` with fixed integer
// coordinates X_{f1}=v1, X_{f2}=v2. Exact match to trace.hpp:242-317.
// Returns: 1 = ok, 0 = ineligible (try next candidate), -1 = overflow/error (fallback).
template <int MAX_DIM>
__device__ inline int dev_trace_axis_segment(const DevLeafView& v, const ember::GpuLeafTask& leaf,
                                             const DevHomoPoint& p_start, const DevHomoPoint& p_end,
                                             const ember::GpuAabb& seg_aabb, int var_axis, int f1,
                                             std::int64_t v1, int f2, std::int64_t v2, int shift,
                                             bool is_last, int dim, std::int64_t w[MAX_DIM]) {
  for (int fi = 0; fi < leaf.frag_count; ++fi) {
    const int gfi = leaf.frag_begin + fi;
    if (ember::gpu_aabb_disjoint(seg_aabb, v.frag_aabbs[gfi])) continue;

    const ember::GpuFragMeta& f = v.frags[gfi];
    const ember::GpuSupportPlane& sf = v.supports[f.support_index];

    const int s_start = dev_classify_support(p_start, sf);
    const int s_end = dev_classify_support(p_end, sf);

    if ((s_start > 0 && s_end > 0) || (s_start < 0 && s_end < 0)) continue;

    const std::uint8_t* fbk = v.bound_kind + f.bound_begin;
    const std::int32_t* fbi = v.bound_index + f.bound_begin;

    if (s_start == 0 && dev_locate_in_poly_raw(p_start, fbk, fbi, f.bound_count, v.supports,
                                               v.edges) <= 0) {
      return 0;  // ineligible
    }
    // Coplanar segment with face f (checked BEFORE surface-endpoint skip, matching trace.hpp:260)
    if (s_start == 0 && s_end == 0) {
      return 0;  // conservative ineligible -> try next candidate or fallback to CPU
    }
    // Surface endpoint skip (handled in aggregation D below)
    if (is_last && s_end == 0) continue;

    if (s_end == 0 &&
        dev_locate_in_poly_raw(p_end, fbk, fbi, f.bound_count, v.supports, v.edges) <= 0) {
      return 0;  // ineligible
    }

    // Only strict sign change (s_start * s_end < 0) can cross strictly inside open segment
    if (s_start == 0 || s_end == 0) continue;

    DevHomoPoint cross;
    if (!dev_intersect_axis_line_plane_scaled(sf, var_axis, f1, v1, f2, v2, shift, &cross)) {
      return 0;
    }
    const int loc = dev_locate_in_poly_raw(cross, fbk, fbi, f.bound_count, v.supports, v.edges);
    if (loc > 0) continue;
    if (loc == 0) return 0;  // edge/vertex contact -> ineligible

    const int sigma = s_start;
    const std::int64_t* dw_src =
        (MAX_DIM == 2) ? f.dw : (v.multi_frag_dw + static_cast<std::size_t>(gfi) * 8u);
    const int d_lim = (MAX_DIM == 2) ? 2 : dim;
    for (int k = 0; k < d_lim; ++k) {
      std::int64_t term = dw_src[k];
      if (term == 0) continue;
      if (sigma < 0 && !dev_neg_checked(term, &term)) return -1;
      if (!dev_add_checked(w[k], term, &w[k])) return -1;
    }
  }
  return 1;
}

__device__ inline ember::GpuAabb dev_make_scaled_aabb(const std::int64_t q[3], int shift) {
  ember::GpuAabb b;
  b.bounded = 1;
  b.pad = 0;
  if (shift == 0) {
    for (int c = 0; c < 3; ++c) {
      b.lo[c] = q[c];
      b.hi[c] = q[c];
    }
    return b;
  }
  const std::int64_t denom = static_cast<std::int64_t>(1) << shift;
  for (int c = 0; c < 3; ++c) {
    std::int64_t fl = q[c] / denom;
    const std::int64_t rem = q[c] % denom;
    if (rem < 0) --fl;
    b.lo[c] = fl;
    b.hi[c] = (rem != 0) ? (fl + 1) : fl;
  }
  return b;
}

__device__ inline ember::GpuAabb dev_make_i64_aabb(const std::int64_t q[3]) {
  ember::GpuAabb b;
  b.bounded = 1;
  b.pad = 0;
  for (int c = 0; c < 3; ++c) {
    b.lo[c] = q[c];
    b.hi[c] = q[c];
  }
  return b;
}

// Exact GPU Manhattan-path classification of convex sub-polygon `poly` on `target_sup_idx`.
// Matches trace.hpp + boolean.hpp indicator/flip semantics 100%.
// Returns true iff exact verdict (out_keep, out_flip) was proved; false => caller falls back to CPU.
template <int MAX_DIM>
__device__ inline bool dev_classify_subpoly(const DevLeafView& v, int leaf_id,
                                            const ember::GpuLeafTask& leaf,
                                            const std::int64_t ref_xyz[3],
                                            std::int32_t target_sup_idx, const std::uint8_t* pbk,
                                            const std::int32_t* pbi, int pcount,
                                            const DevHomoPoint* pverts, int dim, int op_code,
                                            std::uint64_t custom_mask, bool* out_keep,
                                            bool* out_flip) {
  const ember::GpuSupportPlane& st = v.supports[target_sup_idx];

  // Dominant axis k of target support normal (guaranteed n[k] != 0)
  const std::int64_t n[3] = {st.a, st.b, st.c};
  const std::int64_t an[3] = {st.a < 0 ? -st.a : st.a, st.b < 0 ? -st.b : st.b,
                              st.c < 0 ? -st.c : st.c};
  int axis_k = 0;
  if (an[1] > an[axis_k]) axis_k = 1;
  if (an[2] > an[axis_k]) axis_k = 2;
  if (n[axis_k] == 0) return false;
  const int i1 = (axis_k == 0) ? 1 : 0;
  const int i2 = (axis_k == 2) ? 1 : 2;

  // FP centroid of polygon vertices for candidate integer coordinates (r1, r2)
  double csum[3] = {0.0, 0.0, 0.0};
  for (int i = 0; i < pcount; ++i) {
    const double dw = dev_to_double(pverts[i].w);
    if (dw == 0.0 || !isfinite(dw)) return false;
    const double inv_w = 1.0 / dw;
    csum[0] += dev_to_double(pverts[i].x) * inv_w;
    csum[1] += dev_to_double(pverts[i].y) * inv_w;
    csum[2] += dev_to_double(pverts[i].z) * inv_w;
  }
  const double inv_m = 1.0 / static_cast<double>(pcount);
  const std::int64_t kMaxV = (static_cast<std::int64_t>(1) << 26);

  const int dx_tbl[5] = {0, 1, -1, 0, 0};
  const int dy_tbl[5] = {0, 0, 0, 1, -1};

  const int shifts[2] = {0, 10};
  const int end_axes[3] = {axis_k, i1, i2};

  for (int sh_i = 0; sh_i < 2; ++sh_i) {
    const int shift = shifts[sh_i];
    const std::int64_t scale_i = static_cast<std::int64_t>(1) << shift;
    const double scale_d = static_cast<double>(scale_i);
    const std::int64_t kMaxScaled = kMaxV * scale_i;
    const std::int64_t ref_s[3] = {ref_xyz[0] * scale_i, ref_xyz[1] * scale_i,
                                   ref_xyz[2] * scale_i};
    const DevHomoPoint p0_s = dev_point_from_scaled(ref_s[0], ref_s[1], ref_s[2], shift);
    const ember::GpuAabb aabb0_s = dev_make_i64_aabb(ref_xyz);

    for (int ea_i = 0; ea_i < 3; ++ea_i) {
      const int ea = end_axes[ea_i];
      if (n[ea] == 0) continue;
      if (sh_i > 0 && ea_i > 1) break;
      const int u1 = (ea == 0) ? 1 : 0;
      const int u2 = (ea == 2) ? 1 : 2;
      const double cu1 = csum[u1] * inv_m * scale_d;
      const double cu2 = csum[u2] * inv_m * scale_d;
      const double max_sc_d = static_cast<double>(kMaxScaled) + 2.0;
      if (!isfinite(cu1) || !isfinite(cu2) || dev_dabs(cu1) > max_sc_d ||
          dev_dabs(cu2) > max_sc_d) {
        continue;
      }
      const std::int64_t br1 = llround(cu1);
      const std::int64_t br2 = llround(cu2);
      const int max_cand = (sh_i == 0 && ea_i == 0) ? 5 : 2;

      for (int cand = 0; cand < max_cand; ++cand) {
        const std::int64_t r1 = br1 + dx_tbl[cand];
        const std::int64_t r2 = br2 + dy_tbl[cand];
        if (r1 > kMaxScaled || r1 < -kMaxScaled || r2 > kMaxScaled || r2 < -kMaxScaled) continue;

        DevHomoPoint p3;
        if (!dev_intersect_axis_line_plane_scaled(st, ea, u1, r1, u2, r2, shift, &p3)) continue;

        if (dev_locate_in_poly_raw(p3, pbk, pbi, pcount, v.supports, v.edges) != -1) continue;
        bool in_box = true;
        for (int f = 0; f < 6; ++f) {
          if (dev_classify_support(p3, v.supports[leaf.box_face[f]]) > 0) {
            in_box = false;
            break;
          }
        }
        if (!in_box) continue;

        const ember::GpuAabb aabb3 = dev_point_aabb(p3);
        const std::int64_t mid_ea =
            (leaf.box.lo[ea] + (leaf.box.hi[ea] - leaf.box.lo[ea]) / 2) * scale_i;
        const std::int64_t lift_vals[2] = {ref_s[ea], mid_ea};
        const int num_lifts = (mid_ea != ref_s[ea]) ? 2 : 1;

        for (int lf_i = 0; lf_i < num_lifts; ++lf_i) {
          const std::int64_t z_ea = lift_vals[lf_i];
          std::int64_t p2_s[3];
          p2_s[u1] = r1;
          p2_s[u2] = r2;
          p2_s[ea] = z_ea;
          const int sigma_ref =
              dev_classify_support_scaled(p2_s[0], p2_s[1], p2_s[2], shift, st);
          if (sigma_ref == 0) continue;

          const DevHomoPoint p2 = dev_point_from_scaled(p2_s[0], p2_s[1], p2_s[2], shift);
          const ember::GpuAabb aabb2 = dev_make_scaled_aabb(p2_s, shift);

          const int num_orders = (r1 == ref_s[u1] || r2 == ref_s[u2]) ? 1 : 2;
          for (int ord = 0; ord < num_orders; ++ord) {
            const int a1 = (ord == 0) ? u1 : u2;
            const int a2 = (ord == 0) ? u2 : u1;
            const std::int64_t t1 = (ord == 0) ? r1 : r2;
            const std::int64_t t2 = (ord == 0) ? r2 : r1;

            const int d_lim = (MAX_DIM == 2) ? 2 : dim;
            std::int64_t w[MAX_DIM];
            const std::int64_t* wref_src =
                (MAX_DIM == 2) ? leaf.w_ref
                               : (v.multi_w_ref + static_cast<std::size_t>(leaf_id) * 8u);
            for (int k = 0; k < d_lim; ++k) w[k] = wref_src[k];
            bool path_ok = true;

            std::int64_t cur_s[3] = {ref_s[0], ref_s[1], ref_s[2]};
            DevHomoPoint cur_pt = p0_s;
            ember::GpuAabb cur_aabb = aabb0_s;

            if (z_ea != cur_s[ea]) {
              std::int64_t nxt_s[3] = {cur_s[0], cur_s[1], cur_s[2]};
              nxt_s[ea] = z_ea;
              const DevHomoPoint nxt_pt =
                  dev_point_from_scaled(nxt_s[0], nxt_s[1], nxt_s[2], shift);
              const ember::GpuAabb nxt_aabb = dev_make_scaled_aabb(nxt_s, shift);
              const int rc = dev_trace_axis_segment<MAX_DIM>(
                  v, leaf, cur_pt, nxt_pt, dev_aabb_union(cur_aabb, nxt_aabb), ea, u1, cur_s[u1],
                  u2, cur_s[u2], shift, false, d_lim, w);
              if (rc < 0) return false;
              if (rc == 0) path_ok = false;
              for (int c = 0; c < 3; ++c) cur_s[c] = nxt_s[c];
              cur_pt = nxt_pt;
              cur_aabb = nxt_aabb;
            }

            if (path_ok && t1 != cur_s[a1]) {
              std::int64_t nxt_s[3] = {cur_s[0], cur_s[1], cur_s[2]};
              nxt_s[a1] = t1;
              const DevHomoPoint nxt_pt =
                  dev_point_from_scaled(nxt_s[0], nxt_s[1], nxt_s[2], shift);
              const ember::GpuAabb nxt_aabb = dev_make_scaled_aabb(nxt_s, shift);
              const int rc = dev_trace_axis_segment<MAX_DIM>(
                  v, leaf, cur_pt, nxt_pt, dev_aabb_union(cur_aabb, nxt_aabb), a1, a2, cur_s[a2],
                  ea, cur_s[ea], shift, false, d_lim, w);
              if (rc < 0) return false;
              if (rc == 0) path_ok = false;
              for (int c = 0; c < 3; ++c) cur_s[c] = nxt_s[c];
              cur_pt = nxt_pt;
              cur_aabb = nxt_aabb;
            }

            if (path_ok && t2 != cur_s[a2]) {
              const int rc = dev_trace_axis_segment<MAX_DIM>(
                  v, leaf, cur_pt, p2, dev_aabb_union(cur_aabb, aabb2), a2, a1, cur_s[a1], ea,
                  cur_s[ea], shift, false, d_lim, w);
              if (rc < 0) return false;
              if (rc == 0) path_ok = false;
            }

            if (path_ok) {
              const int rc = dev_trace_axis_segment<MAX_DIM>(
                  v, leaf, p2, p3, dev_aabb_union(aabb2, aabb3), ea, u1, r1, u2, r2, shift, true,
                  d_lim, w);
              if (rc < 0) return false;
              if (rc == 0) path_ok = false;
            }

            if (!path_ok) continue;

            // Surface-endpoint aggregation D (exact match to trace.hpp:332-361)
            std::int64_t wf[MAX_DIM];
            std::int64_t wb[MAX_DIM];
            for (int k = 0; k < d_lim; ++k) {
              wf[k] = w[k];
              wb[k] = w[k];
            }
            int reached = 0;
            bool endpoint_ok = true;
            for (int fi = 0; fi < leaf.frag_count; ++fi) {
              const int gfi = leaf.frag_begin + fi;
              if (ember::gpu_aabb_disjoint(aabb3, v.frag_aabbs[gfi])) continue;
              const ember::GpuFragMeta& f = v.frags[gfi];
              const ember::GpuSupportPlane& sf = v.supports[f.support_index];
              if (dev_classify_support(p3, sf) != 0) continue;
              const int loc = dev_locate_in_poly_raw(p3, v.bound_kind + f.bound_begin,
                                                     v.bound_index + f.bound_begin, f.bound_count,
                                                     v.supports, v.edges);
              if (loc > 0) continue;
              if (loc == 0) {
                endpoint_ok = false;
                break;
              }
              const int sigma_f =
                  dev_classify_support_scaled(p2_s[0], p2_s[1], p2_s[2], shift, sf);
              if (sigma_f == 0) {
                endpoint_ok = false;
                break;
              }
              ++reached;
              const std::int64_t* dw_src =
                  (MAX_DIM == 2) ? f.dw : (v.multi_frag_dw + static_cast<std::size_t>(gfi) * 8u);
              for (int k = 0; k < d_lim; ++k) {
                std::int64_t term = dw_src[k];
                if (term == 0) continue;
                if (sigma_f < 0 && !dev_neg_checked(term, &term)) return false;
                std::int64_t* dst = (sigma_ref > 0) ? &wb[k] : &wf[k];
                if (!dev_add_checked(*dst, term, dst)) return false;
              }
            }
            if (!endpoint_ok || reached == 0) continue;

            const bool in_f = dev_indicator<MAX_DIM>(wf, d_lim, op_code, custom_mask);
            const bool in_b = dev_indicator<MAX_DIM>(wb, d_lim, op_code, custom_mask);
            *out_keep = (in_f != in_b);
            *out_flip = in_f;
            return true;
          }
        }
      }
    }
  }
  return false;
}

// ---- Kernel 2a: NNC single-mesh leaves (1 thread per leaf, 1 classification/leaf) ---

__global__ void k_nnc_leaves(DevLeafView v, int op_code, std::int32_t* leaf_fallback,
                             std::int8_t* nnc_verdict) {
  const int L = blockIdx.x * blockDim.x + threadIdx.x;
  if (L >= v.leaf_count) return;
  if (v.leaf_mode[L] != 2) return;

  const ember::GpuLeafTask& leaf = v.leaves[L];
  if (leaf.frag_count <= 0) {
    nnc_verdict[L] = 0;
    return;
  }

  std::int64_t ref_xyz[3];
  if (!dev_extract_axis_ref(leaf, v.supports, ref_xyz)) {
    atomicOr(&leaf_fallback[L], 1);
    return;
  }

  const ember::GpuFragMeta& f0 = v.frags[leaf.frag_begin];
  if (f0.bound_count < 3 || f0.bound_count > kGpuMaxVerts) {
    atomicOr(&leaf_fallback[L], 1);
    return;
  }
  DevHomoPoint verts[kGpuMaxVerts];
  const std::uint8_t* bk = v.bound_kind + f0.bound_begin;
  const std::int32_t* bi = v.bound_index + f0.bound_begin;
  if (!dev_enumerate_verts(v.supports[f0.support_index], bk, bi, f0.bound_count, v.supports,
                           v.edges, verts)) {
    atomicOr(&leaf_fallback[L], 1);
    return;
  }

  bool keep = false, flip = false;
  if (!dev_classify_subpoly<2>(v, L, leaf, ref_xyz, f0.support_index, bk, bi, f0.bound_count, verts,
                               2, op_code, 0ULL, &keep, &flip)) {
    atomicOr(&leaf_fallback[L], 1);
    return;
  }
  nnc_verdict[L] = keep ? static_cast<std::int8_t>(flip ? 2 : 1) : static_cast<std::int8_t>(0);
}

// ---- Kernel 2b: General PWN & NSI leaf fragments (1 thread per fragment) ------------

template <int MAX_DIM>
__global__ void k_general_leaf_fragments(DevLeafView v, const std::int32_t* frag_leaf_id,
                                         const std::int32_t* frag_local_idx, int dim, int op_code,
                                         std::uint64_t custom_mask, std::int32_t* leaf_fallback,
                                         CudaLeafOutPoly* out_polys, int out_poly_cap,
                                         int* out_poly_count, std::uint8_t* out_bk,
                                         std::int32_t* out_bi, int out_bound_cap,
                                         int* out_bound_count) {
  const int gf = blockIdx.x * blockDim.x + threadIdx.x;
  if (gf >= v.frag_count) return;

  const int L = frag_leaf_id[gf];
  const std::uint8_t mode = (MAX_DIM == 2) ? v.leaf_mode[L] : 0u;
  if (mode == 2) return;  // handled by k_nnc_leaves

  const ember::GpuLeafTask& leaf = v.leaves[L];
  std::int64_t ref_xyz[3];
  if (!dev_extract_axis_ref(leaf, v.supports, ref_xyz)) {
    atomicOr(&leaf_fallback[L], 1);
    return;
  }

  const ember::GpuFragMeta& ft = v.frags[gf];
  if (ft.bound_count < 3 || ft.bound_count > kGpuMaxVerts) {
    atomicOr(&leaf_fallback[L], 1);
    return;
  }
  const ember::GpuSupportPlane& st = v.supports[ft.support_index];
  const std::uint8_t* tbk = v.bound_kind + ft.bound_begin;
  const std::int32_t* tbi = v.bound_index + ft.bound_begin;

  DevHomoPoint t_verts[kGpuMaxVerts];
  if (!dev_enumerate_verts(st, tbk, tbi, ft.bound_count, v.supports, v.edges, t_verts)) {
    atomicOr(&leaf_fallback[L], 1);
    return;
  }

  DevPoly subpolys[kGpuMaxSubPolys];
  int num_sub = 1;
  subpolys[0].count = ft.bound_count;
  for (int i = 0; i < ft.bound_count; ++i) {
    subpolys[0].kind[i] = tbk[i];
    subpolys[0].idx[i] = tbi[i];
  }

  // Exact iterative BSP clipping against all other fragments o != t in leaf L (mode == 0 only)
  if (mode == 0) {
    const int t_local = frag_local_idx[gf];
    const ember::GpuAabb& aabb_t = v.frag_aabbs[gf];

    for (int o_local = 0; o_local < leaf.frag_count; ++o_local) {
      if (o_local == t_local) continue;
      const int go = leaf.frag_begin + o_local;
      if (ember::gpu_aabb_disjoint(aabb_t, v.frag_aabbs[go])) continue;

      const ember::GpuFragMeta& fo = v.frags[go];
      const ember::GpuSupportPlane& osp = v.supports[fo.support_index];

      signed char t_signs[kGpuMaxVerts];
      int cnt_neg = 0, cnt_pos = 0, cnt_zero = 0;
      for (int i = 0; i < ft.bound_count; ++i) {
        const int c = dev_classify_support(t_verts[i], osp);
        t_signs[i] = static_cast<signed char>(c < 0 ? -1 : (c > 0 ? 1 : 0));
        if (c < 0) ++cnt_neg;
        else if (c > 0) ++cnt_pos;
        else ++cnt_zero;
      }
      // Strictly same side -> no intersection (fast exit)
      if (cnt_zero == 0 && (cnt_neg == 0 || cnt_pos == 0)) continue;
      // Coplanar pair (all vertices of t lie on o's support plane):
      // Exact separating-axis & containment check against o's convex boundary half-spaces:
      //   - If some bound j of o has cls(t_verts[i], ob_j) >= 0 for ALL i:
      //       t and int(o) are 100% disjoint (at most edge/vertex touch) -> no split, no drop!
      //   - Else if ALL bounds j of o have cls(t_verts[i], ob_j) <= 0 for ALL i:
      //       t is completely contained in o (t <= o):
      //         * if orig_id(t) > orig_id(o): t is completely invalidated (drop t, return!)
      //         * if orig_id(t) < orig_id(o): t wins tie-break and is unsplit -> continue!
      //   - Otherwise (partial 2D coplanar overlap): delegate leaf to exact CPU BSP.
      if (cnt_zero == ft.bound_count) {
        const std::uint8_t* obk = v.bound_kind + fo.bound_begin;
        const std::int32_t* obi = v.bound_index + fo.bound_begin;
        bool disjoint_2d = false;
        bool all_inside_o = true;
        for (int j = 0; j < fo.bound_count; ++j) {
          bool all_ge0 = true;
          bool all_le0 = true;
          for (int i = 0; i < ft.bound_count; ++i) {
            const int c = dev_classify_any(t_verts[i], obk[j], obi[j], v.supports, v.edges);
            if (c < 0) all_ge0 = false;
            if (c > 0) all_le0 = false;
          }
          if (all_ge0) {
            disjoint_2d = true;
            break;
          }
          if (!all_le0) {
            all_inside_o = false;
          }
        }
        if (disjoint_2d) continue;
        if (all_inside_o) {
          if (ft.orig_id > fo.orig_id) return;
          if (ft.orig_id < fo.orig_id) continue;
        }
        atomicOr(&leaf_fallback[L], 1);
        return;
      }

      // Extract segment of t with osp (exact match to bsp_insert_other_auto_preenum)
      DevSeg seg;
      seg.state = 0;
      int found = 0;
      for (int i = 0; i < ft.bound_count && found < 2; ++i) {
        if (t_signs[i] != 0) continue;
        if (found == 0) seg.a = t_verts[i];
        else seg.b = t_verts[i];
        ++found;
      }
      for (int i = 0; i < ft.bound_count && found < 2; ++i) {
        const int prev = (i == 0) ? (ft.bound_count - 1) : (i - 1);
        const int a = t_signs[prev];
        const int b = t_signs[i];
        if (!((a < 0 && b > 0) || (a > 0 && b < 0))) continue;
        DevHomoPoint m;
        if (!dev_intersect_3(st, 1, fo.support_index, tbk[i], tbi[i], v.supports, v.edges, &m)) {
          atomicOr(&leaf_fallback[L], 1);
          return;
        }
        if (found == 0) seg.a = m;
        else seg.b = m;
        ++found;
      }
      if (found < 2) continue;  // empty or single point -> C1/C2 (no split)
      seg.state = 2;

      // Clip segment to o's bounds
      if (!dev_clip_seg_to_poly(&seg, st, 1, fo.support_index, v.bound_kind + fo.bound_begin,
                                v.bound_index + fo.bound_begin, fo.bound_count, v.supports,
                                v.edges)) {
        atomicOr(&leaf_fallback[L], 1);
        return;
      }
      if (seg.state != 2) continue;  // empty or point after clipping -> no split

      // Split each active sub-polygon whose interior is entered by seg
      const int cur_count = num_sub;
      for (int sp = 0; sp < cur_count; ++sp) {
        DevSeg local_seg = seg;
        if (!dev_clip_seg_to_poly(&local_seg, st, 1, fo.support_index, subpolys[sp].kind,
                                  subpolys[sp].idx, subpolys[sp].count, v.supports, v.edges)) {
          atomicOr(&leaf_fallback[L], 1);
          return;
        }
        if (local_seg.state != 2) continue;  // seg does not split this sub-polygon

        DevPoly p_neg, p_pos;
        const int sr = dev_split_poly_by_support(subpolys[sp], st, fo.support_index, v.supports,
                                                 v.edges, &p_neg, &p_pos);
        if (sr == 0) {
          atomicOr(&leaf_fallback[L], 1);
          return;
        }
        if (sr == 2) {
          if (num_sub >= kGpuMaxSubPolys) {
            atomicOr(&leaf_fallback[L], 1);
            return;
          }
          subpolys[sp] = p_neg;
          subpolys[num_sub++] = p_pos;
        }
      }
    }
  }

  // Classify each surviving sub-polygon & record kept/flipped results locally first
  int emit_idx[kGpuMaxSubPolys];
  bool emit_flip[kGpuMaxSubPolys];
  int emit_n = 0;
  int emit_bounds_total = 0;

  for (int sp = 0; sp < num_sub; ++sp) {
    DevHomoPoint p_verts[kGpuMaxVerts];
    const DevHomoPoint* vptr = nullptr;
    if (num_sub == 1) {
      vptr = t_verts;
    } else {
      if (!dev_enumerate_verts(st, subpolys[sp].kind, subpolys[sp].idx, subpolys[sp].count,
                               v.supports, v.edges, p_verts)) {
        atomicOr(&leaf_fallback[L], 1);
        return;
      }
      vptr = p_verts;
    }
    bool keep = false, flip = false;
    if (!dev_classify_subpoly<MAX_DIM>(v, L, leaf, ref_xyz, ft.support_index, subpolys[sp].kind,
                                       subpolys[sp].idx, subpolys[sp].count, vptr, dim, op_code,
                                       custom_mask, &keep, &flip)) {
      atomicOr(&leaf_fallback[L], 1);
      return;
    }
    if (keep) {
      emit_idx[emit_n] = sp;
      emit_flip[emit_n] = flip;
      emit_bounds_total += subpolys[sp].count;
      ++emit_n;
    }
  }

  if (emit_n == 0) return;

  // Atomically reserve global output slab (overflow safely triggers leaf_fallback)
  const int p_base = atomicAdd(out_poly_count, emit_n);
  const int b_base = atomicAdd(out_bound_count, emit_bounds_total);
  if (p_base < 0 || b_base < 0 || emit_n > out_poly_cap - p_base ||
      emit_bounds_total > out_bound_cap - b_base) {
    atomicOr(&leaf_fallback[L], 1);
    return;
  }

  int b_cur = b_base;
  const int flocal = frag_local_idx[gf];
  for (int k = 0; k < emit_n; ++k) {
    const int sp = emit_idx[k];
    const bool flip = emit_flip[k];
    const DevPoly& poly = subpolys[sp];
    CudaLeafOutPoly op_rec;
    op_rec.leaf_id = L;
    op_rec.frag_local = flocal;
    op_rec.sub_idx = sp;
    op_rec.support_index = flip ? (ft.support_index ^ 1) : ft.support_index;
    op_rec.bounds_begin = b_cur;
    op_rec.bounds_count = poly.count;
    op_rec.flipped = flip ? 1u : 0u;
    op_rec.pad[0] = 0u;
    op_rec.pad[1] = 0u;
    op_rec.pad[2] = 0u;
    out_polys[p_base + k] = op_rec;
    for (int j = 0; j < poly.count; ++j) {
      const int src = flip ? (poly.count - 1 - j) : j;
      out_bk[b_cur + j] = poly.kind[src];
      out_bi[b_cur + j] = poly.idx[src];
    }
    b_cur += poly.count;
  }
}

}  // namespace

bool cuda_run_leaf_batch(const ember::GpuLeafBatchView& batch, const std::int32_t* frag_leaf_id,
                         const std::int32_t* frag_local_idx, const std::uint8_t* leaf_mode,
                         ember::BoolOp op, CudaLeafBatchOutput* out, CudaStats* stats,
                         std::string* err_msg) {
  if (out == nullptr) {
    if (err_msg != nullptr) *err_msg = "null output in cuda_run_leaf_batch";
    return false;
  }
  out->leaf_fallback.clear();
  out->nnc_verdict.clear();
  out->polys.clear();
  out->bound_kind.clear();
  out->bound_index.clear();

  if (stats != nullptr) {
    *stats = CudaStats{};
    stats->available = cuda_is_available();
    stats->device_name = cuda_get_device_name();
    stats->total_leaves = batch.leaf_count;
    stats->total_frags = batch.frag_count;
  }
  if (batch.leaf_count < 0 || batch.support_count < 0 || batch.edge_count < 0 ||
      batch.frag_count < 0 || batch.bound_count < 0) {
    if (err_msg != nullptr) *err_msg = "negative counts in GpuLeafBatchView";
    return false;
  }
  if (batch.leaf_count == 0) return true;
  if (batch.supports == nullptr || batch.leaves == nullptr || leaf_mode == nullptr) {
    if (err_msg != nullptr) *err_msg = "null required pointers in GpuLeafBatchView";
    return false;
  }
  if (batch.edge_count > 0 && batch.edges == nullptr) {
    if (err_msg != nullptr) *err_msg = "null edge pointers in GpuLeafBatchView";
    return false;
  }
  if (batch.frag_count > 0 &&
      (batch.frags == nullptr || batch.frag_aabbs == nullptr || frag_leaf_id == nullptr ||
       frag_local_idx == nullptr)) {
    if (err_msg != nullptr) *err_msg = "null fragment pointers in GpuLeafBatchView";
    return false;
  }
  if (batch.bound_count > 0 && (batch.bound_kind == nullptr || batch.bound_index == nullptr)) {
    if (err_msg != nullptr) *err_msg = "null bound pointers in GpuLeafBatchView";
    return false;
  }

  int op_code = -1;
  if (op == ember::BoolOp::unite) op_code = 0;
  else if (op == ember::BoolOp::intersect) op_code = 1;
  else if (op == ember::BoolOp::subtract) op_code = 2;
  else {
    if (err_msg != nullptr) *err_msg = "invalid BoolOp in cuda_run_leaf_batch";
    return false;
  }
  const std::size_t n_sup = static_cast<std::size_t>(batch.support_count);
  const std::size_t n_edg = static_cast<std::size_t>(batch.edge_count);
  const std::size_t n_frg = static_cast<std::size_t>(batch.frag_count);
  const std::size_t n_bnd = static_cast<std::size_t>(batch.bound_count);
  const std::size_t n_lf = static_cast<std::size_t>(batch.leaf_count);

  bool has_nnc = false;
  bool has_gen = false;
  std::int64_t gen_frags = 0;
  for (int L = 0; L < batch.leaf_count; ++L) {
    if (leaf_mode[L] == 2) {
      has_nnc = true;
    } else {
      has_gen = true;
      gen_frags += batch.leaves[L].frag_count;
    }
  }

  // Output capacities sized in 64-bit integer and clamped to INT_MAX; overflow triggers fallback.
  const std::int64_t kIntMax64 = static_cast<std::int64_t>(INT_MAX);
  std::int64_t poly_cap_64 = has_gen ? (gen_frags * 4) : 1;
  if (has_gen && poly_cap_64 < 65536) poly_cap_64 = 65536;
  if (poly_cap_64 > kIntMax64) poly_cap_64 = kIntMax64;
  std::int64_t bound_cap_64 = has_gen ? (gen_frags * 20) : 1;
  if (has_gen && bound_cap_64 < 262144) bound_cap_64 = 262144;
  if (bound_cap_64 > kIntMax64) bound_cap_64 = kIntMax64;
  const int out_poly_cap = static_cast<int>(poly_cap_64);
  const int out_bound_cap = static_cast<int>(bound_cap_64);

  DeviceBuf<ember::GpuSupportPlane> d_sup;
  DeviceBuf<ember::GpuEdgePlane> d_edg;
  DeviceBuf<ember::GpuFragMeta> d_frg;
  DeviceBuf<ember::GpuAabb> d_aabb;
  DeviceBuf<std::uint8_t> d_bk;
  DeviceBuf<std::int32_t> d_bi;
  DeviceBuf<ember::GpuLeafTask> d_leaves;
  DeviceBuf<std::uint8_t> d_lmode;
  DeviceBuf<std::int32_t> d_fleaf, d_flocal;
  DeviceBuf<std::int32_t> d_fallback;
  DeviceBuf<std::int8_t> d_nnc_verdict;
  DeviceBuf<CudaLeafOutPoly> d_out_polys;
  DeviceBuf<std::uint8_t> d_out_bk;
  DeviceBuf<std::int32_t> d_out_bi;
  DeviceBuf<int> d_out_pcount, d_out_bcount;

  if (!check_cuda(d_sup.alloc(n_sup), "cudaMalloc d_sup", err_msg)) return false;
  if (!check_cuda(d_edg.alloc(n_edg), "cudaMalloc d_edg", err_msg)) return false;
  if (!check_cuda(d_frg.alloc(n_frg), "cudaMalloc d_frg", err_msg)) return false;
  if (!check_cuda(d_aabb.alloc(n_frg), "cudaMalloc d_aabb", err_msg)) return false;
  if (!check_cuda(d_bk.alloc(n_bnd), "cudaMalloc d_bk", err_msg)) return false;
  if (!check_cuda(d_bi.alloc(n_bnd), "cudaMalloc d_bi", err_msg)) return false;
  if (!check_cuda(d_leaves.alloc(n_lf), "cudaMalloc d_leaves", err_msg)) return false;
  if (!check_cuda(d_lmode.alloc(n_lf), "cudaMalloc d_lmode", err_msg)) return false;
  if (!check_cuda(d_fleaf.alloc(n_frg), "cudaMalloc d_fleaf", err_msg)) return false;
  if (!check_cuda(d_flocal.alloc(n_frg), "cudaMalloc d_flocal", err_msg)) return false;
  if (!check_cuda(d_fallback.alloc(n_lf), "cudaMalloc d_fallback", err_msg)) return false;
  if (!check_cuda(d_nnc_verdict.alloc(n_lf), "cudaMalloc d_nnc_verdict", err_msg)) return false;
  if (!check_cuda(d_out_polys.alloc(static_cast<std::size_t>(out_poly_cap)),
                  "cudaMalloc d_out_polys", err_msg))
    return false;
  if (!check_cuda(d_out_bk.alloc(static_cast<std::size_t>(out_bound_cap)), "cudaMalloc d_out_bk",
                  err_msg))
    return false;
  if (!check_cuda(d_out_bi.alloc(static_cast<std::size_t>(out_bound_cap)), "cudaMalloc d_out_bi",
                  err_msg))
    return false;
  if (!check_cuda(d_out_pcount.alloc(1), "cudaMalloc d_out_pcount", err_msg)) return false;
  if (!check_cuda(d_out_bcount.alloc(1), "cudaMalloc d_out_bcount", err_msg)) return false;

  CudaEventGuard ev_h2d_0, ev_h2d_1, ev_k_1, ev_d2h_1;
  if (ev_h2d_0.valid) cudaEventRecord(ev_h2d_0.ev);

  if (n_sup > 0 && !check_cuda(cudaMemcpy(d_sup.ptr, batch.supports,
                                          n_sup * sizeof(ember::GpuSupportPlane),
                                          cudaMemcpyHostToDevice),
                               "H2D sup", err_msg))
    return false;
  if (n_edg > 0 && !check_cuda(cudaMemcpy(d_edg.ptr, batch.edges,
                                          n_edg * sizeof(ember::GpuEdgePlane),
                                          cudaMemcpyHostToDevice),
                               "H2D edg", err_msg))
    return false;
  if (n_frg > 0) {
    if (!check_cuda(cudaMemcpy(d_frg.ptr, batch.frags, n_frg * sizeof(ember::GpuFragMeta),
                               cudaMemcpyHostToDevice),
                    "H2D frg", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(d_aabb.ptr, batch.frag_aabbs, n_frg * sizeof(ember::GpuAabb),
                               cudaMemcpyHostToDevice),
                    "H2D aabb", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(d_fleaf.ptr, frag_leaf_id, n_frg * sizeof(std::int32_t),
                               cudaMemcpyHostToDevice),
                    "H2D fleaf", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(d_flocal.ptr, frag_local_idx, n_frg * sizeof(std::int32_t),
                               cudaMemcpyHostToDevice),
                    "H2D flocal", err_msg))
      return false;
  }
  if (n_bnd > 0) {
    if (!check_cuda(cudaMemcpy(d_bk.ptr, batch.bound_kind, n_bnd * sizeof(std::uint8_t),
                               cudaMemcpyHostToDevice),
                    "H2D bk", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(d_bi.ptr, batch.bound_index, n_bnd * sizeof(std::int32_t),
                               cudaMemcpyHostToDevice),
                    "H2D bi", err_msg))
      return false;
  }
  if (!check_cuda(cudaMemcpy(d_leaves.ptr, batch.leaves, n_lf * sizeof(ember::GpuLeafTask),
                             cudaMemcpyHostToDevice),
                  "H2D leaves", err_msg))
    return false;
  if (!check_cuda(cudaMemcpy(d_lmode.ptr, leaf_mode, n_lf * sizeof(std::uint8_t),
                             cudaMemcpyHostToDevice),
                  "H2D lmode", err_msg))
    return false;
  if (!check_cuda(cudaMemset(d_fallback.ptr, 0, n_lf * sizeof(std::int32_t)), "memset fallback",
                  err_msg))
    return false;
  if (!check_cuda(cudaMemset(d_nnc_verdict.ptr, -1, n_lf * sizeof(std::int8_t)),
                  "memset nnc_verdict", err_msg))
    return false;
  if (!check_cuda(cudaMemset(d_out_pcount.ptr, 0, sizeof(int)), "memset pcount", err_msg))
    return false;
  if (!check_cuda(cudaMemset(d_out_bcount.ptr, 0, sizeof(int)), "memset bcount", err_msg))
    return false;
  if (has_gen &&
      !check_cuda(cudaMemset(d_out_polys.ptr, 0xff,
                             static_cast<std::size_t>(out_poly_cap) * sizeof(CudaLeafOutPoly)),
                  "memset d_out_polys", err_msg))
    return false;

  if (ev_h2d_1.valid) cudaEventRecord(ev_h2d_1.ev);

  DevLeafView view;
  view.supports = d_sup.ptr;
  view.edges = d_edg.ptr;
  view.frags = d_frg.ptr;
  view.frag_aabbs = d_aabb.ptr;
  view.bound_kind = d_bk.ptr;
  view.bound_index = d_bi.ptr;
  view.leaves = d_leaves.ptr;
  view.leaf_mode = d_lmode.ptr;
  view.multi_w_ref = nullptr;
  view.multi_frag_dw = nullptr;
  view.leaf_count = batch.leaf_count;
  view.frag_count = batch.frag_count;

  const int block = 128;
  if (has_nnc) {
    const int grid_l = (batch.leaf_count + block - 1) / block;
    k_nnc_leaves<<<grid_l, block>>>(view, op_code, d_fallback.ptr, d_nnc_verdict.ptr);
    if (!check_cuda(cudaGetLastError(), "k_nnc_leaves launch", err_msg)) return false;
  }
  if (has_gen && batch.frag_count > 0) {
    const int grid_f = (batch.frag_count + block - 1) / block;
    k_general_leaf_fragments<2><<<grid_f, block>>>(
        view, d_fleaf.ptr, d_flocal.ptr, 2, op_code, 0ULL, d_fallback.ptr, d_out_polys.ptr,
        out_poly_cap, d_out_pcount.ptr, d_out_bk.ptr, d_out_bi.ptr, out_bound_cap,
        d_out_bcount.ptr);
    if (!check_cuda(cudaGetLastError(), "k_general_leaf_fragments<2> launch", err_msg)) return false;
  }

  if (ev_k_1.valid) cudaEventRecord(ev_k_1.ev);

  out->leaf_fallback.assign(n_lf, 0);
  out->nnc_verdict.assign(n_lf, -1);
  if (!check_cuda(cudaMemcpy(out->leaf_fallback.data(), d_fallback.ptr,
                             n_lf * sizeof(std::int32_t), cudaMemcpyDeviceToHost),
                  "D2H fallback", err_msg))
    return false;
  if (has_nnc) {
    if (!check_cuda(cudaMemcpy(out->nnc_verdict.data(), d_nnc_verdict.ptr,
                               n_lf * sizeof(std::int8_t), cudaMemcpyDeviceToHost),
                    "D2H nnc_verdict", err_msg))
      return false;
  }

  int h_pcount = 0, h_bcount = 0;
  if (has_gen) {
    if (!check_cuda(cudaMemcpy(&h_pcount, d_out_pcount.ptr, sizeof(int), cudaMemcpyDeviceToHost),
                    "D2H pcount", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(&h_bcount, d_out_bcount.ptr, sizeof(int), cudaMemcpyDeviceToHost),
                    "D2H bcount", err_msg))
      return false;

    if (h_pcount < 0 || h_bcount < 0) {
      // Counter wraparound: safely force all non-NNC leaves to exact CPU fallback.
      for (int L = 0; L < batch.leaf_count; ++L) {
        if (leaf_mode[L] != 2) out->leaf_fallback[static_cast<std::size_t>(L)] = 1;
      }
    } else {
      const int copy_p = (h_pcount > out_poly_cap) ? out_poly_cap : h_pcount;
      const int copy_b = (h_bcount > out_bound_cap) ? out_bound_cap : h_bcount;
      if (copy_p > 0) {
        out->polys.resize(static_cast<std::size_t>(copy_p));
        if (!check_cuda(cudaMemcpy(out->polys.data(), d_out_polys.ptr,
                                   static_cast<std::size_t>(copy_p) * sizeof(CudaLeafOutPoly),
                                   cudaMemcpyDeviceToHost),
                        "D2H out_polys", err_msg))
          return false;
      }
      if (copy_b > 0) {
        out->bound_kind.resize(static_cast<std::size_t>(copy_b));
        out->bound_index.resize(static_cast<std::size_t>(copy_b));
        if (!check_cuda(cudaMemcpy(out->bound_kind.data(), d_out_bk.ptr,
                                   static_cast<std::size_t>(copy_b) * sizeof(std::uint8_t),
                                   cudaMemcpyDeviceToHost),
                        "D2H out_bk", err_msg))
          return false;
        if (!check_cuda(cudaMemcpy(out->bound_index.data(), d_out_bi.ptr,
                                   static_cast<std::size_t>(copy_b) * sizeof(std::int32_t),
                                   cudaMemcpyDeviceToHost),
                        "D2H out_bi", err_msg))
          return false;
      }
    }
  }

  if (ev_d2h_1.valid) cudaEventRecord(ev_d2h_1.ev);
  if (!check_cuda(cudaDeviceSynchronize(), "cuda_run_leaf_batch final sync", err_msg)) return false;

  if (stats != nullptr) {
    int gpu_ok = 0, fb_cnt = 0;
    for (int L = 0; L < batch.leaf_count; ++L) {
      if (out->leaf_fallback[static_cast<std::size_t>(L)] == 0) ++gpu_ok;
      else ++fb_cnt;
    }
    stats->gpu_leaves = gpu_ok;
    stats->fallback_leaves = fb_cnt;
    stats->gpu_polys_emitted = static_cast<int>(out->polys.size());
    float ms = 0.0f;
    if (ev_h2d_0.valid && ev_h2d_1.valid &&
        cudaEventElapsedTime(&ms, ev_h2d_0.ev, ev_h2d_1.ev) == cudaSuccess) {
      stats->h2d_ms = static_cast<double>(ms);
    }
    if (ev_h2d_1.valid && ev_k_1.valid &&
        cudaEventElapsedTime(&ms, ev_h2d_1.ev, ev_k_1.ev) == cudaSuccess) {
      stats->kernel_ms = static_cast<double>(ms);
    }
    if (ev_k_1.valid && ev_d2h_1.valid &&
        cudaEventElapsedTime(&ms, ev_k_1.ev, ev_d2h_1.ev) == cudaSuccess) {
      stats->d2h_ms = static_cast<double>(ms);
    }
  }
  return true;
}

bool cuda_run_multi_leaf_batch(const ember::GpuLeafBatchView& batch,
                               const std::int64_t* multi_w_ref,
                               const std::int64_t* multi_frag_dw, int dim, int op_code,
                               std::uint64_t custom_mask, const std::int32_t* frag_leaf_id,
                               const std::int32_t* frag_local_idx, CudaLeafBatchOutput* out,
                               CudaStats* stats, std::string* err_msg) {
  if (out == nullptr) {
    if (err_msg != nullptr) *err_msg = "null output in cuda_run_multi_leaf_batch";
    return false;
  }
  out->leaf_fallback.clear();
  out->nnc_verdict.clear();
  out->polys.clear();
  out->bound_kind.clear();
  out->bound_index.clear();

  if (stats != nullptr) {
    *stats = CudaStats{};
    stats->available = cuda_is_available();
    stats->device_name = cuda_get_device_name();
    stats->total_leaves = batch.leaf_count;
    stats->total_frags = batch.frag_count;
  }
  if (dim < 2 || dim > 8) {
    if (err_msg != nullptr) *err_msg = "invalid dim in cuda_run_multi_leaf_batch";
    return false;
  }
  if (op_code < 0 || op_code > 4 || (op_code == 4 && dim > 6)) {
    if (err_msg != nullptr) *err_msg = "invalid op_code/dim in cuda_run_multi_leaf_batch";
    return false;
  }
  if (batch.leaf_count < 0 || batch.support_count < 0 || batch.edge_count < 0 ||
      batch.frag_count < 0 || batch.bound_count < 0) {
    if (err_msg != nullptr) *err_msg = "negative counts in GpuLeafBatchView";
    return false;
  }
  if (batch.leaf_count == 0) return true;
  if (batch.supports == nullptr || batch.leaves == nullptr || multi_w_ref == nullptr) {
    if (err_msg != nullptr) *err_msg = "null required pointers in cuda_run_multi_leaf_batch";
    return false;
  }
  if (batch.edge_count > 0 && batch.edges == nullptr) {
    if (err_msg != nullptr) *err_msg = "null edge pointers in cuda_run_multi_leaf_batch";
    return false;
  }
  if (batch.frag_count > 0 &&
      (batch.frags == nullptr || batch.frag_aabbs == nullptr || multi_frag_dw == nullptr ||
       frag_leaf_id == nullptr || frag_local_idx == nullptr)) {
    if (err_msg != nullptr) *err_msg = "null fragment pointers in cuda_run_multi_leaf_batch";
    return false;
  }
  if (batch.bound_count > 0 && (batch.bound_kind == nullptr || batch.bound_index == nullptr)) {
    if (err_msg != nullptr) *err_msg = "null bound pointers in cuda_run_multi_leaf_batch";
    return false;
  }

  const std::size_t n_sup = static_cast<std::size_t>(batch.support_count);
  const std::size_t n_edg = static_cast<std::size_t>(batch.edge_count);
  const std::size_t n_frg = static_cast<std::size_t>(batch.frag_count);
  const std::size_t n_bnd = static_cast<std::size_t>(batch.bound_count);
  const std::size_t n_lf = static_cast<std::size_t>(batch.leaf_count);

  const std::int64_t kIntMax64 = static_cast<std::int64_t>(INT_MAX);
  std::int64_t poly_cap_64 = static_cast<std::int64_t>(batch.frag_count) * 4;
  if (poly_cap_64 < 65536) poly_cap_64 = 65536;
  if (poly_cap_64 > kIntMax64) poly_cap_64 = kIntMax64;
  std::int64_t bound_cap_64 = static_cast<std::int64_t>(batch.frag_count) * 20;
  if (bound_cap_64 < 262144) bound_cap_64 = 262144;
  if (bound_cap_64 > kIntMax64) bound_cap_64 = kIntMax64;
  const int out_poly_cap = static_cast<int>(poly_cap_64);
  const int out_bound_cap = static_cast<int>(bound_cap_64);

  DeviceBuf<ember::GpuSupportPlane> d_sup;
  DeviceBuf<ember::GpuEdgePlane> d_edg;
  DeviceBuf<ember::GpuFragMeta> d_frg;
  DeviceBuf<ember::GpuAabb> d_aabb;
  DeviceBuf<std::uint8_t> d_bk;
  DeviceBuf<std::int32_t> d_bi;
  DeviceBuf<ember::GpuLeafTask> d_leaves;
  DeviceBuf<std::int64_t> d_mwref, d_mfdw;
  DeviceBuf<std::int32_t> d_fleaf, d_flocal;
  DeviceBuf<std::int32_t> d_fallback;
  DeviceBuf<CudaLeafOutPoly> d_out_polys;
  DeviceBuf<std::uint8_t> d_out_bk;
  DeviceBuf<std::int32_t> d_out_bi;
  DeviceBuf<int> d_out_pcount, d_out_bcount;

  if (!check_cuda(d_sup.alloc(n_sup), "cudaMalloc d_sup", err_msg)) return false;
  if (!check_cuda(d_edg.alloc(n_edg), "cudaMalloc d_edg", err_msg)) return false;
  if (!check_cuda(d_frg.alloc(n_frg), "cudaMalloc d_frg", err_msg)) return false;
  if (!check_cuda(d_aabb.alloc(n_frg), "cudaMalloc d_aabb", err_msg)) return false;
  if (!check_cuda(d_bk.alloc(n_bnd), "cudaMalloc d_bk", err_msg)) return false;
  if (!check_cuda(d_bi.alloc(n_bnd), "cudaMalloc d_bi", err_msg)) return false;
  if (!check_cuda(d_leaves.alloc(n_lf), "cudaMalloc d_leaves", err_msg)) return false;
  if (!check_cuda(d_mwref.alloc(n_lf * 8u), "cudaMalloc d_mwref", err_msg)) return false;
  if (!check_cuda(d_mfdw.alloc(n_frg * 8u), "cudaMalloc d_mfdw", err_msg)) return false;
  if (!check_cuda(d_fleaf.alloc(n_frg), "cudaMalloc d_fleaf", err_msg)) return false;
  if (!check_cuda(d_flocal.alloc(n_frg), "cudaMalloc d_flocal", err_msg)) return false;
  if (!check_cuda(d_fallback.alloc(n_lf), "cudaMalloc d_fallback", err_msg)) return false;
  if (!check_cuda(d_out_polys.alloc(static_cast<std::size_t>(out_poly_cap)),
                  "cudaMalloc d_out_polys", err_msg))
    return false;
  if (!check_cuda(d_out_bk.alloc(static_cast<std::size_t>(out_bound_cap)), "cudaMalloc d_out_bk",
                  err_msg))
    return false;
  if (!check_cuda(d_out_bi.alloc(static_cast<std::size_t>(out_bound_cap)), "cudaMalloc d_out_bi",
                  err_msg))
    return false;
  if (!check_cuda(d_out_pcount.alloc(1), "cudaMalloc d_out_pcount", err_msg)) return false;
  if (!check_cuda(d_out_bcount.alloc(1), "cudaMalloc d_out_bcount", err_msg)) return false;

  CudaEventGuard ev_h2d_0, ev_h2d_1, ev_k_1, ev_d2h_1;
  if (ev_h2d_0.valid) cudaEventRecord(ev_h2d_0.ev);

  if (n_sup > 0 && !check_cuda(cudaMemcpy(d_sup.ptr, batch.supports,
                                          n_sup * sizeof(ember::GpuSupportPlane),
                                          cudaMemcpyHostToDevice),
                               "H2D sup", err_msg))
    return false;
  if (n_edg > 0 && !check_cuda(cudaMemcpy(d_edg.ptr, batch.edges,
                                          n_edg * sizeof(ember::GpuEdgePlane),
                                          cudaMemcpyHostToDevice),
                               "H2D edg", err_msg))
    return false;
  if (n_frg > 0) {
    if (!check_cuda(cudaMemcpy(d_frg.ptr, batch.frags, n_frg * sizeof(ember::GpuFragMeta),
                               cudaMemcpyHostToDevice),
                    "H2D frg", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(d_aabb.ptr, batch.frag_aabbs, n_frg * sizeof(ember::GpuAabb),
                               cudaMemcpyHostToDevice),
                    "H2D aabb", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(d_mfdw.ptr, multi_frag_dw, n_frg * 8u * sizeof(std::int64_t),
                               cudaMemcpyHostToDevice),
                    "H2D mfdw", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(d_fleaf.ptr, frag_leaf_id, n_frg * sizeof(std::int32_t),
                               cudaMemcpyHostToDevice),
                    "H2D fleaf", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(d_flocal.ptr, frag_local_idx, n_frg * sizeof(std::int32_t),
                               cudaMemcpyHostToDevice),
                    "H2D flocal", err_msg))
      return false;
  }
  if (n_bnd > 0) {
    if (!check_cuda(cudaMemcpy(d_bk.ptr, batch.bound_kind, n_bnd * sizeof(std::uint8_t),
                               cudaMemcpyHostToDevice),
                    "H2D bk", err_msg))
      return false;
    if (!check_cuda(cudaMemcpy(d_bi.ptr, batch.bound_index, n_bnd * sizeof(std::int32_t),
                               cudaMemcpyHostToDevice),
                    "H2D bi", err_msg))
      return false;
  }
  if (!check_cuda(cudaMemcpy(d_leaves.ptr, batch.leaves, n_lf * sizeof(ember::GpuLeafTask),
                             cudaMemcpyHostToDevice),
                  "H2D leaves", err_msg))
    return false;
  if (!check_cuda(cudaMemcpy(d_mwref.ptr, multi_w_ref, n_lf * 8u * sizeof(std::int64_t),
                             cudaMemcpyHostToDevice),
                  "H2D mwref", err_msg))
    return false;
  if (!check_cuda(cudaMemset(d_fallback.ptr, 0, n_lf * sizeof(std::int32_t)), "memset fallback",
                  err_msg))
    return false;
  if (!check_cuda(cudaMemset(d_out_pcount.ptr, 0, sizeof(int)), "memset pcount", err_msg))
    return false;
  if (!check_cuda(cudaMemset(d_out_bcount.ptr, 0, sizeof(int)), "memset bcount", err_msg))
    return false;
  if (!check_cuda(cudaMemset(d_out_polys.ptr, 0xff,
                             static_cast<std::size_t>(out_poly_cap) * sizeof(CudaLeafOutPoly)),
                  "memset d_out_polys", err_msg))
    return false;

  if (ev_h2d_1.valid) cudaEventRecord(ev_h2d_1.ev);

  DevLeafView view;
  view.supports = d_sup.ptr;
  view.edges = d_edg.ptr;
  view.frags = d_frg.ptr;
  view.frag_aabbs = d_aabb.ptr;
  view.bound_kind = d_bk.ptr;
  view.bound_index = d_bi.ptr;
  view.leaves = d_leaves.ptr;
  view.leaf_mode = nullptr;
  view.multi_w_ref = d_mwref.ptr;
  view.multi_frag_dw = d_mfdw.ptr;
  view.leaf_count = batch.leaf_count;
  view.frag_count = batch.frag_count;

  const int block = 128;
  if (batch.frag_count > 0) {
    const int grid_f = (batch.frag_count + block - 1) / block;
    k_general_leaf_fragments<8><<<grid_f, block>>>(
        view, d_fleaf.ptr, d_flocal.ptr, dim, op_code, custom_mask, d_fallback.ptr, d_out_polys.ptr,
        out_poly_cap, d_out_pcount.ptr, d_out_bk.ptr, d_out_bi.ptr, out_bound_cap,
        d_out_bcount.ptr);
    if (!check_cuda(cudaGetLastError(), "k_general_leaf_fragments<8> launch", err_msg))
      return false;
  }

  if (ev_k_1.valid) cudaEventRecord(ev_k_1.ev);

  out->leaf_fallback.assign(n_lf, 0);
  if (!check_cuda(cudaMemcpy(out->leaf_fallback.data(), d_fallback.ptr,
                             n_lf * sizeof(std::int32_t), cudaMemcpyDeviceToHost),
                  "D2H fallback", err_msg))
    return false;

  int h_pcount = 0, h_bcount = 0;
  if (!check_cuda(cudaMemcpy(&h_pcount, d_out_pcount.ptr, sizeof(int), cudaMemcpyDeviceToHost),
                  "D2H pcount", err_msg))
    return false;
  if (!check_cuda(cudaMemcpy(&h_bcount, d_out_bcount.ptr, sizeof(int), cudaMemcpyDeviceToHost),
                  "D2H bcount", err_msg))
    return false;

  if (h_pcount < 0 || h_bcount < 0) {
    for (int L = 0; L < batch.leaf_count; ++L) out->leaf_fallback[static_cast<std::size_t>(L)] = 1;
  } else {
    const int copy_p = (h_pcount > out_poly_cap) ? out_poly_cap : h_pcount;
    const int copy_b = (h_bcount > out_bound_cap) ? out_bound_cap : h_bcount;
    if (copy_p > 0) {
      out->polys.resize(static_cast<std::size_t>(copy_p));
      if (!check_cuda(cudaMemcpy(out->polys.data(), d_out_polys.ptr,
                                 static_cast<std::size_t>(copy_p) * sizeof(CudaLeafOutPoly),
                                 cudaMemcpyDeviceToHost),
                      "D2H out_polys", err_msg))
        return false;
    }
    if (copy_b > 0) {
      out->bound_kind.resize(static_cast<std::size_t>(copy_b));
      out->bound_index.resize(static_cast<std::size_t>(copy_b));
      if (!check_cuda(cudaMemcpy(out->bound_kind.data(), d_out_bk.ptr,
                                 static_cast<std::size_t>(copy_b) * sizeof(std::uint8_t),
                                 cudaMemcpyDeviceToHost),
                      "D2H out_bk", err_msg))
        return false;
      if (!check_cuda(cudaMemcpy(out->bound_index.data(), d_out_bi.ptr,
                                 static_cast<std::size_t>(copy_b) * sizeof(std::int32_t),
                                 cudaMemcpyDeviceToHost),
                      "D2H out_bi", err_msg))
        return false;
    }
  }

  if (ev_d2h_1.valid) cudaEventRecord(ev_d2h_1.ev);
  if (!check_cuda(cudaDeviceSynchronize(), "cuda_run_multi_leaf_batch final sync", err_msg))
    return false;

  if (stats != nullptr) {
    int gpu_ok = 0, fb_cnt = 0;
    for (int L = 0; L < batch.leaf_count; ++L) {
      if (out->leaf_fallback[static_cast<std::size_t>(L)] == 0) ++gpu_ok;
      else ++fb_cnt;
    }
    stats->gpu_leaves = gpu_ok;
    stats->fallback_leaves = fb_cnt;
    stats->gpu_polys_emitted = static_cast<int>(out->polys.size());
    float ms = 0.0f;
    if (ev_h2d_0.valid && ev_h2d_1.valid &&
        cudaEventElapsedTime(&ms, ev_h2d_0.ev, ev_h2d_1.ev) == cudaSuccess) {
      stats->h2d_ms = static_cast<double>(ms);
    }
    if (ev_h2d_1.valid && ev_k_1.valid &&
        cudaEventElapsedTime(&ms, ev_h2d_1.ev, ev_k_1.ev) == cudaSuccess) {
      stats->kernel_ms = static_cast<double>(ms);
    }
    if (ev_k_1.valid && ev_d2h_1.valid &&
        cudaEventElapsedTime(&ms, ev_k_1.ev, ev_d2h_1.ev) == cudaSuccess) {
      stats->d2h_ms = static_cast<double>(ms);
    }
  }
  return true;
}

}  // namespace ember_cuda
