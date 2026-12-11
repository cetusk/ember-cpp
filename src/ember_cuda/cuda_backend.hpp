#ifndef EMBER_CUDA_BACKEND_HPP
#define EMBER_CUDA_BACKEND_HPP

// ---- EMBER Stage 2 Optional CUDA Backend Host Interface (Pure C++17 Header) ---------
//
// ★ Contains zero CUDA syntax so standard host C++17 translation units (ember_bool,
//   ember_tool_tests, ember_cuda_tests) include it cleanly with -Wall -Wextra -ffp-contract=off.
// ★ All device kernels live in .cu files compiled with nvcc --fmad=false.

#include <cstdint>
#include <string>
#include <vector>

#include "ember/boolean.hpp"
#include "ember/gpu_buffers.hpp"

namespace ember_cuda {

struct CudaStats {
  bool available = false;
  std::string device_name;
  int total_leaves = 0;
  int gpu_leaves = 0;
  int fallback_leaves = 0;
  int total_frags = 0;
  int gpu_polys_emitted = 0;
  double pack_ms = 0.0;
  double h2d_ms = 0.0;
  double kernel_ms = 0.0;
  double d2h_ms = 0.0;
  double unpack_ms = 0.0;
  double fallback_ms = 0.0;
};

struct CudaLeafOutPoly {
  std::int32_t leaf_id;
  std::int32_t frag_local;
  std::int32_t sub_idx;
  std::int32_t support_index;
  std::int32_t bounds_begin;
  std::int32_t bounds_count;
  std::uint8_t flipped;
  std::uint8_t pad[3];
};

struct CudaLeafBatchOutput {
  // Per-leaf status: 0 = 100% solved on GPU, non-zero = run exact CPU fallback for entire leaf.
  std::vector<std::int32_t> leaf_fallback;
  // For leaf_mode == 2 (use_nnc): 0 = drop all, 1 = keep all, 2 = flip all, -1 = unused/fallback.
  std::vector<std::int8_t> nnc_verdict;
  // For leaf_mode == 0 or 1 GPU-solved leaves: emitted polygons and flat boundary indices.
  std::vector<CudaLeafOutPoly> polys;
  std::vector<std::uint8_t> bound_kind;
  std::vector<std::int32_t> bound_index;
};

// Device query & eager context warmup
bool cuda_is_available();
bool cuda_warmup();
std::string cuda_get_device_name();

// Kernel 1: Exact GPU triangle plane + AABB builder (bit-identical to CPU triangle_planes_from_points)
// Returns true on success; if a degenerate/out-of-range triangle is detected, sets *out_bad_idx >= 0.
bool cuda_build_triangle_planes(const ember::TriangleInput* tris, int count,
                                ember::GpuSupportPlane* out_sup,
                                ember::GpuSupportPlane* out_sup_neg,
                                ember::GpuEdgePlane* out_edges,
                                ember::GpuEdgePlane* out_edges_neg,
                                ember::GpuAabb* out_aabbs, int* out_bad_idx,
                                double* out_kernel_ms = nullptr, std::string* err_msg = nullptr);

// Kernel 2: Exact GPU leaf execution batch (consumes GpuLeafBatchView)
// leaf_mode[L]: 0 = general PWN / mixed-mesh, 1 = use_nsi (single-mesh), 2 = use_nnc (single-mesh).
bool cuda_run_leaf_batch(const ember::GpuLeafBatchView& batch, const std::int32_t* frag_leaf_id,
                         const std::int32_t* frag_local_idx, const std::uint8_t* leaf_mode,
                         ember::BoolOp op, CudaLeafBatchOutput* out, CudaStats* stats,
                         std::string* err_msg = nullptr);

// Kernel 2-multi: Exact GPU multi-input general WNV leaf execution batch (dim = 2..8).
// multi_w_ref: leaf_count * 8 int64s (row-major per leaf, first `dim` entries active).
// multi_frag_dw: frag_count * 8 int64s (row-major per fragment, first `dim` entries active).
// op_code: 0 = unite, 1 = intersect, 2 = subtract_all, 3 = xor_parity, 4 = custom_mask (dim <= 6).
bool cuda_run_multi_leaf_batch(const ember::GpuLeafBatchView& batch,
                               const std::int64_t* multi_w_ref,
                               const std::int64_t* multi_frag_dw, int dim, int op_code,
                               std::uint64_t custom_mask, const std::int32_t* frag_leaf_id,
                               const std::int32_t* frag_local_idx, CudaLeafBatchOutput* out,
                               CudaStats* stats, std::string* err_msg = nullptr);

// Differential unit-test hook: evaluates intersect_3 + classify_support/edge on GPU
struct CudaExactTestQuery {
  ember::GpuSupportPlane s1;
  ember::GpuSupportPlane s2;
  ember::GpuSupportPlane s3;
  ember::GpuSupportPlane query_sup;
  ember::GpuEdgePlane query_edge;
  std::int32_t use_edge_for_p3;  // 0 = s3, 1 = query_edge
};

struct CudaExactTestResult {
  std::int32_t intersected;
  std::int32_t cls_sup;
  std::int32_t cls_edge;
};

bool cuda_run_exact_test_queries(const CudaExactTestQuery* queries, int count,
                                 CudaExactTestResult* results, std::string* err_msg = nullptr);

}  // namespace ember_cuda

#endif  // EMBER_CUDA_BACKEND_HPP
