#include "ember_cuda/cuda_backend.hpp"
#include "ember_cuda/cuda_exact.cuh"

#include <cuda_runtime.h>

#include <cstdio>
#include <string>

namespace ember_cuda {

namespace {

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

__global__ void k_build_triangle_planes(const ember::TriangleInput* tris, int count,
                                        ember::GpuSupportPlane* out_sup,
                                        ember::GpuSupportPlane* out_sup_neg,
                                        ember::GpuEdgePlane* out_edges,
                                        ember::GpuEdgePlane* out_edges_neg,
                                        ember::GpuAabb* out_aabbs, int* bad_idx) {
  const int f = blockIdx.x * blockDim.x + threadIdx.x;
  if (f >= count) return;

  ember::GpuSupportPlane sup, sup_neg;
  ember::GpuEdgePlane e[3], en[3];
  ember::GpuAabb box;
  if (!dev_triangle_planes(tris[f].v, &sup, &sup_neg, e, en, &box)) {
    atomicMin(bad_idx, f);
    return;
  }
  out_sup[f] = sup;
  out_sup_neg[f] = sup_neg;
  for (int k = 0; k < 3; ++k) {
    out_edges[3 * f + k] = e[k];
    out_edges_neg[3 * f + k] = en[k];
  }
  if (out_aabbs != nullptr) out_aabbs[f] = box;
}

__global__ void k_exact_test_queries(const CudaExactTestQuery* queries, int count,
                                     CudaExactTestResult* results) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count) return;

  const CudaExactTestQuery& q = queries[i];
  ember::GpuSupportPlane sups[2] = {q.s2, q.s3};
  ember::GpuEdgePlane edges[1] = {q.query_edge};
  DevHomoPoint pt;
  bool ok = false;
  if (q.use_edge_for_p3 != 0) {
    ok = dev_intersect_3(q.s1, 1, 0, 0, 0, sups, edges, &pt);
  } else {
    ok = dev_intersect_3(q.s1, 1, 0, 1, 1, sups, edges, &pt);
  }
  CudaExactTestResult r;
  r.intersected = ok ? 1 : 0;
  r.cls_sup = ok ? dev_classify_support(pt, q.query_sup) : 0;
  r.cls_edge = ok ? dev_classify_edge(pt, q.query_edge) : 0;
  results[i] = r;
}

}  // namespace

bool cuda_is_available() {
  int count = 0;
  if (cudaGetDeviceCount(&count) != cudaSuccess) return false;
  return count > 0;
}

bool cuda_warmup() {
  if (!cuda_is_available()) return false;
  if (cudaSetDevice(0) != cudaSuccess) return false;
  return cudaFree(nullptr) == cudaSuccess;
}

std::string cuda_get_device_name() {
  int count = 0;
  if (cudaGetDeviceCount(&count) != cudaSuccess || count <= 0) return "";
  cudaDeviceProp prop;
  if (cudaGetDeviceProperties(&prop, 0) != cudaSuccess) return "";
  char buf[640];
  std::snprintf(buf, sizeof(buf), "%.255s (sm_%d%d, %.1f GB)", prop.name, prop.major, prop.minor,
                static_cast<double>(prop.totalGlobalMem) / (1024.0 * 1024.0 * 1024.0));
  return std::string(buf);
}

bool cuda_build_triangle_planes(const ember::TriangleInput* tris, int count,
                                ember::GpuSupportPlane* out_sup,
                                ember::GpuSupportPlane* out_sup_neg,
                                ember::GpuEdgePlane* out_edges,
                                ember::GpuEdgePlane* out_edges_neg, ember::GpuAabb* out_aabbs,
                                int* out_bad_idx, double* out_kernel_ms, std::string* err_msg) {
  if (out_bad_idx != nullptr) *out_bad_idx = -1;
  if (out_kernel_ms != nullptr) *out_kernel_ms = 0.0;
  if (count < 0) {
    if (err_msg != nullptr) *err_msg = "invalid negative triangle count";
    return false;
  }
  if (count == 0) return true;
  if (tris == nullptr || out_sup == nullptr || out_sup_neg == nullptr || out_edges == nullptr ||
      out_edges_neg == nullptr) {
    if (err_msg != nullptr) *err_msg = "null buffer in cuda_build_triangle_planes";
    return false;
  }

  const std::size_t n = static_cast<std::size_t>(count);
  DeviceBuf<ember::TriangleInput> d_tris;
  DeviceBuf<ember::GpuSupportPlane> d_sup, d_sup_neg;
  DeviceBuf<ember::GpuEdgePlane> d_edges, d_edges_neg;
  DeviceBuf<ember::GpuAabb> d_aabbs;
  DeviceBuf<int> d_bad;

  if (!check_cuda(d_tris.alloc(n), "cudaMalloc d_tris", err_msg)) return false;
  if (!check_cuda(d_sup.alloc(n), "cudaMalloc d_sup", err_msg)) return false;
  if (!check_cuda(d_sup_neg.alloc(n), "cudaMalloc d_sup_neg", err_msg)) return false;
  if (!check_cuda(d_edges.alloc(n * 3), "cudaMalloc d_edges", err_msg)) return false;
  if (!check_cuda(d_edges_neg.alloc(n * 3), "cudaMalloc d_edges_neg", err_msg)) return false;
  if (out_aabbs != nullptr) {
    if (!check_cuda(d_aabbs.alloc(n), "cudaMalloc d_aabbs", err_msg)) return false;
  }
  if (!check_cuda(d_bad.alloc(1), "cudaMalloc d_bad", err_msg)) return false;

  const int init_bad = count;
  if (!check_cuda(cudaMemcpy(d_tris.ptr, tris, n * sizeof(ember::TriangleInput),
                             cudaMemcpyHostToDevice),
                  "cudaMemcpy H2D tris", err_msg))
    return false;
  if (!check_cuda(cudaMemcpy(d_bad.ptr, &init_bad, sizeof(int), cudaMemcpyHostToDevice),
                  "cudaMemcpy H2D bad_idx", err_msg))
    return false;

  CudaEventGuard ev_start, ev_stop;
  if (ev_start.valid) cudaEventRecord(ev_start.ev);

  const int block = 256;
  const int grid = (count + block - 1) / block;
  k_build_triangle_planes<<<grid, block>>>(d_tris.ptr, count, d_sup.ptr, d_sup_neg.ptr,
                                           d_edges.ptr, d_edges_neg.ptr,
                                           (out_aabbs != nullptr) ? d_aabbs.ptr : nullptr,
                                           d_bad.ptr);
  if (!check_cuda(cudaGetLastError(), "k_build_triangle_planes launch", err_msg)) return false;
  if (ev_stop.valid) cudaEventRecord(ev_stop.ev);
  if (!check_cuda(cudaDeviceSynchronize(), "k_build_triangle_planes sync", err_msg)) return false;

  if (out_kernel_ms != nullptr && ev_start.valid && ev_stop.valid) {
    float ms = 0.0f;
    if (cudaEventElapsedTime(&ms, ev_start.ev, ev_stop.ev) == cudaSuccess) {
      *out_kernel_ms = static_cast<double>(ms);
    }
  }

  int h_bad = count;
  if (!check_cuda(cudaMemcpy(&h_bad, d_bad.ptr, sizeof(int), cudaMemcpyDeviceToHost),
                  "cudaMemcpy D2H bad_idx", err_msg))
    return false;
  if (h_bad < count) {
    if (out_bad_idx != nullptr) *out_bad_idx = h_bad;
    return true;
  }

  if (!check_cuda(cudaMemcpy(out_sup, d_sup.ptr, n * sizeof(ember::GpuSupportPlane),
                             cudaMemcpyDeviceToHost),
                  "cudaMemcpy D2H sup", err_msg))
    return false;
  if (!check_cuda(cudaMemcpy(out_sup_neg, d_sup_neg.ptr, n * sizeof(ember::GpuSupportPlane),
                             cudaMemcpyDeviceToHost),
                  "cudaMemcpy D2H sup_neg", err_msg))
    return false;
  if (!check_cuda(cudaMemcpy(out_edges, d_edges.ptr, n * 3 * sizeof(ember::GpuEdgePlane),
                             cudaMemcpyDeviceToHost),
                  "cudaMemcpy D2H edges", err_msg))
    return false;
  if (!check_cuda(cudaMemcpy(out_edges_neg, d_edges_neg.ptr, n * 3 * sizeof(ember::GpuEdgePlane),
                             cudaMemcpyDeviceToHost),
                  "cudaMemcpy D2H edges_neg", err_msg))
    return false;
  if (out_aabbs != nullptr) {
    if (!check_cuda(cudaMemcpy(out_aabbs, d_aabbs.ptr, n * sizeof(ember::GpuAabb),
                               cudaMemcpyDeviceToHost),
                    "cudaMemcpy D2H aabbs", err_msg))
      return false;
  }
  return true;
}

bool cuda_run_exact_test_queries(const CudaExactTestQuery* queries, int count,
                                 CudaExactTestResult* results, std::string* err_msg) {
  if (count <= 0) return true;
  if (queries == nullptr || results == nullptr) {
    if (err_msg != nullptr) *err_msg = "null pointers in cuda_run_exact_test_queries";
    return false;
  }
  const std::size_t n = static_cast<std::size_t>(count);
  DeviceBuf<CudaExactTestQuery> d_q;
  DeviceBuf<CudaExactTestResult> d_r;
  if (!check_cuda(d_q.alloc(n), "cudaMalloc d_q", err_msg)) return false;
  if (!check_cuda(d_r.alloc(n), "cudaMalloc d_r", err_msg)) return false;
  if (!check_cuda(cudaMemcpy(d_q.ptr, queries, n * sizeof(CudaExactTestQuery),
                             cudaMemcpyHostToDevice),
                  "cudaMemcpy H2D queries", err_msg))
    return false;

  const int block = 256;
  const int grid = (count + block - 1) / block;
  k_exact_test_queries<<<grid, block>>>(d_q.ptr, count, d_r.ptr);
  if (!check_cuda(cudaGetLastError(), "k_exact_test_queries launch", err_msg)) return false;
  if (!check_cuda(cudaDeviceSynchronize(), "k_exact_test_queries sync", err_msg)) return false;

  if (!check_cuda(cudaMemcpy(results, d_r.ptr, n * sizeof(CudaExactTestResult),
                             cudaMemcpyDeviceToHost),
                  "cudaMemcpy D2H results", err_msg))
    return false;
  return true;
}

}  // namespace ember_cuda
