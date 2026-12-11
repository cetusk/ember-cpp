#ifndef EMBER_GPU_BUFFERS_HPP
#define EMBER_GPU_BUFFERS_HPP

// ---- Stage 1/2 橋渡し: GPU/CUDA 互換フラット POD バッファ表現 ----------------------
//
// ★ 算術コアの制約を厳守:
//   - 動的確保・例外・スレッド・GMP・__int128 を一切持たない。
//   - CUDA (__CUDACC__) と標準 C++17 (GCC/Clang/MSVC/Emscripten) の両方で 0 警告コンパイル可能。
//   - 全構造体は自明コピー可能 (trivially copyable) な固定レイアウト POD とし、
//     cudaMemcpy / 共有メモリへそのまま転送できる。

#include <cstdint>
#include <type_traits>

#include "ember/cells.hpp"

#ifndef EMBER_HD
#ifdef __CUDACC__
#define EMBER_HD __host__ __device__
#else
#define EMBER_HD
#endif
#endif

namespace ember {

// SupportPlane のフラット POD 表現（法線 3 成分 <= 55bit、オフセット <= 83bit = 2 肢）
struct GpuSupportPlane {
  std::int64_t a;
  std::int64_t b;
  std::int64_t c;
  std::uint64_t d_lo;
  std::uint64_t d_hi;
};

// EdgePlane のフラット POD 表現（法線 3 成分 <= 27bit、オフセット <= 54bit、軸 0..2）
struct GpuEdgePlane {
  std::int32_t a;
  std::int32_t b;
  std::int32_t c;
  std::int32_t axis;
  std::int64_t d;
};

// FaceAabb のフラット POD 表現（純整数保守 AABB）
struct GpuAabb {
  std::int64_t lo[3];
  std::int64_t hi[3];
  std::int32_t bounded;
  std::int32_t pad;
};

// 葉内面片のメタデータ（ポインタを持たず、共有フラット配列への添字のみ保持）
struct GpuFragMeta {
  std::int32_t support_index;
  std::int32_t bound_begin;
  std::int32_t bound_count;
  std::int32_t mesh_id;      // 0 = A, 1 = B
  std::int64_t orig_id;
  std::int64_t dw[kBoolDim];
};

// 1 葉タスクのフラット POD 表現（参照点定義 3 平面を値で内包）
struct GpuLeafTask {
  GpuAabb box;
  std::int32_t box_face[6];
  std::int32_t ref_def[3];
  std::int32_t pad0;
  GpuSupportPlane ref_planes[3];
  std::int64_t w_ref[kBoolDim];
  std::int32_t frag_begin;
  std::int32_t frag_count;
  std::int32_t depth;
  std::int32_t sibling;
};

static_assert(std::is_trivially_copyable<GpuSupportPlane>::value &&
                  std::is_standard_layout<GpuSupportPlane>::value,
              "GpuSupportPlane must be standard-layout POD");
static_assert(std::is_trivially_copyable<GpuEdgePlane>::value &&
                  std::is_standard_layout<GpuEdgePlane>::value,
              "GpuEdgePlane must be standard-layout POD");
static_assert(std::is_trivially_copyable<GpuAabb>::value &&
                  std::is_standard_layout<GpuAabb>::value,
              "GpuAabb must be standard-layout POD");
static_assert(std::is_trivially_copyable<GpuFragMeta>::value &&
                  std::is_standard_layout<GpuFragMeta>::value,
              "GpuFragMeta must be standard-layout POD");
static_assert(std::is_trivially_copyable<GpuLeafTask>::value &&
                  std::is_standard_layout<GpuLeafTask>::value,
              "GpuLeafTask must be standard-layout POD");
static_assert(NormalComp::limb_count == 1, "GpuSupportPlane requires 1-limb NormalComp");
static_assert(PlaneOffset::limb_count == 2, "GpuSupportPlane requires 2-limb PlaneOffset");
static_assert(EdgeNormalComp::limb_count == 1 && EdgeNormalComp::bound_bits <= 31,
              "GpuEdgePlane requires 32-bit EdgeNormalComp");
static_assert(EdgeOffset::limb_count == 1, "GpuEdgePlane requires 1-limb EdgeOffset");

// ---- ホスト側パック / アンパック（厳密ビット保存）-----------------------------------

inline GpuSupportPlane pack_support_plane(const SupportPlane& s) {
  GpuSupportPlane g;
  g.a = static_cast<std::int64_t>(s.a().raw_limb(0));
  g.b = static_cast<std::int64_t>(s.b().raw_limb(0));
  g.c = static_cast<std::int64_t>(s.c().raw_limb(0));
  g.d_lo = s.d().raw_limb(0);
  g.d_hi = s.d().raw_limb(1);
  return g;
}

inline Fallible<SupportPlane, PlaneEntryError> unpack_support_plane(const GpuSupportPlane& g) {
  const std::uint64_t raw_d[2] = {g.d_lo, g.d_hi};
  PlaneOffset d;
  if (!PlaneOffset::try_from_limbs(raw_d, 2, d))
    return Fallible<SupportPlane, PlaneEntryError>::failure(PlaneEntryError::out_of_range);
  NormalComp na, nb, nc;
  if (!NormalComp::try_from_i64(g.a, na) || !NormalComp::try_from_i64(g.b, nb) ||
      !NormalComp::try_from_i64(g.c, nc))
    return Fallible<SupportPlane, PlaneEntryError>::failure(PlaneEntryError::out_of_range);
  return Entry::make_plane(na, nb, nc, d);
}

inline GpuEdgePlane pack_edge_plane(const EdgePlane& e) {
  GpuEdgePlane g;
  g.a = static_cast<std::int32_t>(static_cast<std::int64_t>(e.a().raw_limb(0)));
  g.b = static_cast<std::int32_t>(static_cast<std::int64_t>(e.b().raw_limb(0)));
  g.c = static_cast<std::int32_t>(static_cast<std::int64_t>(e.c().raw_limb(0)));
  g.axis = static_cast<std::int32_t>(e.axis());
  g.d = static_cast<std::int64_t>(e.d().raw_limb(0));
  return g;
}

inline Fallible<EdgePlane, PlaneEntryError> unpack_edge_plane(const GpuEdgePlane& g) {
  return Entry::make_edge_plane(static_cast<std::int64_t>(g.a), static_cast<std::int64_t>(g.b),
                                static_cast<std::int64_t>(g.c), g.d, static_cast<int>(g.axis));
}

inline GpuAabb pack_aabb(const FaceAabb& a) {
  GpuAabb g;
  for (int i = 0; i < 3; ++i) {
    g.lo[i] = a.lo[i];
    g.hi[i] = a.hi[i];
  }
  g.bounded = a.bounded ? 1 : 0;
  g.pad = 0;
  return g;
}

inline FaceAabb unpack_aabb(const GpuAabb& g) {
  FaceAabb a;
  for (int i = 0; i < 3; ++i) {
    a.lo[i] = g.lo[i];
    a.hi[i] = g.hi[i];
  }
  a.bounded = (g.bounded != 0);
  return a;
}

inline GpuLeafTask pack_leaf_task(const CellLeafJob& job) {
  GpuLeafTask t;
  for (int i = 0; i < 3; ++i) {
    t.box.lo[i] = job.box.lo[i];
    t.box.hi[i] = job.box.hi[i];
  }
  t.box.bounded = 1;
  t.box.pad = 0;
  for (int i = 0; i < 6; ++i) t.box_face[i] = job.box.face[i];
  for (int i = 0; i < 3; ++i) {
    t.ref_def[i] = job.reference.def[i];
    t.ref_planes[i] = pack_support_plane(job.ref_defs[i]);
  }
  t.pad0 = 0;
  for (int i = 0; i < kBoolDim; ++i) t.w_ref[i] = job.w_ref[i];
  t.frag_begin = job.frag_begin;
  t.frag_count = job.frag_count;
  t.depth = job.depth;
  t.sibling = job.sibling;
  return t;
}

// 呼出側所有のフラットバッファビュー（GPU 転送・バッチ実行の共通境界）
struct GpuLeafBatchView {
  GpuSupportPlane* supports;
  int support_count;
  GpuEdgePlane* edges;
  int edge_count;
  GpuFragMeta* frags;
  GpuAabb* frag_aabbs;
  int frag_count;
  std::uint8_t* bound_kind;
  std::int32_t* bound_index;
  std::int32_t* bound_index_neg;
  int bound_count;
  GpuLeafTask* leaves;
  int leaf_count;
};

// 純整数 AABB 離隔判定（ホスト・デバイス共通）
EMBER_HD inline bool gpu_aabb_disjoint(const GpuAabb& a, const GpuAabb& b) {
  if (!a.bounded || !b.bounded) return false;
  return a.hi[0] < b.lo[0] || b.hi[0] < a.lo[0] || a.hi[1] < b.lo[1] || b.hi[1] < a.lo[1] ||
         a.hi[2] < b.lo[2] || b.hi[2] < a.lo[2];
}

// 軸平行分割面 x[axis] == q に対する面片側判定（-1: 負子のみ / +1: 正子のみ / 0: 跨ぎ要厳密分割）
EMBER_HD inline int gpu_aabb_split_side(const GpuAabb& a, int axis, std::int64_t q) {
  if (!a.bounded || axis < 0 || axis > 2) return 0;
  if (a.hi[axis] <= q) return -1;
  if (a.lo[axis] > q) return 1;
  return 0;
}

}  // namespace ember

#endif  // EMBER_GPU_BUFFERS_HPP
