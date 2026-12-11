#include "ember_c_api.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

#include "ember_tool/arena.hpp"
#include "ember_tool/fp_guard.hpp"
#include "ember_tool/multi_run.hpp"
#include "ember_tool/quantize.hpp"
#include "ember_tool/run.hpp"
#include "ember_tool/soup_io.hpp"
#include "ember_tool/status.hpp"

#ifdef EMBER_ENABLE_CUDA
#include "ember_cuda/cuda_backend.hpp"
#endif

struct EmberSession {
  bool use_gpu = false;
  int num_threads = 1;
  std::string gpu_name;
};

namespace {

using Clock = std::chrono::steady_clock;

void zero_result(EmberMeshResult* r) {
  if (r == nullptr) return;
  std::memset(r, 0, sizeof(EmberMeshResult));
}

void set_err(EmberMeshResult* r, int code, const char* msg) {
  if (r == nullptr) return;
  r->exit_code = code;
  if (msg != nullptr) {
    std::snprintf(r->error_msg, sizeof(r->error_msg), "%s", msg);
  }
}

bool raw_mesh_to_raw_tris(const EmberRawMesh& m, std::vector<ember_tool::RawTri>* out,
                          const char** err_out) {
  if (m.num_verts < 0 || m.num_tris < 0) {
    *err_out = "negative vertex or triangle count";
    return false;
  }
  if (m.num_tris > ember::kBoolArithMaxFaces) {
    *err_out = "triangle count exceeds arithmetic limit";
    return false;
  }
  if (m.num_tris > 0 && (m.verts == nullptr || m.tris == nullptr)) {
    *err_out = "null vertex or triangle pointer";
    return false;
  }
  out->clear();
  out->reserve(static_cast<std::size_t>(m.num_tris));
  for (int32_t i = 0; i < m.num_tris; ++i) {
    const std::size_t ti = static_cast<std::size_t>(i) * 3u;
    const int32_t i0 = m.tris[ti + 0u];
    const int32_t i1 = m.tris[ti + 1u];
    const int32_t i2 = m.tris[ti + 2u];
    if (i0 < 0 || i0 >= m.num_verts || i1 < 0 || i1 >= m.num_verts || i2 < 0 || i2 >= m.num_verts) {
      *err_out = "triangle vertex index out of range";
      return false;
    }
    ember_tool::RawTri rt;
    const int32_t idx[3] = {i0, i1, i2};
    for (int v = 0; v < 3; ++v) {
      const std::size_t vi = static_cast<std::size_t>(idx[v]) * 3u;
      for (int c = 0; c < 3; ++c) {
        const double val = m.verts[vi + static_cast<std::size_t>(c)];
        if (!std::isfinite(val)) {
          *err_out = "non-finite vertex coordinate";
          return false;
        }
        rt.v[v][c] = val;
      }
    }
    out->push_back(rt);
  }
  return true;
}

template <typename T>
T* alloc_copy_vec(const std::vector<T>& v) {
  if (v.empty()) return nullptr;
  T* ptr = static_cast<T*>(std::malloc(v.size() * sizeof(T)));
  if (ptr == nullptr) return nullptr;
  std::memcpy(ptr, v.data(), v.size() * sizeof(T));
  return ptr;
}

// Directly extract fan-triangulated float64 mesh + exact face provenance from OutputSoup + PlanePools.
bool extract_mesh_from_soup(const ember::OutputSoup& out, const ember::PlanePools& pools,
                            const ember_tool::Transform& tr, int faces_a, const int32_t* attrs_a,
                            int count_a, const int32_t* attrs_b, int count_b,
                            const ember::OutputFaceMeta* meta_arr, int meta_count,
                            EmberMeshResult* res, const char** err_out) {
  const double sd = static_cast<double>(tr.scale);
  if (!(sd > 0.0)) {
    *err_out = "invalid transform scale";
    return false;
  }
  int max_b = 16;
  for (int i = 0; i < out.poly_count; ++i) {
    if (out.polys[i].bounds_count > max_b) max_b = out.polys[i].bounds_count;
  }
  std::vector<ember::VertexSlot> vwork(static_cast<std::size_t>(max_b), ember::VertexSlot());

  std::vector<double> verts;
  std::vector<int32_t> tris;
  std::vector<int32_t> mesh_ids;
  std::vector<int64_t> orig_ids;
  std::vector<int32_t> attr_ids;
  std::vector<uint8_t> flipped;
  verts.reserve(static_cast<std::size_t>(out.poly_count) * 9u);
  tris.reserve(static_cast<std::size_t>(out.poly_count) * 3u);
  mesh_ids.reserve(static_cast<std::size_t>(out.poly_count));
  orig_ids.reserve(static_cast<std::size_t>(out.poly_count));
  attr_ids.reserve(static_cast<std::size_t>(out.poly_count));
  flipped.reserve(static_cast<std::size_t>(out.poly_count));

  for (int i = 0; i < out.poly_count; ++i) {
    const ember::OutputPolygon& p = out.polys[i];
    ember::PolygonBounds pb;
    pb.kind = &out.bound_kind[p.bounds_begin];
    pb.index = &out.bound_index[p.bounds_begin];
    pb.edges = pools.edges;
    pb.supports = pools.supports;
    pb.count = p.bounds_count;
    auto vr = ember::enumerate_vertices(pools.supports[p.support_index], pb, vwork.data(), max_b);
    if (!vr.ok() || vr.value() < 3) {
      *err_out = "enumerate_vertices failed on output polygon";
      return false;
    }
    const int n = vr.value();
    constexpr std::size_t kI32Max = 0x7fffffffu;
    const std::size_t cur_verts = verts.size() / 3u;
    const std::size_t cur_tris = tris.size() / 3u;
    if (static_cast<std::size_t>(n) > kI32Max - cur_verts ||
        static_cast<std::size_t>(n - 2) > kI32Max - cur_tris) {
      *err_out = "output mesh exceeds 32-bit vertex/triangle index limit";
      return false;
    }
    const int32_t base_v = static_cast<int32_t>(cur_verts);
    for (int k = 0; k < n; ++k) {
      const ember::HomogeneousPoint& h = vwork[static_cast<std::size_t>(k)].point();
      const double x4 = ember_tool::detail::limbs_to_double(h.x4());
      if (x4 == 0.0) {
        *err_out = "zero homogeneous denominator";
        return false;
      }
      const double xs[3] = {ember_tool::detail::limbs_to_double(h.x1()),
                            ember_tool::detail::limbs_to_double(h.x2()),
                            ember_tool::detail::limbs_to_double(h.x3())};
      for (int c = 0; c < 3; ++c) {
        const double coord = (xs[c] / x4) / sd + tr.origin[c];
        if (!std::isfinite(coord)) {
          *err_out = "non-finite output vertex";
          return false;
        }
        verts.push_back(coord);
      }
    }

    int32_t mid = 0;
    int64_t oid = 0;
    int32_t aid = 0;
    uint8_t flp = static_cast<uint8_t>(p.support_index & 1);
    if (meta_arr != nullptr && i < meta_count) {
      mid = meta_arr[i].mesh_id;
      oid = meta_arr[i].orig_face_id;
      aid = meta_arr[i].attr_id;
      flp = meta_arr[i].flipped;
    } else {
      const int gfid = p.support_index / 2;
      if (gfid < faces_a) {
        mid = 0;
        oid = gfid;
        if (attrs_a != nullptr && gfid >= 0 && gfid < count_a) aid = attrs_a[gfid];
      } else {
        mid = 1;
        oid = gfid - faces_a;
        if (attrs_b != nullptr && oid >= 0 && oid < count_b) aid = attrs_b[oid];
      }
    }

    for (int k = 1; k + 1 < n; ++k) {
      tris.push_back(base_v);
      tris.push_back(base_v + k);
      tris.push_back(base_v + k + 1);
      mesh_ids.push_back(mid);
      orig_ids.push_back(oid);
      attr_ids.push_back(aid);
      flipped.push_back(flp);
    }
  }

  const int32_t nverts = static_cast<int32_t>(verts.size() / 3u);
  const int32_t ntris = static_cast<int32_t>(tris.size() / 3u);
  res->verts = alloc_copy_vec(verts);
  res->tris = alloc_copy_vec(tris);
  res->tri_mesh_ids = alloc_copy_vec(mesh_ids);
  res->tri_orig_ids = alloc_copy_vec(orig_ids);
  res->tri_attr_ids = alloc_copy_vec(attr_ids);
  res->tri_flipped = alloc_copy_vec(flipped);
  if ((nverts > 0 && res->verts == nullptr) ||
      (ntris > 0 && (res->tris == nullptr || res->tri_mesh_ids == nullptr ||
                     res->tri_orig_ids == nullptr || res->tri_attr_ids == nullptr ||
                     res->tri_flipped == nullptr))) {
    ember_mesh_result_free(res);
    *err_out = "out of memory allocating result buffers";
    return false;
  }
  res->num_verts = nverts;
  res->num_tris = ntris;
  return true;
}

bool map_binary_op(int op, ember::BoolOp* out) {
  if (op == EMBER_OP_UNITE) { *out = ember::BoolOp::unite; return true; }
  if (op == EMBER_OP_INTERSECT) { *out = ember::BoolOp::intersect; return true; }
  if (op == EMBER_OP_SUBTRACT) { *out = ember::BoolOp::subtract; return true; }
  return false;
}

bool map_multi_op(int op, ember::MultiBoolOp* out) {
  if (op == EMBER_OP_UNITE) { *out = ember::MultiBoolOp::unite; return true; }
  if (op == EMBER_OP_INTERSECT) { *out = ember::MultiBoolOp::intersect; return true; }
  if (op == EMBER_OP_SUBTRACT) { *out = ember::MultiBoolOp::subtract_all; return true; }
  if (op == EMBER_OP_XOR) { *out = ember::MultiBoolOp::xor_parity; return true; }
  if (op == EMBER_OP_CUSTOM_MASK) { *out = ember::MultiBoolOp::custom_mask; return true; }
  return false;
}

}  // namespace

extern "C" {

EMBER_API EmberSession* ember_session_create(int use_gpu, int num_threads) {
  try {
    EmberSession* s = new EmberSession();
    s->num_threads = (num_threads < 1)
                         ? 1
                         : ((num_threads > ember_tool::kMaxCliThreads) ? ember_tool::kMaxCliThreads
                                                                       : num_threads);
#ifdef EMBER_ENABLE_CUDA
    if (use_gpu != 0 && ember_cuda::cuda_is_available()) {
      if (ember_cuda::cuda_warmup()) {
        s->use_gpu = true;
        s->gpu_name = ember_cuda::cuda_get_device_name();
      }
    }
#else
    (void)use_gpu;
#endif
    return s;
  } catch (...) {
    return nullptr;
  }
}

EMBER_API void ember_session_destroy(EmberSession* session) {
  delete session;
}

EMBER_API int ember_session_has_gpu(const EmberSession* session) {
  if (session == nullptr) return 0;
  return session->use_gpu ? 1 : 0;
}

EMBER_API const char* ember_session_gpu_name(const EmberSession* session) {
  if (session == nullptr) return "";
  return session->gpu_name.c_str();
}

EMBER_API void ember_mesh_result_free(EmberMeshResult* result) {
  if (result == nullptr) return;
  std::free(result->verts);
  std::free(result->tris);
  std::free(result->tri_mesh_ids);
  std::free(result->tri_orig_ids);
  std::free(result->tri_attr_ids);
  std::free(result->tri_flipped);
  std::free(result->exact_esoup);
  zero_result(result);
}

EMBER_API int ember_session_boolean_mesh(
    EmberSession* session, int op, const EmberRawMesh* mesh_a, const EmberRawMesh* mesh_b,
    const int32_t* attrs_a, const int32_t* attrs_b, int assume_nsi, int assume_nnc,
    int leaf_threshold, int max_depth, int want_exact_esoup, EmberMeshResult* out) {
  if (out == nullptr) return static_cast<int>(ember_tool::Exit::bad_args);
  zero_result(out);
  const auto t0 = Clock::now();
  try {
    if (session == nullptr || mesh_a == nullptr || mesh_b == nullptr) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_args), "null session or mesh argument");
      return out->exit_code;
    }
    if (ember_tool::check_fp_environment() != ember_tool::FpEnvError::ok) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_quantize), "invalid FP environment");
      return out->exit_code;
    }
    if (op == EMBER_OP_XOR) {
      EmberRawMesh arr[2] = {*mesh_a, *mesh_b};
      const int32_t* attrs[2] = {attrs_a, attrs_b};
      return ember_session_multi_boolean(session, EMBER_OP_XOR, 0ULL, 2, arr, attrs,
                                           leaf_threshold, max_depth, want_exact_esoup, out);
    }
    ember::BoolOp bop = ember::BoolOp::unite;
    if (!map_binary_op(op, &bop)) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_args), "unsupported op");
      return out->exit_code;
    }
    if (assume_nnc != 0 && assume_nsi == 0) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_args), "assume_nnc requires assume_nsi");
      return out->exit_code;
    }

    const int lt = (leaf_threshold > 0) ? leaf_threshold : ember_tool::kDefaultCliLeafThreshold;
    const int md = (max_depth > 0) ? max_depth : ember_tool::kDefaultCliMaxDepth;

    const auto tq0 = Clock::now();
    std::vector<ember_tool::RawTri> ra, rb;
    const char* perr = nullptr;
    if (!raw_mesh_to_raw_tris(*mesh_a, &ra, &perr) || !raw_mesh_to_raw_tris(*mesh_b, &rb, &perr)) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_input), perr);
      return out->exit_code;
    }
    ember_tool::Transform tr;
    if (ember_tool::derive_transform(ra, rb, &tr) != ember_tool::QuantizeError::ok) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_quantize), "derive_transform failed");
      return out->exit_code;
    }
    std::vector<ember::TriangleInput> qa, qb;
    int bad = -1;
    if (ember_tool::quantize_mesh(tr, ra, &qa, &bad) != ember_tool::QuantizeError::ok ||
        ember_tool::quantize_mesh(tr, rb, &qb, &bad) != ember_tool::QuantizeError::ok) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_quantize), "quantize_mesh failed");
      return out->exit_code;
    }
    const auto tq1 = Clock::now();

    if (qa.size() > static_cast<std::size_t>(ember::kBoolArithMaxFaces) ||
        qb.size() > static_cast<std::size_t>(ember::kBoolArithMaxFaces) - qa.size()) {
      set_err(out, static_cast<int>(ember_tool::Exit::too_many_faces),
              "face count exceeds arithmetic limit");
      return out->exit_code;
    }
    const int total_faces = static_cast<int>(qa.size() + qb.size());
    ember_tool::Options opts;
    opts.leaf_threshold = lt;
    opts.max_depth = md;
    ember_tool::ArenaLimits lim;
    if (!ember_tool::make_cli_arena_limits(total_faces, opts, &lim)) {
      set_err(out, static_cast<int>(ember_tool::Exit::alloc), "arena limits out of range");
      return out->exit_code;
    }
    ember_tool::BooleanArena arena;
    ember_tool::ArenaError ae = ember_tool::ArenaError::bad_limits;
    if (!ember_tool::BooleanArena::create(lim, &arena, &ae)) {
      set_err(out, static_cast<int>(ember_tool::Exit::alloc), "arena creation failed");
      return out->exit_code;
    }

    ember::InputAssumptions assump;
    assump.nsi_a = (assume_nsi != 0);
    assump.nsi_b = (assume_nsi != 0);
    assump.nnc_a = (assume_nnc != 0);
    assump.nnc_b = (assume_nnc != 0);

    ember::MeshInput A = {qa.empty() ? nullptr : qa.data(), static_cast<int>(qa.size())};
    ember::MeshInput B = {qb.empty() ? nullptr : qb.data(), static_cast<int>(qb.size())};
    ember::PlanePools pools;
    ember::BooleanWork work;
    ember::OutputSoup soup_out;
    ember_tool::Failure fail;
    ember_tool::RunOutput ro;
    ember_tool::failure_reset(&fail);

    const auto tc0 = Clock::now();
    ember_tool::Exit ex = ember_tool::Exit::ok;
    if (arena.cells()) {
      ex = ember_tool::detail_run::compute_cells_one_pass(
          A, B, bop, /*dry_run=*/false, ember_tool::budget_fixed_v1(), session->num_threads,
          assump, &arena, &pools, &work, &soup_out, &fail, &ro, session->use_gpu);
    } else {
      ember::BooleanDiagnostics diag;
      ember::BooleanFailure bf;
      arena.bind(&pools, &work, &soup_out);
      auto c = ember::boolean_count(A, B, bop, ember_tool::budget_fixed_v1(), &pools, &work, &diag,
                                    &bf, assump);
      if (!c.ok()) {
        ex = ember_tool::exit_of_result(c);
      } else {
        ro.counts = c.value();
        if (!arena.reserve_output(ro.counts, &ae)) {
          ex = ember_tool::Exit::alloc;
        } else {
          arena.bind(&pools, &work, &soup_out);
          soup_out.poly_capacity = ro.counts.poly_count;
          soup_out.bound_capacity = ro.counts.bound_count;
          auto r = ember::boolean_publish(A, B, bop, ember_tool::budget_fixed_v1(), ro.counts,
                                          &pools, &work, &soup_out, &diag, &bf, assump);
          if (!r.ok()) ex = ember_tool::exit_of_result(r);
        }
      }
    }
    const auto tc1 = Clock::now();
    if (ex != ember_tool::Exit::ok) {
      set_err(out, static_cast<int>(ex), ember_tool::name_of(ex));
      return out->exit_code;
    }

    const auto te0 = Clock::now();
    if (!extract_mesh_from_soup(soup_out, pools, tr, A.count, attrs_a, A.count, attrs_b, B.count,
                                nullptr, 0, out, &perr)) {
      set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), perr);
      return out->exit_code;
    }
    if (want_exact_esoup != 0) {
      std::string bin;
      if (!ember_tool::build_exact_binary(soup_out, pools, tr, A.count, B.count, &bin)) {
        ember_mesh_result_free(out);
        set_err(out, static_cast<int>(ember_tool::Exit::internal_contract),
                "build_exact_binary failed");
        return out->exit_code;
      }
      if (!bin.empty()) {
        out->exact_esoup = static_cast<uint8_t*>(std::malloc(bin.size()));
        if (out->exact_esoup == nullptr) {
          ember_mesh_result_free(out);
          set_err(out, static_cast<int>(ember_tool::Exit::alloc), "out of memory for exact_esoup");
          return out->exit_code;
        }
        std::memcpy(out->exact_esoup, bin.data(), bin.size());
        out->exact_esoup_size = bin.size();
      }
    }
    const auto te1 = Clock::now();

    out->stats.quantize_ms = std::chrono::duration<double, std::milli>(tq1 - tq0).count();
    out->stats.compute_ms = std::chrono::duration<double, std::milli>(tc1 - tc0).count();
    out->stats.extract_ms = std::chrono::duration<double, std::milli>(te1 - te0).count();
    out->stats.total_ms = std::chrono::duration<double, std::milli>(te1 - t0).count();
    out->stats.used_gpu = ro.used_gpu ? 1 : 0;
    out->stats.gpu_leaves = ro.gpu.gpu_leaves;
    out->stats.gpu_fallback_leaves = ro.gpu.fallback_leaves;
    out->stats.gpu_pack_ms = ro.gpu.pack_ms;
    out->stats.gpu_h2d_ms = ro.gpu.h2d_ms;
    out->stats.gpu_kernel_ms = ro.gpu.kernel_ms;
    out->stats.gpu_d2h_ms = ro.gpu.d2h_ms;
    out->stats.gpu_unpack_ms = ro.gpu.unpack_ms;
    out->stats.gpu_fallback_ms = ro.gpu.fallback_ms;
    out->stats.exact_poly_count = ro.counts.poly_count;
    out->stats.exact_bound_count = ro.counts.bound_count;
    out->exit_code = 0;
    return 0;
  } catch (const std::bad_alloc&) {
    ember_mesh_result_free(out);
    set_err(out, static_cast<int>(ember_tool::Exit::alloc), "bad_alloc");
    return out->exit_code;
  } catch (const std::exception& e) {
    ember_mesh_result_free(out);
    set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), e.what());
    return out->exit_code;
  } catch (...) {
    ember_mesh_result_free(out);
    set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), "unknown exception");
    return out->exit_code;
  }
}

EMBER_API int ember_session_boolean_esoup(
    EmberSession* session, int op, const uint8_t* soup_a, size_t soup_a_len,
    const EmberRawMesh* mesh_b, int assume_nsi, int assume_nnc, int leaf_threshold, int max_depth,
    int want_exact_esoup, EmberMeshResult* out) {
  if (out == nullptr) return static_cast<int>(ember_tool::Exit::bad_args);
  zero_result(out);
  const auto t0 = Clock::now();
  try {
    if (session == nullptr || soup_a == nullptr || soup_a_len == 0 || mesh_b == nullptr) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_args), "null argument");
      return out->exit_code;
    }
    if (ember_tool::check_fp_environment() != ember_tool::FpEnvError::ok) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_quantize), "invalid FP environment");
      return out->exit_code;
    }
    ember::BoolOp bop = ember::BoolOp::unite;
    if (!map_binary_op(op, &bop)) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_args), "unsupported op");
      return out->exit_code;
    }
    if (assume_nnc != 0 && assume_nsi == 0) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_args), "assume_nnc requires assume_nsi");
      return out->exit_code;
    }

    const auto tq0 = Clock::now();
    std::string sa_bytes(reinterpret_cast<const char*>(soup_a), soup_a_len);
    ember_tool::LoadedExactSoup sa, sb;
    std::string serr;
    const bool is_bin = (sa_bytes.size() >= 8 &&
                         std::memcmp(sa_bytes.data(), ember_tool::kExactBinaryMagic, 8) == 0);
    const bool loaded = is_bin ? ember_tool::read_exact_soup_binary(sa_bytes, -1, &sa, &serr)
                               : ember_tool::read_exact_soup_text(sa_bytes, -1, &sa, &serr);
    if (!loaded) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_input), serr.c_str());
      return out->exit_code;
    }

    std::vector<ember_tool::RawTri> rb;
    const char* perr = nullptr;
    if (!raw_mesh_to_raw_tris(*mesh_b, &rb, &perr)) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_input), perr);
      return out->exit_code;
    }
    std::vector<ember::TriangleInput> qb;
    int bad = -1;
    if (ember_tool::quantize_mesh(sa.transform, rb, &qb, &bad) != ember_tool::QuantizeError::ok) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_quantize), "quantize_mesh B failed");
      return out->exit_code;
    }
    if (!ember_tool::triangle_mesh_to_exact_soup(qb, sa.transform, &sb, &serr)) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_input), serr.c_str());
      return out->exit_code;
    }
    const auto tq1 = Clock::now();

    const int lt = (leaf_threshold > 0) ? leaf_threshold : ember_tool::kDefaultCliLeafThreshold;
    const int md = (max_depth > 0) ? max_depth : ember_tool::kDefaultCliMaxDepth;
    ember::InputAssumptions assump;
    assump.nsi_a = (assume_nsi != 0);
    assump.nsi_b = (assume_nsi != 0);
    assump.nnc_a = (assume_nnc != 0);
    assump.nnc_b = (assume_nnc != 0);

    ember_tool::Failure fail;
    ember_tool::RunOutput ro;
    const auto tc0 = Clock::now();
    const ember_tool::Exit ex = ember_tool::compute_exact_soups(
        sa, sb, bop, /*dry_run=*/false, ember_tool::budget_fixed_v1(), lt, md,
        session->num_threads, &fail, &ro, /*want_obj=*/false, assump, session->use_gpu,
        /*binary_out=*/true, /*triangulate=*/false, /*want_stl=*/false);
    const auto tc1 = Clock::now();
    if (ex != ember_tool::Exit::ok) {
      set_err(out, static_cast<int>(ex), ember_tool::name_of(ex));
      return out->exit_code;
    }

    const auto te0 = Clock::now();
    ember_tool::LoadedExactSoup res_soup;
    if (!ember_tool::read_exact_soup_binary(ro.exact_text, -1, &res_soup, &serr)) {
      set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), serr.c_str());
      return out->exit_code;
    }
    std::vector<ember::OutputPolygon> opolys(res_soup.polys.size());
    for (std::size_t i = 0; i < res_soup.polys.size(); ++i) {
      opolys[i].support_index = res_soup.polys[i].support_index;
      opolys[i].bounds_begin = res_soup.polys[i].bounds_begin;
      opolys[i].bounds_count = res_soup.polys[i].bounds_count;
    }
    ember::PlanePools rpools;
    rpools.supports = res_soup.supports.empty() ? nullptr : res_soup.supports.data();
    rpools.support_count = static_cast<int>(res_soup.supports.size());
    rpools.support_capacity = rpools.support_count;
    rpools.edges = res_soup.edges.empty() ? nullptr : res_soup.edges.data();
    rpools.edge_count = static_cast<int>(res_soup.edges.size());
    rpools.edge_capacity = rpools.edge_count;
    ember::OutputSoup rsoup;
    rsoup.polys = opolys.empty() ? nullptr : opolys.data();
    rsoup.poly_count = static_cast<int>(opolys.size());
    rsoup.poly_capacity = rsoup.poly_count;
    rsoup.bound_kind = res_soup.bound_kind.empty() ? nullptr : res_soup.bound_kind.data();
    rsoup.bound_index = res_soup.bound_index.empty() ? nullptr : res_soup.bound_index.data();
    rsoup.bound_count = static_cast<int>(res_soup.bound_kind.size());
    rsoup.bound_capacity = rsoup.bound_count;

    if (!extract_mesh_from_soup(rsoup, rpools, res_soup.transform,
                                static_cast<int>(sa.polys.size()), nullptr, 0, nullptr, 0, nullptr,
                                0, out, &perr)) {
      set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), perr);
      return out->exit_code;
    }
    if (want_exact_esoup != 0 && !ro.exact_text.empty()) {
      out->exact_esoup = static_cast<uint8_t*>(std::malloc(ro.exact_text.size()));
      if (out->exact_esoup == nullptr) {
        ember_mesh_result_free(out);
        set_err(out, static_cast<int>(ember_tool::Exit::alloc), "out of memory for exact_esoup");
        return out->exit_code;
      }
      std::memcpy(out->exact_esoup, ro.exact_text.data(), ro.exact_text.size());
      out->exact_esoup_size = ro.exact_text.size();
    }
    const auto te1 = Clock::now();

    out->stats.quantize_ms = std::chrono::duration<double, std::milli>(tq1 - tq0).count();
    out->stats.compute_ms = std::chrono::duration<double, std::milli>(tc1 - tc0).count();
    out->stats.extract_ms = std::chrono::duration<double, std::milli>(te1 - te0).count();
    out->stats.total_ms = std::chrono::duration<double, std::milli>(te1 - t0).count();
    out->stats.used_gpu = ro.used_gpu ? 1 : 0;
    out->stats.gpu_leaves = ro.gpu.gpu_leaves;
    out->stats.gpu_fallback_leaves = ro.gpu.fallback_leaves;
    out->stats.gpu_pack_ms = ro.gpu.pack_ms;
    out->stats.gpu_h2d_ms = ro.gpu.h2d_ms;
    out->stats.gpu_kernel_ms = ro.gpu.kernel_ms;
    out->stats.gpu_d2h_ms = ro.gpu.d2h_ms;
    out->stats.gpu_unpack_ms = ro.gpu.unpack_ms;
    out->stats.gpu_fallback_ms = ro.gpu.fallback_ms;
    out->stats.exact_poly_count = ro.counts.poly_count;
    out->stats.exact_bound_count = ro.counts.bound_count;
    out->exit_code = 0;
    return 0;
  } catch (const std::bad_alloc&) {
    ember_mesh_result_free(out);
    set_err(out, static_cast<int>(ember_tool::Exit::alloc), "bad_alloc");
    return out->exit_code;
  } catch (const std::exception& e) {
    ember_mesh_result_free(out);
    set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), e.what());
    return out->exit_code;
  } catch (...) {
    ember_mesh_result_free(out);
    set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), "unknown exception");
    return out->exit_code;
  }
}

EMBER_API int ember_session_multi_boolean(
    EmberSession* session, int op, uint64_t custom_mask, int num_meshes,
    const EmberRawMesh* meshes, const int32_t* const* face_attrs, int leaf_threshold,
    int max_depth, int want_exact_esoup, EmberMeshResult* out) {
  if (out == nullptr) return static_cast<int>(ember_tool::Exit::bad_args);
  zero_result(out);
  const auto t0 = Clock::now();
  try {
    if (session == nullptr || meshes == nullptr || num_meshes < 2 ||
        num_meshes > ember::kMaxMultiDim) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_args),
              "invalid session, meshes, or num_meshes (must be 2..8)");
      return out->exit_code;
    }
    if (ember_tool::check_fp_environment() != ember_tool::FpEnvError::ok) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_quantize), "invalid FP environment");
      return out->exit_code;
    }
    ember::MultiBoolOp mop = ember::MultiBoolOp::unite;
    if (!map_multi_op(op, &mop) || !ember::multi_op_valid(mop, num_meshes)) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_args), "unsupported multi op");
      return out->exit_code;
    }

    const auto tq0 = Clock::now();
    std::vector<std::vector<ember_tool::RawTri>> rmeshes(static_cast<std::size_t>(num_meshes));
    const char* perr = nullptr;
    for (int m = 0; m < num_meshes; ++m) {
      if (!raw_mesh_to_raw_tris(meshes[m], &rmeshes[static_cast<std::size_t>(m)], &perr)) {
        set_err(out, static_cast<int>(ember_tool::Exit::bad_input), perr);
        return out->exit_code;
      }
    }
    ember_tool::Transform tr;
    if (ember_tool::derive_transform_multi(rmeshes, &tr) != ember_tool::QuantizeError::ok) {
      set_err(out, static_cast<int>(ember_tool::Exit::bad_quantize), "derive_transform_multi failed");
      return out->exit_code;
    }
    std::vector<std::vector<ember::TriangleInput>> qmeshes(static_cast<std::size_t>(num_meshes));
    std::vector<std::vector<std::int32_t>> attr_vecs;
    const std::vector<std::vector<std::int32_t>>* attr_ptr = nullptr;
    if (face_attrs != nullptr) {
      attr_vecs.resize(static_cast<std::size_t>(num_meshes));
      attr_ptr = &attr_vecs;
    }
    for (int m = 0; m < num_meshes; ++m) {
      int bad = -1;
      if (ember_tool::quantize_mesh(tr, rmeshes[static_cast<std::size_t>(m)],
                                    &qmeshes[static_cast<std::size_t>(m)], &bad) !=
          ember_tool::QuantizeError::ok) {
        set_err(out, static_cast<int>(ember_tool::Exit::bad_quantize), "quantize_mesh failed");
        return out->exit_code;
      }
      if (face_attrs != nullptr && face_attrs[m] != nullptr && meshes[m].num_tris > 0) {
        attr_vecs[static_cast<std::size_t>(m)].assign(
            face_attrs[m], face_attrs[m] + meshes[m].num_tris);
      }
    }
    const auto tq1 = Clock::now();

    const int lt = (leaf_threshold > 0) ? leaf_threshold : ember_tool::kDefaultCliLeafThreshold;
    const int md = (max_depth > 0) ? max_depth : ember_tool::kDefaultCliMaxDepth;
    ember_tool::Failure fail;
    ember_tool::MultiRunOutput mro;
    const auto tc0 = Clock::now();
    const ember_tool::Exit ex = ember_tool::compute_multi(
        qmeshes, attr_ptr, mop, custom_mask, /*dry_run=*/false, tr, ember_tool::budget_fixed_v1(),
        lt, md, session->num_threads, &fail, &mro, /*want_obj=*/false,
        /*binary_out=*/(want_exact_esoup != 0), /*triangulate=*/false, /*want_stl=*/false,
        /*keep_in_memory=*/true, /*want_exact=*/(want_exact_esoup != 0));
    const auto tc1 = Clock::now();
    if (ex != ember_tool::Exit::ok) {
      set_err(out, static_cast<int>(ex), ember_tool::name_of(ex));
      return out->exit_code;
    }

    const auto te0 = Clock::now();
    ember::PlanePools rpools;
    rpools.supports = mro.supports_out.empty() ? nullptr : mro.supports_out.data();
    rpools.support_count = static_cast<int>(mro.supports_out.size());
    rpools.support_capacity = rpools.support_count;
    rpools.edges = mro.edges_out.empty() ? nullptr : mro.edges_out.data();
    rpools.edge_count = static_cast<int>(mro.edges_out.size());
    rpools.edge_capacity = rpools.edge_count;
    ember::OutputSoup rsoup;
    rsoup.polys = mro.polys_out.empty() ? nullptr : mro.polys_out.data();
    rsoup.poly_count = static_cast<int>(mro.polys_out.size());
    rsoup.poly_capacity = rsoup.poly_count;
    rsoup.bound_kind = mro.bound_kind_out.empty() ? nullptr : mro.bound_kind_out.data();
    rsoup.bound_index = mro.bound_index_out.empty() ? nullptr : mro.bound_index_out.data();
    rsoup.bound_count = static_cast<int>(mro.bound_kind_out.size());
    rsoup.bound_capacity = rsoup.bound_count;

    if (!extract_mesh_from_soup(rsoup, rpools, tr, meshes[0].num_tris, nullptr, 0, nullptr, 0,
                                mro.face_meta.empty() ? nullptr : mro.face_meta.data(),
                                static_cast<int>(mro.face_meta.size()), out, &perr)) {
      set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), perr);
      return out->exit_code;
    }
    if (want_exact_esoup != 0 && !mro.exact_text.empty()) {
      out->exact_esoup = static_cast<uint8_t*>(std::malloc(mro.exact_text.size()));
      if (out->exact_esoup == nullptr) {
        ember_mesh_result_free(out);
        set_err(out, static_cast<int>(ember_tool::Exit::alloc), "out of memory for exact_esoup");
        return out->exit_code;
      }
      std::memcpy(out->exact_esoup, mro.exact_text.data(), mro.exact_text.size());
      out->exact_esoup_size = mro.exact_text.size();
    }
    const auto te1 = Clock::now();

    out->stats.quantize_ms = std::chrono::duration<double, std::milli>(tq1 - tq0).count();
    out->stats.compute_ms = std::chrono::duration<double, std::milli>(tc1 - tc0).count();
    out->stats.extract_ms = std::chrono::duration<double, std::milli>(te1 - te0).count();
    out->stats.total_ms = std::chrono::duration<double, std::milli>(te1 - t0).count();
    out->stats.used_gpu = 0;
    out->stats.exact_poly_count = mro.counts.poly_count;
    out->stats.exact_bound_count = mro.counts.bound_count;
    out->exit_code = 0;
    return 0;
  } catch (const std::bad_alloc&) {
    ember_mesh_result_free(out);
    set_err(out, static_cast<int>(ember_tool::Exit::alloc), "bad_alloc");
    return out->exit_code;
  } catch (const std::exception& e) {
    ember_mesh_result_free(out);
    set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), e.what());
    return out->exit_code;
  } catch (...) {
    ember_mesh_result_free(out);
    set_err(out, static_cast<int>(ember_tool::Exit::internal_contract), "unknown exception");
    return out->exit_code;
  }
}

}  // extern "C"
