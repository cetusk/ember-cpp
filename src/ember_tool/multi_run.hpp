#ifndef EMBER_TOOL_MULTI_RUN_HPP
#define EMBER_TOOL_MULTI_RUN_HPP

// ---- Multi-Input General WNV (dim = 2..8) Host Driver ------------------------------
//
// Builds a single shared quantization transform across 2..8 meshes, runs the zero-alloc
// core cell tree (multi_whole_build_leaves) and parallel adaptive leaf workers
// (multi_execute_leaf_job), and returns exact OutputSoup + exact OutputFaceMeta[]
// (orig_face_id, mesh_id, attr_id, flipped) + optional OBJ / Binary STL exports.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "ember/multi_boolean.hpp"
#include "ember_tool/arena.hpp"
#include "ember_tool/fp_guard.hpp"
#include "ember_tool/quantize.hpp"
#include "ember_tool/run.hpp"
#include "ember_tool/soup_io.hpp"
#include "ember_tool/status.hpp"

#ifdef EMBER_ENABLE_CUDA
#include "ember_cuda/cuda_backend.hpp"
#endif

namespace ember_tool {

struct MultiRunOutput {
  ember::BooleanCounts counts = {0, 0};
  std::string exact_text;
  std::string obj_text;
  std::string stl_bytes;
  std::vector<ember::OutputFaceMeta> face_meta;
  ember::CellDiagnostics cells = {};
  bool used_gpu = false;
  GpuTelemetry gpu;
  Stage2Telemetry stage2;
  bool is_binary_exact = false;
  // Also preserve exact pools + output soup in-memory when requested by C/Python API
  std::vector<SupportPlane> supports_out;
  std::vector<EdgePlane> edges_out;
  std::vector<ember::OutputPolygon> polys_out;
  std::vector<BoundKind> bound_kind_out;
  std::vector<int> bound_index_out;
};

// Derive a single exact quantization transform across N raw triangle meshes.
inline QuantizeError derive_transform_multi(const std::vector<std::vector<RawTri>>& meshes,
                                            Transform* out) {
  if (out == nullptr) return QuantizeError::bad_explicit;
  std::vector<RawTri> all;
  std::size_t total = 0;
  for (const auto& m : meshes) total += m.size();
  all.reserve(total);
  for (const auto& m : meshes) all.insert(all.end(), m.begin(), m.end());
  const std::vector<RawTri> empty_b;
  return derive_transform(all, empty_b, out);
}

namespace detail_multi {

struct MultiLeafResult {
  bool ok = false;
  bool alloc_failed = false;
  ember::BooleanError bool_err = ember::BooleanError::invalid_input;
  ember::BooleanFailure bool_fail = {};
  int poly_count = 0;
  int bound_count = 0;
  std::vector<ember::OutputPolygon> polys;
  std::vector<ember::OutputFaceMeta> meta;
  std::vector<BoundKind> bound_kind;
  std::vector<int> bound_index;
};

struct MultiWorkerScratch {
  std::vector<SupportPlane> sup;
  std::vector<BspNode> nodes;
  std::vector<BoundKind> bk;
  std::vector<int> bi;
  std::vector<VertexSlot> wv;
  std::vector<signed char> wsgn;
  std::vector<BoundKind> lk;
  std::vector<int> li;
  std::vector<VertexSlot> pts;
  std::vector<VertexSlot> verts;
  std::vector<PathSegment> segs;
  std::vector<std::int64_t> wbuf;
  std::vector<int> leaf_begin;
  std::vector<SoupFace> local_faces;
  std::vector<ember::OutputPolygon> out_polys;
  std::vector<ember::OutputFaceMeta> out_meta;
  std::vector<BoundKind> out_bk;
  std::vector<int> out_bi;

  int max_nodes = 1;
  int max_bounds = 1;
  int max_out_polys = 1;
  int max_out_bounds = 1;

  void init(const ember::PlanePools& shared_pools, const ember::CellTreePlan& plan,
            const DerivedSizes& sz, int mlf, int dim, bool dry_run, const SupportPlane& sproto) {
    const int kIntMax = std::numeric_limits<int>::max();
    const long long sup_cap_ll = static_cast<long long>(plan.support_count) + kAuxReserve;
    if (sup_cap_ll > kIntMax) throw std::length_error("multi support capacity overflow");
    sup.reserve(static_cast<std::size_t>(sup_cap_ll));
    sup.assign(shared_pools.supports, shared_pools.supports + plan.support_count);
    sup.resize(static_cast<std::size_t>(sup_cap_ll), sproto);

    max_nodes = sz.nodes;
    max_bounds = sz.arena_bounds;
    max_out_polys = (sz.poly_ub > static_cast<long long>(kIntMax - 1))
                        ? (kIntMax - 1)
                        : static_cast<int>(sz.poly_ub);
    max_out_bounds = (sz.bound_ub > static_cast<long long>(kIntMax - 1))
                         ? (kIntMax - 1)
                         : static_cast<int>(sz.bound_ub);
    if (max_out_polys < 1) max_out_polys = 1;
    if (max_out_bounds < 1) max_out_bounds = 1;

    nodes.assign(
        static_cast<std::size_t>(detail_run::clamp_init_cap(max_nodes, kInitialWorkerBspNodes)),
        BspNode());
    const int init_b = detail_run::clamp_init_cap(max_bounds, kInitialWorkerBspBounds);
    bk.assign(static_cast<std::size_t>(init_b), BoundKind::support);
    bi.assign(static_cast<std::size_t>(init_b), 0);

    wv.assign(static_cast<std::size_t>(sz.leaf_bounds), VertexSlot());
    wsgn.assign(static_cast<std::size_t>(sz.leaf_bounds), 0);
    lk.assign(static_cast<std::size_t>(sz.leaf_bounds), BoundKind::support);
    li.assign(static_cast<std::size_t>(sz.leaf_bounds), 0);
    pts.assign(static_cast<std::size_t>(kPointsMin), VertexSlot());
    verts.assign(static_cast<std::size_t>(sz.leaf_bounds), VertexSlot());
    segs.assign(static_cast<std::size_t>(kSegsMin), PathSegment());
    wbuf.assign(static_cast<std::size_t>(3 * dim), 0);
    leaf_begin.assign(static_cast<std::size_t>(mlf) + 1, 0);
    local_faces.assign(static_cast<std::size_t>(mlf), SoupFace());

    if (!dry_run) {
      const int init_op = detail_run::clamp_init_cap(max_out_polys, kInitialWorkerOutPolys);
      const int init_ob = detail_run::clamp_init_cap(max_out_bounds, kInitialWorkerOutBounds);
      out_polys.assign(static_cast<std::size_t>(init_op), ember::OutputPolygon());
      out_meta.assign(static_cast<std::size_t>(init_op), ember::OutputFaceMeta{0, 0, 0, 0, {0, 0, 0}});
      out_bk.assign(static_cast<std::size_t>(init_ob), BoundKind::support);
      out_bi.assign(static_cast<std::size_t>(init_ob), -1);
    }
  }

  void bind_work(const ember::PlanePools& shared_pools, const ember::CellTreePlan& plan,
                 const DerivedSizes& sz, int mlf, ember::PlanePools* lpools,
                 ember::BooleanWork* lwork) {
    lpools->supports = sup.data();
    lpools->support_capacity = static_cast<int>(sup.size());
    lpools->support_count = plan.support_count;
    lpools->edges = shared_pools.edges;
    lpools->edge_capacity = shared_pools.edge_capacity;
    lpools->edge_count = plan.edge_count;

    lwork->arena.nodes = nodes.data();
    lwork->arena.node_capacity = static_cast<int>(nodes.size());
    lwork->arena.node_count = 0;
    lwork->arena.bound_kind = bk.data();
    lwork->arena.bound_index = bi.data();
    lwork->arena.bound_capacity = static_cast<int>(bk.size());
    lwork->arena.bound_count = 0;
    lwork->arena.work_vertices = wv.data();
    lwork->arena.work_signs = wsgn.data();
    lwork->arena.work_capacity = static_cast<int>(wv.size());
    lwork->arena.max_depth = sz.m;
    for (int i = 0; i < 5; ++i) lwork->arena.branch_counts[i] = 0;

    lwork->ws.store.planes = sup.data();
    lwork->ws.store.prefix_count = plan.support_count;
    lwork->ws.store.used = plan.support_count;
    lwork->ws.store.capacity = static_cast<int>(sup.size());
    lwork->ws.points = pts.data();
    lwork->ws.point_capacity = static_cast<int>(pts.size());
    lwork->ws.vertices = verts.data();
    lwork->ws.vertex_capacity = static_cast<int>(verts.size());
    lwork->ws.segs = segs.data();
    lwork->ws.seg_capacity = static_cast<int>(segs.size());
    lwork->ws.w = wbuf.data();
    lwork->ws.w_capacity = static_cast<int>(wbuf.size());

    lwork->face_kind = nullptr;
    lwork->face_index = nullptr;
    lwork->face_edge_ref = nullptr;
    lwork->face_bound_begin = nullptr;
    lwork->bound_capacity = 0;
    lwork->face_bounds = nullptr;
    lwork->soup_faces = local_faces.data();
    lwork->face_dw = nullptr;
    lwork->face_capacity = mlf;
    lwork->leaf_kind = lk.data();
    lwork->leaf_index = li.data();
    lwork->leaf_capacity = static_cast<int>(lk.size());
  }
};

inline void run_multi_leaf_adaptive(const ember::MultiCellLeafJob& job,
                                    const ember::CellTreePlan& plan, int dim,
                                    const ember::InputFaceTable& table, ember::MultiBoolOp op,
                                    std::uint64_t custom_mask, bool dry_run,
                                    const CandidateBudget& budget,
                                    const ember::CellWork& shared_cw,
                                    const ember::PlanePools& shared_pools, const DerivedSizes& sz,
                                    int mlf, MultiWorkerScratch* sc, MultiLeafResult* out_res) {
  out_res->ok = false;
  out_res->alloc_failed = false;
  ember::boolean_failure_reset(&out_res->bool_fail);
  out_res->poly_count = 0;
  out_res->bound_count = 0;
  out_res->polys.clear();
  out_res->meta.clear();
  out_res->bound_kind.clear();
  out_res->bound_index.clear();

  const ember::BooleanPass pass = dry_run ? ember::BooleanPass::count : ember::BooleanPass::fill;
  ember::PlanePools lpools;
  ember::BooleanWork lwork;
  ember::OutputSoup lout;
  ember::BooleanFailure bf;

  while (true) {
    sc->bind_work(shared_pools, plan, sz, mlf, &lpools, &lwork);
    ember::OutputFaceMeta* meta_ptr = nullptr;
    if (dry_run) {
      lout = {nullptr, 0, 0, nullptr, nullptr, 0, 0};
    } else {
      lout.polys = sc->out_polys.data();
      lout.poly_capacity = static_cast<int>(sc->out_polys.size());
      lout.poly_count = 0;
      lout.bound_kind = sc->out_bk.data();
      lout.bound_index = sc->out_bi.data();
      lout.bound_capacity = static_cast<int>(sc->out_bk.size());
      lout.bound_count = 0;
      meta_ptr = sc->out_meta.data();
    }
    ember::boolean_failure_reset(&bf);
    Fallible<int, ember::BooleanError> r = ember::multi_execute_leaf_job(
        job, plan, dim, table, op, custom_mask, pass, budget, shared_cw, &lpools, &lwork,
        sc->local_faces.data(), static_cast<int>(sc->local_faces.size()), sc->leaf_begin.data(),
        static_cast<int>(sc->leaf_begin.size()), &lout, meta_ptr, nullptr, &bf);
    if (r.ok()) {
      out_res->ok = true;
      out_res->poly_count = lout.poly_count;
      out_res->bound_count = lout.bound_count;
      if (!dry_run && lout.poly_count > 0) {
        out_res->polys.assign(lout.polys, lout.polys + lout.poly_count);
        out_res->meta.assign(meta_ptr, meta_ptr + lout.poly_count);
      }
      if (!dry_run && lout.bound_count > 0) {
        out_res->bound_kind.assign(lout.bound_kind, lout.bound_kind + lout.bound_count);
        out_res->bound_index.assign(lout.bound_index, lout.bound_index + lout.bound_count);
      }
      return;
    }
    const ember::BooleanError berr = detail_run::boolean_error_of(r);
    if (berr == ember::BooleanError::arrangement_failed && bf.has_bsp &&
        bf.bsp == BspError::node_capacity) {
      const int cur = static_cast<int>(sc->nodes.size());
      const int next = detail_run::grow_cap_2x(cur, sc->max_nodes);
      if (next > cur) {
        sc->nodes.assign(static_cast<std::size_t>(next), BspNode());
        continue;
      }
    }
    if (berr == ember::BooleanError::arrangement_failed && bf.has_bsp &&
        bf.bsp == BspError::bound_capacity) {
      const int cur = static_cast<int>(sc->bk.size());
      const int next = detail_run::grow_cap_2x(cur, sc->max_bounds);
      if (next > cur) {
        sc->bk.assign(static_cast<std::size_t>(next), BoundKind::support);
        sc->bi.assign(static_cast<std::size_t>(next), 0);
        continue;
      }
    }
    if (!dry_run && berr == ember::BooleanError::insufficient_capacity && bf.has_stage &&
        bf.stage == ember::BooleanStage::output) {
      if (lout.poly_count >= lout.poly_capacity) {
        const int cur_p = static_cast<int>(sc->out_polys.size());
        const int next_p = detail_run::grow_cap_2x(cur_p, sc->max_out_polys);
        if (next_p > cur_p) {
          sc->out_polys.assign(static_cast<std::size_t>(next_p), ember::OutputPolygon());
          sc->out_meta.assign(static_cast<std::size_t>(next_p),
                              ember::OutputFaceMeta{0, 0, 0, 0, {0, 0, 0}});
          continue;
        }
      } else {
        const int cur_b = static_cast<int>(sc->out_bk.size());
        const int next_b = detail_run::grow_cap_2x(cur_b, sc->max_out_bounds);
        if (next_b > cur_b) {
          sc->out_bk.assign(static_cast<std::size_t>(next_b), BoundKind::support);
          sc->out_bi.assign(static_cast<std::size_t>(next_b), -1);
          continue;
        }
      }
    }
    out_res->bool_err = berr;
    out_res->bool_fail = bf;
    return;
  }
}

}  // namespace detail_multi

// Execute a multi-input exact Boolean across `2..8` quantized meshes with full face-attribute
// propagation (`orig_face_id`, `mesh_id`, `attr_id`, `flipped`).
inline Exit compute_multi(const std::vector<std::vector<ember::TriangleInput>>& qmeshes,
                          const std::vector<std::vector<std::int32_t>>* face_attrs,
                          ember::MultiBoolOp op, std::uint64_t custom_mask, bool dry_run,
                          const Transform& tr, const CandidateBudget& budget, int leaf_threshold,
                          int max_depth, int num_threads, Failure* fail, MultiRunOutput* ro,
                          bool want_obj, bool binary_out = false, bool triangulate = false,
                          bool want_stl = false, bool keep_in_memory = false,
                          bool want_exact = true, bool use_gpu = false) {
  failure_reset(fail);
  const int dim = static_cast<int>(qmeshes.size());
  if (ro == nullptr || !ember::multi_op_valid(op, dim) || num_threads < 1 ||
      num_threads > kMaxCliThreads || leaf_threshold < 1 || max_depth < 1 ||
      max_depth > ember::kCellMaxDepth) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  ro->counts = {0, 0};
  ro->exact_text.clear();
  ro->obj_text.clear();
  ro->stl_bytes.clear();
  ro->face_meta.clear();
  ro->supports_out.clear();
  ro->edges_out.clear();
  ro->polys_out.clear();
  ro->bound_kind_out.clear();
  ro->bound_index_out.clear();
  ember::cell_diag_reset(&ro->cells);
  ro->used_gpu = false;
  ro->gpu = GpuTelemetry{};
  ro->stage2 = Stage2Telemetry{};
  ro->is_binary_exact = binary_out;

  std::size_t total_sz = 0;
  ember::MeshInput minputs[ember::kMaxMultiDim];
  for (int m = 0; m < dim; ++m) {
    if (qmeshes[static_cast<std::size_t>(m)].size() >
        static_cast<std::size_t>(ember::kBoolArithMaxFaces) - total_sz) {
      if (fail != nullptr) fail->code = Exit::too_many_faces;
      return Exit::too_many_faces;
    }
    total_sz += qmeshes[static_cast<std::size_t>(m)].size();
    minputs[m].tris = qmeshes[static_cast<std::size_t>(m)].empty()
                          ? nullptr
                          : qmeshes[static_cast<std::size_t>(m)].data();
    minputs[m].count = static_cast<int>(qmeshes[static_cast<std::size_t>(m)].size());
  }
  const int total = static_cast<int>(total_sz);
  const int count_m0 = minputs[0].count;
  const int count_rest = total - count_m0;

  if (total == 0) {
    if (dry_run || (!want_exact && !want_obj && !want_stl)) return Exit::ok;
    ember::PlanePools empty_pools = {nullptr, 0, 0, nullptr, 0, 0};
    ember::OutputSoup empty_out = {nullptr, 0, 0, nullptr, nullptr, 0, 0};
    RunOutput tmp_ro;
    const Exit fe = detail_run::finalize_outputs(empty_out, empty_pools, tr, 0, 0, 16, binary_out,
                                                 want_obj, triangulate, want_stl, fail, &tmp_ro);
    if (fe != Exit::ok) return fe;
    ro->exact_text = std::move(tmp_ro.exact_text);
    ro->obj_text = std::move(tmp_ro.obj_text);
    ro->stl_bytes = std::move(tmp_ro.stl_bytes);
    return Exit::ok;
  }

  try {
  // Build flat attribute array if provided
  std::vector<std::int32_t> flat_attr;
  if (face_attrs != nullptr && static_cast<int>(face_attrs->size()) == dim) {
    flat_attr.reserve(total_sz);
    for (int m = 0; m < dim; ++m) {
      const auto& fa_m = (*face_attrs)[static_cast<std::size_t>(m)];
      const std::size_t cnt_m = qmeshes[static_cast<std::size_t>(m)].size();
      for (std::size_t i = 0; i < cnt_m; ++i) {
        flat_attr.push_back((i < fa_m.size()) ? fa_m[i] : 0);
      }
    }
  }

  const long long kIntMaxLL = static_cast<long long>(std::numeric_limits<int>::max());
  ArenaLimits lim;
  lim.max_faces = total;
  lim.max_bounds_per_face = 3;
  lim.max_depth = max_depth;
  const long long F = total;
  const long long mlf_target = static_cast<long long>(leaf_threshold) + kDefaultCliLeafHeadroom;
  const long long mlf = (F < mlf_target) ? F : mlf_target;
  const long long cells_raw = 8LL * F + 1;
  const long long max_cells =
      (cells_raw < 4095LL) ? 4095LL : ((cells_raw > 262143LL) ? 262143LL : cells_raw);
  const long long frag_raw = 32LL * F;
  const long long max_frags = (frag_raw < 65536LL) ? 65536LL : frag_raw;
  const long long bound_raw = 256LL * F;
  const long long max_bounds = (bound_raw < 524288LL) ? 524288LL : bound_raw;
  if (mlf < 1 || mlf > kIntMaxLL || max_cells > kIntMaxLL || max_frags > kIntMaxLL ||
      max_bounds > kIntMaxLL) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
  lim.max_cells = static_cast<int>(max_cells);
  lim.leaf_threshold = leaf_threshold;
  lim.max_leaf_fragments = static_cast<int>(mlf);
  lim.max_fragments_total = max_frags;
  lim.max_bounds_total = max_bounds;
  lim.defer_leaf_bsp = true;

  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  if (!BooleanArena::create(lim, &arena, &ae)) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }

  ember::PlanePools pools;
  ember::BooleanWork work;
  ember::OutputSoup out;
  ember::CellWork cw;
  arena.bind(&pools, &work, &out);
  arena.bind_cells(&cw);

  // Override face_dw & ws.w with dim-sized buffers (BooleanArena defaults to kBoolDim == 2)
  std::vector<std::int64_t> multi_fdw(static_cast<std::size_t>(total) * static_cast<std::size_t>(dim),
                                      0);
  std::vector<std::int64_t> multi_wbuf(static_cast<std::size_t>(3 * dim), 0);
  work.face_dw = multi_fdw.data();
  work.ws.w = multi_wbuf.data();
  work.ws.w_capacity = static_cast<int>(multi_wbuf.size());

  auto sp = detail::proto_support();
  if (!sp.ok()) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
  const SupportPlane sproto = sp.value();
  const ember::CellLimits& clim = arena.cell_limits();
  const long long max_leaves_ll = (static_cast<long long>(clim.max_cells) + 1) / 2;

  std::vector<ember::MultiCellFrame> mframes(static_cast<std::size_t>(clim.max_depth) + 2);
  std::vector<std::int32_t> face_mesh_id(total_sz, 0);
  std::vector<std::int64_t> face_orig_id(total_sz, 0);
  std::vector<ember::MultiCellLeafJob> leaves(static_cast<std::size_t>(max_leaves_ll),
                                              ember::MultiCellLeafJob(sproto));
  ember::CellTreePlan plan;
  ember::CellDiagnostics cd;
  ember::CellFailure cf;

  Fallible<int, ember::CellError> built = ember::multi_whole_build_leaves(
      minputs, dim, op, custom_mask, clim, budget, &pools, &work, &cw, mframes.data(),
      static_cast<int>(mframes.size()), face_mesh_id.data(), face_orig_id.data(), leaves.data(),
      static_cast<int>(leaves.size()), &plan, &cd, &cf);
  if (!built.ok()) {
    adopt_cell(fail, cell_error_of(built), cf);
    const Exit e = exit_of_cell(built, cf);
    if (fail != nullptr) fail->code = e;
    return e;
  }
  {
    int max_lf = 0;
    for (int L = 0; L < plan.leaf_count; ++L) {
      if (leaves[static_cast<std::size_t>(L)].frag_count > max_lf) {
        max_lf = leaves[static_cast<std::size_t>(L)].frag_count;
      }
    }
    ro->stage2 = Stage2Telemetry{};
    ro->stage2.max_leaf_frags = max_lf;
    ro->stage2.support_planes_used = plan.support_count;
    ro->stage2.support_planes_cap = pools.support_capacity;
    ro->stage2.edge_planes_used = plan.edge_count;
    ro->stage2.edge_planes_cap = pools.edge_capacity;
    ro->stage2.frag_used = plan.frag_used;
    ro->stage2.frag_cap = cw.frag_capacity;
    ro->stage2.bound_used = plan.bound_used;
    ro->stage2.bound_cap = cw.bound_capacity;
    ro->stage2.leaf_threshold_used = clim.leaf_threshold;
  }

  ember::InputFaceTable table;
  table.mesh_id = face_mesh_id.data();
  table.orig_face_id = face_orig_id.data();
  table.attr_id = flat_attr.empty() ? nullptr : flat_attr.data();
  table.total_faces = total;

  const int leaf_count = plan.leaf_count;
  std::vector<detail_multi::MultiLeafResult> results(static_cast<std::size_t>(leaf_count));
  std::vector<int> cpu_jobs;
  bool gpu_dispatched = false;

#ifdef EMBER_ENABLE_CUDA
  if (use_gpu && leaf_count > 0 && ember_cuda::cuda_is_available()) {
    const auto t_pack0 = std::chrono::steady_clock::now();
    std::vector<ember::GpuSupportPlane> g_sups(static_cast<std::size_t>(pools.support_count));
    for (int i = 0; i < pools.support_count; ++i)
      g_sups[static_cast<std::size_t>(i)] = ember::pack_support_plane(pools.supports[i]);
    std::vector<ember::GpuEdgePlane> g_edgs(static_cast<std::size_t>(pools.edge_count));
    for (int i = 0; i < pools.edge_count; ++i)
      g_edgs[static_cast<std::size_t>(i)] = ember::pack_edge_plane(pools.edges[i]);

    long long total_gfrags = 0;
    long long total_gbnds = 0;
    for (int L = 0; L < leaf_count; ++L) {
      const auto& jb = leaves[static_cast<std::size_t>(L)];
      total_gfrags += jb.frag_count;
      for (int fi = 0; fi < jb.frag_count; ++fi) {
        total_gbnds += cw.frag[jb.frag_begin + fi].bounds.count;
      }
    }
    const long long kIntMaxLL2 = static_cast<long long>(std::numeric_limits<int>::max());
    if (total_gfrags <= kIntMaxLL2 && total_gbnds <= kIntMaxLL2) {
      std::vector<ember::GpuLeafTask> g_leaves(static_cast<std::size_t>(leaf_count));
      std::vector<std::int64_t> multi_w_ref(static_cast<std::size_t>(leaf_count) * 8u, 0);
      std::vector<ember::GpuFragMeta> g_frags;
      std::vector<ember::GpuAabb> g_aabbs;
      std::vector<std::int64_t> multi_frag_dw;
      std::vector<std::int32_t> g_fleaf;
      std::vector<std::int32_t> g_flocal;
      std::vector<std::uint8_t> g_bk;
      std::vector<std::int32_t> g_bi;
      g_frags.reserve(static_cast<std::size_t>(total_gfrags));
      g_aabbs.reserve(static_cast<std::size_t>(total_gfrags));
      multi_frag_dw.reserve(static_cast<std::size_t>(total_gfrags) * 8u);
      g_fleaf.reserve(static_cast<std::size_t>(total_gfrags));
      g_flocal.reserve(static_cast<std::size_t>(total_gfrags));
      g_bk.reserve(static_cast<std::size_t>(total_gbnds));
      g_bi.reserve(static_cast<std::size_t>(total_gbnds));

      for (int L = 0; L < leaf_count; ++L) {
        const auto& jb = leaves[static_cast<std::size_t>(L)];
        ember::GpuLeafTask gt;
        for (int c = 0; c < 3; ++c) {
          gt.box.lo[c] = jb.box.lo[c];
          gt.box.hi[c] = jb.box.hi[c];
        }
        gt.box.bounded = 1;
        gt.box.pad = 0;
        for (int f = 0; f < 6; ++f) gt.box_face[f] = jb.box.face[f];
        for (int d = 0; d < 3; ++d) {
          gt.ref_def[d] = jb.reference.def[d];
          gt.ref_planes[d] = ember::pack_support_plane(jb.ref_defs[d]);
        }
        gt.pad0 = 0;
        gt.w_ref[0] = jb.w_ref[0];
        gt.w_ref[1] = jb.w_ref[1];
        gt.frag_begin = static_cast<std::int32_t>(g_frags.size());
        gt.frag_count = jb.frag_count;
        gt.depth = jb.depth;
        gt.sibling = jb.sibling;
        g_leaves[static_cast<std::size_t>(L)] = gt;
        for (int k = 0; k < dim; ++k)
          multi_w_ref[static_cast<std::size_t>(L) * 8u + static_cast<std::size_t>(k)] = jb.w_ref[k];

        for (int fi = 0; fi < jb.frag_count; ++fi) {
          const int gidx = jb.frag_begin + fi;
          const ember::SoupFace& cf_frag = cw.frag[gidx];
          const std::int64_t gid = cf_frag.id;
          ember::GpuFragMeta gm;
          gm.support_index = cf_frag.support_index;
          gm.bound_begin = static_cast<std::int32_t>(g_bk.size());
          gm.bound_count = cf_frag.bounds.count;
          gm.mesh_id = (gid >= 0 && gid < total) ? face_mesh_id[static_cast<std::size_t>(gid)] : 0;
          gm.orig_id = gid;
          gm.dw[0] = (gid >= 0 && gid < total) ? multi_fdw[static_cast<std::size_t>(gid) * static_cast<std::size_t>(dim)] : 0;
          gm.dw[1] = (gid >= 0 && gid < total && dim > 1) ? multi_fdw[static_cast<std::size_t>(gid) * static_cast<std::size_t>(dim) + 1u] : 0;
          g_frags.push_back(gm);
          g_aabbs.push_back(ember::pack_aabb(
              cw.frag_aabb != nullptr ? cw.frag_aabb[gidx] : ember::aabb_unbounded()));
          for (int k = 0; k < 8; ++k) {
            multi_frag_dw.push_back((k < dim && gid >= 0 && gid < total)
                                        ? multi_fdw[static_cast<std::size_t>(gid) *
                                                        static_cast<std::size_t>(dim) +
                                                    static_cast<std::size_t>(k)]
                                        : 0);
          }
          g_fleaf.push_back(L);
          g_flocal.push_back(fi);
          for (int bi = 0; bi < cf_frag.bounds.count; ++bi) {
            g_bk.push_back(static_cast<std::uint8_t>(cf_frag.bounds.kind[bi]));
            g_bi.push_back(cf_frag.bounds.index[bi]);
          }
        }
      }

      ember::GpuLeafBatchView bview;
      bview.supports = g_sups.empty() ? nullptr : g_sups.data();
      bview.support_count = static_cast<int>(g_sups.size());
      bview.edges = g_edgs.empty() ? nullptr : g_edgs.data();
      bview.edge_count = static_cast<int>(g_edgs.size());
      bview.frags = g_frags.empty() ? nullptr : g_frags.data();
      bview.frag_aabbs = g_aabbs.empty() ? nullptr : g_aabbs.data();
      bview.frag_count = static_cast<int>(g_frags.size());
      bview.bound_kind = g_bk.empty() ? nullptr : g_bk.data();
      bview.bound_index = g_bi.empty() ? nullptr : g_bi.data();
      bview.bound_index_neg = nullptr;
      bview.bound_count = static_cast<int>(g_bk.size());
      bview.leaves = g_leaves.data();
      bview.leaf_count = leaf_count;
      const auto t_pack1 = std::chrono::steady_clock::now();

      ember_cuda::CudaLeafBatchOutput cout;
      ember_cuda::CudaStats cstats;
      std::string cerr_msg;
      if (ember_cuda::cuda_run_multi_leaf_batch(
              bview, multi_w_ref.data(), multi_frag_dw.data(), dim, static_cast<int>(op),
              custom_mask, g_fleaf.data(), g_flocal.data(), &cout, &cstats, &cerr_msg)) {
        const auto t_unp0 = std::chrono::steady_clock::now();
        std::vector<std::vector<std::size_t>> leaf_poly_idx(static_cast<std::size_t>(leaf_count));
        const bool bound_sizes_match = (cout.bound_kind.size() == cout.bound_index.size());
        if (!bound_sizes_match) {
          for (int L = 0; L < leaf_count; ++L) cout.leaf_fallback[static_cast<std::size_t>(L)] = 1;
        }
        const std::size_t btotal = bound_sizes_match ? cout.bound_kind.size() : 0;
        for (std::size_t pi = 0; pi < cout.polys.size(); ++pi) {
          const auto& gp = cout.polys[pi];
          if (gp.leaf_id < 0 || gp.leaf_id >= leaf_count) continue;
          const std::size_t L = static_cast<std::size_t>(gp.leaf_id);
          if (cout.leaf_fallback[L] != 0) continue;
          const auto& jb = leaves[L];
          bool poly_valid =
              (gp.frag_local >= 0 && gp.frag_local < jb.frag_count && gp.bounds_count >= 3 &&
               gp.bounds_begin >= 0 && gp.flipped <= 1 &&
               static_cast<std::size_t>(gp.bounds_begin) <= btotal &&
               static_cast<std::size_t>(gp.bounds_count) <=
                   btotal - static_cast<std::size_t>(gp.bounds_begin) &&
               gp.support_index >= 0 && gp.support_index < pools.support_count);
          if (poly_valid) {
            for (int j = 0; j < gp.bounds_count; ++j) {
              const std::size_t bp = static_cast<std::size_t>(gp.bounds_begin + j);
              const std::uint8_t bk = cout.bound_kind[bp];
              const std::int32_t bi = cout.bound_index[bp];
              if (bk > 1) {
                poly_valid = false;
                break;
              }
              const int b_lim = (bk == 0) ? plan.edge_count : plan.support_count;
              if (bi < 0 || bi >= b_lim) {
                poly_valid = false;
                break;
              }
            }
          }
          if (!poly_valid) {
            cout.leaf_fallback[L] = 1;
            continue;
          }
          leaf_poly_idx[L].push_back(pi);
        }

        int gpu_ok_leaves = 0;
        for (int L = 0; L < leaf_count; ++L) {
          const std::size_t Lu = static_cast<std::size_t>(L);
          if (cout.leaf_fallback[Lu] != 0) {
            cpu_jobs.push_back(L);
            continue;
          }
          auto& idxs = leaf_poly_idx[Lu];
          std::sort(idxs.begin(), idxs.end(), [&](std::size_t a, std::size_t b) {
            const auto& pa = cout.polys[a];
            const auto& pb = cout.polys[b];
            if (pa.frag_local != pb.frag_local) return pa.frag_local < pb.frag_local;
            return pa.sub_idx < pb.sub_idx;
          });
          auto& lr = results[Lu];
          lr.ok = true;
          long long bsum_ll = 0;
          for (std::size_t pi : idxs) bsum_ll += cout.polys[pi].bounds_count;
          if (idxs.size() > static_cast<std::size_t>(kIntMaxLL) || bsum_ll > kIntMaxLL) {
            lr.ok = false;
            cpu_jobs.push_back(L);
            continue;
          }
          const int bsum = static_cast<int>(bsum_ll);
          lr.poly_count = static_cast<int>(idxs.size());
          lr.bound_count = bsum;
          if (!dry_run) {
            lr.polys.reserve(idxs.size());
            lr.meta.reserve(idxs.size());
            lr.bound_kind.reserve(static_cast<std::size_t>(bsum));
            lr.bound_index.reserve(static_cast<std::size_t>(bsum));
            const auto& jb = leaves[Lu];
            for (std::size_t pi : idxs) {
              const auto& gp = cout.polys[pi];
              ember::OutputPolygon op_poly;
              op_poly.support_index = gp.support_index;
              op_poly.bounds_begin = static_cast<int>(lr.bound_kind.size());
              op_poly.bounds_count = gp.bounds_count;
              lr.polys.push_back(op_poly);
              for (int j = 0; j < gp.bounds_count; ++j) {
                const std::size_t bi = static_cast<std::size_t>(gp.bounds_begin + j);
                lr.bound_kind.push_back(static_cast<BoundKind>(cout.bound_kind[bi]));
                lr.bound_index.push_back(cout.bound_index[bi]);
              }
              const std::int64_t gid = cw.frag[jb.frag_begin + gp.frag_local].id;
              ember::OutputFaceMeta fm;
              fm.mesh_id = (gid >= 0 && gid < total) ? table.mesh_id[gid] : 0;
              fm.orig_face_id = (gid >= 0 && gid < total) ? table.orig_face_id[gid] : gid;
              fm.attr_id =
                  (table.attr_id != nullptr && gid >= 0 && gid < total) ? table.attr_id[gid] : 0;
              fm.flipped = gp.flipped;
              fm.pad[0] = fm.pad[1] = fm.pad[2] = 0u;
              lr.meta.push_back(fm);
            }
          }
          ++gpu_ok_leaves;
        }
        const auto t_unp1 = std::chrono::steady_clock::now();
        gpu_dispatched = true;
        ro->used_gpu = true;
        ro->gpu.device_name = cstats.device_name;
        ro->gpu.total_leaves = leaf_count;
        ro->gpu.gpu_leaves = gpu_ok_leaves;
        ro->gpu.fallback_leaves = static_cast<int>(cpu_jobs.size());
        ro->gpu.total_frags = static_cast<int>(g_frags.size());
        ro->gpu.pack_ms = std::chrono::duration<double, std::milli>(t_pack1 - t_pack0).count();
        ro->gpu.h2d_ms = cstats.h2d_ms;
        ro->gpu.kernel_ms = cstats.kernel_ms;
        ro->gpu.d2h_ms = cstats.d2h_ms;
        ro->gpu.unpack_ms = std::chrono::duration<double, std::milli>(t_unp1 - t_unp0).count();
      }
    }
  }
#else
  (void)use_gpu;
#endif

  if (!gpu_dispatched) {
    cpu_jobs.resize(static_cast<std::size_t>(leaf_count));
    for (int L = 0; L < leaf_count; ++L) cpu_jobs[static_cast<std::size_t>(L)] = L;
  }

  const int cpu_job_count = static_cast<int>(cpu_jobs.size());
  if (cpu_job_count > 0) {
    const auto t_fb0 = std::chrono::steady_clock::now();
    const int workers = (num_threads < cpu_job_count) ? num_threads : cpu_job_count;
    const DerivedSizes& sz = arena.sizes();
    std::atomic<int> next_job(0);
    std::atomic<int> first_failed(leaf_count);
    std::atomic<bool> init_alloc_failed(false);
    std::atomic<bool> init_fp_failed(false);

    auto worker_fn = [&]() {
      try {
        if (check_fp_environment() != FpEnvError::ok) {
          init_fp_failed.store(true, std::memory_order_release);
          detail_run::record_min_failed(&first_failed, 0);
          return;
        }
        detail_multi::MultiWorkerScratch scratch;
        scratch.init(pools, plan, sz, clim.max_leaf_fragments, dim, dry_run, sproto);
        while (true) {
          const int jpos = next_job.fetch_add(1, std::memory_order_relaxed);
          if (jpos >= cpu_job_count) break;
          const int idx = cpu_jobs[static_cast<std::size_t>(jpos)];
          if (idx >= first_failed.load(std::memory_order_acquire)) break;
          try {
            detail_multi::run_multi_leaf_adaptive(
                leaves[static_cast<std::size_t>(idx)], plan, dim, table, op, custom_mask, dry_run,
                budget, cw, pools, sz, clim.max_leaf_fragments, &scratch,
                &results[static_cast<std::size_t>(idx)]);
          } catch (const std::length_error&) {
            results[static_cast<std::size_t>(idx)].alloc_failed = true;
            results[static_cast<std::size_t>(idx)].ok = false;
          } catch (const std::bad_alloc&) {
            results[static_cast<std::size_t>(idx)].alloc_failed = true;
            results[static_cast<std::size_t>(idx)].ok = false;
          }
          if (!results[static_cast<std::size_t>(idx)].ok) {
            detail_run::record_min_failed(&first_failed, idx);
            break;
          }
        }
      } catch (const std::length_error&) {
        init_alloc_failed.store(true, std::memory_order_release);
        detail_run::record_min_failed(&first_failed, 0);
      } catch (const std::bad_alloc&) {
        init_alloc_failed.store(true, std::memory_order_release);
        detail_run::record_min_failed(&first_failed, 0);
      }
    };

    if (workers <= 1) {
      worker_fn();
    } else {
      std::vector<std::thread> pool_threads;
      bool spawn_failed = false;
      {
        detail_run::ThreadJoiner joiner{pool_threads};
        try {
          pool_threads.reserve(static_cast<std::size_t>(workers));
          for (int w = 0; w < workers; ++w) pool_threads.emplace_back(worker_fn);
        } catch (...) {
          spawn_failed = true;
          detail_run::record_min_failed(&first_failed, 0);
        }
      }
      if (spawn_failed) {
        if (fail != nullptr) fail->code = Exit::alloc;
        return Exit::alloc;
      }
    }
    if (init_fp_failed.load(std::memory_order_acquire)) {
      if (fail != nullptr) fail->code = Exit::bad_quantize;
      return Exit::bad_quantize;
    }
    if (init_alloc_failed.load(std::memory_order_acquire)) {
      if (fail != nullptr) fail->code = Exit::alloc;
      return Exit::alloc;
    }
    const int failed_idx = first_failed.load(std::memory_order_acquire);
    if (failed_idx < leaf_count) {
      const auto& lr = results[static_cast<std::size_t>(failed_idx)];
      if (lr.alloc_failed) {
        if (fail != nullptr) fail->code = Exit::alloc;
        return Exit::alloc;
      }
      ember::CellFailure lcf;
      ember::cell_failure_reset(&lcf);
      lcf.has_cell = true;
      lcf.depth = leaves[static_cast<std::size_t>(failed_idx)].depth;
      lcf.fragments = leaves[static_cast<std::size_t>(failed_idx)].frag_count;
      lcf.has_bool = true;
      lcf.boolean_error = lr.bool_err;
      lcf.boolean_failure = lr.bool_fail;
      adopt_cell(fail, ember::CellError::leaf_failed, lcf);
      const Exit e = exit_of_cell_error(ember::CellError::leaf_failed, lcf);
      if (fail != nullptr) fail->code = e;
      return e;
    }
    if (gpu_dispatched) {
      const auto t_fb1 = std::chrono::steady_clock::now();
      ro->gpu.fallback_ms = std::chrono::duration<double, std::milli>(t_fb1 - t_fb0).count();
    }
  }

  ro->cells = cd;
  long long total_polys = 0;
  long long total_bounds = 0;
  for (int i = 0; i < leaf_count; ++i) {
    total_polys += results[static_cast<std::size_t>(i)].poly_count;
    total_bounds += results[static_cast<std::size_t>(i)].bound_count;
    if (total_polys > kIntMaxLL - 1 || total_bounds > kIntMaxLL - 1) {
      if (fail != nullptr) fail->code = Exit::alloc;
      return Exit::alloc;
    }
  }
  ro->counts.poly_count = static_cast<int>(total_polys);
  ro->counts.bound_count = static_cast<int>(total_bounds);
  if (dry_run) return Exit::ok;

  if (!arena.reserve_output(ro->counts, &ae)) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
  arena.bind(nullptr, nullptr, &out);
  out.poly_capacity = ro->counts.poly_count;
  out.bound_capacity = ro->counts.bound_count;
  ro->face_meta.reserve(static_cast<std::size_t>(ro->counts.poly_count));

  int p_off = 0;
  int b_off = 0;
  for (int i = 0; i < leaf_count; ++i) {
    const auto& lr = results[static_cast<std::size_t>(i)];
    for (int k = 0; k < lr.poly_count; ++k) {
      ember::OutputPolygon p = lr.polys[static_cast<std::size_t>(k)];
      p.bounds_begin += b_off;
      out.polys[p_off + k] = p;
      ro->face_meta.push_back(lr.meta[static_cast<std::size_t>(k)]);
    }
    for (int k = 0; k < lr.bound_count; ++k) {
      out.bound_kind[b_off + k] = lr.bound_kind[static_cast<std::size_t>(k)];
      out.bound_index[b_off + k] = lr.bound_index[static_cast<std::size_t>(k)];
    }
    p_off += lr.poly_count;
    b_off += lr.bound_count;
  }
  out.poly_count = p_off;
  out.bound_count = b_off;

  if (keep_in_memory) {
    ro->supports_out.assign(pools.supports, pools.supports + pools.support_count);
    ro->edges_out.assign(pools.edges, pools.edges + pools.edge_count);
    ro->polys_out.assign(out.polys, out.polys + out.poly_count);
    ro->bound_kind_out.assign(out.bound_kind, out.bound_kind + out.bound_count);
    ro->bound_index_out.assign(out.bound_index, out.bound_index + out.bound_count);
  }

  if (want_exact || want_obj || want_stl) {
    RunOutput tmp_ro;
    const Exit fe = detail_run::finalize_outputs(out, pools, tr, count_m0, count_rest,
                                                 arena.sizes().leaf_bounds, binary_out, want_obj,
                                                 triangulate, want_stl, fail, &tmp_ro);
    if (fe != Exit::ok) return fe;
    if (want_exact) ro->exact_text = std::move(tmp_ro.exact_text);
    ro->obj_text = std::move(tmp_ro.obj_text);
    ro->stl_bytes = std::move(tmp_ro.stl_bytes);
  }
  return Exit::ok;
  } catch (const std::bad_alloc&) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  } catch (const std::length_error&) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_MULTI_RUN_HPP
