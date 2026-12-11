#ifndef EMBER_TOOL_RUN_HPP
#define EMBER_TOOL_RUN_HPP

// ---- CLI の組み立て（TOOL_DESIGN_PLAN 版8 §1・§3.4・§5 + Track G 並列 1 パス）---
//
// ★ 第 1 段（単一セル）: bind → boolean_count → reserve_output → 再 bind → boolean_publish → 保存
// ★ 第 2 段（セル木・Track G）:
//   whole_build_leaves（1 回）→ 葉並列 1 パス実行（dry_run は count、本実行は fill）
//   → 葉番号昇順連結 → reserve_output → out のみ再 bind → 厳密保存

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "ember_tool/core_types.hpp"
#include "ember/boolean.hpp"
#include "ember/cells.hpp"
#include "ember_tool/arena.hpp"
#include "ember_tool/fp_guard.hpp"
#include "ember_tool/mesh_io.hpp"
#include "ember_tool/quantize.hpp"
#if !defined(_WIN32)
#include "ember_tool/save.hpp"
#endif
#include "ember_tool/soup_io.hpp"
#include "ember_tool/status.hpp"
#ifdef EMBER_ENABLE_CUDA
#include "ember/gpu_buffers.hpp"
#include "ember_cuda/cuda_backend.hpp"
#endif

namespace ember_tool {

// CLI の既定上限（一般サイズ対応・セル木自動切替）
constexpr int kDefaultCliMaxFaces = 100000;
constexpr int kDefaultCliLeafThreshold = 25;  // EMBER 原論文既定 L = 25
constexpr int kDefaultCliMaxDepth = 12;       // D = 12（b <= 15）
constexpr int kDefaultCliLeafHeadroom = 7;    // L = 25 時に mlf = 32（停止条件 2/3 の余白）
constexpr int kDefaultCliThreads = 1;         // 既定は単一スレッド（明示 --threads N で並列）
constexpr int kMaxCliThreads = 256;

// Track G: ワーカーローカル適応作業域の初期容量（不足時のみ理論上界まで 2 倍拡張）
constexpr int kInitialWorkerBspNodes = 4096;
constexpr int kInitialWorkerBspBounds = 65536;
constexpr int kInitialWorkerOutPolys = 256;
constexpr int kInitialWorkerOutBounds = 2048;

struct Options {
  ember::BoolOp op = ember::BoolOp::unite;
  std::string a, b, a_soup, b_soup, out, report, export_obj, export_stl;
  std::vector<std::string> multi_meshes;
  bool dry_run = false;
  bool binary_out = false;
  bool triangulate = false;
  bool explicit_transform = false;
  Transform transform = {{0.0, 0.0, 0.0}, 1};
  int max_faces = kDefaultCliMaxFaces;
  int leaf_threshold = kDefaultCliLeafThreshold;
  int max_depth = kDefaultCliMaxDepth;
  int threads = kDefaultCliThreads;
  bool use_gpu = false;
  bool auto_leaf_threshold = false;
  ember::InputAssumptions assumptions;
};

// Bounded adaptive leaf-threshold escalation schedule for opt-in high-valence pole handling.
// Returns true when an exit=capacity cell-tree failure is retryable via leaf-threshold escalation
// (either max-depth exhaustion or an unsplit high-valence leaf exceeding max_leaf_fragments).
inline bool is_auto_leaf_retryable(Exit ex, const Failure& f) noexcept {
  if (ex != Exit::capacity || !f.has_cell) return false;
  return f.cell == ember::CellError::limit_depth ||
         f.cell == ember::CellError::limit_fragments;
}

// Returns the next larger threshold (<= min(512, max_limit)), or -1 when exhausted.
inline int next_auto_leaf_threshold(int cur, int max_limit, int needed_frags = 0) noexcept {
  const int cap = (max_limit > 0 && max_limit < 512) ? max_limit : 512;
  if (cur >= cap) return -1;
  const int floor_need = (needed_frags > cur) ? needed_frags : (cur + 1);
  static constexpr int kSchedule[] = {48, 96, 192, 256, 384, 512};
  for (int s : kSchedule) {
    if (s >= floor_need) return (s <= cap) ? s : cap;
  }
  return (cur < cap) ? cap : -1;
}

// 入力総面数と CLI 設定から ArenaLimits を構成する。
// - total_faces <= o.leaf_threshold: 単一セル（第 1 段の軽量器。総面数 0 でも max_faces = 1）
// - total_faces >  o.leaf_threshold: セル木（第 2 段。mlf = min(F, L + headroom)、defer_leaf_bsp = true）
inline bool make_cli_arena_limits(int total_faces, const Options& o, ArenaLimits* out) {
  if (out == nullptr) return false;
  if (total_faces < 0 || total_faces > ember::kBoolArithMaxFaces) return false;
  if (o.leaf_threshold < 1 || o.leaf_threshold > ember::kBoolArithMaxFaces) return false;
  if (o.max_depth < 1 || o.max_depth > ember::kCellMaxDepth) return false;
  ArenaLimits lim;
  lim.max_faces = (total_faces > 0) ? total_faces : 1;
  if (total_faces > o.leaf_threshold || total_faces > kDefaultCliLeafThreshold) {
    const long long F = total_faces;
    const long long mlf_target = static_cast<long long>(o.leaf_threshold) + kDefaultCliLeafHeadroom;
    const long long mlf = (F < mlf_target) ? F : mlf_target;
    const long long cells_raw = 8LL * F + 1;
    const long long max_cells =
        (cells_raw < 4095LL) ? 4095LL : ((cells_raw > 262143LL) ? 262143LL : cells_raw);
    const long long frag_raw = 32LL * F;
    const long long max_frags = (frag_raw < 65536LL) ? 65536LL : frag_raw;
    const long long bound_raw = 256LL * F;
    const long long max_bounds = (bound_raw < 524288LL) ? 524288LL : bound_raw;
    const long long kIntMax = 0x7fffffffLL;
    if (mlf < 1 || mlf > kIntMax || max_cells > kIntMax ||
        max_frags > kIntMax || max_bounds > kIntMax)
      return false;
    lim.max_depth = o.max_depth;
    lim.max_cells = static_cast<int>(max_cells);
    lim.leaf_threshold = o.leaf_threshold;
    lim.max_leaf_fragments = static_cast<int>(mlf);
    lim.max_fragments_total = max_frags;
    lim.max_bounds_total = max_bounds;
    lim.defer_leaf_bsp = true;
  }
  *out = lim;
  return true;
}

// ★ fixed-v1（単一プリセット。FP 重心優先＋有理フォールバック＋参照更新対角脱出＋段 2 定義基底）
//   CLI は入口で check_fp_environment() を検証し、generate.hpp 側でも 4 種プローブを実行する。
inline CandidateBudget budget_fixed_v1() {
  CandidateBudget b;
  b.interior_candidates = 64;
  b.reference_candidates = 128;
  b.path_candidates = 256;
  b.attempts_per_vertex = 2;
  b.seed = 12345u;
  b.offset_limit = 8;
  b.use_fp_heuristic = true;
  b.trap_assurance = FpTrapAssurance::caller_guarantees_non_trapping;
  b.basis_interior_candidates = 8;
  b.basis_path_candidates = 5760;  // ★ 8 内点 × 最大 648 件/内点（5184）+ 段 2c 中継余裕 576
  return b;
}

#ifdef EMBER_TOOL_TEST_FAULTS
// ★ 試験専用の観測窓。compute が【失敗分岐で扱った借用出力そのもの】をここへ写す。
//   ★ これが無いと「製品側の invalidate を消しても試験が通る」状態になる。
inline ember::OutputSoup& observed_output() {
  static ember::OutputSoup v = {nullptr, 0, 0, nullptr, nullptr, 0, 0};
  return v;
}
// ★ 試験専用: 適応リトライ経路を発火させるための初期容量上書き（0 なら既定値）。
inline int& test_worker_init_bsp_nodes() {
  static int v = 0;
  return v;
}
inline int& test_worker_init_bsp_bounds() {
  static int v = 0;
  return v;
}
inline int& test_worker_init_out_polys() {
  static int v = 0;
  return v;
}
inline int& test_worker_init_out_bounds() {
  static int v = 0;
  return v;
}
struct WorkerRetryCounters {
  std::atomic<int> bsp_nodes{0};
  std::atomic<int> bsp_bounds{0};
  std::atomic<int> out_polys{0};
  std::atomic<int> out_bounds{0};
  void reset() {
    bsp_nodes.store(0, std::memory_order_relaxed);
    bsp_bounds.store(0, std::memory_order_relaxed);
    out_polys.store(0, std::memory_order_relaxed);
    out_bounds.store(0, std::memory_order_relaxed);
  }
};
inline WorkerRetryCounters& test_worker_retry_counters() {
  static WorkerRetryCounters c;
  return c;
}
inline std::atomic<int>& test_parallel_tree_ok_count() {
  static std::atomic<int> c{0};
  return c;
}
#endif

struct GpuTelemetry {
  std::string device_name;
  std::string error_msg;
  int total_leaves = 0;
  int gpu_leaves = 0;
  int fallback_leaves = 0;
  int total_frags = 0;
  double pack_ms = 0.0;
  double h2d_ms = 0.0;
  double kernel_ms = 0.0;
  double d2h_ms = 0.0;
  double unpack_ms = 0.0;
  double fallback_ms = 0.0;
};

struct Stage2Telemetry {
  int max_leaf_frags = 0;
  int support_planes_used = 0;
  int support_planes_cap = 0;
  int edge_planes_used = 0;
  int edge_planes_cap = 0;
  int frag_used = 0;
  int frag_cap = 0;
  int bound_used = 0;
  int bound_cap = 0;
  int leaf_threshold_used = 0;
  int auto_leaf_retries = 0;
};

struct RunOutput {
  ember::BooleanCounts counts;  // 公開された件数（--dry-run なら計数だけ）
  std::string exact_text;       // 厳密表現（テキスト ember-soup 3 またはバイナリ ESUP v1。--dry-run では空）
  std::string obj_text;         // 近似 OBJ（--export-obj を求めたときだけ）
  std::string stl_bytes;        // 近似 Binary STL（--export-stl を求めたときだけ）
  std::string report_text;
  bool is_binary_exact = false;
  // ★★ セル木の診断（★ 番人へ接続するために公開する。★ 器がセル木を持たないときは 0 のまま）
  ember::CellDiagnostics cells;
  bool used_cells = false;
  bool used_gpu = false;
  GpuTelemetry gpu;
  Stage2Telemetry stage2;
};

namespace detail_run {

struct LeafResult {
  bool ok = false;
  bool alloc_failed = false;
  ember::BooleanError bool_err = ember::BooleanError::invalid_input;
  ember::BooleanFailure bool_fail = {};
  int poly_count = 0;
  int bound_count = 0;
  std::vector<ember::OutputPolygon> polys;
  std::vector<BoundKind> bound_kind;
  std::vector<int> bound_index;
};

template <class T>
inline ember::BooleanError boolean_error_of(const Fallible<T, ember::BooleanError>& r) {
  if (r.has_error(ember::BooleanError::invalid_input)) return ember::BooleanError::invalid_input;
  if (r.has_error(ember::BooleanError::insufficient_capacity))
    return ember::BooleanError::insufficient_capacity;
  if (r.has_error(ember::BooleanError::arrangement_failed))
    return ember::BooleanError::arrangement_failed;
  if (r.has_error(ember::BooleanError::classification_failed))
    return ember::BooleanError::classification_failed;
  if (r.has_error(ember::BooleanError::exhausted_leaf)) return ember::BooleanError::exhausted_leaf;
  return ember::BooleanError::scan_mismatch;
}

inline int clamp_init_cap(int limit, int desired) {
  if (limit < 1) return 1;
  if (desired < 1) return 1;
  return (desired < limit) ? desired : limit;
}

inline int grow_cap_2x(int cur, int limit) {
  if (cur >= limit) return limit;
  if (cur > limit / 2) return limit;
  return cur * 2;
}

struct ThreadJoiner {
  std::vector<std::thread>& threads;
  ~ThreadJoiner() {
    for (std::thread& t : threads) {
      if (t.joinable()) t.join();
    }
  }
};

struct LeafWorkerScratch {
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
  // 一時出力バッファ（!dry_run 時のみ使用）
  std::vector<ember::OutputPolygon> out_polys;
  std::vector<BoundKind> out_bk;
  std::vector<int> out_bi;

  int max_nodes = 1;
  int max_bounds = 1;
  int max_out_polys = 1;
  int max_out_bounds = 1;

  void init(const ember::PlanePools& shared_pools, const ember::CellTreePlan& plan,
            const DerivedSizes& sz, int mlf, bool dry_run, const SupportPlane& sproto) {
    const int kIntMax = std::numeric_limits<int>::max();
    const long long sup_cap_ll = static_cast<long long>(plan.support_count) + kAuxReserve;
    if (sup_cap_ll > kIntMax) throw std::length_error("support capacity overflow");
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

    int req_nodes = kInitialWorkerBspNodes;
    int req_bounds = kInitialWorkerBspBounds;
    int req_out_p = kInitialWorkerOutPolys;
    int req_out_b = kInitialWorkerOutBounds;
#ifdef EMBER_TOOL_TEST_FAULTS
    if (test_worker_init_bsp_nodes() > 0) req_nodes = test_worker_init_bsp_nodes();
    if (test_worker_init_bsp_bounds() > 0) req_bounds = test_worker_init_bsp_bounds();
    if (test_worker_init_out_polys() > 0) req_out_p = test_worker_init_out_polys();
    if (test_worker_init_out_bounds() > 0) req_out_b = test_worker_init_out_bounds();
#endif
    nodes.assign(static_cast<std::size_t>(clamp_init_cap(max_nodes, req_nodes)), BspNode());
    const int init_b = clamp_init_cap(max_bounds, req_bounds);
    bk.assign(static_cast<std::size_t>(init_b), BoundKind::support);
    bi.assign(static_cast<std::size_t>(init_b), 0);

    wv.assign(static_cast<std::size_t>(sz.leaf_bounds), VertexSlot());
    wsgn.assign(static_cast<std::size_t>(sz.leaf_bounds), 0);
    lk.assign(static_cast<std::size_t>(sz.leaf_bounds), BoundKind::support);
    li.assign(static_cast<std::size_t>(sz.leaf_bounds), 0);
    pts.assign(static_cast<std::size_t>(kPointsMin), VertexSlot());
    verts.assign(static_cast<std::size_t>(sz.leaf_bounds), VertexSlot());
    segs.assign(static_cast<std::size_t>(kSegsMin), PathSegment());
    wbuf.assign(static_cast<std::size_t>(3 * ember::kBoolDim), 0);
    leaf_begin.assign(static_cast<std::size_t>(mlf) + 1, 0);
    local_faces.assign(static_cast<std::size_t>(mlf), SoupFace());

    if (!dry_run) {
      const int init_op = clamp_init_cap(max_out_polys, req_out_p);
      const int init_ob = clamp_init_cap(max_out_bounds, req_out_b);
      out_polys.assign(static_cast<std::size_t>(init_op), ember::OutputPolygon());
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

inline void record_min_failed(std::atomic<int>* first_failed, int idx) {
  int cur = first_failed->load(std::memory_order_acquire);
  while (idx < cur &&
         !first_failed->compare_exchange_weak(cur, idx, std::memory_order_acq_rel,
                                              std::memory_order_acquire)) {
  }
}

inline void run_single_leaf_adaptive(const ember::CellLeafJob& job,
                                     const ember::CellTreePlan& plan, ember::BoolOp op,
                                     bool dry_run, const CandidateBudget& budget,
                                     const ember::InputAssumptions& assumptions,
                                     const ember::CellWork& shared_cw,
                                     const ember::PlanePools& shared_pools,
                                     const DerivedSizes& sz, int mlf, LeafWorkerScratch* sc,
                                     LeafResult* out_res) {
  out_res->ok = false;
  out_res->alloc_failed = false;
  ember::boolean_failure_reset(&out_res->bool_fail);
  out_res->poly_count = 0;
  out_res->bound_count = 0;
  out_res->polys.clear();
  out_res->bound_kind.clear();
  out_res->bound_index.clear();

  const ember::BooleanPass pass = dry_run ? ember::BooleanPass::count : ember::BooleanPass::fill;
  ember::PlanePools lpools;
  ember::BooleanWork lwork;
  ember::OutputSoup lout;
  ember::BooleanFailure bf;

  while (true) {
    sc->bind_work(shared_pools, plan, sz, mlf, &lpools, &lwork);
    if (dry_run) {
      lout.polys = nullptr;
      lout.poly_capacity = 0;
      lout.poly_count = 0;
      lout.bound_kind = nullptr;
      lout.bound_index = nullptr;
      lout.bound_capacity = 0;
      lout.bound_count = 0;
    } else {
      lout.polys = sc->out_polys.data();
      lout.poly_capacity = static_cast<int>(sc->out_polys.size());
      lout.poly_count = 0;
      lout.bound_kind = sc->out_bk.data();
      lout.bound_index = sc->out_bi.data();
      lout.bound_capacity = static_cast<int>(sc->out_bk.size());
      lout.bound_count = 0;
    }
    ember::boolean_failure_reset(&bf);
    Fallible<int, ember::BooleanError> r = ember::execute_leaf_job(
        job, plan, op, pass, budget, shared_cw, &lpools, &lwork, sc->local_faces.data(),
        static_cast<int>(sc->local_faces.size()), sc->leaf_begin.data(),
        static_cast<int>(sc->leaf_begin.size()), &lout, nullptr, &bf, assumptions);
    if (r.ok()) {
      out_res->ok = true;
      out_res->poly_count = lout.poly_count;
      out_res->bound_count = lout.bound_count;
      if (!dry_run && lout.poly_count > 0) {
        out_res->polys.assign(lout.polys, lout.polys + lout.poly_count);
      }
      if (!dry_run && lout.bound_count > 0) {
        out_res->bound_kind.assign(lout.bound_kind, lout.bound_kind + lout.bound_count);
        out_res->bound_index.assign(lout.bound_index, lout.bound_index + lout.bound_count);
      }
      return;
    }

    const ember::BooleanError berr = boolean_error_of(r);
    // ★ ワーカー適応拡張: BSP ノード容量不足
    if (berr == ember::BooleanError::arrangement_failed && bf.has_bsp &&
        bf.bsp == BspError::node_capacity) {
      const int cur = static_cast<int>(sc->nodes.size());
      const int next = grow_cap_2x(cur, sc->max_nodes);
      if (next > cur) {
        sc->nodes.assign(static_cast<std::size_t>(next), BspNode());
#ifdef EMBER_TOOL_TEST_FAULTS
        test_worker_retry_counters().bsp_nodes.fetch_add(1, std::memory_order_relaxed);
#endif
        continue;
      }
    }
    // ★ ワーカー適応拡張: BSP 境界アリーナ容量不足
    if (berr == ember::BooleanError::arrangement_failed && bf.has_bsp &&
        bf.bsp == BspError::bound_capacity) {
      const int cur = static_cast<int>(sc->bk.size());
      const int next = grow_cap_2x(cur, sc->max_bounds);
      if (next > cur) {
        sc->bk.assign(static_cast<std::size_t>(next), BoundKind::support);
        sc->bi.assign(static_cast<std::size_t>(next), 0);
#ifdef EMBER_TOOL_TEST_FAULTS
        test_worker_retry_counters().bsp_bounds.fetch_add(1, std::memory_order_relaxed);
#endif
        continue;
      }
    }
    // ★ ワーカー適応拡張: fill 時の一時出力バッファ不足（原因別に片側のみ拡張）
    if (!dry_run && berr == ember::BooleanError::insufficient_capacity && bf.has_stage &&
        bf.stage == ember::BooleanStage::output) {
      if (lout.poly_count >= lout.poly_capacity) {
        const int cur_p = static_cast<int>(sc->out_polys.size());
        const int next_p = grow_cap_2x(cur_p, sc->max_out_polys);
        if (next_p > cur_p) {
          sc->out_polys.assign(static_cast<std::size_t>(next_p), ember::OutputPolygon());
#ifdef EMBER_TOOL_TEST_FAULTS
          test_worker_retry_counters().out_polys.fetch_add(1, std::memory_order_relaxed);
#endif
          continue;
        }
      } else {
        const int cur_b = static_cast<int>(sc->out_bk.size());
        const int next_b = grow_cap_2x(cur_b, sc->max_out_bounds);
        if (next_b > cur_b) {
          sc->out_bk.assign(static_cast<std::size_t>(next_b), BoundKind::support);
          sc->out_bi.assign(static_cast<std::size_t>(next_b), -1);
#ifdef EMBER_TOOL_TEST_FAULTS
          test_worker_retry_counters().out_bounds.fetch_add(1, std::memory_order_relaxed);
#endif
          continue;
        }
      }
    }

    out_res->bool_err = berr;
    out_res->bool_fail = bf;
    return;
  }
}

enum class ParallelTreeOutcome : unsigned char { ok, fallback_serial, fp_env_failed };

struct SubtreeResult {
  bool ok = false;
  ember::CellDiagnostics cdiag = {};
  std::vector<SupportPlane> new_supports;
  std::vector<unsigned char> reserve_dirty;
  std::vector<SupportPlane> reserve_planes;
  std::vector<ember::CellLeafJob> leaves;
  std::vector<SoupFace> frags;
  std::vector<int> frag_bound_off;
  std::vector<ember::FaceAabb> frag_aabbs;
  std::vector<BoundKind> bkind;
  std::vector<int> bindex;
  std::vector<CutPlaneRef> bref;
};

struct SubtreeWorkerScratch {
  std::vector<SupportPlane> sup;
  std::vector<SoupFace> frag;
  std::vector<ember::FaceAabb> frag_aabb;
  std::vector<BoundKind> bkind;
  std::vector<int> bindex;
  std::vector<CutPlaneRef> bref;
  std::vector<ember::CellFrame> frames;
  std::vector<VertexSlot> split_v;
  std::vector<signed char> split_s;
  std::vector<VertexSlot> sel_v;
  std::vector<unsigned char> reserve_dirty;
  std::vector<VertexSlot> pts;
  std::vector<VertexSlot> verts;
  std::vector<PathSegment> segs;
  std::vector<std::int64_t> wbuf;
  std::vector<ember::CellLeafJob> sub_leaves;

  void init(const ember::PlanePools& shared_pools, const ember::CellTreePlan& plan,
            const ember::CellLimits& clim, const ember::CellWork& shared_cw,
            const ember::BooleanWork& shared_work, int max_frontier_frags, int max_leaf_cap,
            const SupportPlane& sproto) {
    const int base_sup = plan.support_count;
    const long long rem_sup = static_cast<long long>(shared_pools.support_capacity) - base_sup;
    const long long want_extra = 4096LL + kAuxReserve;
    const long long extra_sup = (want_extra < rem_sup) ? want_extra : rem_sup;
    const int init_sup = base_sup + ((extra_sup > 0) ? static_cast<int>(extra_sup) : 0);
    sup.clear();
    sup.reserve(static_cast<std::size_t>(init_sup));
    sup.insert(sup.end(), shared_pools.supports, shared_pools.supports + base_sup);
    sup.resize(static_cast<std::size_t>(init_sup), sproto);

    const long long want_f_ll =
        (static_cast<long long>(max_frontier_frags) * 8LL > 16384LL)
            ? (static_cast<long long>(max_frontier_frags) * 8LL)
            : 16384LL;
    const int init_f =
        clamp_init_cap(shared_cw.frag_capacity,
                       (want_f_ll > shared_cw.frag_capacity)
                           ? shared_cw.frag_capacity
                           : static_cast<int>(want_f_ll));
    const long long want_b_ll = static_cast<long long>(init_f) * 6LL;
    const int init_b =
        clamp_init_cap(shared_cw.bound_capacity,
                       (want_b_ll > shared_cw.bound_capacity)
                           ? shared_cw.bound_capacity
                           : static_cast<int>(want_b_ll));
    const int init_l = clamp_init_cap(max_leaf_cap, 4096);

    frag.assign(static_cast<std::size_t>(init_f), SoupFace());
    if (shared_cw.frag_aabb != nullptr)
      frag_aabb.assign(static_cast<std::size_t>(init_f), ember::aabb_unbounded());
    bkind.assign(static_cast<std::size_t>(init_b), BoundKind::support);
    bindex.assign(static_cast<std::size_t>(init_b), 0);
    bref.assign(static_cast<std::size_t>(init_b), CutPlaneRef());
    frames.assign(static_cast<std::size_t>(clim.max_depth + 2), ember::CellFrame());
    split_v.assign(static_cast<std::size_t>(shared_cw.split_capacity), VertexSlot());
    split_s.assign(static_cast<std::size_t>(shared_cw.split_capacity), 0);
    sel_v.assign(static_cast<std::size_t>(shared_cw.sel_capacity), VertexSlot());
    reserve_dirty.assign(static_cast<std::size_t>(2 * (clim.max_depth + 1)), 0);

    pts.assign(static_cast<std::size_t>(shared_work.ws.point_capacity), VertexSlot());
    verts.assign(static_cast<std::size_t>(shared_work.ws.vertex_capacity), VertexSlot());
    segs.assign(static_cast<std::size_t>(shared_work.ws.seg_capacity), PathSegment());
    wbuf.assign(static_cast<std::size_t>(shared_work.ws.w_capacity), 0);
    sub_leaves.assign(static_cast<std::size_t>(init_l), ember::CellLeafJob(sproto));
  }
};

// Parallel triangle plane + AABB pre-builder (100% bit-identical to ember::boolean_build).
// Populates pools->supports[0..2*total+5], pools->edges[0..6*total-1], cw->frag[0..total-1],
// cw->frag_aabb[0..total-1], cw->bkind/bindex/bref[0..3*total-1], and work->face_dw[0..2*total-1].
inline bool build_triangles_parallel(const ember::MeshInput& A, const ember::MeshInput& B,
                                     int num_threads, ember::PlanePools* pools,
                                     ember::BooleanWork* work, ember::CellWork* cw,
                                     ember::Box* out_box, ember::DefinedPoint* out_ref,
                                     bool* out_fp_failed) {
  *out_fp_failed = false;
  if (A.count < 0 || B.count < 0 || (A.count > 0 && A.tris == nullptr) ||
      (B.count > 0 && B.tris == nullptr))
    return false;
  const int fa = A.count;
  const int fb = B.count;
  if (fa > ember::kBoolArithMaxFaces - fb) return false;
  const int total = fa + fb;
  if (total <= 0 || total > ember::kBoolArithMaxFaces) return false;
  if (total > work->face_capacity || 3 * total > work->bound_capacity ||
      2 * total + 6 > pools->support_capacity || 6 * total > pools->edge_capacity ||
      total > cw->frag_capacity || 3 * total > cw->bound_capacity)
    return false;

  const int workers = (num_threads < total) ? num_threads : total;
  std::vector<std::int64_t> t_lo(static_cast<std::size_t>(workers) * 3u, 0);
  std::vector<std::int64_t> t_hi(static_cast<std::size_t>(workers) * 3u, 0);
  std::vector<unsigned char> t_any(static_cast<std::size_t>(workers), 0);
  std::atomic<bool> failed(false);
  std::atomic<bool> fp_bad(false);
  const std::int64_t limit = ember::kCoordLimitV - 1;

  auto worker_fn = [&](int wid) {
    if (check_fp_environment() != FpEnvError::ok) {
      fp_bad.store(true, std::memory_order_release);
      failed.store(true, std::memory_order_release);
      return;
    }
    const int f_begin = static_cast<int>((static_cast<long long>(total) * wid) / workers);
    const int f_end = static_cast<int>((static_cast<long long>(total) * (wid + 1)) / workers);
    std::int64_t lo[3] = {0, 0, 0};
    std::int64_t hi[3] = {0, 0, 0};
    bool any = false;

    for (int f = f_begin; f < f_end; ++f) {
      if ((f & 255) == 0 && failed.load(std::memory_order_relaxed)) return;
      const ember::TriangleInput& t = (f < fa) ? A.tris[f] : B.tris[f - fa];
      for (int k = 0; k < 3; ++k) {
        for (int c = 0; c < 3; ++c) {
          if (t.v[k][c] > limit || t.v[k][c] < -limit) {
            failed.store(true, std::memory_order_release);
            return;
          }
        }
      }
      auto q0 = Entry::make_point(t.v[0][0], t.v[0][1], t.v[0][2]);
      auto q1 = Entry::make_point(t.v[1][0], t.v[1][1], t.v[1][2]);
      auto q2 = Entry::make_point(t.v[2][0], t.v[2][1], t.v[2][2]);
      if (!q0.ok() || !q1.ok() || !q2.ok()) {
        failed.store(true, std::memory_order_release);
        return;
      }
      auto tp = ember::triangle_planes_from_points(q0.value(), q1.value(), q2.value());
      if (!tp.ok()) {
        failed.store(true, std::memory_order_release);
        return;
      }
      ember::FaceAabb faabb;
      faabb.bounded = true;
      for (int c = 0; c < 3; ++c) {
        std::int64_t mn = t.v[0][c];
        std::int64_t mx = t.v[0][c];
        if (t.v[1][c] < mn) mn = t.v[1][c];
        if (t.v[1][c] > mx) mx = t.v[1][c];
        if (t.v[2][c] < mn) mn = t.v[2][c];
        if (t.v[2][c] > mx) mx = t.v[2][c];
        faabb.lo[c] = mn;
        faabb.hi[c] = mx;
        if (!any || mn < lo[c]) lo[c] = mn;
        if (!any || mx > hi[c]) hi[c] = mx;
      }
      any = true;

      pools->supports[2 * f] = tp.value().support();
      pools->supports[2 * f + 1] = ember::negate_plane(tp.value().support());

      const int b_off = 3 * f;
      for (int e = 0; e < 3; ++e) {
        const EdgePlane& ep = tp.value().edge(e);
        const int ei = 6 * f + 2 * e;
        const int eni = ei + 1;
        pools->edges[ei] = ep;
        pools->edges[eni] = ember::negate_plane(ep);
        cw->bkind[b_off + e] = BoundKind::edge;
        cw->bindex[b_off + e] = ei;
        cw->bref[b_off + e].kind = BoundKind::edge;
        cw->bref[b_off + e].index = ei;
        cw->bref[b_off + e].index_neg = eni;
      }
      work->face_dw[2 * f + 0] = (f < fa) ? 1 : 0;
      work->face_dw[2 * f + 1] = (f < fa) ? 0 : 1;

      SoupFace& sf = cw->frag[f];
      sf.support_index = 2 * f;
      sf.bounds.kind = &cw->bkind[b_off];
      sf.bounds.index = &cw->bindex[b_off];
      sf.bounds.edges = pools->edges;
      sf.bounds.supports = pools->supports;
      sf.bounds.count = 3;
      sf.dw = &work->face_dw[2 * f];
      sf.id = static_cast<long long>(f);
      if (cw->frag_aabb != nullptr) cw->frag_aabb[f] = faabb;
    }
    if (any) {
      t_any[static_cast<std::size_t>(wid)] = 1;
      for (int c = 0; c < 3; ++c) {
        t_lo[static_cast<std::size_t>(wid) * 3u + static_cast<std::size_t>(c)] = lo[c];
        t_hi[static_cast<std::size_t>(wid) * 3u + static_cast<std::size_t>(c)] = hi[c];
      }
    }
  };

  if (workers <= 1) {
    worker_fn(0);
  } else {
    std::vector<std::thread> threads;
    bool spawn_failed = false;
    {
      ThreadJoiner joiner{threads};
      try {
        threads.reserve(static_cast<std::size_t>(workers));
        for (int w = 0; w < workers; ++w) threads.emplace_back(worker_fn, w);
      } catch (...) {
        spawn_failed = true;
        failed.store(true, std::memory_order_release);
      }
    }
    if (spawn_failed) return false;
  }
  if (fp_bad.load(std::memory_order_acquire)) {
    *out_fp_failed = true;
    return false;
  }
  if (failed.load(std::memory_order_acquire)) return false;

  std::int64_t glo[3] = {0, 0, 0};
  std::int64_t ghi[3] = {0, 0, 0};
  bool any = false;
  for (int w = 0; w < workers; ++w) {
    if (!t_any[static_cast<std::size_t>(w)]) continue;
    for (int c = 0; c < 3; ++c) {
      const std::int64_t l = t_lo[static_cast<std::size_t>(w) * 3u + static_cast<std::size_t>(c)];
      const std::int64_t h = t_hi[static_cast<std::size_t>(w) * 3u + static_cast<std::size_t>(c)];
      if (!any || l < glo[c]) glo[c] = l;
      if (!any || h > ghi[c]) ghi[c] = h;
    }
    any = true;
  }
  if (!any) return false;

  for (int c = 0; c < 3; ++c) {
    glo[c] -= 1;
    ghi[c] += 1;
    out_box->lo[c] = glo[c];
    out_box->hi[c] = ghi[c];
  }
  pools->support_count = 2 * total;
  pools->edge_count = 6 * total;

  auto make_box_plane = [](int axis, std::int64_t val,
                           int sgn) -> Fallible<SupportPlane, ember::PlaneEntryError> {
    ember::BoundedInt<2> n[3];
    for (int i = 0; i < 3; ++i) {
      if (!ember::BoundedInt<2>::try_from_i64((i == axis) ? sgn : 0, n[i]))
        return Fallible<SupportPlane, ember::PlaneEntryError>::failure(
            ember::PlaneEntryError::out_of_range);
    }
    ember::BoundedInt<63> d;
    if (!ember::BoundedInt<63>::try_from_i64((sgn > 0) ? -val : val, d))
      return Fallible<SupportPlane, ember::PlaneEntryError>::failure(
          ember::PlaneEntryError::out_of_range);
    return Entry::make_plane(n[0], n[1], n[2], d);
  };
  for (int axis = 0; axis < 3; ++axis) {
    auto ph = make_box_plane(axis, ghi[axis], 1);
    auto pl = make_box_plane(axis, glo[axis], -1);
    if (!ph.ok() || !pl.ok()) return false;
    out_box->face[2 * axis] = pools->support_count;
    pools->supports[pools->support_count++] = ph.value();
    out_box->face[2 * axis + 1] = pools->support_count;
    pools->supports[pools->support_count++] = pl.value();
  }
  auto rp = ember::intersect_3_planes(pools->supports[out_box->face[1]],
                                      pools->supports[out_box->face[3]],
                                      pools->supports[out_box->face[5]]);
  if (!rp.ok()) return false;
  out_ref->slot.assign(rp.value());
  out_ref->def[0] = out_box->face[1];
  out_ref->def[1] = out_box->face[3];
  out_ref->def[2] = out_box->face[5];
  return true;
}

// Track I-3 (EMBER §4.5.4): フロンティア分割 → 並列部分木構築 → 直列 DFS 完全一致マージ。
inline ParallelTreeOutcome build_leaves_parallel_tree(
    const ember::MeshInput& A, const ember::MeshInput& B, ember::BoolOp op, int num_threads,
    const ember::CellLimits& clim, const CandidateBudget& budget, const SupportPlane& sproto,
    ember::PlanePools* pools, ember::BooleanWork* work, ember::CellWork* cw,
    ember::CellLeafJob* leaves, int leaf_capacity, ember::CellTreePlan* plan,
    ember::CellDiagnostics* cd, ember::CellFailure* cf) {
  try {
    const long long total_in = static_cast<long long>(A.count) + B.count;
    int frontier_depth =
        (num_threads >= 8 && total_in >= 16384 && clim.max_depth >= 6)
            ? 5
            : ((num_threads >= 8) ? 4 : 3);
    if (frontier_depth > clim.max_depth - 1) frontier_depth = clim.max_depth - 1;
    if (frontier_depth < 1) return ParallelTreeOutcome::fallback_serial;

    const int task_cap = 1 << (frontier_depth + 1);
    std::vector<ember::CellLeafJob> tasks;
    tasks.assign(static_cast<std::size_t>(task_cap), ember::CellLeafJob(sproto));

    bool built_preloaded = false;
    if (num_threads > 1 && total_in >= 1024) {
      ember::Box root_box;
      ember::DefinedPoint root_ref;
      bool fp_bad = false;
      if (build_triangles_parallel(A, B, num_threads, pools, work, cw, &root_box, &root_ref,
                                   &fp_bad)) {
        Fallible<int, ember::CellError> fr = ember::whole_build_leaves_preloaded(
            A.count, static_cast<int>(total_in), static_cast<int>(3 * total_in), root_box,
            root_ref, op, clim, budget, pools, work, cw, tasks.data(), task_cap, plan, cd, cf,
            frontier_depth);
        if (!fr.ok()) return ParallelTreeOutcome::fallback_serial;
        built_preloaded = true;
      } else if (fp_bad) {
        return ParallelTreeOutcome::fp_env_failed;
      }
    }
    if (!built_preloaded) {
      Fallible<int, ember::CellError> fr = ember::whole_build_frontier(
          A, B, op, frontier_depth, clim, budget, pools, work, cw, tasks.data(), task_cap, plan,
          cd, cf);
      if (!fr.ok()) return ParallelTreeOutcome::fallback_serial;
    }

    const int nt = plan->leaf_count;
    if (nt <= 0) {
      plan->leaf_count = 0;
      return ParallelTreeOutcome::ok;
    }

    int frontier_count = 0;
    for (int t = 0; t < nt; ++t) {
      if (tasks[static_cast<std::size_t>(t)].is_frontier) ++frontier_count;
    }
    if (frontier_count == 0) {
      if (nt > leaf_capacity) return ParallelTreeOutcome::fallback_serial;
      for (int t = 0; t < nt; ++t) leaves[t] = tasks[static_cast<std::size_t>(t)];
      plan->leaf_count = nt;
      return ParallelTreeOutcome::ok;
    }

    const int P0 = plan->permanent_base;
    const int R0 = plan->reserve_base;
    const int base_sup = plan->support_count;
    if (P0 < R0 || base_sup < P0 || base_sup > pools->support_capacity)
      return ParallelTreeOutcome::fallback_serial;
    const int reserve_groups = 2 * (clim.max_depth + 1);
    if (P0 - R0 != 3 * reserve_groups) return ParallelTreeOutcome::fallback_serial;

    int max_frontier_frags = 0;
    std::vector<int> frontier_indices;
    frontier_indices.reserve(static_cast<std::size_t>(frontier_count));
    for (int t = 0; t < nt; ++t) {
      if (tasks[static_cast<std::size_t>(t)].is_frontier) {
        frontier_indices.push_back(t);
        if (tasks[static_cast<std::size_t>(t)].frag_count > max_frontier_frags)
          max_frontier_frags = tasks[static_cast<std::size_t>(t)].frag_count;
      }
    }

    std::vector<SubtreeResult> sub_res(static_cast<std::size_t>(nt));
    const int sub_workers = (num_threads < frontier_count) ? num_threads : frontier_count;
    std::atomic<int> next_ft(0);
    std::atomic<bool> any_failed(false);
    std::atomic<bool> fp_failed(false);

    auto worker_fn = [&]() {
      try {
        if (check_fp_environment() != FpEnvError::ok) {
          fp_failed.store(true, std::memory_order_release);
          any_failed.store(true, std::memory_order_release);
          return;
        }
        SubtreeWorkerScratch sc;
        sc.init(*pools, *plan, clim, *cw, *work, max_frontier_frags, leaf_capacity, sproto);

        while (true) {
          if (any_failed.load(std::memory_order_acquire)) break;
          const int fi_idx = next_ft.fetch_add(1, std::memory_order_relaxed);
          if (fi_idx >= frontier_count) break;
          const int t = frontier_indices[static_cast<std::size_t>(fi_idx)];
          const ember::CellLeafJob& root_job = tasks[static_cast<std::size_t>(t)];
          SubtreeResult& res = sub_res[static_cast<std::size_t>(t)];

          bool done = false;
          while (!done) {
            for (std::size_t g = 0; g < sc.reserve_dirty.size(); ++g) sc.reserve_dirty[g] = 0;

            ember::PlanePools lpools;
            lpools.supports = sc.sup.data();
            lpools.support_capacity = static_cast<int>(sc.sup.size());
            lpools.support_count = base_sup;
            lpools.edges = pools->edges;
            lpools.edge_capacity = pools->edge_capacity;
            lpools.edge_count = plan->edge_count;

            ember::BooleanWork lwork = {};
            lwork.ws.store.planes = sc.sup.data();
            lwork.ws.store.prefix_count = base_sup;
            lwork.ws.store.used = base_sup;
            lwork.ws.store.capacity = static_cast<int>(sc.sup.size());
            lwork.ws.points = sc.pts.data();
            lwork.ws.point_capacity = static_cast<int>(sc.pts.size());
            lwork.ws.vertices = sc.verts.data();
            lwork.ws.vertex_capacity = static_cast<int>(sc.verts.size());
            lwork.ws.segs = sc.segs.data();
            lwork.ws.seg_capacity = static_cast<int>(sc.segs.size());
            lwork.ws.w = sc.wbuf.data();
            lwork.ws.w_capacity = static_cast<int>(sc.wbuf.size());

            ember::CellWork lcw;
            lcw.frag = sc.frag.data();
            lcw.frag_capacity = static_cast<int>(sc.frag.size());
            lcw.frag_aabb = sc.frag_aabb.empty() ? nullptr : sc.frag_aabb.data();
            lcw.bkind = sc.bkind.data();
            lcw.bindex = sc.bindex.data();
            lcw.bref = sc.bref.data();
            lcw.bound_capacity = static_cast<int>(sc.bkind.size());
            lcw.leaf_begin = nullptr;
            lcw.leaf_begin_capacity = 0;
            lcw.frames = sc.frames.data();
            lcw.frame_capacity = static_cast<int>(sc.frames.size());
            lcw.split_vertices = sc.split_v.data();
            lcw.split_signs = sc.split_s.data();
            lcw.split_capacity = static_cast<int>(sc.split_v.size());
            lcw.sel_vertices = sc.sel_v.data();
            lcw.sel_capacity = static_cast<int>(sc.sel_v.size());
            lcw.reserve_base = R0;
            lcw.reserve_slots = P0 - R0;
            lcw.permanent_base = P0;
            lcw.permanent_slots = cw->permanent_slots;
            lcw.reserve_dirty = sc.reserve_dirty.data();

            ember::CellDiagnostics scd;
            ember::CellFailure scf;
            Fallible<int, ember::CellError> sr = ember::subtree_build_leaves(
                root_job, *plan, op, clim, budget, *cw, &lpools, &lwork, &lcw,
                sc.sub_leaves.data(), static_cast<int>(sc.sub_leaves.size()), &scd, &scf);

            if (sr.ok()) {
              const int n_sub = sr.value();
              res.cdiag = scd;
              res.new_supports.assign(sc.sup.begin() + base_sup,
                                      sc.sup.begin() + lpools.support_count);
              res.reserve_dirty = sc.reserve_dirty;
              res.reserve_planes.assign(sc.sup.begin() + R0, sc.sup.begin() + P0);
              res.leaves.assign(sc.sub_leaves.begin(), sc.sub_leaves.begin() + n_sub);

              std::size_t tot_f = 0;
              std::size_t tot_b = 0;
              for (int li = 0; li < n_sub; ++li) {
                const ember::CellLeafJob& lf = res.leaves[static_cast<std::size_t>(li)];
                tot_f += static_cast<std::size_t>(lf.frag_count);
                for (int fi = 0; fi < lf.frag_count; ++fi)
                  tot_b += static_cast<std::size_t>(lcw.frag[lf.frag_begin + fi].bounds.count);
              }
              res.frags.reserve(tot_f);
              res.frag_bound_off.reserve(tot_f);
              if (lcw.frag_aabb != nullptr) res.frag_aabbs.reserve(tot_f);
              res.bkind.reserve(tot_b);
              res.bindex.reserve(tot_b);
              res.bref.reserve(tot_b);

              for (int li = 0; li < n_sub; ++li) {
                ember::CellLeafJob& lf = res.leaves[static_cast<std::size_t>(li)];
                const int new_fb = static_cast<int>(res.frags.size());
                for (int fi = 0; fi < lf.frag_count; ++fi) {
                  const SoupFace& sf = lcw.frag[lf.frag_begin + fi];
                  const int bc = sf.bounds.count;
                  const int src_b = static_cast<int>(sf.bounds.kind - lcw.bkind);
                  const int dst_b = static_cast<int>(res.bkind.size());
                  for (int j = 0; j < bc; ++j) {
                    res.bkind.push_back(lcw.bkind[src_b + j]);
                    res.bindex.push_back(lcw.bindex[src_b + j]);
                    res.bref.push_back(lcw.bref[src_b + j]);
                  }
                  res.frags.push_back(sf);
                  res.frag_bound_off.push_back(dst_b);
                  if (lcw.frag_aabb != nullptr)
                    res.frag_aabbs.push_back(lcw.frag_aabb[lf.frag_begin + fi]);
                }
                lf.frag_begin = new_fb;
              }
              res.ok = true;
              done = true;
            } else if (sr.has_error(ember::CellError::limit_planes) ||
                       (sr.has_error(ember::CellError::reference_failed) && scf.has_gen &&
                        scf.gen == ember::GenerationError::insufficient_capacity)) {
              const int cur_s = static_cast<int>(sc.sup.size());
              if (cur_s < pools->support_capacity) {
                const int next_s = grow_cap_2x(cur_s, pools->support_capacity);
                sc.sup.resize(static_cast<std::size_t>(next_s), sproto);
              } else {
                any_failed.store(true, std::memory_order_release);
                return;
              }
            } else if (sr.has_error(ember::CellError::insufficient_capacity)) {
              bool grew = false;
              const int cur_s = static_cast<int>(sc.sup.size());
              if (cur_s < pools->support_capacity) {
                const int next_s = grow_cap_2x(cur_s, pools->support_capacity);
                sc.sup.resize(static_cast<std::size_t>(next_s), sproto);
                grew = true;
              }
              const int cur_f = static_cast<int>(sc.frag.size());
              if (cur_f < cw->frag_capacity) {
                const int next_f = grow_cap_2x(cur_f, cw->frag_capacity);
                sc.frag.assign(static_cast<std::size_t>(next_f), SoupFace());
                if (cw->frag_aabb != nullptr)
                  sc.frag_aabb.assign(static_cast<std::size_t>(next_f), ember::aabb_unbounded());
                grew = true;
              }
              const int cur_b = static_cast<int>(sc.bkind.size());
              if (cur_b < cw->bound_capacity) {
                const int next_b = grow_cap_2x(cur_b, cw->bound_capacity);
                sc.bkind.assign(static_cast<std::size_t>(next_b), BoundKind::support);
                sc.bindex.assign(static_cast<std::size_t>(next_b), 0);
                sc.bref.assign(static_cast<std::size_t>(next_b), CutPlaneRef());
                grew = true;
              }
              const int cur_l = static_cast<int>(sc.sub_leaves.size());
              if (cur_l < leaf_capacity) {
                const int next_l = grow_cap_2x(cur_l, leaf_capacity);
                sc.sub_leaves.assign(static_cast<std::size_t>(next_l), ember::CellLeafJob(sproto));
                grew = true;
              }
              if (!grew) {
                any_failed.store(true, std::memory_order_release);
                return;
              }
            } else {
              any_failed.store(true, std::memory_order_release);
              return;
            }
          }
        }
      } catch (const std::length_error&) {
        any_failed.store(true, std::memory_order_release);
      } catch (const std::bad_alloc&) {
        any_failed.store(true, std::memory_order_release);
      }
    };

    if (sub_workers <= 1) {
      worker_fn();
    } else {
      std::vector<std::thread> threads;
      bool spawn_failed = false;
      {
        ThreadJoiner joiner{threads};
        try {
          threads.reserve(static_cast<std::size_t>(sub_workers));
          for (int w = 0; w < sub_workers; ++w) threads.emplace_back(worker_fn);
        } catch (const std::system_error&) {
          spawn_failed = true;
          any_failed.store(true, std::memory_order_release);
        } catch (const std::length_error&) {
          spawn_failed = true;
          any_failed.store(true, std::memory_order_release);
        } catch (const std::bad_alloc&) {
          spawn_failed = true;
          any_failed.store(true, std::memory_order_release);
        }
      }
      if (spawn_failed) return ParallelTreeOutcome::fallback_serial;
    }

    if (fp_failed.load(std::memory_order_acquire)) return ParallelTreeOutcome::fp_env_failed;
    if (any_failed.load(std::memory_order_acquire)) return ParallelTreeOutcome::fallback_serial;

    // 累積上限・容量検査（直列 whole_build_leaves と同一条件）
    long long tot_cells = cd->cells;
    long long tot_splits = cd->splits;
    long long tot_leaves = cd->leaves;
    long long tot_early = cd->early_discarded;
    long long tot_frags_made = cd->fragments_made;
    long long tot_bounds_made = cd->bounds_made;
    long long max_depth_seen = cd->depth_seen;
    long long tot_sep = cd->split_separating;
    long long tot_fb = cd->split_fallback;
    long long tot_cand = cd->candidates_tried;
    long long tot_new_sup = 0;
    long long tot_copy_frags = 0;
    long long tot_copy_bounds = 0;
    long long out_leaf_total = 0;

    for (int t = 0; t < nt; ++t) {
      if (!tasks[static_cast<std::size_t>(t)].is_frontier) {
        out_leaf_total += 1;
        continue;
      }
      const SubtreeResult& sr = sub_res[static_cast<std::size_t>(t)];
      if (!sr.ok) return ParallelTreeOutcome::fallback_serial;
      tot_cells += sr.cdiag.cells;
      tot_splits += sr.cdiag.splits;
      tot_leaves += sr.cdiag.leaves;
      tot_early += sr.cdiag.early_discarded;
      tot_frags_made += sr.cdiag.fragments_made;
      tot_bounds_made += sr.cdiag.bounds_made;
      if (sr.cdiag.depth_seen > max_depth_seen) max_depth_seen = sr.cdiag.depth_seen;
      tot_sep += sr.cdiag.split_separating;
      tot_fb += sr.cdiag.split_fallback;
      tot_cand += sr.cdiag.candidates_tried;
      tot_new_sup += static_cast<long long>(sr.new_supports.size());
      tot_copy_frags += static_cast<long long>(sr.frags.size());
      tot_copy_bounds += static_cast<long long>(sr.bkind.size());
      out_leaf_total += static_cast<long long>(sr.leaves.size());
    }

    if (tot_cells > clim.max_cells || tot_frags_made > clim.max_fragments_total ||
        tot_bounds_made > clim.max_bounds_total || out_leaf_total > leaf_capacity)
      return ParallelTreeOutcome::fallback_serial;
    const long long final_sup_ll = static_cast<long long>(base_sup) + tot_new_sup;
    if (final_sup_ll > pools->support_capacity) return ParallelTreeOutcome::fallback_serial;
    if (cw->permanent_base >= 0 && cw->permanent_slots > 0 &&
        final_sup_ll - cw->permanent_base > cw->permanent_slots)
      return ParallelTreeOutcome::fallback_serial;
    if (static_cast<long long>(plan->frag_used) + tot_copy_frags > cw->frag_capacity ||
        static_cast<long long>(plan->bound_used) + tot_copy_bounds > cw->bound_capacity)
      return ParallelTreeOutcome::fallback_serial;

    // パス 1: 永久分割平面を直列 DFS 前順へ厳密インターリーブし、リマップ表を構築
    const int n_fperm = base_sup - P0;
    std::vector<SupportPlane> frontier_perm;
    frontier_perm.assign(pools->supports + P0, pools->supports + base_sup);
    std::vector<int> frontier_remap(static_cast<std::size_t>(n_fperm), -1);
    std::vector<int> sub_delta(static_cast<std::size_t>(nt), 0);

    int dst_sup = P0;
    int prev_fend = P0;
    for (int t = 0; t < nt; ++t) {
      const int fend = tasks[static_cast<std::size_t>(t)].frontier_support_end;
      if (fend < prev_fend || fend > base_sup) return ParallelTreeOutcome::fallback_serial;
      for (int s = prev_fend; s < fend; ++s) {
        frontier_remap[static_cast<std::size_t>(s - P0)] = dst_sup;
        pools->supports[dst_sup++] = frontier_perm[static_cast<std::size_t>(s - P0)];
      }
      prev_fend = fend;
      if (tasks[static_cast<std::size_t>(t)].is_frontier) {
        const SubtreeResult& sr = sub_res[static_cast<std::size_t>(t)];
        sub_delta[static_cast<std::size_t>(t)] = dst_sup - base_sup;
        for (std::size_t k = 0; k < sr.new_supports.size(); ++k)
          pools->supports[dst_sup++] = sr.new_supports[k];
      }
    }
    for (int s = prev_fend; s < base_sup; ++s) {
      frontier_remap[static_cast<std::size_t>(s - P0)] = dst_sup;
      pools->supports[dst_sup++] = frontier_perm[static_cast<std::size_t>(s - P0)];
    }

    const auto remap_idx = [&](int idx, int delta) -> int {
      if (idx < P0) return idx;
      if (idx < base_sup) return frontier_remap[static_cast<std::size_t>(idx - P0)];
      return idx + delta;
    };

    // パス 2: 葉ジョブ・面片・境界・予約域を厳密 DFS 順でマージ＆リマップ
    int dst_frag = plan->frag_used;
    int dst_bound = plan->bound_used;
    int dst_leaf = 0;
    for (int t = 0; t < nt; ++t) {
      if (!tasks[static_cast<std::size_t>(t)].is_frontier) {
        ember::CellLeafJob out_lf = tasks[static_cast<std::size_t>(t)];
        for (int k = 0; k < 6; ++k) out_lf.box.face[k] = remap_idx(out_lf.box.face[k], 0);
        for (int fi = 0; fi < out_lf.frag_count; ++fi) {
          const SoupFace& sf = cw->frag[out_lf.frag_begin + fi];
          const int b_off = static_cast<int>(sf.bounds.kind - cw->bkind);
          for (int j = 0; j < sf.bounds.count; ++j) {
            if (cw->bkind[b_off + j] == BoundKind::support)
              cw->bindex[b_off + j] = remap_idx(cw->bindex[b_off + j], 0);
            if (cw->bref[b_off + j].kind == BoundKind::support) {
              cw->bref[b_off + j].index = remap_idx(cw->bref[b_off + j].index, 0);
              cw->bref[b_off + j].index_neg = remap_idx(cw->bref[b_off + j].index_neg, 0);
            }
          }
        }
        leaves[dst_leaf++] = out_lf;
        continue;
      }

      const SubtreeResult& sr = sub_res[static_cast<std::size_t>(t)];
      const int delta = sub_delta[static_cast<std::size_t>(t)];
      for (int g = 0; g < reserve_groups; ++g) {
        if (sr.reserve_dirty[static_cast<std::size_t>(g)] != 0) {
          for (int k = 0; k < 3; ++k) {
            pools->supports[R0 + 3 * g + k] =
                sr.reserve_planes[static_cast<std::size_t>(3 * g + k)];
          }
        }
      }

      for (std::size_t li = 0; li < sr.leaves.size(); ++li) {
        ember::CellLeafJob out_lf = sr.leaves[li];
        out_lf.is_frontier = false;
        for (int k = 0; k < 6; ++k) out_lf.box.face[k] = remap_idx(out_lf.box.face[k], delta);
        const int lf_dst_fb = dst_frag;
        for (int fi = 0; fi < out_lf.frag_count; ++fi) {
          const std::size_t sfi = static_cast<std::size_t>(out_lf.frag_begin + fi);
          SoupFace sf = sr.frags[sfi];
          const int bc = sf.bounds.count;
          const int sbo = sr.frag_bound_off[sfi];
          const int dbo = dst_bound;
          for (int j = 0; j < bc; ++j) {
            const BoundKind bk = sr.bkind[static_cast<std::size_t>(sbo + j)];
            int bi = sr.bindex[static_cast<std::size_t>(sbo + j)];
            if (bk == BoundKind::support) bi = remap_idx(bi, delta);
            CutPlaneRef br = sr.bref[static_cast<std::size_t>(sbo + j)];
            if (br.kind == BoundKind::support) {
              br.index = remap_idx(br.index, delta);
              br.index_neg = remap_idx(br.index_neg, delta);
            }
            cw->bkind[dst_bound] = bk;
            cw->bindex[dst_bound] = bi;
            cw->bref[dst_bound] = br;
            ++dst_bound;
          }
          sf.bounds.kind = &cw->bkind[dbo];
          sf.bounds.index = &cw->bindex[dbo];
          sf.bounds.edges = pools->edges;
          sf.bounds.supports = pools->supports;
          cw->frag[dst_frag] = sf;
          if (cw->frag_aabb != nullptr) cw->frag_aabb[dst_frag] = sr.frag_aabbs[sfi];
          ++dst_frag;
        }
        out_lf.frag_begin = lf_dst_fb;
        leaves[dst_leaf++] = out_lf;
      }
    }

    pools->support_count = dst_sup;
    work->ws.store.prefix_count = dst_sup;
    work->ws.store.used = dst_sup;
    plan->support_count = dst_sup;
    plan->leaf_count = dst_leaf;
    plan->frag_used = dst_frag;
    plan->bound_used = dst_bound;

    cd->cells = tot_cells;
    cd->splits = tot_splits;
    cd->leaves = tot_leaves;
    cd->early_discarded = tot_early;
    cd->fragments_made = tot_frags_made;
    cd->bounds_made = tot_bounds_made;
    cd->depth_seen = max_depth_seen;
    cd->split_separating = tot_sep;
    cd->split_fallback = tot_fb;
    cd->candidates_tried = tot_cand;
#ifdef EMBER_TOOL_TEST_FAULTS
    test_parallel_tree_ok_count().fetch_add(1, std::memory_order_relaxed);
#endif
    return ParallelTreeOutcome::ok;
  } catch (const std::length_error&) {
    return ParallelTreeOutcome::fallback_serial;
  } catch (const std::bad_alloc&) {
    return ParallelTreeOutcome::fallback_serial;
  }
}

inline Exit execute_collected_leaves(const std::vector<ember::CellLeafJob>& leaves,
                                     const ember::CellTreePlan& plan,
                                     const ember::CellDiagnostics& cd, ember::BoolOp op,
                                     bool dry_run, const CandidateBudget& budget, int num_threads,
                                     const ember::InputAssumptions& assumptions,
                                     const SupportPlane& sproto, const ember::CellWork& cw,
                                     BooleanArena* arena, ember::PlanePools* pools,
                                     ember::OutputSoup* out, Failure* fail, RunOutput* ro,
                                     bool use_gpu);

inline Exit compute_cells_one_pass(const ember::MeshInput& A, const ember::MeshInput& B,
                                   ember::BoolOp op, bool dry_run, const CandidateBudget& budget,
                                   int num_threads, const ember::InputAssumptions& assumptions,
                                   BooleanArena* arena, ember::PlanePools* pools,
                                   ember::BooleanWork* work, ember::OutputSoup* out, Failure* fail,
                                   RunOutput* ro, bool use_gpu = false) {
  ember::CellWork cw;
  ember::CellDiagnostics cd;
  ember::CellFailure cf;
  ember::cell_failure_reset(&cf);
  // ★ 旧 whole_execute と同じく、セル木構築・空入力早期成功より前に op の有効性を検証する
  if (op != ember::BoolOp::unite && op != ember::BoolOp::intersect &&
      op != ember::BoolOp::subtract) {
    adopt_cell(fail, ember::CellError::invalid_input, cf);
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  arena->bind(pools, work, out);
  arena->bind_cells(&cw);

  const ember::CellLimits& clim = arena->cell_limits();
  const long long max_leaves_ll = (static_cast<long long>(clim.max_cells) + 1) / 2;
  if (max_leaves_ll < 1 || max_leaves_ll > 0x7fffffffLL) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
  Fallible<SupportPlane, PlaneEntryError> sp = detail::proto_support();
  if (!sp.ok()) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
  const SupportPlane sproto = sp.value();

  std::vector<ember::CellLeafJob> leaves;
  try {
    leaves.assign(static_cast<std::size_t>(max_leaves_ll), ember::CellLeafJob(sproto));
  } catch (const std::length_error&) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  } catch (const std::bad_alloc&) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }

  // 1. セル木分割・葉ジョブ収集（1 回のみ。op 付きで EMBER §4.5.2 早期棄却を有効化）
  //    Track I-3: 複数スレッドかつ十分大きい入力では EMBER §4.5.4 並列木分割を実行し、
  //    全平面・葉順序・予約域を直列 DFS とビット完全一致でマージする（異常・上限超過時は直列へフォールバック）。
  ember::CellTreePlan plan;
  bool tree_built = false;
  if (num_threads > 1 && (static_cast<long long>(A.count) + B.count) >= 512 &&
      clim.max_depth >= 4) {
    const ParallelTreeOutcome po = build_leaves_parallel_tree(
        A, B, op, num_threads, clim, budget, sproto, pools, work, &cw, leaves.data(),
        static_cast<int>(leaves.size()), &plan, &cd, &cf);
    if (po == ParallelTreeOutcome::fp_env_failed) {
      if (fail != nullptr) fail->code = Exit::bad_quantize;
      return Exit::bad_quantize;
    }
    if (po == ParallelTreeOutcome::ok) {
      tree_built = true;
    } else {
      arena->bind(pools, work, out);
      arena->bind_cells(&cw);
      ember::cell_diag_reset(&cd);
      ember::cell_failure_reset(&cf);
    }
  }
  if (!tree_built) {
    Fallible<int, ember::CellError> built = ember::whole_build_leaves(
        A, B, op, clim, budget, pools, work, &cw, leaves.data(), static_cast<int>(leaves.size()),
        &plan, &cd, &cf);
    if (!built.ok()) {
      adopt_cell(fail, cell_error_of(built), cf);
      out->poly_count = 0;
      out->bound_count = 0;
      const Exit e = exit_of_cell(built, cf);
      if (fail != nullptr) fail->code = e;
      return e;
    }
  }
  return execute_collected_leaves(leaves, plan, cd, op, dry_run, budget, num_threads, assumptions,
                                  sproto, cw, arena, pools, out, fail, ro, use_gpu);
}

inline Exit execute_collected_leaves(const std::vector<ember::CellLeafJob>& leaves,
                                     const ember::CellTreePlan& plan,
                                     const ember::CellDiagnostics& cd, ember::BoolOp op,
                                     bool dry_run, const CandidateBudget& budget, int num_threads,
                                     const ember::InputAssumptions& assumptions,
                                     const SupportPlane& sproto, const ember::CellWork& cw,
                                     BooleanArena* arena, ember::PlanePools* pools,
                                     ember::OutputSoup* out, Failure* fail, RunOutput* ro,
                                     bool use_gpu) {
  const ember::CellLimits& clim = arena->cell_limits();
  // 2. 葉実行（1 パス・GPU+CPU フォールバック、または CPU 並列/直列）
  const int leaf_count = plan.leaf_count;
  {
    int max_lf = 0;
    for (int L = 0; L < leaf_count; ++L) {
      if (leaves[static_cast<std::size_t>(L)].frag_count > max_lf) {
        max_lf = leaves[static_cast<std::size_t>(L)].frag_count;
      }
    }
    ro->stage2.max_leaf_frags = max_lf;
    ro->stage2.support_planes_used = plan.support_count;
    ro->stage2.support_planes_cap = pools->support_capacity;
    ro->stage2.edge_planes_used = plan.edge_count;
    ro->stage2.edge_planes_cap = pools->edge_capacity;
    ro->stage2.frag_used = plan.frag_used;
    ro->stage2.frag_cap = cw.frag_capacity;
    ro->stage2.bound_used = plan.bound_used;
    ro->stage2.bound_cap = cw.bound_capacity;
    ro->stage2.leaf_threshold_used = clim.leaf_threshold;
  }
  std::vector<LeafResult> results;
  if (leaf_count > 0) {
    try {
      results.resize(static_cast<std::size_t>(leaf_count));
    } catch (const std::length_error&) {
      if (fail != nullptr) fail->code = Exit::alloc;
      return Exit::alloc;
    } catch (const std::bad_alloc&) {
      if (fail != nullptr) fail->code = Exit::alloc;
      return Exit::alloc;
    }

    std::vector<int> cpu_leaf_indices;
    bool gpu_dispatched = false;
#ifdef EMBER_ENABLE_CUDA
    if (use_gpu && ember_cuda::cuda_is_available()) {
      try {
        using Clock = std::chrono::steady_clock;
        const auto t_pack0 = Clock::now();
        std::vector<ember::GpuSupportPlane> h_sups(static_cast<std::size_t>(plan.support_count));
        std::vector<ember::GpuEdgePlane> h_edgs(static_cast<std::size_t>(plan.edge_count));
        std::vector<ember::GpuLeafTask> h_leaves(static_cast<std::size_t>(leaf_count));
        std::vector<std::uint8_t> h_lmode(static_cast<std::size_t>(leaf_count), 0);
        std::vector<int> leaf_frag_off(static_cast<std::size_t>(leaf_count) + 1u, 0);
        std::vector<int> leaf_bound_off(static_cast<std::size_t>(leaf_count) + 1u, 0);
        int total_frags = 0;
        int total_bounds = 0;
        for (int L = 0; L < leaf_count; ++L) {
          leaf_frag_off[static_cast<std::size_t>(L)] = total_frags;
          leaf_bound_off[static_cast<std::size_t>(L)] = total_bounds;
          const ember::CellLeafJob& job = leaves[static_cast<std::size_t>(L)];
          total_frags += job.frag_count;
          for (int fi = 0; fi < job.frag_count; ++fi) {
            total_bounds += cw.frag[job.frag_begin + fi].bounds.count;
          }
        }
        leaf_frag_off[static_cast<std::size_t>(leaf_count)] = total_frags;
        leaf_bound_off[static_cast<std::size_t>(leaf_count)] = total_bounds;

        std::vector<ember::GpuFragMeta> h_frags(static_cast<std::size_t>(total_frags));
        std::vector<ember::GpuAabb> h_aabbs(static_cast<std::size_t>(total_frags));
        std::vector<std::int32_t> h_fleaf(static_cast<std::size_t>(total_frags));
        std::vector<std::int32_t> h_flocal(static_cast<std::size_t>(total_frags));
        std::vector<std::uint8_t> h_bk(static_cast<std::size_t>(total_bounds));
        std::vector<std::int32_t> h_bi(static_cast<std::size_t>(total_bounds));

        int pack_workers =
            (num_threads > 1 && (plan.support_count + total_frags) >= 4096) ? num_threads : 1;
        auto pack_worker = [&](int wid) {
          const int s0 = static_cast<int>((static_cast<long long>(plan.support_count) * wid) /
                                          pack_workers);
          const int s1 = static_cast<int>(
              (static_cast<long long>(plan.support_count) * (wid + 1)) / pack_workers);
          for (int i = s0; i < s1; ++i) {
            h_sups[static_cast<std::size_t>(i)] = ember::pack_support_plane(pools->supports[i]);
          }
          const int e0 =
              static_cast<int>((static_cast<long long>(plan.edge_count) * wid) / pack_workers);
          const int e1 = static_cast<int>((static_cast<long long>(plan.edge_count) * (wid + 1)) /
                                          pack_workers);
          for (int i = e0; i < e1; ++i) {
            h_edgs[static_cast<std::size_t>(i)] = ember::pack_edge_plane(pools->edges[i]);
          }
          const int l0 =
              static_cast<int>((static_cast<long long>(leaf_count) * wid) / pack_workers);
          const int l1 =
              static_cast<int>((static_cast<long long>(leaf_count) * (wid + 1)) / pack_workers);
          for (int L = l0; L < l1; ++L) {
            const ember::CellLeafJob& job = leaves[static_cast<std::size_t>(L)];
            int f_dst = leaf_frag_off[static_cast<std::size_t>(L)];
            int b_dst = leaf_bound_off[static_cast<std::size_t>(L)];
            ember::GpuLeafTask gt = ember::pack_leaf_task(job);
            gt.frag_begin = static_cast<std::int32_t>(f_dst);
            h_leaves[static_cast<std::size_t>(L)] = gt;

            bool all_a = true;
            bool all_b = true;
            for (int fi = 0; fi < job.frag_count; ++fi) {
              const SoupFace& sf = cw.frag[job.frag_begin + fi];
              if (sf.id < plan.faces_a) all_b = false;
              else all_a = false;

              ember::GpuFragMeta fm;
              fm.support_index = sf.support_index;
              fm.bound_begin = static_cast<std::int32_t>(b_dst);
              fm.bound_count = sf.bounds.count;
              fm.mesh_id = (sf.id < plan.faces_a) ? 0 : 1;
              fm.orig_id = static_cast<std::int64_t>(sf.id);
              fm.dw[0] = sf.dw[0];
              fm.dw[1] = sf.dw[1];
              h_frags[static_cast<std::size_t>(f_dst)] = fm;
              if (cw.frag_aabb != nullptr) {
                h_aabbs[static_cast<std::size_t>(f_dst)] =
                    ember::pack_aabb(cw.frag_aabb[job.frag_begin + fi]);
              } else {
                ember::GpuAabb ua = {{0, 0, 0}, {0, 0, 0}, 0, 0};
                h_aabbs[static_cast<std::size_t>(f_dst)] = ua;
              }
              h_fleaf[static_cast<std::size_t>(f_dst)] = L;
              h_flocal[static_cast<std::size_t>(f_dst)] = fi;
              for (int j = 0; j < sf.bounds.count; ++j) {
                h_bk[static_cast<std::size_t>(b_dst)] = static_cast<std::uint8_t>(sf.bounds.kind[j]);
                h_bi[static_cast<std::size_t>(b_dst)] = sf.bounds.index[j];
                ++b_dst;
              }
              ++f_dst;
            }
            const bool use_nsi = (job.frag_count > 0) &&
                                 ((all_a && assumptions.nsi_a) || (all_b && assumptions.nsi_b));
            const bool use_nnc =
                use_nsi && ((all_a && assumptions.nnc_a) || (all_b && assumptions.nnc_b));
            h_lmode[static_cast<std::size_t>(L)] = use_nnc ? 2 : (use_nsi ? 1 : 0);
          }
        };
        if (pack_workers <= 1) {
          pack_worker(0);
        } else {
          bool pack_spawn_failed = false;
          try {
            std::vector<std::thread> pthreads;
            ThreadJoiner pjoiner{pthreads};
            pthreads.reserve(static_cast<std::size_t>(pack_workers));
            for (int w = 0; w < pack_workers; ++w) pthreads.emplace_back(pack_worker, w);
          } catch (const std::system_error&) {
            pack_spawn_failed = true;
          }
          if (pack_spawn_failed) {
            pack_workers = 1;
            pack_worker(0);
          }
        }

        ember::GpuLeafBatchView view;
        view.supports = h_sups.empty() ? nullptr : h_sups.data();
        view.support_count = static_cast<int>(h_sups.size());
        view.edges = h_edgs.empty() ? nullptr : h_edgs.data();
        view.edge_count = static_cast<int>(h_edgs.size());
        view.frags = h_frags.empty() ? nullptr : h_frags.data();
        view.frag_aabbs = h_aabbs.empty() ? nullptr : h_aabbs.data();
        view.frag_count = static_cast<int>(h_frags.size());
        view.bound_kind = h_bk.empty() ? nullptr : h_bk.data();
        view.bound_index = h_bi.empty() ? nullptr : h_bi.data();
        view.bound_index_neg = nullptr;
        view.bound_count = static_cast<int>(h_bk.size());
        view.leaves = h_leaves.data();
        view.leaf_count = leaf_count;

        const auto t_pack1 = Clock::now();
        ember_cuda::CudaLeafBatchOutput gpu_out;
        ember_cuda::CudaStats gpu_st;
        std::string cuda_err;
        if (ember_cuda::cuda_run_leaf_batch(view, h_fleaf.empty() ? nullptr : h_fleaf.data(),
                                            h_flocal.empty() ? nullptr : h_flocal.data(),
                                            h_lmode.data(), op, &gpu_out, &gpu_st, &cuda_err)) {
          const auto t_unp0 = Clock::now();
          // Bucket general/NSI GPU polygons by leaf_id with strict bounds & index validation
          std::vector<std::vector<std::size_t>> leaf_buckets(static_cast<std::size_t>(leaf_count));
          const bool bound_sizes_match =
              (gpu_out.bound_kind.size() == gpu_out.bound_index.size());
          if (!bound_sizes_match) {
            for (int L = 0; L < leaf_count; ++L) {
              if (h_lmode[static_cast<std::size_t>(L)] != 2) {
                gpu_out.leaf_fallback[static_cast<std::size_t>(L)] = 1;
              }
            }
          }
          const std::size_t b_total = bound_sizes_match ? gpu_out.bound_kind.size() : 0;
          for (std::size_t pi = 0; pi < gpu_out.polys.size(); ++pi) {
            const ember_cuda::CudaLeafOutPoly& gp = gpu_out.polys[pi];
            if (gp.leaf_id < 0 || gp.leaf_id >= leaf_count) continue;
            const std::size_t lu = static_cast<std::size_t>(gp.leaf_id);
            if (gpu_out.leaf_fallback[lu] != 0) continue;
            bool poly_valid = (gp.support_index >= 0 && gp.support_index < plan.support_count &&
                               gp.bounds_begin >= 0 && gp.bounds_count >= 3 &&
                               static_cast<std::size_t>(gp.bounds_begin) <= b_total &&
                               static_cast<std::size_t>(gp.bounds_count) <=
                                   b_total - static_cast<std::size_t>(gp.bounds_begin));
            if (poly_valid) {
              for (int j = 0; j < gp.bounds_count; ++j) {
                const std::size_t bi_pos = static_cast<std::size_t>(gp.bounds_begin + j);
                const std::uint8_t bk = gpu_out.bound_kind[bi_pos];
                const std::int32_t bi = gpu_out.bound_index[bi_pos];
                if (bk > 1) {
                  poly_valid = false;
                  break;
                }
                const int lim = (bk == 0) ? plan.edge_count : plan.support_count;
                if (bi < 0 || bi >= lim) {
                  poly_valid = false;
                  break;
                }
              }
            }
            if (!poly_valid) {
              gpu_out.leaf_fallback[lu] = 1;
              continue;
            }
            leaf_buckets[lu].push_back(pi);
          }

          const long long kIntMaxLL = static_cast<long long>(std::numeric_limits<int>::max());
          int gpu_solved_cnt = 0;
          for (int L = 0; L < leaf_count; ++L) {
            const std::size_t lu = static_cast<std::size_t>(L);
            if (gpu_out.leaf_fallback[lu] != 0) {
              cpu_leaf_indices.push_back(L);
              continue;
            }
            LeafResult& lr = results[lu];
            lr.ok = true;
            lr.poly_count = 0;
            lr.bound_count = 0;
            lr.polys.clear();
            lr.bound_kind.clear();
            lr.bound_index.clear();

            if (h_lmode[lu] == 2) {
              const std::int8_t vd = gpu_out.nnc_verdict[lu];
              if (vd < 0 || vd > 2) {
                lr.ok = false;
                cpu_leaf_indices.push_back(L);
                continue;
              }
              if (vd != 0) {
                const bool flip = (vd == 2);
                const ember::CellLeafJob& job = leaves[lu];
                long long tot_b_ll = 0;
                for (int fi = 0; fi < job.frag_count; ++fi)
                  tot_b_ll += cw.frag[job.frag_begin + fi].bounds.count;
                if (tot_b_ll > kIntMaxLL) {
                  lr.ok = false;
                  cpu_leaf_indices.push_back(L);
                  continue;
                }
                const int tot_b = static_cast<int>(tot_b_ll);
                lr.poly_count = job.frag_count;
                lr.bound_count = tot_b;
                if (!dry_run) {
                  lr.polys.reserve(static_cast<std::size_t>(job.frag_count));
                  lr.bound_kind.reserve(static_cast<std::size_t>(tot_b));
                  lr.bound_index.reserve(static_cast<std::size_t>(tot_b));
                  int boff = 0;
                  for (int fi = 0; fi < job.frag_count; ++fi) {
                    const SoupFace& sf = cw.frag[job.frag_begin + fi];
                    ember::OutputPolygon op_rec;
                    op_rec.support_index = flip ? (sf.support_index ^ 1) : sf.support_index;
                    op_rec.bounds_begin = boff;
                    op_rec.bounds_count = sf.bounds.count;
                    lr.polys.push_back(op_rec);
                    for (int j = 0; j < sf.bounds.count; ++j) {
                      const int src = flip ? (sf.bounds.count - 1 - j) : j;
                      lr.bound_kind.push_back(sf.bounds.kind[src]);
                      lr.bound_index.push_back(sf.bounds.index[src]);
                    }
                    boff += sf.bounds.count;
                  }
                }
              }
              ++gpu_solved_cnt;
            } else {
              auto& bkt = leaf_buckets[lu];
              std::sort(bkt.begin(), bkt.end(), [&](std::size_t a_i, std::size_t b_i) {
                const auto& pa = gpu_out.polys[a_i];
                const auto& pb = gpu_out.polys[b_i];
                if (pa.frag_local != pb.frag_local) return pa.frag_local < pb.frag_local;
                return pa.sub_idx < pb.sub_idx;
              });
              long long tot_b_ll = 0;
              for (std::size_t pi : bkt) tot_b_ll += gpu_out.polys[pi].bounds_count;
              if (bkt.size() > static_cast<std::size_t>(kIntMaxLL) || tot_b_ll > kIntMaxLL) {
                lr.ok = false;
                cpu_leaf_indices.push_back(L);
                continue;
              }
              const int tot_b = static_cast<int>(tot_b_ll);
              lr.poly_count = static_cast<int>(bkt.size());
              lr.bound_count = tot_b;
              if (!dry_run && !bkt.empty()) {
                lr.polys.reserve(bkt.size());
                lr.bound_kind.reserve(static_cast<std::size_t>(tot_b));
                lr.bound_index.reserve(static_cast<std::size_t>(tot_b));
                int boff = 0;
                for (std::size_t pi : bkt) {
                  const ember_cuda::CudaLeafOutPoly& gp = gpu_out.polys[pi];
                  ember::OutputPolygon op_rec;
                  op_rec.support_index = gp.support_index;
                  op_rec.bounds_begin = boff;
                  op_rec.bounds_count = gp.bounds_count;
                  lr.polys.push_back(op_rec);
                  for (int j = 0; j < gp.bounds_count; ++j) {
                    const std::size_t bi_pos = static_cast<std::size_t>(gp.bounds_begin + j);
                    lr.bound_kind.push_back(static_cast<BoundKind>(gpu_out.bound_kind[bi_pos]));
                    lr.bound_index.push_back(gpu_out.bound_index[bi_pos]);
                  }
                  boff += gp.bounds_count;
                }
              }
              ++gpu_solved_cnt;
            }
          }
          const auto t_unp1 = Clock::now();
          ro->used_gpu = true;
          ro->gpu.device_name = gpu_st.device_name;
          ro->gpu.total_leaves = leaf_count;
          ro->gpu.gpu_leaves = gpu_solved_cnt;
          ro->gpu.fallback_leaves = static_cast<int>(cpu_leaf_indices.size());
          ro->gpu.total_frags = total_frags;
          ro->gpu.pack_ms = std::chrono::duration<double, std::milli>(t_pack1 - t_pack0).count();
          ro->gpu.h2d_ms = gpu_st.h2d_ms;
          ro->gpu.kernel_ms = gpu_st.kernel_ms;
          ro->gpu.d2h_ms = gpu_st.d2h_ms;
          ro->gpu.unpack_ms = std::chrono::duration<double, std::milli>(t_unp1 - t_unp0).count();
          gpu_dispatched = true;
        } else {
          ro->gpu.error_msg = cuda_err;
        }
      } catch (const std::length_error&) {
        if (fail != nullptr) fail->code = Exit::alloc;
        return Exit::alloc;
      } catch (const std::bad_alloc&) {
        if (fail != nullptr) fail->code = Exit::alloc;
        return Exit::alloc;
      }
    }
#else
    (void)use_gpu;
#endif

    const auto t_fb0 = std::chrono::steady_clock::now();
    const int cpu_job_count = gpu_dispatched ? static_cast<int>(cpu_leaf_indices.size()) : leaf_count;
    if (cpu_job_count > 0) {
      const int workers = (num_threads < cpu_job_count) ? num_threads : cpu_job_count;
      const DerivedSizes& sz = arena->sizes();
      const int mlf = clim.max_leaf_fragments;

      std::atomic<int> next_job(0);
      std::atomic<int> first_failed(leaf_count);
      std::atomic<bool> init_alloc_failed(false);
      std::atomic<bool> init_fp_failed(false);

      auto worker_fn = [&]() {
        try {
          if (check_fp_environment() != FpEnvError::ok) {
            init_fp_failed.store(true, std::memory_order_release);
            record_min_failed(&first_failed, 0);
            return;
          }
          LeafWorkerScratch scratch;
          scratch.init(*pools, plan, sz, mlf, dry_run, sproto);
          while (true) {
            const int jpos = next_job.fetch_add(1, std::memory_order_relaxed);
            if (jpos >= cpu_job_count) break;
            const int idx = gpu_dispatched ? cpu_leaf_indices[static_cast<std::size_t>(jpos)] : jpos;
            if (idx >= first_failed.load(std::memory_order_acquire)) break;
            try {
              run_single_leaf_adaptive(leaves[static_cast<std::size_t>(idx)], plan, op, dry_run,
                                       budget, assumptions, cw, *pools, sz, mlf, &scratch,
                                       &results[static_cast<std::size_t>(idx)]);
            } catch (const std::length_error&) {
              results[static_cast<std::size_t>(idx)].alloc_failed = true;
              results[static_cast<std::size_t>(idx)].ok = false;
            } catch (const std::bad_alloc&) {
              results[static_cast<std::size_t>(idx)].alloc_failed = true;
              results[static_cast<std::size_t>(idx)].ok = false;
            }
            if (!results[static_cast<std::size_t>(idx)].ok) {
              record_min_failed(&first_failed, idx);
              break;
            }
          }
        } catch (const std::length_error&) {
          init_alloc_failed.store(true, std::memory_order_release);
          record_min_failed(&first_failed, 0);
        } catch (const std::bad_alloc&) {
          init_alloc_failed.store(true, std::memory_order_release);
          record_min_failed(&first_failed, 0);
        }
      };

      if (workers <= 1) {
        worker_fn();
      } else {
        std::vector<std::thread> pool_threads;
        bool spawn_failed = false;
        {
          ThreadJoiner joiner{pool_threads};
          try {
            pool_threads.reserve(static_cast<std::size_t>(workers));
            for (int w = 0; w < workers; ++w) pool_threads.emplace_back(worker_fn);
          } catch (const std::system_error&) {
            spawn_failed = true;
            record_min_failed(&first_failed, 0);
          } catch (const std::length_error&) {
            spawn_failed = true;
            record_min_failed(&first_failed, 0);
          } catch (const std::bad_alloc&) {
            spawn_failed = true;
            record_min_failed(&first_failed, 0);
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
        const LeafResult& lr = results[static_cast<std::size_t>(failed_idx)];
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
        out->poly_count = 0;
        out->bound_count = 0;
        const Exit e = exit_of_cell_error(ember::CellError::leaf_failed, lcf);
        if (fail != nullptr) fail->code = e;
        return e;
      }
    }
    if (gpu_dispatched) {
      const auto t_fb1 = std::chrono::steady_clock::now();
      ro->gpu.fallback_ms = std::chrono::duration<double, std::milli>(t_fb1 - t_fb0).count();
    }
  }

  // 3. 全葉成功後に診断を公開し、全葉の件数を合算
  ro->cells = cd;
  ro->used_cells = true;
  const int kIntMax = std::numeric_limits<int>::max();
  long long total_polys = 0;
  long long total_bounds = 0;
  for (int i = 0; i < leaf_count; ++i) {
    total_polys += results[static_cast<std::size_t>(i)].poly_count;
    total_bounds += results[static_cast<std::size_t>(i)].bound_count;
    if (total_polys > kIntMax - 1 || total_bounds > kIntMax - 1) {
      BooleanArena::invalidate(out);
      if (fail != nullptr) fail->code = Exit::alloc;
      return Exit::alloc;
    }
  }
  ro->counts.poly_count = static_cast<int>(total_polys);
  ro->counts.bound_count = static_cast<int>(total_bounds);
  if (dry_run) return Exit::ok;

  // 4. 出力領域を確保し、out のみ再 bind（pools の support_count / edge_count は維持）
  ArenaError ae = ArenaError::not_reserved;
  if (!arena->reserve_output(ro->counts, &ae)) {
    BooleanArena::invalidate(out);
#ifdef EMBER_TOOL_TEST_FAULTS
    observed_output() = *out;
#endif
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
  arena->bind(nullptr, nullptr, out);
  out->poly_capacity = ro->counts.poly_count;
  out->bound_capacity = ro->counts.bound_count;

  // 5. 葉番号昇順で決定的に連結
  int p_off = 0;
  int b_off = 0;
  for (int i = 0; i < leaf_count; ++i) {
    const LeafResult& lr = results[static_cast<std::size_t>(i)];
    if (lr.poly_count != static_cast<int>(lr.polys.size()) ||
        lr.bound_count != static_cast<int>(lr.bound_kind.size()) ||
        lr.bound_count != static_cast<int>(lr.bound_index.size())) {
      BooleanArena::invalidate(out);
      if (fail != nullptr) {
        fail->code = Exit::scan_mismatch;
        fail->has_stage = true;
        fail->stage = ember::BooleanStage::finalize;
      }
      return Exit::scan_mismatch;
    }
    for (int k = 0; k < lr.poly_count; ++k) {
      ember::OutputPolygon p = lr.polys[static_cast<std::size_t>(k)];
      p.bounds_begin += b_off;
      out->polys[p_off + k] = p;
    }
    for (int k = 0; k < lr.bound_count; ++k) {
      out->bound_kind[b_off + k] = lr.bound_kind[static_cast<std::size_t>(k)];
      out->bound_index[b_off + k] = lr.bound_index[static_cast<std::size_t>(k)];
    }
    p_off += lr.poly_count;
    b_off += lr.bound_count;
  }
  out->poly_count = p_off;
  out->bound_count = b_off;
  if (out->poly_count != ro->counts.poly_count || out->bound_count != ro->counts.bound_count) {
    BooleanArena::invalidate(out);
    if (fail != nullptr) {
      fail->code = Exit::scan_mismatch;
      fail->has_stage = true;
      fail->stage = ember::BooleanStage::finalize;
    }
    return Exit::scan_mismatch;
  }
  return Exit::ok;
}

inline Exit finalize_outputs(const ember::OutputSoup& out, const ember::PlanePools& pools,
                             const Transform& tr, int count_a, int count_b, int vwork_cap,
                             bool binary_out, bool want_obj, bool triangulate, bool want_stl,
                             Failure* fail, RunOutput* ro) {
  ro->is_binary_exact = binary_out;
  const bool exact_ok = binary_out
                            ? build_exact_binary(out, pools, tr, count_a, count_b, &ro->exact_text)
                            : build_exact_text(out, pools, tr, count_a, count_b, &ro->exact_text);
  if (!exact_ok) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  if (want_obj || want_stl) {
    int cap = (vwork_cap < 16) ? 16 : vwork_cap;
    for (int i = 0; i < out.poly_count; ++i) {
      if (out.polys[i].bounds_count > cap) cap = out.polys[i].bounds_count;
    }
    std::vector<VertexSlot> vwork(static_cast<std::size_t>(cap), VertexSlot());
    if (want_obj) {
      if (!build_approx_obj(out, pools, tr, &vwork, &ro->obj_text, triangulate)) {
        if (fail != nullptr) fail->code = Exit::internal_contract;
        return Exit::internal_contract;
      }
    }
    if (want_stl) {
      if (!build_approx_stl_binary(out, pools, tr, &vwork, &ro->stl_bytes)) {
        if (fail != nullptr) fail->code = Exit::internal_contract;
        return Exit::internal_contract;
      }
    }
  }
  return Exit::ok;
}

}  // namespace detail_run

// 量子化済みの 2 メッシュを回して、厳密表現の文字列まで作る（明示予算・スレッド数・入力仮定指定版）。
// ★ 保存はしない（呼出側が §5.3 の順序で行う）。
inline Exit compute(const std::vector<ember::TriangleInput>& qa,
                    const std::vector<ember::TriangleInput>& qb, ember::BoolOp op, bool dry_run,
                    const Transform& tr, const CandidateBudget& budget, int num_threads,
                    BooleanArena* arena, Failure* fail, RunOutput* ro, bool want_obj,
                    const ember::InputAssumptions& assumptions = ember::InputAssumptions(),
                    bool use_gpu = false, bool binary_out = false, bool triangulate = false,
                    bool want_stl = false) {
  failure_reset(fail);
  if (arena == nullptr || ro == nullptr || num_threads < 1 || num_threads > kMaxCliThreads) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  ro->counts.poly_count = 0;
  ro->counts.bound_count = 0;
  ember::cell_diag_reset(&ro->cells);
  ro->used_cells = false;
  ro->used_gpu = false;
  ro->gpu = GpuTelemetry{};
  ro->stage2 = Stage2Telemetry{};
  ro->exact_text.clear();
  ro->obj_text.clear();
  ro->stl_bytes.clear();
  ro->is_binary_exact = binary_out;

  ember::MeshInput A, B;
  A.tris = qa.empty() ? nullptr : qa.data();
  A.count = static_cast<int>(qa.size());
  B.tris = qb.empty() ? nullptr : qb.data();
  B.count = static_cast<int>(qb.size());

  ember::PlanePools pools;
  ember::BooleanWork work;
  ember::OutputSoup out;

  const bool use_cells = arena->cells();
  if (use_cells) {
    const Exit ce = detail_run::compute_cells_one_pass(A, B, op, dry_run, budget, num_threads,
                                                       assumptions, arena, &pools, &work, &out,
                                                       fail, ro, use_gpu);
    if (ce != Exit::ok) return ce;
    if (dry_run) return Exit::ok;
  } else {
    ember::BooleanDiagnostics diag;
    ember::BooleanFailure bf;
    // 1. bind（第 1 走査用）
    arena->bind(&pools, &work, &out);
    // 2. 計数
    Fallible<ember::BooleanCounts, ember::BooleanError> c =
        ember::boolean_count(A, B, op, budget, &pools, &work, &diag, &bf, assumptions);
    if (!c.ok()) {
      adopt(fail, bf);
      const Exit e = exit_of_result(c);
      if (fail != nullptr) fail->code = e;
      return e;
    }
    ro->counts = c.value();
    if (dry_run) return Exit::ok;  // ★ 何も書かない

    // 3. 数えた分だけ確保し直す
    ArenaError ae = ArenaError::not_reserved;
    if (!arena->reserve_output(ro->counts, &ae)) {
      BooleanArena::invalidate(&out);
#ifdef EMBER_TOOL_TEST_FAULTS
      observed_output() = out;
#endif
      if (fail != nullptr) fail->code = Exit::alloc;
      return Exit::alloc;
    }
    // 4. ★ bind をもう一度（新しいポインタと容量を渡し直す）
    arena->bind(&pools, &work, &out);
    out.poly_capacity = ro->counts.poly_count;
    out.bound_capacity = ro->counts.bound_count;
    // 5. 充填と公開
    Fallible<ember::BooleanCounts, ember::BooleanError> r = ember::boolean_publish(
        A, B, op, budget, ro->counts, &pools, &work, &out, &diag, &bf, assumptions);
    if (!r.ok()) {
      adopt(fail, bf);
      const Exit e = exit_of_result(r);
      if (fail != nullptr) fail->code = e;
      return e;
    }
  }

  return detail_run::finalize_outputs(out, pools, tr, A.count, B.count,
                                      arena->sizes().leaf_bounds, binary_out, want_obj,
                                      triangulate, want_stl, fail, ro);
}

// EMBER §6 反復 CSG: 厳密凸多角形スープ（--a-soup / --b-soup / 混合入力）の再量子化なし演算。
inline Exit compute_exact_soups(const LoadedExactSoup& sa, const LoadedExactSoup& sb,
                                ember::BoolOp op, bool dry_run, const CandidateBudget& budget,
                                int leaf_threshold, int max_depth, int num_threads, Failure* fail,
                                RunOutput* ro, bool want_obj,
                                const ember::InputAssumptions& assumptions =
                                    ember::InputAssumptions(),
                                bool use_gpu = false, bool binary_out = false,
                                bool triangulate = false, bool want_stl = false) {
  failure_reset(fail);
  if (ro == nullptr || num_threads < 1 || num_threads > kMaxCliThreads || leaf_threshold < 1 ||
      max_depth < 1 || max_depth > ember::kCellMaxDepth) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  ro->counts.poly_count = 0;
  ro->counts.bound_count = 0;
  ember::cell_diag_reset(&ro->cells);
  ro->used_cells = false;
  ro->used_gpu = false;
  ro->gpu = GpuTelemetry{};
  ro->stage2 = Stage2Telemetry{};
  ro->exact_text.clear();
  ro->obj_text.clear();
  ro->stl_bytes.clear();
  ro->is_binary_exact = binary_out;

  if (op != ember::BoolOp::unite && op != ember::BoolOp::intersect &&
      op != ember::BoolOp::subtract) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  if (!transforms_exact_equal(sa.transform, sb.transform)) {
    if (fail != nullptr) fail->code = Exit::bad_quantize;
    return Exit::bad_quantize;
  }
  const Transform& tr = sa.transform;
  const std::size_t fa_sz = sa.polys.size();
  const std::size_t fb_sz = sb.polys.size();
  if (fa_sz > static_cast<std::size_t>(ember::kBoolArithMaxFaces) ||
      fb_sz > static_cast<std::size_t>(ember::kBoolArithMaxFaces) - fa_sz) {
    if (fail != nullptr) fail->code = Exit::too_many_faces;
    return Exit::too_many_faces;
  }
  const int fa = static_cast<int>(fa_sz);
  const int fb = static_cast<int>(fb_sz);
  const int total = fa + fb;

  if (total == 0) {
    if (dry_run) return Exit::ok;
    ember::PlanePools empty_pools = {nullptr, 0, 0, nullptr, 0, 0};
    ember::OutputSoup empty_out = {nullptr, 0, 0, nullptr, nullptr, 0, 0};
    return detail_run::finalize_outputs(empty_out, empty_pools, tr, 0, 0, 16, binary_out, want_obj,
                                        triangulate, want_stl, fail, ro);
  }

  try {
  // 1. 参照される境界平面のユニーク数と最大辺数・総境界数を集計
  int max_b = 3;
  long long root_bounds_ll = 0;
  std::vector<int> sup_map_a(sa.supports.size(), -1);
  std::vector<int> edg_map_a(sa.edges.size(), -1);
  std::vector<int> sup_map_b(sb.supports.size(), -1);
  std::vector<int> edg_map_b(sb.edges.size(), -1);
  long long uniq_sup_bounds = 0;
  long long uniq_edg_bounds = 0;

  auto scan_soup = [&](const LoadedExactSoup& s, std::vector<int>* smap, std::vector<int>* emap) {
    if (s.bound_kind.size() != s.bound_index.size()) return false;
    const std::size_t nb = s.bound_index.size();
    for (const LoadedExactPoly& lp : s.polys) {
      if (lp.support_index < 0 || static_cast<std::size_t>(lp.support_index) >= s.supports.size())
        return false;
      if (lp.bounds_count < 3 || lp.bounds_begin < 0 ||
          static_cast<std::size_t>(lp.bounds_begin) > nb ||
          static_cast<std::size_t>(lp.bounds_count) > nb - static_cast<std::size_t>(lp.bounds_begin))
        return false;
      if (lp.bounds_count > max_b) max_b = lp.bounds_count;
      root_bounds_ll += lp.bounds_count;
      for (int k = 0; k < lp.bounds_count; ++k) {
        const std::size_t j = static_cast<std::size_t>(lp.bounds_begin + k);
        const int idx = s.bound_index[j];
        if (s.bound_kind[j] == BoundKind::support) {
          if (idx < 0 || static_cast<std::size_t>(idx) >= smap->size()) return false;
          if ((*smap)[static_cast<std::size_t>(idx)] < 0) {
            (*smap)[static_cast<std::size_t>(idx)] = static_cast<int>(uniq_sup_bounds++);
          }
        } else {
          if (idx < 0 || static_cast<std::size_t>(idx) >= emap->size()) return false;
          if ((*emap)[static_cast<std::size_t>(idx)] < 0) {
            (*emap)[static_cast<std::size_t>(idx)] = static_cast<int>(uniq_edg_bounds++);
          }
        }
      }
    }
    return true;
  };
  if (!scan_soup(sa, &sup_map_a, &edg_map_a) || !scan_soup(sb, &sup_map_b, &edg_map_b)) {
    if (fail != nullptr) fail->code = Exit::bad_input;
    return Exit::bad_input;
  }
  const long long kIntMaxLL = static_cast<long long>(std::numeric_limits<int>::max());
  if (root_bounds_ll > kIntMaxLL || 2LL * uniq_sup_bounds > kIntMaxLL ||
      2LL * uniq_edg_bounds > kIntMaxLL) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
  const int root_bounds = static_cast<int>(root_bounds_ll);

  // 2. ArenaLimits を構成（セル木 1 パス・一般多角形境界数 max_b + extra 平面プール）
  ArenaLimits lim;
  lim.max_faces = total;
  lim.max_bounds_per_face = max_b;
  lim.max_depth = max_depth;
  const long long F = total;
  const long long mlf_target = static_cast<long long>(leaf_threshold) + kDefaultCliLeafHeadroom;
  const long long mlf = (F < mlf_target) ? F : mlf_target;
  const long long cells_raw = 8LL * F + 1;
  const long long max_cells =
      (cells_raw < 4095LL) ? 4095LL : ((cells_raw > 262143LL) ? 262143LL : cells_raw);
  const long long frag_raw = 32LL * F;
  const long long max_frags = (frag_raw < 65536LL) ? 65536LL : frag_raw;
  long long bound_raw = 256LL * F;
  if (bound_raw < 32LL * root_bounds_ll) bound_raw = 32LL * root_bounds_ll;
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
  lim.extra_supports = static_cast<int>(2LL * uniq_sup_bounds);
  lim.extra_edges = static_cast<int>(2LL * uniq_edg_bounds);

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

  // 3. 平面プールへ (S_f, -S_f) [0..2F-1]、参照境界の support ペア、edge ペアを配置
  auto push_sup_pair = [&](const SupportPlane& s) -> int {
    const int idx = pools.support_count;
    if (idx + 2 > pools.support_capacity) return -1;
    pools.supports[idx] = s;
    pools.supports[idx + 1] = negate_plane(s);
    pools.support_count += 2;
    return idx;
  };
  auto push_edg_pair = [&](const EdgePlane& e) -> int {
    const int idx = pools.edge_count;
    if (idx + 2 > pools.edge_capacity) return -1;
    pools.edges[idx] = e;
    pools.edges[idx + 1] = negate_plane(e);
    pools.edge_count += 2;
    return idx;
  };

  for (int i = 0; i < fa; ++i) {
    if (push_sup_pair(sa.supports[static_cast<std::size_t>(sa.polys[static_cast<std::size_t>(i)].support_index)]) < 0) {
      if (fail != nullptr) fail->code = Exit::alloc;
      return Exit::alloc;
    }
  }
  for (int i = 0; i < fb; ++i) {
    if (push_sup_pair(sb.supports[static_cast<std::size_t>(sb.polys[static_cast<std::size_t>(i)].support_index)]) < 0) {
      if (fail != nullptr) fail->code = Exit::alloc;
      return Exit::alloc;
    }
  }

  // 境界平面ペアをプールへ配置して実添字へ置換
  auto populate_maps = [&](const LoadedExactSoup& s, std::vector<int>* smap,
                           std::vector<int>* emap) -> bool {
    for (std::size_t i = 0; i < smap->size(); ++i) {
      if ((*smap)[i] >= 0) {
        const int ni = push_sup_pair(s.supports[i]);
        if (ni < 0) return false;
        (*smap)[i] = ni;
      }
    }
    for (std::size_t i = 0; i < emap->size(); ++i) {
      if ((*emap)[i] >= 0) {
        const int ni = push_edg_pair(s.edges[i]);
        if (ni < 0) return false;
        (*emap)[i] = ni;
      }
    }
    return true;
  };
  if (!populate_maps(sa, &sup_map_a, &edg_map_a) || !populate_maps(sb, &sup_map_b, &edg_map_b)) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }

  // 4. 全面の SoupFace・bkind/bindex/bref・FaceAabb を構築し全体整数 Box を算出
  std::vector<VertexSlot> vwork(static_cast<std::size_t>(max_b), VertexSlot());
  bool any_box = false;
  std::int64_t glo[3] = {0, 0, 0};
  std::int64_t ghi[3] = {0, 0, 0};
  int bpos = 0;

  auto append_faces = [&](const LoadedExactSoup& s, const std::vector<int>& smap,
                          const std::vector<int>& emap, int face_base, bool is_a) -> bool {
    for (std::size_t i = 0; i < s.polys.size(); ++i) {
      const int f = face_base + static_cast<int>(i);
      const LoadedExactPoly& lp = s.polys[i];
      const int begin = bpos;
      for (int k = 0; k < lp.bounds_count; ++k) {
        const std::size_t j = static_cast<std::size_t>(lp.bounds_begin + k);
        const BoundKind bk = s.bound_kind[j];
        const int new_idx = (bk == BoundKind::support)
                                ? smap[static_cast<std::size_t>(s.bound_index[j])]
                                : emap[static_cast<std::size_t>(s.bound_index[j])];
        cw.bkind[bpos] = bk;
        cw.bindex[bpos] = new_idx;
        cw.bref[bpos].kind = bk;
        cw.bref[bpos].index = new_idx;
        cw.bref[bpos].index_neg = new_idx + 1;
        ++bpos;
      }
      work.face_dw[2 * f + 0] = is_a ? 1 : 0;
      work.face_dw[2 * f + 1] = is_a ? 0 : 1;

      SoupFace sf;
      sf.bounds.kind = &cw.bkind[begin];
      sf.bounds.index = &cw.bindex[begin];
      sf.bounds.edges = pools.edges;
      sf.bounds.supports = pools.supports;
      sf.bounds.count = lp.bounds_count;
      sf.support_index = 2 * f;
      sf.dw = &work.face_dw[2 * f];
      sf.id = static_cast<long long>(f);
      cw.frag[f] = sf;

      Fallible<int, VertexEnumError> vr =
          enumerate_vertices(pools.supports[sf.support_index], sf.bounds, vwork.data(), max_b);
      if (!vr.ok() || vr.value() < 3) return false;
      ember::FaceAabb faabb = ember::point_aabb(vwork[0].point());
      if (!faabb.bounded) return false;
      for (int k = 1; k < vr.value(); ++k) {
        const ember::FaceAabb pa = ember::point_aabb(vwork[static_cast<std::size_t>(k)].point());
        if (!pa.bounded) return false;
        for (int c = 0; c < 3; ++c) {
          if (pa.lo[c] < faabb.lo[c]) faabb.lo[c] = pa.lo[c];
          if (pa.hi[c] > faabb.hi[c]) faabb.hi[c] = pa.hi[c];
        }
      }
      if (cw.frag_aabb != nullptr) cw.frag_aabb[f] = faabb;
      if (!any_box) {
        for (int c = 0; c < 3; ++c) {
          glo[c] = faabb.lo[c];
          ghi[c] = faabb.hi[c];
        }
        any_box = true;
      } else {
        for (int c = 0; c < 3; ++c) {
          if (faabb.lo[c] < glo[c]) glo[c] = faabb.lo[c];
          if (faabb.hi[c] > ghi[c]) ghi[c] = faabb.hi[c];
        }
      }
    }
    return true;
  };
  if (!append_faces(sa, sup_map_a, edg_map_a, 0, true) ||
      !append_faces(sb, sup_map_b, edg_map_b, fa, false)) {
    if (fail != nullptr) fail->code = Exit::bad_input;
    return Exit::bad_input;
  }

  // 5. 全体 Box の 6 面と root_ref を構成（boolean_build と同一の符号規約）
  ember::Box root_box;
  for (int c = 0; c < 3; ++c) {
    if (glo[c] < -ember::kCoordLimitV || ghi[c] > ember::kCoordLimitV) {
      if (fail != nullptr) fail->code = Exit::bad_input;
      return Exit::bad_input;
    }
    glo[c] -= 1;
    ghi[c] += 1;
    if (glo[c] < -ember::kCoordLimitV) glo[c] = -ember::kCoordLimitV;
    if (ghi[c] > ember::kCoordLimitV) ghi[c] = ember::kCoordLimitV;
    root_box.lo[c] = glo[c];
    root_box.hi[c] = ghi[c];
  }
  auto make_box_plane = [](int axis, std::int64_t val, int sgn) -> Fallible<SupportPlane, PlaneEntryError> {
    BoundedInt<2> n[3];
    for (int i = 0; i < 3; ++i) {
      if (!BoundedInt<2>::try_from_i64((i == axis) ? sgn : 0, n[i]))
        return Fallible<SupportPlane, PlaneEntryError>::failure(PlaneEntryError::out_of_range);
    }
    BoundedInt<63> d;
    if (!BoundedInt<63>::try_from_i64((sgn > 0) ? -val : val, d))
      return Fallible<SupportPlane, PlaneEntryError>::failure(PlaneEntryError::out_of_range);
    return Entry::make_plane(n[0], n[1], n[2], d);
  };
  for (int axis = 0; axis < 3; ++axis) {
    auto ph = make_box_plane(axis, ghi[axis], 1);
    auto pl = make_box_plane(axis, glo[axis], -1);
    if (!ph.ok() || !pl.ok()) {
      if (fail != nullptr) fail->code = Exit::bad_input;
      return Exit::bad_input;
    }
    if (pools.support_count + 2 > pools.support_capacity) {
      if (fail != nullptr) fail->code = Exit::alloc;
      return Exit::alloc;
    }
    root_box.face[2 * axis] = pools.support_count;
    pools.supports[pools.support_count++] = ph.value();
    root_box.face[2 * axis + 1] = pools.support_count;
    pools.supports[pools.support_count++] = pl.value();
  }
  auto rp = intersect_3_planes(pools.supports[root_box.face[1]], pools.supports[root_box.face[3]],
                               pools.supports[root_box.face[5]]);
  if (!rp.ok()) {
    if (fail != nullptr) fail->code = Exit::bad_input;
    return Exit::bad_input;
  }
  ember::DefinedPoint root_ref;
  root_ref.slot.assign(rp.value());
  root_ref.def[0] = root_box.face[1];
  root_ref.def[1] = root_box.face[3];
  root_ref.def[2] = root_box.face[5];

  // 6. セル木構築 & 葉並列/GPU 実行
  const ember::CellLimits& clim = arena.cell_limits();
  const long long max_leaves_ll = (static_cast<long long>(clim.max_cells) + 1) / 2;
  auto sp = detail::proto_support();
  if (!sp.ok() || max_leaves_ll < 1 || max_leaves_ll > kIntMaxLL) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
  const SupportPlane sproto = sp.value();
  std::vector<ember::CellLeafJob> leaves(static_cast<std::size_t>(max_leaves_ll),
                                         ember::CellLeafJob(sproto));
  ember::CellTreePlan plan;
  ember::CellDiagnostics cd;
  ember::CellFailure cf;
  Fallible<int, ember::CellError> built = ember::whole_build_leaves_preloaded(
      fa, total, root_bounds, root_box, root_ref, op, clim, budget, &pools, &work, &cw,
      leaves.data(), static_cast<int>(leaves.size()), &plan, &cd, &cf);
  if (!built.ok()) {
    adopt_cell(fail, cell_error_of(built), cf);
    const Exit e = exit_of_cell(built, cf);
    if (fail != nullptr) fail->code = e;
    return e;
  }

  const Exit ce = detail_run::execute_collected_leaves(
      leaves, plan, cd, op, dry_run, budget, num_threads, assumptions, sproto, cw, &arena, &pools,
      &out, fail, ro, use_gpu);
  if (ce != Exit::ok) return ce;
  if (dry_run) return Exit::ok;

  return detail_run::finalize_outputs(out, pools, tr, fa, fb, arena.sizes().leaf_bounds,
                                      binary_out, want_obj, triangulate, want_stl, fail, ro);
  } catch (const std::bad_alloc&) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  } catch (const std::length_error&) {
    if (fail != nullptr) fail->code = Exit::alloc;
    return Exit::alloc;
  }
}

// 明示予算・単一スレッド互換入口。
inline Exit compute(const std::vector<ember::TriangleInput>& qa,
                    const std::vector<ember::TriangleInput>& qb, ember::BoolOp op, bool dry_run,
                    const Transform& tr, const CandidateBudget& budget, BooleanArena* arena,
                    Failure* fail, RunOutput* ro, bool want_obj) {
  return compute(qa, qb, op, dry_run, tr, budget, kDefaultCliThreads, arena, fail, ro, want_obj);
}

// 既定予算（fixed-v1）・単一スレッド互換入口。
inline Exit compute(const std::vector<ember::TriangleInput>& qa,
                    const std::vector<ember::TriangleInput>& qb, ember::BoolOp op, bool dry_run,
                    const Transform& tr, BooleanArena* arena, Failure* fail, RunOutput* ro,
                    bool want_obj) {
  return compute(qa, qb, op, dry_run, tr, budget_fixed_v1(), kDefaultCliThreads, arena, fail, ro,
                 want_obj);
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_RUN_HPP
