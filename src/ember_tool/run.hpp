#ifndef EMBER_TOOL_RUN_HPP
#define EMBER_TOOL_RUN_HPP

// ---- CLI の組み立て（TOOL_DESIGN_PLAN 版8 §1・§3.4・§5 + Track G 並列 1 パス）---
//
// ★ 第 1 段（単一セル）: bind → boolean_count → reserve_output → 再 bind → boolean_publish → 保存
// ★ 第 2 段（セル木・Track G）:
//   whole_build_leaves（1 回）→ 葉並列 1 パス実行（dry_run は count、本実行は fill）
//   → 葉番号昇順連結 → reserve_output → out のみ再 bind → 厳密保存

#include <atomic>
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
#include "ember_tool/save.hpp"
#include "ember_tool/soup_io.hpp"
#include "ember_tool/status.hpp"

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
  std::string a, b, out, report, export_obj;
  bool dry_run = false;
  bool explicit_transform = false;
  Transform transform = {{0.0, 0.0, 0.0}, 1};
  int max_faces = kDefaultCliMaxFaces;
  int leaf_threshold = kDefaultCliLeafThreshold;
  int max_depth = kDefaultCliMaxDepth;
  int threads = kDefaultCliThreads;
  ember::InputAssumptions assumptions;
};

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
  if (total_faces > o.leaf_threshold) {
    const long long F = total_faces;
    const long long mlf_target = static_cast<long long>(o.leaf_threshold) + kDefaultCliLeafHeadroom;
    const long long mlf = (F < mlf_target) ? F : mlf_target;
    const long long cells_raw = 8LL * F + 1;
    const long long max_cells =
        (cells_raw < 4095LL) ? 4095LL : ((cells_raw > 65535LL) ? 65535LL : cells_raw);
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
#endif

struct RunOutput {
  ember::BooleanCounts counts;  // 公開された件数（--dry-run なら計数だけ）
  std::string exact_text;       // 厳密表現（--dry-run では空）
  std::string obj_text;         // 近似 OBJ（--export-obj を求めたときだけ）
  std::string report_text;
  // ★★ セル木の診断（★ 番人へ接続するために公開する。★ 器がセル木を持たないときは 0 のまま）
  ember::CellDiagnostics cells;
  bool used_cells = false;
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
    sup.assign(static_cast<std::size_t>(sup_cap_ll), sproto);
    for (int i = 0; i < plan.support_count; ++i)
      sup[static_cast<std::size_t>(i)] = shared_pools.supports[i];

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

inline Exit compute_cells_one_pass(const ember::MeshInput& A, const ember::MeshInput& B,
                                   ember::BoolOp op, bool dry_run, const CandidateBudget& budget,
                                   int num_threads, const ember::InputAssumptions& assumptions,
                                   BooleanArena* arena, ember::PlanePools* pools,
                                   ember::BooleanWork* work, ember::OutputSoup* out, Failure* fail,
                                   RunOutput* ro) {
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
  ember::CellTreePlan plan;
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

  // 2. 葉実行（1 パス・並列または直列）
  const int leaf_count = plan.leaf_count;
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

    const int workers = (num_threads < leaf_count) ? num_threads : leaf_count;
    const DerivedSizes& sz = arena->sizes();
    const int mlf = clim.max_leaf_fragments;

    std::atomic<int> next_leaf(0);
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
          const int idx = next_leaf.fetch_add(1, std::memory_order_relaxed);
          if (idx >= leaf_count) break;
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

}  // namespace detail_run

// 量子化済みの 2 メッシュを回して、厳密表現の文字列まで作る（明示予算・スレッド数・入力仮定指定版）。
// ★ 保存はしない（呼出側が §5.3 の順序で行う）。
inline Exit compute(const std::vector<ember::TriangleInput>& qa,
                    const std::vector<ember::TriangleInput>& qb, ember::BoolOp op, bool dry_run,
                    const Transform& tr, const CandidateBudget& budget, int num_threads,
                    BooleanArena* arena, Failure* fail, RunOutput* ro, bool want_obj,
                    const ember::InputAssumptions& assumptions = ember::InputAssumptions()) {
  failure_reset(fail);
  if (arena == nullptr || ro == nullptr || num_threads < 1 || num_threads > kMaxCliThreads) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  ro->counts.poly_count = 0;
  ro->counts.bound_count = 0;
  ember::cell_diag_reset(&ro->cells);
  ro->used_cells = false;
  ro->exact_text.clear();
  ro->obj_text.clear();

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
                                                       fail, ro);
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

  // 6. 厳密表現を組む
  if (!build_exact_text(out, pools, tr, A.count, B.count, &ro->exact_text)) {
    if (fail != nullptr) fail->code = Exit::internal_contract;
    return Exit::internal_contract;
  }
  // 7. 近似 OBJ（求められたときだけ）。★ 厳密保存の代用にはしない。
  if (want_obj) {
    std::vector<VertexSlot> vwork(static_cast<std::size_t>(arena->sizes().leaf_bounds),
                                  VertexSlot());
    if (!build_approx_obj(out, pools, tr, &vwork, &ro->obj_text)) {
      if (fail != nullptr) fail->code = Exit::internal_contract;
      return Exit::internal_contract;
    }
  }
  return Exit::ok;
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
