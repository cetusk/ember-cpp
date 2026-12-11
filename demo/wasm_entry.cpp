// WebAssembly entry point for the interactive browser demo of ember-cpp.
// Wraps src/ember_tool/run.hpp (pure C++17, fixed-width exact integer core, zero GMP).
#include <cstdio>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

#include <emscripten/emscripten.h>

#include "ember_tool/fp_guard.hpp"
#include "ember_tool/run.hpp"

using namespace ember_tool;

namespace {

constexpr int kWasmMaxInputTris = 20000;

std::string g_last_obj;
std::string g_last_soup;
std::string g_last_json;
bool g_has_cached_arena = false;
ArenaLimits g_cached_lim{};
BooleanArena g_cached_arena;

bool same_arena_limits(const ArenaLimits& a, const ArenaLimits& b) {
  return a.max_faces == b.max_faces && a.max_depth == b.max_depth && a.max_cells == b.max_cells &&
         a.leaf_threshold == b.leaf_threshold && a.max_leaf_fragments == b.max_leaf_fragments &&
         a.max_fragments_total == b.max_fragments_total &&
         a.max_bounds_total == b.max_bounds_total &&
         a.max_bounds_per_face == b.max_bounds_per_face && a.defer_leaf_bsp == b.defer_leaf_bsp &&
         a.extra_supports == b.extra_supports && a.extra_edges == b.extra_edges;
}

std::vector<RawTri> unpack_flat_tris(const double* ptr, int n_tris) {
  std::vector<RawTri> out;
  out.reserve(static_cast<std::size_t>(n_tris > 0 ? n_tris : 0));
  for (int i = 0; i < n_tris; ++i) {
    RawTri t;
    const double* base = ptr + static_cast<std::size_t>(i) * 9;
    for (int v = 0; v < 3; ++v)
      for (int c = 0; c < 3; ++c)
        t.v[v][c] = base[v * 3 + c];
    out.push_back(t);
  }
  return out;
}

const char* run_impl(int op_id, const double* tris_a, int na, const double* tris_b, int nb,
                     int assume_nnc, int leaf_threshold, int max_depth) {
  g_last_obj.clear();
  g_last_soup.clear();
  g_last_json.clear();

  if (op_id < 0 || op_id > 2 || na < 0 || nb < 0 || na > kWasmMaxInputTris ||
      nb > kWasmMaxInputTris) {
    g_last_json = "{\"ok\":false,\"error\":\"invalid_args\"}";
    return g_last_json.c_str();
  }
  if ((na > 0 && tris_a == nullptr) || (nb > 0 && tris_b == nullptr)) {
    g_last_json = "{\"ok\":false,\"error\":\"null_input\"}";
    return g_last_json.c_str();
  }

  const ember::BoolOp op = (op_id == 0) ? ember::BoolOp::unite
                         : (op_id == 1) ? ember::BoolOp::intersect
                                        : ember::BoolOp::subtract;

  const std::vector<RawTri> ra = unpack_flat_tris(tris_a, na);
  const std::vector<RawTri> rb = unpack_flat_tris(tris_b, nb);

  Transform tr;
  if (derive_transform(ra, rb, &tr) != QuantizeError::ok) {
    g_last_json = "{\"ok\":false,\"error\":\"derive_transform_failed\"}";
    return g_last_json.c_str();
  }

  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  if (quantize_mesh(tr, ra, &qa, &bad) != QuantizeError::ok) {
    char buf[128];
    std::snprintf(buf, sizeof(buf), "{\"ok\":false,\"error\":\"quantize_a_failed\",\"tri\":%d}",
                  bad);
    g_last_json = buf;
    return g_last_json.c_str();
  }
  if (quantize_mesh(tr, rb, &qb, &bad) != QuantizeError::ok) {
    char buf[128];
    std::snprintf(buf, sizeof(buf), "{\"ok\":false,\"error\":\"quantize_b_failed\",\"tri\":%d}",
                  bad);
    g_last_json = buf;
    return g_last_json.c_str();
  }

  Options opt;
  opt.op = op;
  opt.leaf_threshold = (leaf_threshold >= 1 && leaf_threshold <= 48) ? leaf_threshold : 25;
  opt.max_depth = (max_depth >= 1 && max_depth <= 18) ? max_depth : 12;
  opt.threads = 1;
  if (assume_nnc != 0) {
    opt.assumptions.nsi_a = true;
    opt.assumptions.nsi_b = true;
    opt.assumptions.nnc_a = true;
    opt.assumptions.nnc_b = true;
  }

  ArenaLimits lim;
  const int total_faces = static_cast<int>(qa.size() + qb.size());
  if (!make_cli_arena_limits(total_faces, opt, &lim)) {
    g_last_json = "{\"ok\":false,\"error\":\"arena_limits_failed\"}";
    return g_last_json.c_str();
  }
  if (!g_has_cached_arena || !same_arena_limits(g_cached_lim, lim)) {
    BooleanArena fresh;
    ArenaError ae = ArenaError::bad_limits;
    if (!BooleanArena::create(lim, &fresh, &ae)) {
      g_last_json = "{\"ok\":false,\"error\":\"arena_create_failed\"}";
      return g_last_json.c_str();
    }
    g_cached_arena = std::move(fresh);
    g_cached_lim = lim;
    g_has_cached_arena = true;
  }

  CandidateBudget budget = budget_fixed_v1();
  const bool fp_ok = (check_fp_environment() == FpEnvError::ok);
  if (!fp_ok) {
    budget.use_fp_heuristic = false;
    budget.trap_assurance = FpTrapAssurance::not_assured;
  }

  Failure fail;
  RunOutput ro;
  const Exit ex =
      compute(qa, qb, op, false, tr, budget, 1, &g_cached_arena, &fail, &ro, true, opt.assumptions);
  if (ex != Exit::ok) {
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "{\"ok\":false,\"error\":\"%s\",\"stage\":%d,\"cell\":%d,\"fp_ok\":%s}",
                  name_of(ex), fail.has_stage ? static_cast<int>(fail.stage) : -1,
                  fail.has_cell ? static_cast<int>(fail.cell) : -1, fp_ok ? "true" : "false");
    g_last_json = buf;
    return g_last_json.c_str();
  }

  g_last_obj = std::move(ro.obj_text);
  g_last_soup = std::move(ro.exact_text);

  char buf[512];
  std::snprintf(buf, sizeof(buf),
                "{\"ok\":true,\"fp_ok\":%s,\"polygons\":%d,\"bounds\":%d,"
                "\"scale\":%lld,\"used_cells\":%s,\"cells\":%lld,\"splits\":%lld,"
                "\"leaves\":%lld,\"early_discarded\":%lld,\"depth_seen\":%lld,"
                "\"obj_bytes\":%zu,\"soup_bytes\":%zu}",
                fp_ok ? "true" : "false", static_cast<int>(ro.counts.poly_count),
                static_cast<int>(ro.counts.bound_count), static_cast<long long>(tr.scale),
                ro.used_cells ? "true" : "false", static_cast<long long>(ro.cells.cells),
                static_cast<long long>(ro.cells.splits), static_cast<long long>(ro.cells.leaves),
                static_cast<long long>(ro.cells.early_discarded),
                static_cast<long long>(ro.cells.depth_seen), g_last_obj.size(), g_last_soup.size());
  g_last_json = buf;
  return g_last_json.c_str();
}

}  // namespace

extern "C" {

EMSCRIPTEN_KEEPALIVE
int ember_wasm_check_fp() { return static_cast<int>(check_fp_environment()); }

EMSCRIPTEN_KEEPALIVE
const char* ember_wasm_run(int op_id, const double* tris_a, int na, const double* tris_b, int nb,
                           int assume_nnc, int leaf_threshold, int max_depth) {
  static const char kErrOom[] = "{\"ok\":false,\"error\":\"out_of_memory\"}";
  static const char kErrLen[] = "{\"ok\":false,\"error\":\"length_error\"}";
  static const char kErrUnknown[] = "{\"ok\":false,\"error\":\"internal_exception\"}";
  try {
    return run_impl(op_id, tris_a, na, tris_b, nb, assume_nnc, leaf_threshold, max_depth);
  } catch (const std::bad_alloc&) {
    g_last_obj.clear();
    g_last_soup.clear();
    return kErrOom;
  } catch (const std::length_error&) {
    g_last_obj.clear();
    g_last_soup.clear();
    return kErrLen;
  } catch (...) {
    g_last_obj.clear();
    g_last_soup.clear();
    return kErrUnknown;
  }
}

EMSCRIPTEN_KEEPALIVE
const char* ember_wasm_get_obj() { return g_last_obj.c_str(); }

EMSCRIPTEN_KEEPALIVE
const char* ember_wasm_get_soup() { return g_last_soup.c_str(); }

}  // extern "C"
