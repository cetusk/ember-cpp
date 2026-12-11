// WebAssembly entry point for the interactive browser demo of ember-cpp.
// Wraps src/ember_tool/run.hpp and multi_run.hpp (pure C++17, fixed-width exact integer core, zero GMP).
#include <cstdint>
#include <cstdio>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

#include <emscripten/emscripten.h>

#include "ember_tool/fp_guard.hpp"
#include "ember_tool/multi_run.hpp"
#include "ember_tool/run.hpp"

using namespace ember_tool;

namespace {

constexpr int kWasmMaxInputTris = 20000;

std::string g_last_obj;
std::string g_last_soup;
std::string g_baked_soup;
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

CandidateBudget make_wasm_budget(bool* out_fp_ok) {
  CandidateBudget budget = budget_fixed_v1();
  const bool fp_ok = (check_fp_environment() == FpEnvError::ok);
  if (!fp_ok) {
    budget.use_fp_heuristic = false;
    budget.trap_assurance = FpTrapAssurance::not_assured;
  }
  if (out_fp_ok != nullptr) *out_fp_ok = fp_ok;
  return budget;
}

const char* format_ok_json(bool fp_ok, int polys, int bounds, std::int64_t scale, bool used_cells,
                           const ember::CellDiagnostics& cd) {
  char buf[512];
  std::snprintf(buf, sizeof(buf),
                "{\"ok\":true,\"fp_ok\":%s,\"polygons\":%d,\"bounds\":%d,"
                "\"scale\":%lld,\"used_cells\":%s,\"cells\":%lld,\"splits\":%lld,"
                "\"leaves\":%lld,\"early_discarded\":%lld,\"depth_seen\":%lld,"
                "\"obj_bytes\":%zu,\"soup_bytes\":%zu}",
                fp_ok ? "true" : "false", polys, bounds, static_cast<long long>(scale),
                used_cells ? "true" : "false", static_cast<long long>(cd.cells),
                static_cast<long long>(cd.splits), static_cast<long long>(cd.leaves),
                static_cast<long long>(cd.early_discarded), static_cast<long long>(cd.depth_seen),
                g_last_obj.size(), g_last_soup.size());
  g_last_json = buf;
  return g_last_json.c_str();
}

const char* format_fail_json(Exit ex, const Failure& fail, bool fp_ok) {
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "{\"ok\":false,\"error\":\"%s\",\"stage\":%d,\"cell\":%d,\"fp_ok\":%s}",
                name_of(ex), fail.has_stage ? static_cast<int>(fail.stage) : -1,
                fail.has_cell ? static_cast<int>(fail.cell) : -1, fp_ok ? "true" : "false");
  g_last_json = buf;
  return g_last_json.c_str();
}

ember::MultiBoolOp map_multi_op_id(int op_id) {
  if (op_id == 0) return ember::MultiBoolOp::unite;
  if (op_id == 1) return ember::MultiBoolOp::intersect;
  if (op_id == 2) return ember::MultiBoolOp::subtract_all;
  return ember::MultiBoolOp::xor_parity;
}

const char* run_multi_vec(int op_id, const std::vector<std::vector<RawTri>>& raw_meshes,
                          int leaf_threshold, int max_depth) {
  g_last_obj.clear();
  g_last_soup.clear();
  g_last_json.clear();

  if (op_id < 0 || op_id > 3 || raw_meshes.size() < 2 || raw_meshes.size() > 8) {
    g_last_json = "{\"ok\":false,\"error\":\"invalid_args\"}";
    return g_last_json.c_str();
  }

  Transform tr;
  if (derive_transform_multi(raw_meshes, &tr) != QuantizeError::ok) {
    g_last_json = "{\"ok\":false,\"error\":\"derive_transform_failed\"}";
    return g_last_json.c_str();
  }
  // Reserve 2x spatial headroom on the 26-bit grid so "Bake Result -> Mesh A" iterated CSG
  // allows subsequent cutters to move freely around the scene without hitting grid limits.
  if (tr.scale > 1) tr.scale /= 2;

  std::vector<std::vector<ember::TriangleInput>> qmeshes(raw_meshes.size());
  for (std::size_t m = 0; m < raw_meshes.size(); ++m) {
    int bad = -1;
    if (quantize_mesh(tr, raw_meshes[m], &qmeshes[m], &bad) != QuantizeError::ok) {
      char buf[128];
      std::snprintf(buf, sizeof(buf),
                    "{\"ok\":false,\"error\":\"quantize_mesh_failed\",\"mesh\":%zu,\"tri\":%d}", m,
                    bad);
      g_last_json = buf;
      return g_last_json.c_str();
    }
  }

  const int lt = (leaf_threshold >= 1 && leaf_threshold <= 64) ? leaf_threshold : 25;
  const int md = (max_depth >= 1 && max_depth <= 18) ? max_depth : 14;
  bool fp_ok = false;
  CandidateBudget budget = make_wasm_budget(&fp_ok);

  Failure fail;
  MultiRunOutput mro;
  const Exit ex = compute_multi(qmeshes, nullptr, map_multi_op_id(op_id), 0ULL, /*dry_run=*/false,
                                tr, budget, lt, md, /*num_threads=*/1, &fail, &mro,
                                /*want_obj=*/true, /*binary_out=*/false, /*triangulate=*/false,
                                /*want_stl=*/false, /*keep_in_memory=*/false, /*want_exact=*/true,
                                /*use_gpu=*/false);
  if (ex != Exit::ok) return format_fail_json(ex, fail, fp_ok);

  g_last_obj = std::move(mro.obj_text);
  g_last_soup = std::move(mro.exact_text);
  return format_ok_json(fp_ok, mro.counts.poly_count, mro.counts.bound_count, tr.scale, true,
                        mro.cells);
}

const char* run_impl(int op_id, const double* tris_a, int na, const double* tris_b, int nb,
                     int assume_nnc, int leaf_threshold, int max_depth) {
  g_last_obj.clear();
  g_last_soup.clear();
  g_last_json.clear();

  if (op_id < 0 || op_id > 3 || na < 0 || nb < 0 || na > kWasmMaxInputTris ||
      nb > kWasmMaxInputTris) {
    g_last_json = "{\"ok\":false,\"error\":\"invalid_args\"}";
    return g_last_json.c_str();
  }
  if ((na > 0 && tris_a == nullptr) || (nb > 0 && tris_b == nullptr)) {
    g_last_json = "{\"ok\":false,\"error\":\"null_input\"}";
    return g_last_json.c_str();
  }

  const std::vector<RawTri> ra = unpack_flat_tris(tris_a, na);
  const std::vector<RawTri> rb = unpack_flat_tris(tris_b, nb);

  // op_id == 3 (A XOR B) runs on the general WNV multi-input engine (dim = 2)
  if (op_id == 3) {
    std::vector<std::vector<RawTri>> meshes;
    meshes.push_back(ra);
    meshes.push_back(rb);
    return run_multi_vec(op_id, meshes, leaf_threshold, max_depth);
  }

  const ember::BoolOp op = (op_id == 0) ? ember::BoolOp::unite
                         : (op_id == 1) ? ember::BoolOp::intersect
                                        : ember::BoolOp::subtract;

  Transform tr;
  if (derive_transform(ra, rb, &tr) != QuantizeError::ok) {
    g_last_json = "{\"ok\":false,\"error\":\"derive_transform_failed\"}";
    return g_last_json.c_str();
  }
  // Reserve 2x spatial headroom on the 26-bit grid for lossless "Bake Result -> Mesh A" CSG.
  if (tr.scale > 1) tr.scale /= 2;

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
  opt.leaf_threshold = (leaf_threshold >= 1 && leaf_threshold <= 64) ? leaf_threshold : 25;
  opt.max_depth = (max_depth >= 1 && max_depth <= 18) ? max_depth : 14;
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

  bool fp_ok = false;
  CandidateBudget budget = make_wasm_budget(&fp_ok);

  Failure fail;
  RunOutput ro;
  const Exit ex =
      compute(qa, qb, op, false, tr, budget, 1, &g_cached_arena, &fail, &ro, true, opt.assumptions);
  if (ex != Exit::ok) return format_fail_json(ex, fail, fp_ok);

  g_last_obj = std::move(ro.obj_text);
  g_last_soup = std::move(ro.exact_text);
  return format_ok_json(fp_ok, ro.counts.poly_count, ro.counts.bound_count, tr.scale, ro.used_cells,
                        ro.cells);
}

const char* run_baked_impl(int op_id, const double* tris_b, int nb, int assume_nnc,
                           int leaf_threshold, int max_depth) {
  g_last_obj.clear();
  g_last_soup.clear();
  g_last_json.clear();

  if (g_baked_soup.empty()) {
    g_last_json = "{\"ok\":false,\"error\":\"no_baked_soup\"}";
    return g_last_json.c_str();
  }
  if (op_id < 0 || op_id > 2 || nb < 0 || nb > kWasmMaxInputTris) {
    g_last_json = "{\"ok\":false,\"error\":\"baked_op_must_be_unite_intersect_subtract\"}";
    return g_last_json.c_str();
  }
  if (nb > 0 && tris_b == nullptr) {
    g_last_json = "{\"ok\":false,\"error\":\"null_input\"}";
    return g_last_json.c_str();
  }

  LoadedExactSoup sa, sb;
  std::string serr;
  if (!read_exact_soup_text(g_baked_soup, -1, &sa, &serr)) {
    g_last_json = "{\"ok\":false,\"error\":\"baked_soup_parse_failed\"}";
    return g_last_json.c_str();
  }

  const std::vector<RawTri> rb = unpack_flat_tris(tris_b, nb);
  std::vector<ember::TriangleInput> qb;
  int bad = -1;
  if (quantize_mesh(sa.transform, rb, &qb, &bad) != QuantizeError::ok) {
    g_last_json = "{\"ok\":false,\"error\":\"mesh_b_outside_baked_grid\"}";
    return g_last_json.c_str();
  }
  if (!triangle_mesh_to_exact_soup(qb, sa.transform, &sb, &serr)) {
    g_last_json = "{\"ok\":false,\"error\":\"soup_b_convert_failed\"}";
    return g_last_json.c_str();
  }

  const ember::BoolOp op = (op_id == 0) ? ember::BoolOp::unite
                         : (op_id == 1) ? ember::BoolOp::intersect
                                        : ember::BoolOp::subtract;
  const int lt = (leaf_threshold >= 1 && leaf_threshold <= 64) ? leaf_threshold : 25;
  const int md = (max_depth >= 1 && max_depth <= 18) ? max_depth : 14;

  // Baked Boolean outputs (e.g., cavities from A \ B or non-manifold edges from A XOR B)
  // are NOT guaranteed to satisfy NSI/NNC; only apply the checkbox to primitive Mesh B.
  ember::InputAssumptions assump;
  if (assume_nnc != 0) {
    assump.nsi_b = true;
    assump.nnc_b = true;
  }

  bool fp_ok = false;
  CandidateBudget budget = make_wasm_budget(&fp_ok);
  Failure fail;
  RunOutput ro;
  const Exit ex = compute_exact_soups(sa, sb, op, /*dry_run=*/false, budget, lt, md,
                                      /*num_threads=*/1, &fail, &ro, /*want_obj=*/true, assump,
                                      /*use_gpu=*/false, /*binary_out=*/false, /*triangulate=*/false,
                                      /*want_stl=*/false);
  if (ex != Exit::ok) return format_fail_json(ex, fail, fp_ok);

  g_last_obj = std::move(ro.obj_text);
  g_last_soup = std::move(ro.exact_text);
  return format_ok_json(fp_ok, ro.counts.poly_count, ro.counts.bound_count, sa.transform.scale,
                        ro.used_cells, ro.cells);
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
const char* ember_wasm_run_multi(int op_id, const double* tris_a, int na, const double* tris_b,
                                 int nb, const double* tris_c, int nc, int leaf_threshold,
                                 int max_depth) {
  static const char kErrOom[] = "{\"ok\":false,\"error\":\"out_of_memory\"}";
  static const char kErrLen[] = "{\"ok\":false,\"error\":\"length_error\"}";
  static const char kErrUnknown[] = "{\"ok\":false,\"error\":\"internal_exception\"}";
  try {
    if (na < 0 || nb < 0 || nc < 0 || na > kWasmMaxInputTris || nb > kWasmMaxInputTris ||
        nc > kWasmMaxInputTris) {
      g_last_json = "{\"ok\":false,\"error\":\"invalid_args\"}";
      return g_last_json.c_str();
    }
    if ((na > 0 && tris_a == nullptr) || (nb > 0 && tris_b == nullptr) ||
        (nc > 0 && tris_c == nullptr)) {
      g_last_json = "{\"ok\":false,\"error\":\"null_input\"}";
      return g_last_json.c_str();
    }
    std::vector<std::vector<RawTri>> meshes;
    meshes.push_back(unpack_flat_tris(tris_a, na));
    meshes.push_back(unpack_flat_tris(tris_b, nb));
    meshes.push_back(unpack_flat_tris(tris_c, nc));
    return run_multi_vec(op_id, meshes, leaf_threshold, max_depth);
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
int ember_wasm_bake_last() {
  if (g_last_soup.empty()) return 0;
  try {
    g_baked_soup = g_last_soup;
    return 1;
  } catch (...) {
    g_baked_soup.clear();
    return 0;
  }
}

EMSCRIPTEN_KEEPALIVE
void ember_wasm_clear_baked() { g_baked_soup.clear(); }

EMSCRIPTEN_KEEPALIVE
const char* ember_wasm_run_baked(int op_id, const double* tris_b, int nb, int assume_nnc,
                                 int leaf_threshold, int max_depth) {
  static const char kErrOom[] = "{\"ok\":false,\"error\":\"out_of_memory\"}";
  static const char kErrLen[] = "{\"ok\":false,\"error\":\"length_error\"}";
  static const char kErrUnknown[] = "{\"ok\":false,\"error\":\"internal_exception\"}";
  try {
    return run_baked_impl(op_id, tris_b, nb, assume_nnc, leaf_threshold, max_depth);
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
