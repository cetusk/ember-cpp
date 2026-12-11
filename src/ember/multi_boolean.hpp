#ifndef EMBER_MULTI_BOOLEAN_HPP
#define EMBER_MULTI_BOOLEAN_HPP

// ---- Multi-Input General WNV (dim = 2..8) & Face-Attribute Propagation -------------
//
// Core invariants strictly preserved:
//   - Zero dynamic allocation, zero exceptions, zero threads, zero GMP, zero __int128.
//   - Reuses existing verified exact primitives: triangle_planes_from_points, bsp_init/bsp_split,
//     classify_leaf (generate.hpp), trace_path (trace.hpp), and cell splitting (cells.hpp).
//   - Existing binary BoolOp (kBoolDim == 2) APIs remain 100% untouched.

#include <cstddef>
#include <cstdint>
#include <limits>

#include "ember/boolean.hpp"
#include "ember/cells.hpp"

namespace ember {

constexpr int kMaxMultiDim = 8;

enum class MultiBoolOp : unsigned char {
  unite = 0,         // any m in [0, dim): w[m] != 0
  intersect = 1,     // all m in [0, dim): w[m] != 0
  subtract_all = 2,  // w[0] != 0 && all m in [1, dim): w[m] == 0
  xor_parity = 3,    // odd number of m in [0, dim) with w[m] != 0
  custom_mask = 4    // bit ((mask >> state_bits) & 1) for dim <= 6
};

// Per-output-polygon exact provenance & attribute record.
struct OutputFaceMeta {
  std::int64_t orig_face_id;  // 0-based triangle/face index inside source mesh `mesh_id`
  std::int32_t mesh_id;       // 0..dim-1
  std::int32_t attr_id;       // user-supplied per-input-face attribute (0 if omitted)
  std::uint8_t flipped;       // 0 = original orientation, 1 = negated support
  std::uint8_t pad[3];
};

inline bool multi_op_valid(MultiBoolOp op, int dim) {
  if (dim < 2 || dim > kMaxMultiDim) return false;
  switch (op) {
    case MultiBoolOp::unite:
    case MultiBoolOp::intersect:
    case MultiBoolOp::subtract_all:
    case MultiBoolOp::xor_parity:
      return true;
    case MultiBoolOp::custom_mask:
      return dim <= 6;
  }
  return false;
}

inline bool multi_indicator(const std::int64_t* w, int dim, MultiBoolOp op,
                            std::uint64_t custom_mask = 0) {
  switch (op) {
    case MultiBoolOp::unite: {
      for (int m = 0; m < dim; ++m)
        if (w[m] != 0) return true;
      return false;
    }
    case MultiBoolOp::intersect: {
      for (int m = 0; m < dim; ++m)
        if (w[m] == 0) return false;
      return true;
    }
    case MultiBoolOp::subtract_all: {
      if (w[0] == 0) return false;
      for (int m = 1; m < dim; ++m)
        if (w[m] != 0) return false;
      return true;
    }
    case MultiBoolOp::xor_parity: {
      int parity = 0;
      for (int m = 0; m < dim; ++m)
        if (w[m] != 0) parity ^= 1;
      return parity != 0;
    }
    case MultiBoolOp::custom_mask: {
      if (dim < 0 || dim > 6) return false;
      unsigned bits = 0;
      for (int m = 0; m < dim; ++m)
        if (w[m] != 0) bits |= (1u << static_cast<unsigned>(m));
      return ((custom_mask >> bits) & 1ULL) != 0ULL;
    }
  }
  return false;
}

// Exact algebraic early-discard test for a cell containing only meshes in `present_mask`.
// For every absent mesh m, w[m] is identically w_ref[m] throughout the cell.
inline bool multi_cell_early_discard(MultiBoolOp op, std::uint64_t custom_mask, int dim,
                                     unsigned present_mask,
                                     const std::int64_t w_ref[kMaxMultiDim]) {
  if (present_mask == 0u) return true;
  switch (op) {
    case MultiBoolOp::unite: {
      for (int m = 0; m < dim; ++m) {
        if (((present_mask >> static_cast<unsigned>(m)) & 1u) == 0u && w_ref[m] != 0) return true;
      }
      return false;
    }
    case MultiBoolOp::intersect: {
      for (int m = 0; m < dim; ++m) {
        if (((present_mask >> static_cast<unsigned>(m)) & 1u) == 0u && w_ref[m] == 0) return true;
      }
      return false;
    }
    case MultiBoolOp::subtract_all: {
      if ((present_mask & 1u) == 0u && w_ref[0] == 0) return true;
      for (int m = 1; m < dim; ++m) {
        if (((present_mask >> static_cast<unsigned>(m)) & 1u) == 0u && w_ref[m] != 0) return true;
      }
      return false;
    }
    case MultiBoolOp::xor_parity:
      return false;
    case MultiBoolOp::custom_mask: {
      if (dim < 0 || dim > 6) return false;
      unsigned fixed_bits = 0u;
      int p_axes[6];
      int p_cnt = 0;
      for (int m = 0; m < dim; ++m) {
        if (((present_mask >> static_cast<unsigned>(m)) & 1u) != 0u) {
          p_axes[p_cnt++] = m;
        } else if (w_ref[m] != 0) {
          fixed_bits |= (1u << static_cast<unsigned>(m));
        }
      }
      const bool first = ((custom_mask >> fixed_bits) & 1ULL) != 0ULL;
      const unsigned combos = 1u << static_cast<unsigned>(p_cnt);
      for (unsigned c = 1u; c < combos; ++c) {
        unsigned bits = fixed_bits;
        for (int k = 0; k < p_cnt; ++k) {
          if ((c >> static_cast<unsigned>(k)) & 1u)
            bits |= (1u << static_cast<unsigned>(p_axes[k]));
        }
        const bool val = ((custom_mask >> bits) & 1ULL) != 0ULL;
        if (val != first) return false;
      }
      return true;
    }
  }
  return false;
}

// Per-input-face provenance table (parallel to global face id 0..total_faces-1).
struct InputFaceTable {
  const std::int32_t* mesh_id;       // [total_faces]
  const std::int64_t* orig_face_id;  // [total_faces]
  const std::int32_t* attr_id;       // [total_faces] or nullptr (defaults to 0)
  int total_faces;
};

// Multi-input cell frame (arbitrary dim <= kMaxMultiDim).
struct MultiCellFrame {
  Box box;
  DefinedPoint reference;
  std::int64_t w_ref[kMaxMultiDim];
  int frag_begin;
  int frag_count;
  int depth;
  int sibling;
};

// Multi-input leaf job (mirrors CellLeafJob for dim = 2..8).
struct MultiCellLeafJob {
  Box box;
  DefinedPoint reference;
  SupportPlane ref_defs[3];
  std::int64_t w_ref[kMaxMultiDim];
  int frag_begin;
  int frag_count;
  int depth;
  int sibling;

  explicit MultiCellLeafJob(const SupportPlane& proto)
      : box(),
        reference(),
        ref_defs{proto, proto, proto},
        w_ref{0, 0, 0, 0, 0, 0, 0, 0},
        frag_begin(0),
        frag_count(0),
        depth(0),
        sibling(0) {}
};

// Multi-input root build (N meshes, dim = 2..8).
// Caller provides:
//   - pools->supports capacity >= 2*total + 6, pools->edges capacity >= 6*total
//   - work->face_capacity >= total, work->bound_capacity >= 3*total
//   - work->face_dw capacity >= dim * total (stored as work->face_dw[f * dim + m])
//   - out_mesh_id[total], out_orig_id[total] (optional; if non-null filled per face)
inline Fallible<int, BooleanError> multi_boolean_build(
    const MeshInput* meshes, int dim, PlanePools* pools, BooleanWork* work, Box* out_box,
    DefinedPoint* out_ref, std::int32_t* out_mesh_id, std::int64_t* out_orig_id) {
  using F = Fallible<int, BooleanError>;
  namespace d6 = detail_a6;
  if (meshes == nullptr || dim < 2 || dim > kMaxMultiDim || pools == nullptr || work == nullptr ||
      out_box == nullptr || out_ref == nullptr)
    return F::failure(BooleanError::invalid_input);
  if (pools->supports == nullptr || pools->edges == nullptr || work->face_kind == nullptr ||
      work->face_index == nullptr || work->face_edge_ref == nullptr ||
      work->face_bound_begin == nullptr || work->face_bounds == nullptr ||
      work->soup_faces == nullptr || work->face_dw == nullptr)
    return F::failure(BooleanError::invalid_input);

  int total = 0;
  for (int m = 0; m < dim; ++m) {
    if (meshes[m].count < 0 || (meshes[m].count > 0 && meshes[m].tris == nullptr))
      return F::failure(BooleanError::invalid_input);
    if (meshes[m].count > kBoolArithMaxFaces - total)
      return F::failure(BooleanError::insufficient_capacity);
    total += meshes[m].count;
  }
  if (total > work->face_capacity) return F::failure(BooleanError::insufficient_capacity);
  if (3 * total > work->bound_capacity) return F::failure(BooleanError::insufficient_capacity);
  if (2 * total + 6 > pools->support_capacity) return F::failure(BooleanError::insufficient_capacity);
  if (6 * total > pools->edge_capacity) return F::failure(BooleanError::insufficient_capacity);

  pools->support_count = 0;
  pools->edge_count = 0;
  bool any = false;
  std::int64_t lo[3] = {0, 0, 0};
  std::int64_t hi[3] = {0, 0, 0};

  int f = 0;
  for (int m = 0; m < dim; ++m) {
    for (int ti = 0; ti < meshes[m].count; ++ti, ++f) {
      const TriangleInput& t = meshes[m].tris[ti];
      Fallible<QuantizedPoint, PointEntryError> q0 = Entry::make_point(t.v[0][0], t.v[0][1], t.v[0][2]);
      Fallible<QuantizedPoint, PointEntryError> q1 = Entry::make_point(t.v[1][0], t.v[1][1], t.v[1][2]);
      Fallible<QuantizedPoint, PointEntryError> q2 = Entry::make_point(t.v[2][0], t.v[2][1], t.v[2][2]);
      if (!q0.ok() || !q1.ok() || !q2.ok()) return F::failure(BooleanError::invalid_input);

      for (int vi = 0; vi < 3; ++vi) {
        for (int c = 0; c < 3; ++c) {
          const std::int64_t v = t.v[vi][c];
          if (v < -(kCoordLimitV - 1) || v > (kCoordLimitV - 1))
            return F::failure(BooleanError::invalid_input);
          if (!any) {
            lo[c] = hi[c] = v;
          } else {
            if (v < lo[c]) lo[c] = v;
            if (v > hi[c]) hi[c] = v;
          }
        }
        any = true;
      }

      Fallible<TrianglePlanes, PlaneFromPointsError> tp =
          triangle_planes_from_points(q0.value(), q1.value(), q2.value());
      if (!tp.ok()) return F::failure(BooleanError::invalid_input);
      int si = -1, si_neg = -1;
      if (!d6::push_support(pools, tp.value().support(), &si) ||
          !d6::push_support(pools, negate_plane(tp.value().support()), &si_neg))
        return F::failure(BooleanError::insufficient_capacity);
      if (si != 2 * f || si_neg != 2 * f + 1) return F::failure(BooleanError::invalid_input);

      for (int e = 0; e < 3; ++e) {
        int ei = -1, ei_neg = -1;
        if (!d6::push_edge(pools, tp.value().edge(e), &ei) ||
            !d6::push_edge(pools, negate_plane(tp.value().edge(e)), &ei_neg))
          return F::failure(BooleanError::insufficient_capacity);
        work->face_kind[3 * f + e] = BoundKind::edge;
        work->face_index[3 * f + e] = ei;
        work->face_edge_ref[3 * f + e].kind = BoundKind::edge;
        work->face_edge_ref[3 * f + e].index = ei;
        work->face_edge_ref[3 * f + e].index_neg = ei_neg;
      }
      work->face_bound_begin[f] = 3 * f;
      work->face_bounds[f].kind = &work->face_kind[3 * f];
      work->face_bounds[f].index = &work->face_index[3 * f];
      work->face_bounds[f].edges = pools->edges;
      work->face_bounds[f].supports = pools->supports;
      work->face_bounds[f].count = 3;

      for (int k = 0; k < dim; ++k) work->face_dw[f * dim + k] = (k == m) ? 1 : 0;
      work->soup_faces[f].bounds = work->face_bounds[f];
      work->soup_faces[f].support_index = 2 * f;
      work->soup_faces[f].dw = &work->face_dw[f * dim];
      work->soup_faces[f].id = static_cast<long long>(f);

      if (out_mesh_id != nullptr) out_mesh_id[f] = static_cast<std::int32_t>(m);
      if (out_orig_id != nullptr) out_orig_id[f] = static_cast<std::int64_t>(ti);
    }
  }
  work->face_bound_begin[total] = 3 * total;

  if (!any) {
    out_box->lo[0] = out_box->lo[1] = out_box->lo[2] = 0;
    out_box->hi[0] = out_box->hi[1] = out_box->hi[2] = 0;
    for (int i = 0; i < 6; ++i) out_box->face[i] = -1;
    return F::success(0);
  }

  for (int c = 0; c < 3; ++c) {
    lo[c] -= 1;
    hi[c] += 1;
    out_box->lo[c] = lo[c];
    out_box->hi[c] = hi[c];
  }
  for (int axis = 0; axis < 3; ++axis) {
    Fallible<SupportPlane, PlaneEntryError> ph = d6::make_axis_plane(axis, hi[axis], 1);
    Fallible<SupportPlane, PlaneEntryError> pl2 = d6::make_axis_plane(axis, lo[axis], -1);
    if (!ph.ok() || !pl2.ok()) return F::failure(BooleanError::invalid_input);
    int ih = -1, il = -1;
    if (!d6::push_support(pools, ph.value(), &ih) || !d6::push_support(pools, pl2.value(), &il))
      return F::failure(BooleanError::insufficient_capacity);
    out_box->face[2 * axis] = ih;
    out_box->face[2 * axis + 1] = il;
  }
  Fallible<HomogeneousPoint, IntersectError> rp = intersect_3_planes(
      pools->supports[out_box->face[1]], pools->supports[out_box->face[3]],
      pools->supports[out_box->face[5]]);
  if (!rp.ok()) return F::failure(BooleanError::invalid_input);
  out_ref->slot.assign(rp.value());
  out_ref->def[0] = out_box->face[1];
  out_ref->def[1] = out_box->face[3];
  out_ref->def[2] = out_box->face[5];
  return F::success(total);
}

// Multi-input single-cell execution (dim = 2..8) with optional exact OutputFaceMeta propagation.
inline Fallible<int, BooleanError> multi_cell_execute(
    const LocalContext& ctx, const InputFaceTable& table, MultiBoolOp op,
    std::uint64_t custom_mask, BooleanPass pass, const CandidateBudget& budget, PlanePools* pools,
    BooleanWork* work, OutputSoup* out, OutputFaceMeta* out_meta, BooleanDiagnostics* diag,
    BooleanFailure* fail) {
  using F = Fallible<int, BooleanError>;
  namespace d6 = detail_a6;
  const auto entry_fail = [&](BooleanError e) {
    if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::build; }
    return F::failure(e);
  };
  if (pools == nullptr || work == nullptr || out == nullptr)
    return entry_fail(BooleanError::invalid_input);
  if (!multi_op_valid(op, ctx.dim) || ctx.soup.dim != ctx.dim)
    return entry_fail(BooleanError::invalid_input);
  if (pass != BooleanPass::count && pass != BooleanPass::fill)
    return entry_fail(BooleanError::invalid_input);
  if (ctx.soup.count < 0 || ctx.w_ref == nullptr || table.total_faces < 0 ||
      (table.total_faces > 0 && (table.mesh_id == nullptr || table.orig_face_id == nullptr)))
    return entry_fail(BooleanError::invalid_input);
  if (work->ws.w == nullptr || work->ws.w_capacity < 3 * ctx.dim)
    return entry_fail(BooleanError::insufficient_capacity);
  if (out->poly_count < 0 || out->bound_count < 0 || out->poly_capacity < 0 ||
      out->bound_capacity < 0)
    return entry_fail(BooleanError::invalid_input);
  if (pass == BooleanPass::fill &&
      (out->poly_count > out->poly_capacity || out->bound_count > out->bound_capacity))
    return entry_fail(BooleanError::invalid_input);
  if (ctx.soup.count == 0) return F::success(out->poly_count);
  if (ctx.soup.faces == nullptr || work->face_bound_begin == nullptr ||
      work->face_edge_ref == nullptr)
    return entry_fail(BooleanError::invalid_input);
  if (pools->support_count < 0 || pools->support_count > pools->support_capacity ||
      pools->edge_count < 0 || pools->edge_count > pools->edge_capacity)
    return entry_fail(BooleanError::invalid_input);
  if (ctx.soup.count > work->face_capacity) return entry_fail(BooleanError::insufficient_capacity);
  if (ctx.pl.supports != pools->supports || ctx.pl.edges != pools->edges)
    return entry_fail(BooleanError::invalid_input);
  if (work->ws.store.planes != ctx.pl.supports ||
      work->ws.store.prefix_count != pools->support_count ||
      work->ws.store.capacity > pools->support_capacity)
    return entry_fail(BooleanError::invalid_input);

  const int total = ctx.soup.count;
  const int dim = ctx.dim;
  for (int i = 0; i < total; ++i) {
    const SoupFace& f = ctx.soup.faces[i];
    if (f.id < 0 || f.id >= static_cast<long long>(table.total_faces))
      return entry_fail(BooleanError::invalid_input);
    if (f.support_index < 0 || (f.support_index & 1) != 0 ||
        f.support_index + 1 >= pools->support_count)
      return entry_fail(BooleanError::invalid_input);
    if (f.bounds.count < 3 || f.bounds.kind == nullptr || f.bounds.index == nullptr ||
        f.dw == nullptr)
      return entry_fail(BooleanError::invalid_input);
    const int b0 = work->face_bound_begin[i];
    const int b1 = work->face_bound_begin[i + 1];
    if (b0 < 0 || b1 < b0 || b1 > work->bound_capacity || b1 - b0 != f.bounds.count)
      return entry_fail(BooleanError::invalid_input);
    for (int j = 0; j < f.bounds.count; ++j) {
      const CutPlaneRef& r = work->face_edge_ref[b0 + j];
      if (r.kind != f.bounds.kind[j] || r.index != f.bounds.index[j])
        return entry_fail(BooleanError::invalid_input);
      const int lim = (r.kind == BoundKind::edge) ? pools->edge_count : pools->support_count;
      if (r.index < 0 || r.index >= lim || r.index_neg < 0 || r.index_neg >= lim)
        return entry_fail(BooleanError::invalid_input);
    }
  }
  for (int i = 0; i < total; ++i)
    for (int j = i + 1; j < total; ++j)
      if (ctx.soup.faces[i].id == ctx.soup.faces[j].id)
        return entry_fail(BooleanError::invalid_input);

  // Compute tight conservative AABBs for small cells (stack-allocated, zero alloc)
  constexpr int kAabbStackMax = 128;
  FaceAabb aabbs[kAabbStackMax];
  const FaceAabb* face_aabbs = (total > kAabbStackMax) ? ctx.face_aabbs : nullptr;
  if (face_aabbs == nullptr && total <= kAabbStackMax) {
    for (int i = 0; i < total; ++i) {
      const SoupFace& fi = ctx.soup.faces[i];
      if (work->ws.vertices != nullptr && work->ws.vertex_capacity >= fi.bounds.count) {
        PolygonBounds fb = fi.bounds;
        fb.edges = ctx.pl.edges;
        fb.supports = ctx.pl.supports;
        Fallible<int, VertexEnumError> ev =
            enumerate_vertices(ctx.pl.supports[fi.support_index], fb, work->ws.vertices,
                               work->ws.vertex_capacity);
        if (ev.ok() && ev.value() >= 3) {
          FaceAabb bx = point_aabb(work->ws.vertices[0].point());
          for (int vi = 1; vi < ev.value(); ++vi)
            bx = aabb_union(bx, point_aabb(work->ws.vertices[vi].point()));
          aabbs[i] = bx;
        } else {
          aabbs[i] = aabb_unbounded();
        }
      } else {
        aabbs[i] = aabb_unbounded();
      }
    }
    face_aabbs = aabbs;
  }
  LocalContext ctx_local = ctx;
  ctx_local.face_aabbs = face_aabbs;

  for (int t = 0; t < total; ++t) {
    for (int i = 0; i < 5; ++i) work->arena.branch_counts[i] = 0;
    Fallible<int, BspError> bi = bsp_init(&work->arena, ctx.soup.faces[t].bounds);
    if (!bi.ok()) {
      if (fail != nullptr) {
        fail->has_stage = true;
        fail->stage = BooleanStage::arrangement;
        fail->has_bsp = true;
        fail->bsp = error_of(bi);
      }
      return F::failure(BooleanError::arrangement_failed);
    }

    for (int o = 0; o < total; ++o) {
      if (o == t) continue;
      if (face_aabbs != nullptr && aabb_disjoint(face_aabbs[t], face_aabbs[o])) continue;
      const CutPlaneRef* o_edges = &work->face_edge_ref[work->face_bound_begin[o]];
      CutPlaneRef o_sup;
      o_sup.kind = BoundKind::support;
      o_sup.index = ctx.soup.faces[o].support_index;
      o_sup.index_neg = ctx.soup.faces[o].support_index + 1;
      Fallible<CutDim, BspError> ins = bsp_insert_other_auto(
          &work->arena, ctx.pl.supports[ctx.soup.faces[t].support_index], ctx.pl,
          ctx.soup.faces[t].bounds, ctx.soup.faces[o].bounds, o_sup, o_edges,
          ctx.soup.faces[t].id, ctx.soup.faces[o].id);
      if (!ins.ok()) {
        if (fail != nullptr) {
          fail->has_stage = true;
          fail->stage = BooleanStage::arrangement;
          fail->has_bsp = true;
          fail->bsp = d6::bsp_error_of_cut(ins);
        }
        return F::failure(BooleanError::arrangement_failed);
      }
    }

    if (diag != nullptr) {
      diag->faces += 1;
      diag->leaf_splits += work->arena.branch_counts[4];
    }

    const std::int64_t gfid = ctx.soup.faces[t].id;
    const std::int32_t f_mesh = table.mesh_id[gfid];
    const std::int64_t f_orig = table.orig_face_id[gfid];
    const std::int32_t f_attr = (table.attr_id != nullptr) ? table.attr_id[gfid] : 0;

    for (int ni = 0; ni < work->arena.node_count; ++ni) {
      const BspNode& nd = work->arena.nodes[ni];
      if (nd.left >= 0) continue;
      if (nd.bounds_count < 3) continue;
      if (diag != nullptr) diag->leaves += 1;
      if (!nd.valid) continue;
      if (diag != nullptr) diag->leaves_valid += 1;
      if (nd.bounds_count > work->leaf_capacity) {
        if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::arrangement; }
        return F::failure(BooleanError::insufficient_capacity);
      }

      for (int i = 0; i < nd.bounds_count; ++i) {
        work->leaf_kind[i] = work->arena.bound_kind[nd.bounds_begin + i];
        work->leaf_index[i] = work->arena.bound_index[nd.bounds_begin + i];
      }
      PolygonBounds lb;
      lb.kind = work->leaf_kind;
      lb.index = work->leaf_index;
      lb.edges = ctx.pl.edges;
      lb.supports = ctx.pl.supports;
      lb.count = nd.bounds_count;

      LeafOutcome outcome;
      std::int64_t wf[kMaxMultiDim];
      std::int64_t wb[kMaxMultiDim];
      for (int k = 0; k < kMaxMultiDim; ++k) {
        wf[k] = 0;
        wb[k] = 0;
      }
      GenerationDiagnostics gd;
      work->ws.store.used = work->ws.store.prefix_count;
      Fallible<Completion, GenerationError> r =
          classify_leaf(ctx_local, budget, ctx.soup.faces[t].support_index, lb, true, &work->ws,
                        &outcome, wf, wb, nullptr, nullptr, &gd);
      if (!r.ok()) {
        if (fail != nullptr) {
          fail->has_stage = true;
          fail->stage = BooleanStage::classification;
          fail->has_gen = true;
          fail->gen = d6::gen_error_of_completion(r);
        }
        return F::failure(BooleanError::classification_failed);
      }
      if (r.value() == Completion::exhausted) {
        if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::classification; }
        return F::failure(BooleanError::exhausted_leaf);
      }
      if (diag != nullptr) diag->invalid_excluded += gd.invalid_excluded;
      if (!outcome.published) continue;
      if (diag != nullptr) diag->published += 1;

      const bool in_f = multi_indicator(wf, dim, op, custom_mask);
      const bool in_b = multi_indicator(wb, dim, op, custom_mask);
      if (in_f == in_b) {
        if (diag != nullptr) diag->dropped += 1;
        continue;
      }
      const bool flip = in_f;
      if (diag != nullptr) {
        if (flip) diag->flipped += 1;
        else diag->kept += 1;
      }

      if (pass == BooleanPass::fill) {
        if (out->poly_count >= out->poly_capacity) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
          return F::failure(BooleanError::insufficient_capacity);
        }
        if (nd.bounds_count > out->bound_capacity - out->bound_count) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
          return F::failure(BooleanError::insufficient_capacity);
        }
        OutputPolygon& p = out->polys[out->poly_count];
        p.support_index = flip ? (ctx.soup.faces[t].support_index + 1)
                               : ctx.soup.faces[t].support_index;
        p.bounds_begin = out->bound_count;
        p.bounds_count = nd.bounds_count;
        for (int i = 0; i < nd.bounds_count; ++i) {
          const int src = flip ? (nd.bounds_count - 1 - i) : i;
          out->bound_kind[out->bound_count + i] = work->leaf_kind[src];
          out->bound_index[out->bound_count + i] = work->leaf_index[src];
        }
        if (out_meta != nullptr) {
          OutputFaceMeta& fm = out_meta[out->poly_count];
          fm.orig_face_id = f_orig;
          fm.mesh_id = f_mesh;
          fm.attr_id = f_attr;
          fm.flipped = flip ? 1u : 0u;
          fm.pad[0] = fm.pad[1] = fm.pad[2] = 0u;
        }
        out->bound_count += nd.bounds_count;
        out->poly_count += 1;
      } else {
        const int kIntMax = std::numeric_limits<int>::max();
        if (out->poly_count == kIntMax || nd.bounds_count > kIntMax - out->bound_count) {
          if (fail != nullptr) { fail->has_stage = true; fail->stage = BooleanStage::output; }
          return F::failure(BooleanError::insufficient_capacity);
        }
        out->poly_count += 1;
        out->bound_count += nd.bounds_count;
      }
    }
  }
  return F::success(out->poly_count);
}

// Multi-input cell-tree leaf builder (collect-only; works with dim = 2..8 and exact early-out).
// Uses caller-owned MultiCellFrame[max_depth + 2] and MultiCellLeafJob[leaf_capacity].
inline Fallible<int, CellError> multi_whole_build_leaves(
    const MeshInput* meshes, int dim, MultiBoolOp op, std::uint64_t custom_mask,
    const CellLimits& limits, const CandidateBudget& budget, PlanePools* pools, BooleanWork* work,
    CellWork* cw, MultiCellFrame* mframes, int mframe_capacity, std::int32_t* face_mesh_id,
    std::int64_t* face_orig_id, MultiCellLeafJob* leaves, int leaf_capacity,
    CellTreePlan* plan_out, CellDiagnostics* cdiag, CellFailure* fail) {
  using F = Fallible<int, CellError>;
  cell_diag_reset(cdiag);
  cell_failure_reset(fail);
  cell_tree_plan_reset(plan_out);
  const auto at_cell = [fail](int depth, int frags) {
    if (fail != nullptr) { fail->has_cell = true; fail->depth = depth; fail->fragments = frags; }
  };
  if (meshes == nullptr || !multi_op_valid(op, dim) || !cell_limits_valid(limits) ||
      pools == nullptr || work == nullptr || cw == nullptr || mframes == nullptr ||
      face_mesh_id == nullptr || face_orig_id == nullptr || leaves == nullptr ||
      plan_out == nullptr || leaf_capacity < 0)
    return F::failure(CellError::invalid_input);
  if (cw->frag == nullptr || cw->bkind == nullptr || cw->bindex == nullptr ||
      cw->bref == nullptr || cw->split_vertices == nullptr || cw->split_signs == nullptr ||
      cw->sel_vertices == nullptr)
    return F::failure(CellError::invalid_input);

  Box root_box;
  DefinedPoint root_ref;
  Fallible<int, BooleanError> built = multi_boolean_build(
      meshes, dim, pools, work, &root_box, &root_ref, face_mesh_id, face_orig_id);
  if (!built.ok()) {
    if (fail != nullptr) {
      fail->has_bool = true;
      fail->boolean_error = detail_a6::error_of_bool(built);
      fail->boolean_failure.has_stage = true;
      fail->boolean_failure.stage = BooleanStage::build;
    }
    return F::failure(CellError::build_failed);
  }
  const int total = built.value();
  if (static_cast<long long>(total) > limits.max_fragments_total) {
    at_cell(0, total);
    return F::failure(CellError::limit_fragments);
  }
  if (3LL * total > limits.max_bounds_total) {
    at_cell(0, total);
    return F::failure(CellError::limit_bounds);
  }
  if (total == 0) {
    plan_out->total_faces = 0;
    plan_out->faces_a = meshes[0].count;
    plan_out->support_count = pools->support_count;
    plan_out->edge_count = pools->edge_count;
    plan_out->leaf_count = 0;
    return F::success(0);
  }

  const int R0 = pools->support_count;
  const long long slots = 6LL * (static_cast<long long>(limits.max_depth) + 1);
  work->ws.store.planes = pools->supports;
  work->ws.store.prefix_count = R0;
  work->ws.store.used = R0;
  work->ws.store.capacity = pools->support_capacity;
  const SupportPlane proto = pools->supports[0];
  for (long long i = 0; i < slots; ++i) {
    if (detail_a5g::store_push(&work->ws, proto) < 0) {
      at_cell(0, total);
      return F::failure(CellError::insufficient_capacity);
    }
  }
  const int P0 = R0 + static_cast<int>(slots);
  work->ws.store.prefix_count = P0;
  pools->support_count = P0;
  cw->reserve_base = R0;
  cw->reserve_slots = static_cast<int>(slots);
  cw->permanent_base = P0;

  if (total > cw->frag_capacity || 3 * total > cw->bound_capacity ||
      mframe_capacity < limits.max_depth + 2) {
    at_cell(0, total);
    return F::failure(CellError::insufficient_capacity);
  }

  int frag_used = 0;
  int bound_used = 0;
  int f_idx = 0;
  for (int m = 0; m < dim; ++m) {
    for (int ti = 0; ti < meshes[m].count; ++ti, ++f_idx) {
      const SoupFace& src = work->soup_faces[f_idx];
      const int begin = bound_used;
      for (int j = 0; j < src.bounds.count; ++j) {
        cw->bkind[bound_used] = src.bounds.kind[j];
        cw->bindex[bound_used] = src.bounds.index[j];
        cw->bref[bound_used] = work->face_edge_ref[work->face_bound_begin[f_idx] + j];
        ++bound_used;
      }
      SoupFace sf = src;
      sf.bounds.kind = &cw->bkind[begin];
      sf.bounds.index = &cw->bindex[begin];
      sf.bounds.edges = pools->edges;
      sf.bounds.supports = pools->supports;
      cw->frag[frag_used] = sf;
      if (cw->frag_aabb != nullptr) {
        const TriangleInput& tri = meshes[m].tris[ti];
        FaceAabb bx;
        for (int ax = 0; ax < 3; ++ax) {
          const std::int64_t v0 = tri.v[0][ax];
          const std::int64_t v1 = tri.v[1][ax];
          const std::int64_t v2 = tri.v[2][ax];
          std::int64_t mn = (v0 < v1) ? v0 : v1;
          if (v2 < mn) mn = v2;
          std::int64_t mx = (v0 > v1) ? v0 : v1;
          if (v2 > mx) mx = v2;
          bx.lo[ax] = mn;
          bx.hi[ax] = mx;
        }
        bx.bounded = true;
        cw->frag_aabb[frag_used] = bx;
      }
      ++frag_used;
    }
  }
  if (cdiag != nullptr) {
    cdiag->fragments_made += total;
    cdiag->bounds_made += bound_used;
  }

  int sp = 0;
  {
    MultiCellFrame& r = mframes[sp++];
    r.box = root_box;
    r.reference = root_ref;
    for (int k = 0; k < kMaxMultiDim; ++k) r.w_ref[k] = 0;
    r.frag_begin = 0;
    r.frag_count = total;
    r.depth = 0;
    r.sibling = 0;
  }

  long long cells_made = 1;
  long long frags_total = total;
  long long bounds_total = bound_used;
  int leaf_count = 0;
  const int kIntMax = std::numeric_limits<int>::max();

  PlaneArrays pl;
  pl.edges = pools->edges;
  pl.supports = pools->supports;

  while (sp > 0) {
    const MultiCellFrame frame = mframes[--sp];
    const int fcount = frame.frag_count;
    if (cdiag != nullptr) {
      cdiag->cells += 1;
      if (frame.depth > cdiag->depth_seen) cdiag->depth_seen = frame.depth;
    }
    if (fcount == 0) {
      continue;
    }

    unsigned present_mask = 0u;
    for (int i = 0; i < fcount; ++i) {
      const std::int32_t mid = face_mesh_id[cw->frag[frame.frag_begin + i].id];
      present_mask |= (1u << static_cast<unsigned>(mid));
    }
    if (multi_cell_early_discard(op, custom_mask, dim, present_mask, frame.w_ref)) {
      if (cdiag != nullptr) {
        cdiag->early_discarded += 1;
      }
      continue;
    }

    SoupFace* const frag = &cw->frag[frame.frag_begin];
    const FaceAabb* const fa =
        (cw->frag_aabb != nullptr) ? (cw->frag_aabb + frame.frag_begin) : nullptr;

    bool make_leaf = (fcount <= limits.leaf_threshold);
    int split_axis = -1;
    std::int64_t split_q = 0;
    if (!make_leaf) {
      // Choose longest box axis with an interior integer coordinate
      std::int64_t best_span = 0;
      for (int ax = 0; ax < 3; ++ax) {
        if (frame.box.lo[ax] + 1 <= frame.box.hi[ax] - 1) {
          const std::int64_t span = frame.box.hi[ax] - frame.box.lo[ax];
          if (split_axis < 0 || span > best_span) {
            best_span = span;
            split_axis = ax;
          }
        }
      }
      if (split_axis < 0) {
        make_leaf = true;
      } else {
        split_q = frame.box.lo[split_axis] + (frame.box.hi[split_axis] - frame.box.lo[split_axis]) / 2;
        if (split_q <= frame.box.lo[split_axis]) split_q = frame.box.lo[split_axis] + 1;
        if (split_q >= frame.box.hi[split_axis]) split_q = frame.box.hi[split_axis] - 1;
      }
    }

    int need_neg_total = 0, need_pos_total = 0;
    int f_neg = 0, f_pos = 0;
    if (!make_leaf) {
      const int mark = detail_a5g::store_mark(work->ws);
      const int qtmp = detail_a5g::push_axis_plane(&work->ws, split_axis, split_q, 1);
      if (qtmp < 0) {
        detail_a5g::store_rewind(&work->ws, mark);
        at_cell(frame.depth, fcount);
        return F::failure(CellError::limit_planes);
      }
      SplitWork sw;
      sw.vertices = cw->split_vertices;
      sw.signs = cw->split_signs;
      sw.capacity = cw->split_capacity;
      BoundOut zero = {nullptr, nullptr, 0};
      bool probe_ok = true;
      for (int i = 0; i < fcount; ++i) {
        if (fa != nullptr && fa[i].bounded) {
          const int bc = frag[i].bounds.count;
          if (fa[i].hi[split_axis] <= split_q) {
            if (bc > kIntMax - need_neg_total) { probe_ok = false; break; }
            need_neg_total += bc;
            ++f_neg;
            continue;
          }
          if (fa[i].lo[split_axis] > split_q) {
            if (bc > kIntMax - need_pos_total) { probe_ok = false; break; }
            need_pos_total += bc;
            ++f_pos;
            continue;
          }
        }
        SplitInfo info;
        info.valid = false;
        Fallible<int, SplitError> r =
            split_polygon(pools->supports[frag[i].support_index], frag[i].bounds,
                          work->ws.store.planes[qtmp], 0, 0, sw, zero, zero, &info);
        if (!r.ok() && !info.valid) { probe_ok = false; break; }
        if (info.negative_bounds > kIntMax - need_neg_total ||
            info.positive_bounds > kIntMax - need_pos_total) { probe_ok = false; break; }
        need_neg_total += info.negative_bounds;
        need_pos_total += info.positive_bounds;
        if (info.negative_bounds > 0) ++f_neg;
        if (info.positive_bounds > 0) ++f_pos;
      }
      detail_a5g::store_rewind(&work->ws, mark);
      if (!probe_ok) {
        at_cell(frame.depth, fcount);
        return F::failure(CellError::split_failed);
      }
      if (f_neg == fcount && f_pos == fcount) make_leaf = true;
    }

    if (make_leaf) {
      if (fcount > limits.max_leaf_fragments) {
        at_cell(frame.depth, fcount);
        return F::failure(CellError::limit_fragments);
      }
      if (leaf_count >= leaf_capacity || leaf_count == kIntMax) {
        at_cell(frame.depth, fcount);
        return F::failure(CellError::insufficient_capacity);
      }
      MultiCellLeafJob& job = leaves[leaf_count];
      job.box = frame.box;
      job.reference = frame.reference;
      for (int k = 0; k < 3; ++k) {
        const int idx = frame.reference.def[k];
        if (idx < 0 || idx >= pools->support_count) {
          at_cell(frame.depth, fcount);
          return F::failure(CellError::invalid_input);
        }
        job.ref_defs[k] = pools->supports[idx];
      }
      for (int k = 0; k < kMaxMultiDim; ++k) job.w_ref[k] = frame.w_ref[k];
      job.frag_begin = frame.frag_begin;
      job.frag_count = fcount;
      job.depth = frame.depth;
      job.sibling = frame.sibling;
      ++leaf_count;
      if (cdiag != nullptr) cdiag->leaves += 1;
      continue;
    }

    if (frame.depth + 1 > limits.max_depth) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_depth);
    }
    if (cells_made + 2 > limits.max_cells) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_cells);
    }
    if (sp + 2 > mframe_capacity) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::insufficient_capacity);
    }
    const long long new_frags = static_cast<long long>(f_neg) + f_pos;
    const long long new_bounds = static_cast<long long>(need_neg_total) + need_pos_total;
    if (frags_total + new_frags > limits.max_fragments_total) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_fragments);
    }
    if (bounds_total + new_bounds > limits.max_bounds_total) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_bounds);
    }
    if (frag_used + new_frags > cw->frag_capacity || bound_used + new_bounds > cw->bound_capacity) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::insufficient_capacity);
    }
    if (pools->support_capacity - pools->support_count < 2) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_planes);
    }
    if (cw->permanent_base >= 0 && cw->permanent_slots > 0 &&
        (pools->support_count < cw->permanent_base ||
         cw->permanent_slots - (pools->support_count - cw->permanent_base) < 2)) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_planes);
    }
    if (work->ws.store.used != work->ws.store.prefix_count) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::invalid_input);
    }
    const int qneg = detail_a5g::push_axis_plane(&work->ws, split_axis, split_q, 1);
    const int qpos = detail_a5g::push_axis_plane(&work->ws, split_axis, split_q, -1);
    if (qneg < 0 || qpos < 0) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::limit_planes);
    }
    work->ws.store.prefix_count = work->ws.store.used;
    pools->support_count = work->ws.store.used;

    const int neg_frag_base = frag_used;
    const int pos_frag_base = frag_used + f_neg;
    const int neg_bound_base = bound_used;
    const int pos_bound_base = bound_used + need_neg_total;
    int nf = 0, pf = 0, nb = neg_bound_base, pb = pos_bound_base;
    SplitWork sw;
    sw.vertices = cw->split_vertices;
    sw.signs = cw->split_signs;
    sw.capacity = cw->split_capacity;

    for (int i = 0; i < fcount; ++i) {
      if (fa != nullptr && fa[i].bounded) {
        const bool only_neg = (fa[i].hi[split_axis] <= split_q);
        const bool only_pos = !only_neg && (fa[i].lo[split_axis] > split_q);
        if (only_neg || only_pos) {
          const int bc = frag[i].bounds.count;
          const std::ptrdiff_t src_off_d = frag[i].bounds.kind - cw->bkind;
          if (src_off_d < 0 || src_off_d > cw->bound_capacity - bc) {
            at_cell(frame.depth, fcount);
            return F::failure(CellError::split_failed);
          }
          const int src_off = static_cast<int>(src_off_d);
          if (only_neg) {
            if (bc > pos_bound_base - nb || nf >= f_neg) {
              at_cell(frame.depth, fcount);
              return F::failure(CellError::split_failed);
            }
            for (int j = 0; j < bc; ++j) {
              cw->bkind[nb + j] = cw->bkind[src_off + j];
              cw->bindex[nb + j] = cw->bindex[src_off + j];
              cw->bref[nb + j] = cw->bref[src_off + j];
            }
            SoupFace f = frag[i];
            f.bounds.kind = &cw->bkind[nb];
            f.bounds.index = &cw->bindex[nb];
            f.bounds.count = bc;
            cw->frag[neg_frag_base + nf] = f;
            cw->frag_aabb[neg_frag_base + nf] = fa[i];
            ++nf;
            nb += bc;
          } else {
            if (bc > (bound_used + static_cast<int>(new_bounds)) - pb || pf >= f_pos) {
              at_cell(frame.depth, fcount);
              return F::failure(CellError::split_failed);
            }
            for (int j = 0; j < bc; ++j) {
              cw->bkind[pb + j] = cw->bkind[src_off + j];
              cw->bindex[pb + j] = cw->bindex[src_off + j];
              cw->bref[pb + j] = cw->bref[src_off + j];
            }
            SoupFace f = frag[i];
            f.bounds.kind = &cw->bkind[pb];
            f.bounds.index = &cw->bindex[pb];
            f.bounds.count = bc;
            cw->frag[pos_frag_base + pf] = f;
            cw->frag_aabb[pos_frag_base + pf] = fa[i];
            ++pf;
            pb += bc;
          }
          continue;
        }
      }
      SplitInfo info;
      info.valid = false;
      BoundOut on, opv;
      on.kind = &cw->bkind[nb];
      on.index = &cw->bindex[nb];
      on.capacity = pos_bound_base - nb;
      opv.kind = &cw->bkind[pb];
      opv.index = &cw->bindex[pb];
      opv.capacity = (bound_used + static_cast<int>(new_bounds)) - pb;
      Fallible<int, SplitError> r =
          split_polygon(pools->supports[frag[i].support_index], frag[i].bounds,
                        pools->supports[qneg], qneg, qpos, sw, on, opv, &info);
      if (!r.ok() || !info.valid) {
        at_cell(frame.depth, fcount);
        return F::failure(CellError::split_failed);
      }
      for (int side = 0; side < 2; ++side) {
        const int base = (side == 0) ? nb : pb;
        const int cnt = (side == 0) ? info.negative_bounds : info.positive_bounds;
        const int cut = (side == 0) ? qneg : qpos;
        const int cut_inv = (side == 0) ? qpos : qneg;
        for (int j = 0; j < cnt; ++j) {
          CutPlaneRef ref;
          ref.kind = cw->bkind[base + j];
          ref.index = cw->bindex[base + j];
          ref.index_neg = -1;
          if (ref.kind == BoundKind::support && ref.index == cut) {
            ref.index_neg = cut_inv;
          } else {
            for (int k = 0; k < frag[i].bounds.count; ++k) {
              if (frag[i].bounds.kind[k] == ref.kind && frag[i].bounds.index[k] == ref.index) {
                const int off = static_cast<int>(&frag[i].bounds.kind[0] - cw->bkind);
                ref.index_neg = cw->bref[off + k].index_neg;
                break;
              }
            }
          }
          if (ref.index_neg < 0) {
            at_cell(frame.depth, fcount);
            return F::failure(CellError::split_failed);
          }
          cw->bref[base + j] = ref;
        }
      }
      if (info.negative_bounds > 0) {
        SoupFace f = frag[i];
        f.bounds.kind = &cw->bkind[nb];
        f.bounds.index = &cw->bindex[nb];
        f.bounds.count = info.negative_bounds;
        cw->frag[neg_frag_base + nf] = f;
        if (cw->frag_aabb != nullptr) {
          FaceAabb ca = (fa != nullptr) ? fa[i] : aabb_unbounded();
          if (ca.bounded && split_q < ca.hi[split_axis]) ca.hi[split_axis] = split_q;
          cw->frag_aabb[neg_frag_base + nf] = ca;
        }
        ++nf;
        nb += info.negative_bounds;
      }
      if (info.positive_bounds > 0) {
        SoupFace f = frag[i];
        f.bounds.kind = &cw->bkind[pb];
        f.bounds.index = &cw->bindex[pb];
        f.bounds.count = info.positive_bounds;
        cw->frag[pos_frag_base + pf] = f;
        if (cw->frag_aabb != nullptr) {
          FaceAabb ca = (fa != nullptr) ? fa[i] : aabb_unbounded();
          if (ca.bounded && split_q > ca.lo[split_axis]) ca.lo[split_axis] = split_q;
          cw->frag_aabb[pos_frag_base + pf] = ca;
        }
        ++pf;
        pb += info.positive_bounds;
      }
    }
    if (nf != f_neg || pf != f_pos) {
      at_cell(frame.depth, fcount);
      return F::failure(CellError::split_failed);
    }
    frag_used += static_cast<int>(new_frags);
    bound_used += static_cast<int>(new_bounds);
    frags_total += new_frags;
    bounds_total += new_bounds;
    if (cdiag != nullptr) {
      cdiag->fragments_made += new_frags;
      cdiag->bounds_made += new_bounds;
      cdiag->splits += 1;
      cdiag->split_fallback += 1;
    }
    cells_made += 2;

    MultiCellFrame child[2];
    for (int side = 0; side < 2; ++side) {
      MultiCellFrame& c = child[side];
      c.box = frame.box;
      if (side == 0) { c.box.hi[split_axis] = split_q; c.box.face[2 * split_axis] = qneg; }
      else { c.box.lo[split_axis] = split_q; c.box.face[2 * split_axis + 1] = qpos; }
      c.depth = frame.depth + 1;
      c.sibling = side;
      c.frag_begin = (side == 0) ? neg_frag_base : pos_frag_base;
      c.frag_count = (side == 0) ? nf : pf;
      for (int k = 0; k < kMaxMultiDim; ++k) c.w_ref[k] = 0;
    }
    {
      Soup psoup;
      psoup.faces = frag;
      psoup.count = fcount;
      psoup.dim = dim;
      std::int64_t pw[kMaxMultiDim];
      for (int k = 0; k < kMaxMultiDim; ++k) pw[k] = frame.w_ref[k];
      LocalContext pctx;
      pctx.soup = psoup;
      pctx.pl = pl;
      pctx.box = frame.box;
      pctx.reference = frame.reference;
      pctx.w_ref = pw;
      pctx.dim = dim;
      pctx.face_aabbs = fa;
      for (int side = 0; side < 2; ++side) {
        const long long slot_index = 3LL * (2LL * child[side].depth + child[side].sibling);
        if (slot_index < 0 || slot_index + 3 > cw->reserve_slots) {
          at_cell(frame.depth, fcount);
          return F::failure(CellError::invalid_input);
        }
        const int slot = cw->reserve_base + static_cast<int>(slot_index);
        SupportPlane defs_tmp[3] = {proto, proto, proto};
        ReferenceResult res;
        res.defs = defs_tmp;
        res.w = child[side].w_ref;
        BudgetState bs;
        GenerationDiagnostics gd;
        Fallible<Completion, GenerationError> r =
            update_reference(pctx, child[side].box, budget, &work->ws, &res, &bs, &gd);
        if (!r.ok() || r.value() != Completion::propagated) {
          at_cell(frame.depth, fcount);
          if (fail != nullptr && !r.ok()) {
            fail->has_gen = true;
            fail->gen = detail_a6::gen_error_of_completion(r);
          }
          if (r.ok() && r.value() == Completion::exhausted)
            return F::failure(CellError::reference_exhausted);
          return F::failure(CellError::reference_failed);
        }
        if (work->ws.store.used != work->ws.store.prefix_count) {
          at_cell(frame.depth, fcount);
          return F::failure(CellError::invalid_input);
        }
        for (int k = 0; k < 3; ++k) pools->supports[slot + k] = defs_tmp[k];
        child[side].reference.slot = res.point;
        for (int k = 0; k < 3; ++k) child[side].reference.def[k] = slot + k;
      }
    }
    mframes[sp++] = child[1];
    mframes[sp++] = child[0];
  }

  plan_out->total_faces = total;
  plan_out->faces_a = meshes[0].count;
  plan_out->support_count = pools->support_count;
  plan_out->edge_count = pools->edge_count;
  plan_out->leaf_count = leaf_count;
  plan_out->reserve_base = cw->reserve_base;
  plan_out->permanent_base = cw->permanent_base;
  plan_out->frag_used = frag_used;
  plan_out->bound_used = bound_used;
  return F::success(leaf_count);
}

// Execute a single collected multi-input leaf job (dim = 2..8, zero alloc, thread-safe with local buffers).
inline Fallible<int, BooleanError> multi_execute_leaf_job(
    const MultiCellLeafJob& job, const CellTreePlan& plan, int dim, const InputFaceTable& table,
    MultiBoolOp op, std::uint64_t custom_mask, BooleanPass pass, const CandidateBudget& budget,
    const CellWork& shared_cw, PlanePools* local_pools, BooleanWork* local_work,
    SoupFace* local_faces, int local_faces_cap, int* local_leaf_begin, int local_leaf_begin_cap,
    OutputSoup* leaf_out, OutputFaceMeta* leaf_meta, BooleanDiagnostics* bdiag,
    BooleanFailure* bfail) {
  using F = Fallible<int, BooleanError>;
  const auto entry_fail = [&](BooleanError e) {
    if (bfail != nullptr) { bfail->has_stage = true; bfail->stage = BooleanStage::build; }
    return F::failure(e);
  };
  if (local_pools == nullptr || local_work == nullptr || local_faces == nullptr ||
      local_leaf_begin == nullptr || leaf_out == nullptr)
    return entry_fail(BooleanError::invalid_input);
  if (local_pools->supports == nullptr || (plan.edge_count > 0 && local_pools->edges == nullptr))
    return entry_fail(BooleanError::invalid_input);
  if (shared_cw.frag == nullptr || shared_cw.bkind == nullptr || shared_cw.bindex == nullptr ||
      shared_cw.bref == nullptr)
    return entry_fail(BooleanError::invalid_input);
  if (shared_cw.frag_capacity < 0 || shared_cw.bound_capacity < 0 ||
      local_faces_cap < 0 || local_leaf_begin_cap < 1)
    return entry_fail(BooleanError::invalid_input);
  if (plan.total_faces < 0 || plan.faces_a < 0 || plan.faces_a > plan.total_faces)
    return entry_fail(BooleanError::invalid_input);
  if (plan.support_count < 0 || plan.support_count > local_pools->support_capacity)
    return entry_fail(BooleanError::invalid_input);
  if (plan.edge_count < 0 || plan.edge_count > local_pools->edge_capacity)
    return entry_fail(BooleanError::invalid_input);
  if (job.frag_count < 0 || job.frag_begin < 0 || job.frag_begin > shared_cw.frag_capacity ||
      job.frag_count > shared_cw.frag_capacity - job.frag_begin)
    return entry_fail(BooleanError::invalid_input);
  if (job.frag_count > local_faces_cap || job.frag_count >= local_leaf_begin_cap ||
      job.frag_count > local_work->face_capacity)
    return entry_fail(BooleanError::insufficient_capacity);

  local_pools->support_count = plan.support_count;
  local_pools->edge_count = plan.edge_count;
  for (int k = 0; k < 3; ++k) {
    const int idx = job.reference.def[k];
    if (idx < 0 || idx >= plan.support_count) return entry_fail(BooleanError::invalid_input);
    if (idx >= plan.reserve_base && idx < plan.permanent_base)
      local_pools->supports[idx] = job.ref_defs[k];
  }

  const SoupFace* src_frag =
      (job.frag_count > 0) ? (shared_cw.frag + job.frag_begin) : nullptr;
  int at = 0;
  for (int i = 0; i < job.frag_count; ++i) {
    if (src_frag[i].bounds.kind == nullptr) return entry_fail(BooleanError::invalid_input);
    const std::ptrdiff_t diff = src_frag[i].bounds.kind - shared_cw.bkind;
    if (diff < 0 || diff > shared_cw.bound_capacity || src_frag[i].bounds.count < 0 ||
        src_frag[i].bounds.count > shared_cw.bound_capacity - static_cast<int>(diff))
      return entry_fail(BooleanError::invalid_input);
    const int off = static_cast<int>(diff);
    local_leaf_begin[i] = off;
    at = off + src_frag[i].bounds.count;
    local_faces[i] = src_frag[i];
    local_faces[i].bounds.supports = local_pools->supports;
    local_faces[i].bounds.edges = local_pools->edges;
  }
  local_leaf_begin[job.frag_count] = at;

  local_work->ws.store.planes = local_pools->supports;
  local_work->ws.store.prefix_count = plan.support_count;
  local_work->ws.store.used = plan.support_count;
  local_work->ws.store.capacity = local_pools->support_capacity;

  int* const saved_fbb = local_work->face_bound_begin;
  CutPlaneRef* const saved_fer = local_work->face_edge_ref;
  const int saved_bcap = local_work->bound_capacity;
  local_work->face_bound_begin = local_leaf_begin;
  local_work->face_edge_ref = shared_cw.bref;
  local_work->bound_capacity = shared_cw.bound_capacity;

  PlaneArrays pl;
  pl.edges = local_pools->edges;
  pl.supports = local_pools->supports;
  Soup soup;
  soup.faces = local_faces;
  soup.count = job.frag_count;
  soup.dim = dim;
  std::int64_t wref[kMaxMultiDim];
  for (int k = 0; k < kMaxMultiDim; ++k) wref[k] = job.w_ref[k];
  LocalContext ctx;
  ctx.soup = soup;
  ctx.pl = pl;
  ctx.box = job.box;
  ctx.reference = job.reference;
  ctx.w_ref = wref;
  ctx.dim = dim;
  ctx.face_aabbs = (shared_cw.frag_aabb != nullptr && job.frag_count > 0)
                       ? (shared_cw.frag_aabb + job.frag_begin)
                       : nullptr;

  Fallible<int, BooleanError> r = multi_cell_execute(
      ctx, table, op, custom_mask, pass, budget, local_pools, local_work, leaf_out, leaf_meta,
      bdiag, bfail);

  local_work->face_bound_begin = saved_fbb;
  local_work->face_edge_ref = saved_fer;
  local_work->bound_capacity = saved_bcap;
  return r;
}

}  // namespace ember

#endif  // EMBER_MULTI_BOOLEAN_HPP
