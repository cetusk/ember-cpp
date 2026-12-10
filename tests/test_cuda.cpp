// ---- Stage 2 CUDA GPU Backend Unit & Exact Differential Tests -----------------------
//
// Verifies:
//   1. CUDA device detection & properties
//   2. k_build_triangle_planes: bit-for-bit limb parity vs CPU triangle_planes_from_points
//      on 5,000+ triangles (including large coords, slanted faces, and degenerate detection)
//   3. cuda_exact.cuh: exact DevInt<N> + binary64 FP filter (--fmad=false) parity vs CPU
//      intersect_3_planes / intersect_support_bounds / classify on 2,000+ queries
//      (including coplanar, near-coplanar, parallel, and extreme coordinate triples)
//   4. End-to-end ember_tool::compute(..., use_gpu=true) vs CPU across unite/intersect/subtract,
//      slanted cubes, coplanar overlap, and 2K-tri torus (both n=0 general PWN and n=1 NSI+NNC),
//      verified by independent GMP exact rational judge (tool_judge) + GPU hit rate > 0!

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "ember/boolean.hpp"
#include "ember/geometry.hpp"
#include "ember/gpu_buffers.hpp"
#include "ember/polygon.hpp"
#include "ember_cuda/cuda_backend.hpp"
#include "ember_tool/fp_guard.hpp"
#include "ember_tool/run.hpp"
#include "tool_judge.hpp"

namespace {

int g_fail = 0;

void fail_msg(const char* name, const std::string& msg) {
  std::fprintf(stderr, "FAIL [%s]: %s\n", name, msg.c_str());
  ++g_fail;
}

std::vector<ember::TriangleInput> make_box_tris(std::int64_t x0, std::int64_t y0, std::int64_t z0,
                                                std::int64_t x1, std::int64_t y1, std::int64_t z1) {
  const std::int64_t p[8][3] = {
      {x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0},
      {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1},
  };
  const int f[12][3] = {
      {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4},
      {2, 3, 7}, {2, 7, 6}, {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5},
  };
  std::vector<ember::TriangleInput> out;
  for (int i = 0; i < 12; ++i) {
    ember::TriangleInput t;
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 3; ++c) t.v[k][c] = p[f[i][k]][c];
    out.push_back(t);
  }
  return out;
}

std::vector<ember::TriangleInput> make_torus_tris(int nu, int nv, double R, double r, double ox,
                                                  double oy, double oz, double rot,
                                                  std::int64_t scale) {
  const double cr = std::cos(rot), sr = std::sin(rot);
  std::vector<std::array<std::int64_t, 3>> verts;
  verts.reserve(static_cast<std::size_t>(nu * nv));
  const double kPi = 3.14159265358979323846;
  for (int i = 0; i < nu; ++i) {
    const double u = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(nu);
    const double cu = std::cos(u), su = std::sin(u);
    for (int j = 0; j < nv; ++j) {
      const double v = 2.0 * kPi * static_cast<double>(j) / static_cast<double>(nv);
      const double cv = std::cos(v), sv = std::sin(v);
      const double x = (R + r * cv) * cu;
      const double y = (R + r * cv) * su;
      const double z = r * sv;
      const double xr = x * cr - z * sr + ox;
      const double yr = y + oy;
      const double zr = x * sr + z * cr + oz;
      verts.push_back({static_cast<std::int64_t>(std::llround(xr * static_cast<double>(scale))),
                       static_cast<std::int64_t>(std::llround(yr * static_cast<double>(scale))),
                       static_cast<std::int64_t>(std::llround(zr * static_cast<double>(scale)))});
    }
  }
  std::vector<ember::TriangleInput> tris;
  tris.reserve(static_cast<std::size_t>(nu * nv * 2));
  for (int i = 0; i < nu; ++i) {
    const int i2 = (i + 1) % nu;
    for (int j = 0; j < nv; ++j) {
      const int j2 = (j + 1) % nv;
      const int v00 = i * nv + j;
      const int v10 = i2 * nv + j;
      const int v11 = i2 * nv + j2;
      const int v01 = i * nv + j2;
      ember::TriangleInput t1, t2;
      for (int c = 0; c < 3; ++c) {
        t1.v[0][c] = verts[static_cast<std::size_t>(v00)][static_cast<std::size_t>(c)];
        t1.v[1][c] = verts[static_cast<std::size_t>(v10)][static_cast<std::size_t>(c)];
        t1.v[2][c] = verts[static_cast<std::size_t>(v11)][static_cast<std::size_t>(c)];
        t2.v[0][c] = verts[static_cast<std::size_t>(v00)][static_cast<std::size_t>(c)];
        t2.v[1][c] = verts[static_cast<std::size_t>(v11)][static_cast<std::size_t>(c)];
        t2.v[2][c] = verts[static_cast<std::size_t>(v01)][static_cast<std::size_t>(c)];
      }
      tris.push_back(t1);
      tris.push_back(t2);
    }
  }
  return tris;
}

void t_cuda_device_available() {
  if (!ember_cuda::cuda_is_available()) {
    fail_msg("device", "No CUDA device detected");
    return;
  }
  std::printf("[PASS] cuda_device: %s\n", ember_cuda::cuda_get_device_name().c_str());
}

void t_cuda_build_triangle_planes_exact() {
  constexpr int N = 5000;
  std::mt19937_64 rng(20261211ULL);
  std::uniform_int_distribution<std::int64_t> dist_big(-(1LL << 25), (1LL << 25));
  std::uniform_int_distribution<std::int64_t> dist_small(-1000, 1000);

  std::vector<ember::TriangleInput> tris;
  tris.reserve(N);
  while (static_cast<int>(tris.size()) < N) {
    ember::TriangleInput t;
    const bool big = (tris.size() % 2 == 0);
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 3; ++c) t.v[k][c] = big ? dist_big(rng) : dist_small(rng);
    auto q0 = ember::Entry::make_point(t.v[0][0], t.v[0][1], t.v[0][2]);
    auto q1 = ember::Entry::make_point(t.v[1][0], t.v[1][1], t.v[1][2]);
    auto q2 = ember::Entry::make_point(t.v[2][0], t.v[2][1], t.v[2][2]);
    if (!q0.ok() || !q1.ok() || !q2.ok()) continue;
    auto tp = ember::triangle_planes_from_points(q0.value(), q1.value(), q2.value());
    if (!tp.ok()) continue;
    tris.push_back(t);
  }

  std::vector<ember::GpuSupportPlane> gsup(N), gsup_neg(N);
  std::vector<ember::GpuEdgePlane> gedg(N * 3), gedg_neg(N * 3);
  std::vector<ember::GpuAabb> gaabb(N);
  int bad_idx = -1;
  double kms = 0.0;
  std::string err;
  if (!ember_cuda::cuda_build_triangle_planes(tris.data(), N, gsup.data(), gsup_neg.data(),
                                              gedg.data(), gedg_neg.data(), gaabb.data(), &bad_idx,
                                              &kms, &err)) {
    fail_msg("build_planes", "CUDA call failed: " + err);
    return;
  }
  if (bad_idx != -1) {
    fail_msg("build_planes", "unexpected bad_idx=" + std::to_string(bad_idx));
    return;
  }

  for (int i = 0; i < N; ++i) {
    const auto& t = tris[static_cast<std::size_t>(i)];
    auto q0 = ember::Entry::make_point(t.v[0][0], t.v[0][1], t.v[0][2]).value();
    auto q1 = ember::Entry::make_point(t.v[1][0], t.v[1][1], t.v[1][2]).value();
    auto q2 = ember::Entry::make_point(t.v[2][0], t.v[2][1], t.v[2][2]).value();
    auto tp = ember::triangle_planes_from_points(q0, q1, q2).value();
    const ember::GpuSupportPlane csup = ember::pack_support_plane(tp.support());
    const ember::GpuSupportPlane csup_n = ember::pack_support_plane(ember::negate_plane(tp.support()));
    const auto& gs = gsup[static_cast<std::size_t>(i)];
    const auto& gsn = gsup_neg[static_cast<std::size_t>(i)];
    if (gs.a != csup.a || gs.b != csup.b || gs.c != csup.c || gs.d_lo != csup.d_lo ||
        gs.d_hi != csup.d_hi || gsn.a != csup_n.a || gsn.b != csup_n.b || gsn.c != csup_n.c ||
        gsn.d_lo != csup_n.d_lo || gsn.d_hi != csup_n.d_hi) {
      fail_msg("build_planes", "support plane mismatch at i=" + std::to_string(i));
      return;
    }
    for (int e = 0; e < 3; ++e) {
      const ember::GpuEdgePlane ce = ember::pack_edge_plane(tp.edge(e));
      const ember::GpuEdgePlane cen = ember::pack_edge_plane(ember::negate_plane(tp.edge(e)));
      const auto& ge = gedg[static_cast<std::size_t>(3 * i + e)];
      const auto& gen = gedg_neg[static_cast<std::size_t>(3 * i + e)];
      if (ge.a != ce.a || ge.b != ce.b || ge.c != ce.c || ge.axis != ce.axis || ge.d != ce.d ||
          gen.a != cen.a || gen.b != cen.b || gen.c != cen.c || gen.axis != cen.axis ||
          gen.d != cen.d) {
        fail_msg("build_planes", "edge plane mismatch at i=" + std::to_string(i));
        return;
      }
    }
    const auto& gb = gaabb[static_cast<std::size_t>(i)];
    if (gb.bounded != 1) {
      fail_msg("build_planes", "unbounded aabb at i=" + std::to_string(i));
      return;
    }
    for (int c = 0; c < 3; ++c) {
      std::int64_t lo = t.v[0][c], hi = t.v[0][c];
      if (t.v[1][c] < lo) lo = t.v[1][c];
      if (t.v[1][c] > hi) hi = t.v[1][c];
      if (t.v[2][c] < lo) lo = t.v[2][c];
      if (t.v[2][c] > hi) hi = t.v[2][c];
      if (gb.lo[c] != lo || gb.hi[c] != hi) {
        fail_msg("build_planes", "aabb mismatch at i=" + std::to_string(i));
        return;
      }
    }
  }

  // Extreme valid coordinate (±(2^26-1)) and out-of-range (±2^26) rejection checks
  {
    const std::int64_t vmax = (1LL << 26) - 1;
    ember::TriangleInput ext_ok = {{{-vmax, -vmax, 0}, {vmax, -vmax, 0}, {0, vmax, vmax}}};
    ember::GpuSupportPlane es, esn;
    ember::GpuEdgePlane ee[3], een[3];
    ember::GpuAabb eb;
    int b_ok = -1;
    if (!ember_cuda::cuda_build_triangle_planes(&ext_ok, 1, &es, &esn, ee, een, &eb, &b_ok,
                                                nullptr, &err) ||
        b_ok != -1) {
      fail_msg("build_planes", "extreme valid coord failed");
      return;
    }
    ember::TriangleInput ext_oob = ext_ok;
    ext_oob.v[0][0] = (1LL << 26);  // out of range
    int b_oob = -1;
    if (!ember_cuda::cuda_build_triangle_planes(&ext_oob, 1, &es, &esn, ee, een, &eb, &b_oob,
                                                nullptr, &err) ||
        b_oob != 0) {
      fail_msg("build_planes", "out-of-range coord was not rejected");
      return;
    }
  }

  // Degenerate detection check
  std::vector<ember::TriangleInput> deg(4, tris[0]);
  deg[2].v[2][0] = deg[2].v[0][0];
  deg[2].v[2][1] = deg[2].v[0][1];
  deg[2].v[2][2] = deg[2].v[0][2];
  bad_idx = -1;
  if (!ember_cuda::cuda_build_triangle_planes(deg.data(), 4, gsup.data(), gsup_neg.data(),
                                              gedg.data(), gedg_neg.data(), gaabb.data(), &bad_idx,
                                              nullptr, &err) ||
      bad_idx != 2) {
    fail_msg("build_planes", "degenerate detection failed, expected 2 got " + std::to_string(bad_idx));
    return;
  }
  std::printf("[PASS] cuda_build_triangle_planes_exact (%d tris, kernel=%.3f ms, 0 limb diffs)\n", N,
              kms);
}

void t_cuda_exact_intersect_and_classify() {
  constexpr int Q = 2000;
  std::mt19937_64 rng(99887766ULL);
  std::uniform_int_distribution<std::int64_t> dist_big(-(1LL << 25), (1LL << 25));

  std::vector<ember::TrianglePlanes> pool;
  pool.reserve(400);
  while (pool.size() < 400) {
    std::int64_t v[3][3];
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 3; ++c) v[k][c] = dist_big(rng);
    auto q0 = ember::Entry::make_point(v[0][0], v[0][1], v[0][2]).value();
    auto q1 = ember::Entry::make_point(v[1][0], v[1][1], v[1][2]).value();
    auto q2 = ember::Entry::make_point(v[2][0], v[2][1], v[2][2]).value();
    auto tp = ember::triangle_planes_from_points(q0, q1, q2);
    if (tp.ok()) pool.push_back(tp.value());
  }

  std::vector<ember_cuda::CudaExactTestQuery> queries(Q);
  std::vector<ember_cuda::CudaExactTestResult> cpu_res(Q), gpu_res(Q);
  std::uniform_int_distribution<std::size_t> pick(0, pool.size() - 1);

  for (int i = 0; i < Q; ++i) {
    const auto& t1 = pool[pick(rng)];
    const auto& t2 = (i % 10 == 0) ? t1 : pool[pick(rng)];  // force parallel/coplanar cases
    const auto& t3 = pool[pick(rng)];
    const auto& tq = (i % 5 == 0) ? t1 : pool[pick(rng)];   // force exact-zero classify cases
    const int use_edge = (i % 2);
    const ember::EdgePlane& ep = t3.edge(i % 3);

    ember::SupportPlane qsup_cpu = tq.support();
    // Inject near-coplanar (tiny ±1 ULP perturbation in d -> forces exact DevInt<5> Stage 2 fallback!)
    // and axis-aligned support planes (exercises dev_classify_axis).
    if (i % 7 == 1) {
      ember::PlaneOffset one;
      ember::PlaneOffset::try_from_i64((i % 14 == 1) ? 1 : -1, one);
      auto pd = ember::add(t1.support().d(), one);
      auto mp = ember::Entry::make_plane(t1.support().a(), t1.support().b(), t1.support().c(), pd);
      if (mp.ok()) qsup_cpu = mp.value();
    } else if (i % 7 == 2) {
      ember::NormalComp z0, n1;
      ember::NormalComp::try_from_i64(0, z0);
      ember::NormalComp::try_from_i64((i % 14 == 2) ? 1 : -1, n1);
      ember::PlaneOffset d0;
      ember::PlaneOffset::try_from_i64((i % 3 == 0) ? 0 : (i - 1000), d0);
      const int ax = i % 3;
      auto mp = ember::Entry::make_plane(ax == 0 ? n1 : z0, ax == 1 ? n1 : z0, ax == 2 ? n1 : z0,
                                         d0);
      if (mp.ok()) qsup_cpu = mp.value();
    }

    queries[static_cast<std::size_t>(i)].s1 = ember::pack_support_plane(t1.support());
    queries[static_cast<std::size_t>(i)].s2 = ember::pack_support_plane(t2.support());
    queries[static_cast<std::size_t>(i)].s3 = ember::pack_support_plane(t3.support());
    queries[static_cast<std::size_t>(i)].query_sup = ember::pack_support_plane(qsup_cpu);
    queries[static_cast<std::size_t>(i)].query_edge = ember::pack_edge_plane(ep);
    queries[static_cast<std::size_t>(i)].use_edge_for_p3 = use_edge;

    auto hr = use_edge ? ember::intersect_support_bounds(t1.support(), t2.support(), ep)
                       : ember::intersect_3_planes(t1.support(), t2.support(), t3.support());
    cpu_res[static_cast<std::size_t>(i)].intersected = hr.ok() ? 1 : 0;
    cpu_res[static_cast<std::size_t>(i)].cls_sup =
        hr.ok() ? ember::classify(hr.value(), qsup_cpu) : 0;
    cpu_res[static_cast<std::size_t>(i)].cls_edge = hr.ok() ? ember::classify(hr.value(), ep) : 0;
  }

  std::string err;
  if (!ember_cuda::cuda_run_exact_test_queries(queries.data(), Q, gpu_res.data(), &err)) {
    fail_msg("exact_ops", "CUDA query failed: " + err);
    return;
  }
  for (int i = 0; i < Q; ++i) {
    const auto& c = cpu_res[static_cast<std::size_t>(i)];
    const auto& g = gpu_res[static_cast<std::size_t>(i)];
    if (c.intersected != g.intersected || c.cls_sup != g.cls_sup || c.cls_edge != g.cls_edge) {
      fail_msg("exact_ops", "mismatch at q=" + std::to_string(i) + " cpu=(" +
                                std::to_string(c.intersected) + "," + std::to_string(c.cls_sup) +
                                "," + std::to_string(c.cls_edge) + ") gpu=(" +
                                std::to_string(g.intersected) + "," + std::to_string(g.cls_sup) +
                                "," + std::to_string(g.cls_edge) + ")");
      return;
    }
  }
  std::printf("[PASS] cuda_exact_intersect_and_classify (%d queries, 0 mismatches)\n", Q);
}

void verify_gpu_vs_cpu_case(const char* label, const std::vector<ember::TriangleInput>& qa,
                            const std::vector<ember::TriangleInput>& qb, ember::BoolOp op,
                            ember::InputAssumptions assump, int leaf_thresh, bool expect_gpu_hit) {
  ember_tool::Options opt;
  opt.op = op;
  opt.leaf_threshold = leaf_thresh;
  opt.max_depth = 14;
  opt.threads = 4;
  opt.assumptions = assump;

  const int total_faces = static_cast<int>(qa.size() + qb.size());
  ember_tool::ArenaLimits lim;
  if (!ember_tool::make_cli_arena_limits(total_faces, opt, &lim)) {
    fail_msg(label, "make_cli_arena_limits failed");
    return;
  }

  ember_tool::Transform tr;
  tr.scale = 10000;
  tr.origin[0] = tr.origin[1] = tr.origin[2] = 0.0;

  ember_tool::BooleanArena arena_cpu, arena_gpu;
  ember_tool::ArenaError ae = ember_tool::ArenaError::bad_limits;
  if (!ember_tool::BooleanArena::create(lim, &arena_cpu, &ae) ||
      !ember_tool::BooleanArena::create(lim, &arena_gpu, &ae)) {
    fail_msg(label, "arena create failed");
    return;
  }

  ember_tool::Failure fc, fg;
  ember_tool::RunOutput rc, rg;
  const ember_tool::Exit ec =
      ember_tool::compute(qa, qb, op, false, tr, ember_tool::budget_fixed_v1(), opt.threads,
                          &arena_cpu, &fc, &rc, false, assump, /*use_gpu=*/false);
  const ember_tool::Exit eg =
      ember_tool::compute(qa, qb, op, false, tr, ember_tool::budget_fixed_v1(), opt.threads,
                          &arena_gpu, &fg, &rg, false, assump, /*use_gpu=*/true);
  if (ec != ember_tool::Exit::ok || eg != ember_tool::Exit::ok) {
    fail_msg(label, "compute failed ec=" + std::to_string(static_cast<int>(ec)) +
                        " eg=" + std::to_string(static_cast<int>(eg)));
    return;
  }
  if (expect_gpu_hit && (!rg.used_gpu || rg.gpu.gpu_leaves <= 0)) {
    fail_msg(label, "expected GPU to solve leaves, but used_gpu=" + std::to_string(rg.used_gpu) +
                        " gpu_leaves=" + std::to_string(rg.gpu.gpu_leaves));
    return;
  }

  // Independent GMP exact rational comparison (CPU vs GPU)
  tool_judge::Soup sc = tool_judge::read_soup(rc.exact_text);
  tool_judge::Soup sg = tool_judge::read_soup(rg.exact_text);
  if (!sc.ok || !sg.ok) {
    fail_msg(label, "parse_soup failed");
    return;
  }
  oracle::Q zero_q;
  mpq_set_ui(zero_q.v, 0, 1);
  // First judge CPU to obtain exact rational volume6 (volume mismatch vs 0 is expected when vol!=0,
  // while any geometry error sets err != "volume mismatch"), then judge GPU against CPU's volume6!
  tool_judge::JudgeReport jc = tool_judge::judge(sc, zero_q, false);
  if (!jc.ok && jc.err != "volume mismatch") {
    fail_msg(label, "CPU GMP geometry invalid: " + jc.err);
    return;
  }
  tool_judge::JudgeReport jg = tool_judge::judge(sg, jc.volume6, false);
  if (!jg.ok) {
    fail_msg(label, "GPU GMP judge failed: " + jg.err);
    return;
  }
  const double hit_pct = (rg.gpu.total_leaves > 0)
                             ? (100.0 * static_cast<double>(rg.gpu.gpu_leaves) /
                                static_cast<double>(rg.gpu.total_leaves))
                             : 0.0;
  std::printf("[PASS] %-24s polys(cpu=%d,gpu=%d) gpu_leaves=%d/%d (%.1f%%) kernel=%.3fms vol6_diff=0\n",
              label, rc.counts.poly_count, rg.counts.poly_count, rg.gpu.gpu_leaves,
              rg.gpu.total_leaves, hit_pct, rg.gpu.kernel_ms);
}

void t_cuda_end_to_end_exact_equivalence() {
  // 1. Overlapping cubes (force cell tree with leaf_threshold=8; cube faces have coplanar triangle
  // pairs so n=0 exercises coplanar fallback while n=1 NSI+NNC solves single-mesh leaves on GPU)
  {
    auto a = make_box_tris(0, 0, 0, 1000, 1000, 1000);
    auto b = make_box_tris(400, 300, 200, 1400, 1300, 1200);
    ember::InputAssumptions n0{};
    ember::InputAssumptions n1{true, true, true, true};
    verify_gpu_vs_cpu_case("cubes_offset_n0_unite", a, b, ember::BoolOp::unite, n0, 8, false);
    verify_gpu_vs_cpu_case("cubes_offset_n0_inter", a, b, ember::BoolOp::intersect, n0, 8, false);
    verify_gpu_vs_cpu_case("cubes_offset_n0_sub", a, b, ember::BoolOp::subtract, n0, 8, false);
    verify_gpu_vs_cpu_case("cubes_offset_n1_unite", a, b, ember::BoolOp::unite, n1, 8, true);
  }
  // 2. Coplanar overlapping cubes (tests clean CPU fallback on coplanar leaves + exact match)
  {
    auto a = make_box_tris(0, 0, 0, 1000, 1000, 1000);
    auto b = make_box_tris(500, 0, 0, 1500, 1000, 1000);
    ember::InputAssumptions n0{};
    verify_gpu_vs_cpu_case("cubes_coplanar_unite", a, b, ember::BoolOp::unite, n0, 8, false);
    verify_gpu_vs_cpu_case("cubes_coplanar_sub", a, b, ember::BoolOp::subtract, n0, 8, false);
  }
  // 3. 2,048-tri rotated intersecting tori (both n=0 general PWN and n=1 NSI+NNC)
  {
    auto a = make_torus_tris(32, 16, 1.0, 0.4, 0.0, 0.0, 0.0, 0.1, 100000);
    auto b = make_torus_tris(32, 16, 1.0, 0.4, 0.6, 0.3, 0.1, 0.7, 100000);
    ember::InputAssumptions n0{};
    ember::InputAssumptions nsi_only{true, false, true, false};
    ember::InputAssumptions n1{true, true, true, true};
    verify_gpu_vs_cpu_case("torus2K_n0_unite", a, b, ember::BoolOp::unite, n0, 25, true);
    verify_gpu_vs_cpu_case("torus2K_n0_inter", a, b, ember::BoolOp::intersect, n0, 25, true);
    verify_gpu_vs_cpu_case("torus2K_n0_sub", a, b, ember::BoolOp::subtract, n0, 25, true);
    verify_gpu_vs_cpu_case("torus2K_nsi_unite", a, b, ember::BoolOp::unite, nsi_only, 25, true);
    verify_gpu_vs_cpu_case("torus2K_n1_unite", a, b, ember::BoolOp::unite, n1, 25, true);
    verify_gpu_vs_cpu_case("torus2K_n1_inter", a, b, ember::BoolOp::intersect, n1, 25, true);
    verify_gpu_vs_cpu_case("torus2K_n1_sub", a, b, ember::BoolOp::subtract, n1, 25, true);

    // Dry-run GPU vs CPU count parity check
    ember_tool::Options opt;
    opt.op = ember::BoolOp::unite;
    opt.leaf_threshold = 25;
    opt.max_depth = 14;
    opt.threads = 4;
    ember_tool::ArenaLimits lim;
    ember_tool::make_cli_arena_limits(static_cast<int>(a.size() + b.size()), opt, &lim);
    ember_tool::Transform tr{{0.0, 0.0, 0.0}, 10000};
    ember_tool::BooleanArena ac, ag;
    ember_tool::ArenaError ae = ember_tool::ArenaError::bad_limits;
    ember_tool::BooleanArena::create(lim, &ac, &ae);
    ember_tool::BooleanArena::create(lim, &ag, &ae);
    ember_tool::Failure fc, fg;
    ember_tool::RunOutput rc, rg;
    auto ec = ember_tool::compute(a, b, ember::BoolOp::unite, /*dry_run=*/true, tr,
                                  ember_tool::budget_fixed_v1(), 4, &ac, &fc, &rc, false, n1,
                                  false);
    auto eg = ember_tool::compute(a, b, ember::BoolOp::unite, /*dry_run=*/true, tr,
                                  ember_tool::budget_fixed_v1(), 4, &ag, &fg, &rg, false, n1,
                                  true);
    if (ec != ember_tool::Exit::ok || eg != ember_tool::Exit::ok ||
        rc.counts.poly_count != rg.counts.poly_count ||
        rc.counts.bound_count != rg.counts.bound_count || !rg.used_gpu || rg.gpu.gpu_leaves <= 0) {
      fail_msg("torus2K_dry_run_gpu", "dry-run GPU vs CPU count parity failed");
    } else {
      std::printf("[PASS] torus2K_dry_run_gpu      polys=%d bounds=%d gpu_leaves=%d/%d\n",
                  rg.counts.poly_count, rg.counts.bound_count, rg.gpu.gpu_leaves,
                  rg.gpu.total_leaves);
    }
  }
}

}  // namespace

int main() {
  if (ember_tool::check_fp_environment() != ember_tool::FpEnvError::ok) {
    std::fprintf(stderr, "FAIL: host FP environment check failed\n");
    return 1;
  }
  t_cuda_device_available();
  if (g_fail == 0) {
    t_cuda_build_triangle_planes_exact();
    t_cuda_exact_intersect_and_classify();
    t_cuda_end_to_end_exact_equivalence();
  }
  if (g_fail != 0) {
    std::fprintf(stderr, "cuda_unit: %d failure(s)\n", g_fail);
    return 1;
  }
  std::printf("cuda_unit: ALL PASSED\n");
  return 0;
}
