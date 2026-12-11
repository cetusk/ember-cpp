#include "ember_c_api.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {

struct BoxMesh {
  std::vector<double> verts;
  std::vector<int32_t> tris;
  std::vector<int32_t> attrs;
};

BoxMesh make_box(double x0, double y0, double z0, double x1, double y1, double z1,
                 int32_t attr_base) {
  BoxMesh b;
  b.verts = {
      x0, y0, z0, x1, y0, z0, x1, y1, z0, x0, y1, z0,
      x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1,
  };
  b.tris = {
      0, 2, 1, 0, 3, 2,  // -Z
      4, 5, 6, 4, 6, 7,  // +Z
      0, 1, 5, 0, 5, 4,  // -Y
      2, 3, 7, 2, 7, 6,  // +Y
      0, 4, 7, 0, 7, 3,  // -X
      1, 2, 6, 1, 6, 5,  // +X
  };
  b.attrs.resize(12);
  for (int i = 0; i < 12; ++i) b.attrs[static_cast<std::size_t>(i)] = attr_base + i;
  return b;
}

EmberRawMesh view_of(const BoxMesh& b) {
  EmberRawMesh m;
  m.verts = b.verts.data();
  m.num_verts = static_cast<int32_t>(b.verts.size() / 3u);
  m.tris = b.tris.data();
  m.num_tris = static_cast<int32_t>(b.tris.size() / 3u);
  return m;
}

double signed_volume(const EmberMeshResult& r) {
  double v6 = 0.0;
  for (int32_t i = 0; i < r.num_tris; ++i) {
    const double* a = &r.verts[3 * r.tris[3 * i + 0]];
    const double* b = &r.verts[3 * r.tris[3 * i + 1]];
    const double* c = &r.verts[3 * r.tris[3 * i + 2]];
    const double cx = b[1] * c[2] - b[2] * c[1];
    const double cy = b[2] * c[0] - b[0] * c[2];
    const double cz = b[0] * c[1] - b[1] * c[0];
    v6 += a[0] * cx + a[1] * cy + a[2] * cz;
  }
  return v6 / 6.0;
}

bool near(double a, double b, double tol = 1e-6) {
  return std::fabs(a - b) <= tol;
}

}  // namespace

int main() {
  int fails = 0;
  auto check = [&](bool cond, const char* msg) {
    if (!cond) {
      std::fprintf(stderr, "FAIL: %s\n", msg);
      ++fails;
    }
  };

  EmberSession* sess = ember_session_create(/*use_gpu=*/1, /*num_threads=*/2);
  check(sess != nullptr, "ember_session_create");
  if (!sess) return 1;
  std::printf("ember_api_tests: has_gpu=%d gpu='%s'\n", ember_session_has_gpu(sess),
              ember_session_gpu_name(sess));

  // 1. 2-input Boolean + attribute propagation + lossless ESUP v1 export
  const BoxMesh a = make_box(0.0, 0.0, 0.0, 2.0, 2.0, 2.0, 100);
  const BoxMesh b = make_box(1.0, 0.0, 0.0, 3.0, 2.0, 2.0, 200);
  const EmberRawMesh ra = view_of(a);
  const EmberRawMesh rb = view_of(b);

  EmberMeshResult r_union;
  int rc = ember_session_boolean_mesh(sess, EMBER_OP_UNITE, &ra, &rb, a.attrs.data(),
                                      b.attrs.data(), 1, 1, 25, 12, /*want_exact_esoup=*/1,
                                      &r_union);
  check(rc == 0 && r_union.exit_code == 0, "2-input unite exit==0");
  check(near(signed_volume(r_union), 12.0), "2-input unite volume == 12.0");
  check(r_union.exact_esoup != nullptr && r_union.exact_esoup_size >= 64, "exact_esoup present");
  bool saw_a_attr = false, saw_b_attr = false;
  for (int32_t i = 0; i < r_union.num_tris; ++i) {
    if (r_union.tri_mesh_ids[i] == 0) {
      check(r_union.tri_attr_ids[i] == 100 + r_union.tri_orig_ids[i], "mesh 0 attr_id matches orig");
      saw_a_attr = true;
    } else if (r_union.tri_mesh_ids[i] == 1) {
      check(r_union.tri_attr_ids[i] == 200 + r_union.tri_orig_ids[i], "mesh 1 attr_id matches orig");
      saw_b_attr = true;
    } else {
      check(false, "unexpected mesh_id");
    }
  }
  check(saw_a_attr && saw_b_attr, "both mesh A and B attributes propagated");

  // 2. In-memory Iterated CSG (EMBER §6): (A U B) \ C without re-quantizing (A U B)
  const BoxMesh c = make_box(0.5, 0.5, -0.5, 2.5, 1.5, 2.5, 300);
  const EmberRawMesh rc_mesh = view_of(c);
  EmberMeshResult r_iter;
  rc = ember_session_boolean_esoup(sess, EMBER_OP_SUBTRACT, r_union.exact_esoup,
                                   r_union.exact_esoup_size, &rc_mesh, 0, 0, 25, 12, 1, &r_iter);
  check(rc == 0 && r_iter.exit_code == 0, "iterated esoup subtract exit==0");
  // Volume = 12 - (2.0 * 1.0 * 2.0) = 8.0
  check(near(signed_volume(r_iter), 8.0), "iterated esoup subtract volume == 8.0");
  ember_mesh_result_free(&r_iter);
  ember_mesh_result_free(&r_union);

  // 3. Multi-input 3-mesh union, intersection, subtract_all, and custom mask
  const BoxMesh m0 = make_box(0.0, 0.0, 0.0, 2.0, 2.0, 2.0, 1000);
  const BoxMesh m1 = make_box(1.0, 0.0, 0.0, 3.0, 2.0, 2.0, 2000);
  const BoxMesh m2 = make_box(1.0, 1.0, 0.0, 3.0, 3.0, 2.0, 3000);
  const EmberRawMesh arr3[3] = {view_of(m0), view_of(m1), view_of(m2)};
  const int32_t* attrs3[3] = {m0.attrs.data(), m1.attrs.data(), m2.attrs.data()};

  EmberMeshResult r3u, r3i, r3s, r3x;
  rc = ember_session_multi_boolean(sess, EMBER_OP_UNITE, 0ULL, 3, arr3, attrs3, 25, 12, 0, &r3u);
  check(rc == 0 && near(signed_volume(r3u), 16.0), "3-mesh unite volume == 16.0");
  if (ember_session_has_gpu(sess)) {
    check(r3u.stats.used_gpu == 1, "3-mesh unite used GPU");
    std::printf("ember_api_tests: 3-mesh unite GPU leaves=%d fallback=%d kernel=%.3fms\n",
                r3u.stats.gpu_leaves, r3u.stats.gpu_fallback_leaves, r3u.stats.gpu_kernel_ms);
  }
  bool seen_m[3] = {false, false, false};
  for (int32_t i = 0; i < r3u.num_tris; ++i) {
    const int32_t mid = r3u.tri_mesh_ids[i];
    check(mid >= 0 && mid < 3, "3-mesh mid in 0..2");
    if (mid >= 0 && mid < 3) {
      seen_m[mid] = true;
      check(r3u.tri_attr_ids[i] == (mid + 1) * 1000 + r3u.tri_orig_ids[i],
            "3-mesh attr matches orig");
    }
  }
  check(seen_m[0] && seen_m[1] && seen_m[2], "3-mesh all 3 meshes represented");
  ember_mesh_result_free(&r3u);

  rc = ember_session_multi_boolean(sess, EMBER_OP_INTERSECT, 0ULL, 3, arr3, attrs3, 25, 12, 0, &r3i);
  // Overlap of all 3 is [1,2] x [1,2] x [0,2] -> volume 2.0
  check(rc == 0 && near(signed_volume(r3i), 2.0), "3-mesh intersect volume == 2.0");
  ember_mesh_result_free(&r3i);

  rc = ember_session_multi_boolean(sess, EMBER_OP_SUBTRACT, 0ULL, 3, arr3, attrs3, 25, 12, 0, &r3s);
  // m0 \ (m1 U m2) = [0,1] x [0,2] x [0,2] -> volume 4.0
  check(rc == 0 && near(signed_volume(r3s), 4.0), "3-mesh subtract_all volume == 4.0");
  ember_mesh_result_free(&r3s);

  rc = ember_session_multi_boolean(sess, EMBER_OP_XOR, 0ULL, 3, arr3, attrs3, 25, 12, 0, &r3x);
  // 5 single-overlap cells (vol 2 each) + 1 triple-overlap cell (vol 2) = 12.0
  check(rc == 0 && near(signed_volume(r3x), 12.0), "3-mesh xor_parity volume == 12.0");
  ember_mesh_result_free(&r3x);

  // 4. Custom truth table: exactly 2 of 3 meshes (popcount == 2 -> bits 3, 5, 6 -> mask 0b01101000 = 0x68)
  EmberMeshResult r3c;
  rc = ember_session_multi_boolean(sess, EMBER_OP_CUSTOM_MASK, 0x68ULL, 3, arr3, attrs3, 25, 12, 0,
                                   &r3c);
  // m0&m1&!m2: [1,2]x[0,1]x[0,2]=2.0, m1&m2&!m0: [2,3]x[1,2]x[0,2]=2.0, m0&m2&!m1: empty -> total 4.0
  check(rc == 0 && near(signed_volume(r3c), 4.0), "3-mesh custom_mask (exactly 2 of 3) vol == 4.0");
  ember_mesh_result_free(&r3c);

  // 5. GPU vs CPU exact multi-input parity check (4 overlapping boxes, xor + unite + subtract)
  if (ember_session_has_gpu(sess)) {
    EmberSession* cpu_sess = ember_session_create(/*use_gpu=*/0, /*num_threads=*/2);
    check(cpu_sess != nullptr, "cpu_sess create");
    if (cpu_sess) {
      const BoxMesh m3 = make_box(0.5, 0.5, 0.5, 2.5, 2.5, 2.5, 4000);
      const EmberRawMesh arr4[4] = {view_of(m0), view_of(m1), view_of(m2), view_of(m3)};
      const int32_t* attrs4[4] = {m0.attrs.data(), m1.attrs.data(), m2.attrs.data(),
                                  m3.attrs.data()};
      const int ops[4] = {EMBER_OP_UNITE, EMBER_OP_INTERSECT, EMBER_OP_SUBTRACT, EMBER_OP_XOR};
      for (int oi = 0; oi < 4; ++oi) {
        EmberMeshResult rg, rc_res;
        int eg = ember_session_multi_boolean(sess, ops[oi], 0ULL, 4, arr4, attrs4, 25, 12, 0, &rg);
        int ec = ember_session_multi_boolean(cpu_sess, ops[oi], 0ULL, 4, arr4, attrs4, 25, 12, 0,
                                             &rc_res);
        check(eg == 0 && ec == 0, "4-mesh GPU vs CPU exit==0");
        check(rg.stats.used_gpu == 1, "4-mesh GPU used_gpu==1");
        check(near(signed_volume(rg), signed_volume(rc_res), 1e-5), "4-mesh GPU vs CPU vol match");
        ember_mesh_result_free(&rg);
        ember_mesh_result_free(&rc_res);
      }
      ember_session_destroy(cpu_sess);
    }
  }

  // 6. Adaptive high-valence pole handling (64-tri cone apex: strict L=25 fails closed,
  //    EMBER_AUTO_LEAF_THRESHOLD escalates & succeeds with exact volume)
  {
    const int N = 64;
    const double R = 1.0, H = 2.0;
    std::vector<double> cv;
    std::vector<int32_t> ct;
    // vertex 0 = apex (0,0,H), vertex 1 = base center (0,0,0), vertices 2..N+1 = ring
    cv.insert(cv.end(), {0.0, 0.0, H, 0.0, 0.0, 0.0});
    for (int i = 0; i < N; ++i) {
      const double ang =
          2.0 * 3.14159265358979323846 * static_cast<double>(i) / static_cast<double>(N);
      cv.push_back(R * std::cos(ang));
      cv.push_back(R * std::sin(ang));
      cv.push_back(0.0);
    }
    for (int i = 0; i < N; ++i) {
      const int v0 = 2 + i;
      const int v1 = 2 + ((i + 1) % N);
      // Side face (CCW outward)
      ct.insert(ct.end(), {v0, v1, 0});
      // Base face (CCW outward, -z normal)
      ct.insert(ct.end(), {1, v1, v0});
    }
    EmberRawMesh cone{cv.data(), static_cast<int32_t>(cv.size() / 3),
                      ct.data(), static_cast<int32_t>(ct.size() / 3)};
    const BoxMesh cut_box = make_box(-0.5, -0.5, 0.5, 0.5, 0.5, 2.5, 5000);
    EmberRawMesh cut_box_raw = view_of(cut_box);

    EmberMeshResult r_strict;
    int rc_strict = ember_session_boolean_mesh(sess, EMBER_OP_UNITE, &cone, &cut_box_raw, nullptr,
                                               nullptr, 0, 0, 25, 10, 0, &r_strict);
    check(rc_strict == 5, "high-valence 64-fan strict L=25 D=10 fails closed with exit=5");
    ember_mesh_result_free(&r_strict);

    EmberMeshResult r_auto;
    int rc_auto = ember_session_boolean_mesh(sess, EMBER_OP_UNITE, &cone, &cut_box_raw, nullptr,
                                             nullptr, 0, 0, EMBER_AUTO_LEAF_THRESHOLD, 10, 0,
                                             &r_auto);
    check(rc_auto == 0, "high-valence 64-fan EMBER_AUTO_LEAF_THRESHOLD succeeds");
    check(signed_volume(r_auto) > 2.0, "high-valence 64-fan auto unite volume > 2.0");
    ember_mesh_result_free(&r_auto);
  }

  ember_session_destroy(sess);
  if (fails == 0) {
    std::printf("ember_api_tests: ALL PASS\n");
    return 0;
  }
  std::fprintf(stderr, "ember_api_tests: %d FAILED\n", fails);
  return 1;
}
