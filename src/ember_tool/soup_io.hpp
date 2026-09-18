#ifndef EMBER_TOOL_SOUP_IO_HPP
#define EMBER_TOOL_SOUP_IO_HPP

// ---- 出力の保存（TOOL_DESIGN_PLAN 版8 §4・§5.3）-------------------------------
//
// ★ 厳密表現が正で、近似 OBJ は可視化用。両者を同じ契約にしない。
// ★ 係数は 10 進では書かない。PlaneOffset は BoundedInt<83> で int64 に入らず、
//   bounded_int.hpp に 10 進変換は無い（raw_limb だけ）。→【肢を固定幅の 16 進で書く】。
// ★ 原点 o は binary64 なので %a（16 進浮動小数点）で厳密に書く。
//   任意の binary64 は分母が 2^1074 に達し得るので、int64 の分母 1 つでは厳密に表せない。
// ★ N = support_count、M = edge_count（★ capacity ではない。容量側には A5 の補助枠が入る）。
// ★ 元面 ID の欄は作らない。読み手は support_index / 2 で辿れる（meshes 行で A と B を分ける）。

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "ember_tool/core_types.hpp"
#include "ember/boolean.hpp"
#include "ember/geometry.hpp"
#include "ember/polygon.hpp"
#include "ember_tool/quantize.hpp"

namespace ember_tool {

enum class SaveStage : unsigned char {
  create_temp,   // 公開前
  write,         // 公開前
  fsync_file,    // 公開前
  close_file,    // 公開前
  rename,        // 公開前（★ ここが「公開」の瞬間）
  fsync_dir      // ★ 公開後（旧出力は戻せない）
};

struct SaveOutcome {
  bool ok;
  bool published;      // rename を通ったか
  SaveStage stage;     // 失敗した段
  int err;             // errno
  std::size_t written; // ★ 一時ファイルへ実際に書けた byte 数（注入が効いた証跡）
};

namespace detail {

// 1 つの BoundedInt を「下位の肢から」固定幅 16 進で書く。★ 厳密・可逆・決定的。
template <int B>
inline void append_limbs_hex(const BoundedInt<B>& v, std::string* out) {
  char buf[24];
  for (int i = 0; i < BoundedInt<B>::limb_count; ++i) {
    if (i > 0) out->push_back(':');
    std::snprintf(buf, sizeof(buf), "%016llx",
                  static_cast<unsigned long long>(v.raw_limb(i)));
    out->append(buf);
  }
}

// BoundedInt → double（★ (a) 段階的近似。正しい丸めであるとは主張しない）。
// ★ コアの detail_a5g::int_to_double には依存しない（内部名前空間への依存を作らない）。
template <int B>
inline double limbs_to_double(const BoundedInt<B>& v) {
  const int n = BoundedInt<B>::limb_count;
  const bool neg = v.is_negative_raw();
  // 2 の補数を絶対値へ（下位から繰り上がりを追う）
  std::uint64_t mag[BoundedInt<B>::limb_count];
  if (!neg) {
    for (int i = 0; i < n; ++i) mag[i] = v.raw_limb(i);
  } else {
    std::uint64_t carry = 1;
    for (int i = 0; i < n; ++i) {
      const std::uint64_t inv = ~v.raw_limb(i);
      const std::uint64_t s = inv + carry;
      carry = (s < inv) ? 1u : 0u;
      mag[i] = s;
    }
  }
  double acc = 0.0;
  const double base = 18446744073709551616.0;  // 2^64（厳密）
  for (int i = n - 1; i >= 0; --i) acc = acc * base + static_cast<double>(mag[i]);
  return neg ? -acc : acc;
}

}  // namespace detail

// 厳密表現をバッファへ組む。★ 形式・欄順・並び順・改行・ロケールを固定する（§4.1）。
inline bool build_exact_text(const ember::OutputSoup& out, const ember::PlanePools& pools,
                             const Transform& t, int count_a, int count_b, std::string* text) {
  if (text == nullptr) return false;
  text->clear();
  char buf[256];

  text->append("ember-soup 3\n");
  std::snprintf(buf, sizeof(buf), "transform scale %lld origin %a %a %a rounding half_even\n",
                static_cast<long long>(t.scale), t.origin[0], t.origin[1], t.origin[2]);
  text->append(buf);
  std::snprintf(buf, sizeof(buf), "meshes %d %d\n", count_a, count_b);
  text->append(buf);

  std::snprintf(buf, sizeof(buf), "supports %d\n", pools.support_count);
  text->append(buf);
  for (int i = 0; i < pools.support_count; ++i) {
    const SupportPlane& s = pools.supports[i];
    text->append("  ");
    detail::append_limbs_hex(s.a(), text); text->push_back(' ');
    detail::append_limbs_hex(s.b(), text); text->push_back(' ');
    detail::append_limbs_hex(s.c(), text); text->push_back(' ');
    detail::append_limbs_hex(s.d(), text); text->push_back('\n');
  }

  std::snprintf(buf, sizeof(buf), "edges %d\n", pools.edge_count);
  text->append(buf);
  for (int i = 0; i < pools.edge_count; ++i) {
    const EdgePlane& e = pools.edges[i];
    std::snprintf(buf, sizeof(buf), "  %d ", e.axis());  // ★ axis も書く（係数だけでは復元できない）
    text->append(buf);
    detail::append_limbs_hex(e.a(), text); text->push_back(' ');
    detail::append_limbs_hex(e.b(), text); text->push_back(' ');
    detail::append_limbs_hex(e.c(), text); text->push_back(' ');
    detail::append_limbs_hex(e.d(), text); text->push_back('\n');
  }

  std::snprintf(buf, sizeof(buf), "polygons %d\n", out.poly_count);
  text->append(buf);
  for (int i = 0; i < out.poly_count; ++i) {
    const ember::OutputPolygon& p = out.polys[i];
    std::snprintf(buf, sizeof(buf), "  %d %d", p.support_index, p.bounds_count);
    text->append(buf);
    for (int k = 0; k < p.bounds_count; ++k) {
      const int j = p.bounds_begin + k;
      const char* kind = (out.bound_kind[j] == BoundKind::support) ? "s" : "e";
      std::snprintf(buf, sizeof(buf), " %s %d", kind, out.bound_index[j]);
      text->append(buf);
    }
    text->push_back('\n');
  }
  return true;
}

// 近似 OBJ の export（★ (a) 段階的近似。正しく丸めたとは主張しない。版8 §4.2）
//
// ★ 逆変換の評価順は p̂ = (q̂ / s) + o に固定する（先に割り、後で足す）。
//   q̂ / s + o と (q̂ + s·o) / s は別の値になり得るので、順序を決めないと決定的にならない。
// ★ 表記は %.17g・C ロケール（%a は使わない。OBJ の読み手が扱えない）。
inline bool build_approx_obj(const ember::OutputSoup& out, const ember::PlanePools& pools,
                             const Transform& t, std::vector<VertexSlot>* work,
                             std::string* text) {
  if (text == nullptr || work == nullptr) return false;
  text->clear();
  text->append("# ember-bool approximate export (staged rounding; no error bound)\n");
  char buf[256];
  const double sd = static_cast<double>(t.scale);
  if (!(sd > 0.0)) return false;

  std::vector<int> starts;
  std::string faces;
  int next = 1;  // OBJ の索引は 1 始まり
  for (int i = 0; i < out.poly_count; ++i) {
    const ember::OutputPolygon& p = out.polys[i];
    PolygonBounds pb;
    pb.kind = &out.bound_kind[p.bounds_begin];
    pb.index = &out.bound_index[p.bounds_begin];
    pb.edges = pools.edges;
    pb.supports = pools.supports;
    pb.count = p.bounds_count;
    if (static_cast<int>(work->size()) < p.bounds_count) return false;
    Fallible<int, VertexEnumError> r = enumerate_vertices(
        pools.supports[p.support_index], pb, work->data(), static_cast<int>(work->size()));
    if (!r.ok()) return false;
    const int n = r.value();
    if (n < 3) return false;
    starts.push_back(next);
    for (int k = 0; k < n; ++k) {
      const HomogeneousPoint& h = (*work)[static_cast<std::size_t>(k)].point();
      const double x4 = detail::limbs_to_double(h.x4());
      if (x4 == 0.0) return false;
      const double xs[3] = {detail::limbs_to_double(h.x1()), detail::limbs_to_double(h.x2()),
                            detail::limbs_to_double(h.x3())};
      double ph[3];
      for (int c = 0; c < 3; ++c) {
        const double q = xs[c] / x4;          // 量子化座標系の近似値 q̂
        const double v = (q / sd) + t.origin[c];  // ★ 先に割り、後で足す
        if (!std::isfinite(v)) return false;  // ★ 有限性（1.0e308 との比較では DBL_MAX 近傍を誤って弾く）
        ph[c] = v;
      }
      std::snprintf(buf, sizeof(buf), "v %.17g %.17g %.17g\n", ph[0], ph[1], ph[2]);
      text->append(buf);
      ++next;
    }
    faces.append("f");
    for (int k = 0; k < n; ++k) {
      std::snprintf(buf, sizeof(buf), " %d", starts.back() + k);
      faces.append(buf);
    }
    faces.push_back('\n');
  }
  text->append(faces);
  return true;
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_SOUP_IO_HPP
