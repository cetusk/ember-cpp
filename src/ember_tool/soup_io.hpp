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

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

#include "ember_tool/core_types.hpp"
#include "ember/boolean.hpp"
#include "ember/geometry.hpp"
#include "ember/gpu_buffers.hpp"
#include "ember/polygon.hpp"
#include "ember_tool/mesh_io.hpp"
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
// ★ triangulate == true のとき、各凸多角形を扇形三角形 (v0, vk, v{k+1}) として出力する。
inline bool build_approx_obj(const ember::OutputSoup& out, const ember::PlanePools& pools,
                             const Transform& t, std::vector<VertexSlot>* work,
                             std::string* text, bool triangulate = false) {
  if (text == nullptr || work == nullptr) return false;
  text->clear();
  text->append("# ember-bool approximate export (staged rounding; no error bound)\n");
  char buf[256];
  const double sd = static_cast<double>(t.scale);
  if (!(sd > 0.0)) return false;

  std::vector<std::int64_t> starts;
  std::string faces;
  std::int64_t next = 1;  // OBJ の索引は 1 始まり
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
    const std::int64_t base = starts.back();
    if (triangulate) {
      for (int k = 1; k + 1 < n; ++k) {
        std::snprintf(buf, sizeof(buf), "f %lld %lld %lld\n", static_cast<long long>(base),
                      static_cast<long long>(base + k), static_cast<long long>(base + k + 1));
        faces.append(buf);
      }
    } else {
      faces.append("f");
      for (int k = 0; k < n; ++k) {
        std::snprintf(buf, sizeof(buf), " %lld", static_cast<long long>(base + k));
        faces.append(buf);
      }
      faces.push_back('\n');
    }
  }
  text->append(faces);
  return true;
}

// 近似 Binary STL の export（80B ヘッダ + uint32 三角形数 + 50B/三角形）。
// ★ 各凸多角形を厳密頂点列挙後に扇形三角形分割し、float64 で法線計算後に IEEE-754 float32 へ書き出す。
inline bool build_approx_stl_binary(const ember::OutputSoup& out, const ember::PlanePools& pools,
                                    const Transform& t, std::vector<VertexSlot>* work,
                                    std::string* bytes) {
  if (bytes == nullptr || work == nullptr) return false;
  bytes->clear();
  const double sd = static_cast<double>(t.scale);
  if (!(sd > 0.0)) return false;

  std::vector<float> tri_data;  // 12 floats per tri: nx,ny,nz, v0xyz, v1xyz, v2xyz
  std::vector<double> poly_pts;
  std::uint64_t tri_count = 0;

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

    poly_pts.resize(static_cast<std::size_t>(n) * 3u);
    for (int k = 0; k < n; ++k) {
      const HomogeneousPoint& h = (*work)[static_cast<std::size_t>(k)].point();
      const double x4 = detail::limbs_to_double(h.x4());
      if (x4 == 0.0) return false;
      const double xs[3] = {detail::limbs_to_double(h.x1()), detail::limbs_to_double(h.x2()),
                            detail::limbs_to_double(h.x3())};
      for (int c = 0; c < 3; ++c) {
        const double v = (xs[c] / x4) / sd + t.origin[c];
        if (!std::isfinite(v)) return false;
        poly_pts[static_cast<std::size_t>(k) * 3u + static_cast<std::size_t>(c)] = v;
      }
    }
    const double* v0 = &poly_pts[0];
    for (int k = 1; k + 1 < n; ++k) {
      if (tri_count >= 0xffffffffULL) return false;
      const double* v1 = &poly_pts[static_cast<std::size_t>(k) * 3u];
      const double* v2 = &poly_pts[static_cast<std::size_t>(k + 1) * 3u];
      const double e1[3] = {v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]};
      const double e2[3] = {v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]};
      double nx = e1[1] * e2[2] - e1[2] * e2[1];
      double ny = e1[2] * e2[0] - e1[0] * e2[2];
      double nz = e1[0] * e2[1] - e1[1] * e2[0];
      const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
      if (len > 0.0 && std::isfinite(len)) {
        nx /= len;
        ny /= len;
        nz /= len;
      } else {
        nx = ny = nz = 0.0;
      }
      const float rec[12] = {static_cast<float>(nx),    static_cast<float>(ny),
                             static_cast<float>(nz),    static_cast<float>(v0[0]),
                             static_cast<float>(v0[1]), static_cast<float>(v0[2]),
                             static_cast<float>(v1[0]), static_cast<float>(v1[1]),
                             static_cast<float>(v1[2]), static_cast<float>(v2[0]),
                             static_cast<float>(v2[1]), static_cast<float>(v2[2])};
      for (int c = 0; c < 12; ++c) {
        if (!std::isfinite(rec[c])) return false;
      }
      tri_data.insert(tri_data.end(), rec, rec + 12);
      ++tri_count;
    }
  }

  bytes->reserve(84u + static_cast<std::size_t>(tri_count) * 50u);
  char header[80];
  std::memset(header, 0, sizeof(header));
  const char* banner = "ember-bool approximate binary STL (staged rounding; no error bound)";
  std::memcpy(header, banner, std::strlen(banner));
  bytes->append(header, sizeof(header));

  const std::uint32_t cnt32 = static_cast<std::uint32_t>(tri_count);
  char cnt_buf[4];
  std::memcpy(cnt_buf, &cnt32, 4);
  bytes->append(cnt_buf, 4);

  const std::uint16_t attr = 0;
  char facet[50];
  for (std::uint64_t ti = 0; ti < tri_count; ++ti) {
    std::memcpy(facet, &tri_data[static_cast<std::size_t>(ti) * 12u], 48);
    std::memcpy(facet + 48, &attr, 2);
    bytes->append(facet, 50);
  }
  return true;
}

// ---- 厳密スープ（テキスト ember-soup 3 / バイナリ ESUP v1）の読み書き ---------------

struct LoadedExactPoly {
  std::int32_t support_index;
  std::int32_t bounds_begin;
  std::int32_t bounds_count;
};

struct LoadedExactSoup {
  Transform transform = {{0.0, 0.0, 0.0}, 1};
  int faces_a = 0;
  int faces_b = 0;
  std::vector<SupportPlane> supports;
  std::vector<EdgePlane> edges;
  std::vector<LoadedExactPoly> polys;
  std::vector<BoundKind> bound_kind;
  std::vector<int> bound_index;
};

inline bool transforms_exact_equal(const Transform& a, const Transform& b) {
  return a.scale == b.scale && a.origin[0] == b.origin[0] && a.origin[1] == b.origin[1] &&
         a.origin[2] == b.origin[2];
}

constexpr char kExactBinaryMagic[8] = {'E', 'S', 'U', 'P', 1, 0, 0, 0};

struct ExactBinaryHeader {
  char magic[8];
  std::int64_t scale;
  double origin[3];
  std::int32_t faces_a;
  std::int32_t faces_b;
  std::int32_t n_supports;
  std::int32_t n_edges;
  std::int32_t n_polys;
  std::int32_t n_bounds;
};

static_assert(sizeof(ExactBinaryHeader) == 64, "ExactBinaryHeader must be 64 bytes");
static_assert(sizeof(LoadedExactPoly) == 12, "LoadedExactPoly must be 12 bytes");

inline bool build_exact_binary(const ember::OutputSoup& out, const ember::PlanePools& pools,
                               const Transform& t, int count_a, int count_b, std::string* bytes) {
  if (bytes == nullptr) return false;
  if (pools.support_count < 0 || pools.edge_count < 0 || out.poly_count < 0 ||
      out.bound_count < 0 || count_a < 0 || count_b < 0)
    return false;
  bytes->clear();

  ExactBinaryHeader hdr;
  std::memcpy(hdr.magic, kExactBinaryMagic, 8);
  hdr.scale = t.scale;
  hdr.origin[0] = t.origin[0];
  hdr.origin[1] = t.origin[1];
  hdr.origin[2] = t.origin[2];
  hdr.faces_a = static_cast<std::int32_t>(count_a);
  hdr.faces_b = static_cast<std::int32_t>(count_b);
  hdr.n_supports = static_cast<std::int32_t>(pools.support_count);
  hdr.n_edges = static_cast<std::int32_t>(pools.edge_count);
  hdr.n_polys = static_cast<std::int32_t>(out.poly_count);
  hdr.n_bounds = static_cast<std::int32_t>(out.bound_count);

  const std::size_t total_size =
      sizeof(ExactBinaryHeader) +
      static_cast<std::size_t>(pools.support_count) * sizeof(ember::GpuSupportPlane) +
      static_cast<std::size_t>(pools.edge_count) * sizeof(ember::GpuEdgePlane) +
      static_cast<std::size_t>(out.poly_count) * sizeof(LoadedExactPoly) +
      static_cast<std::size_t>(out.bound_count) * (sizeof(std::uint8_t) + sizeof(std::int32_t));
  bytes->reserve(total_size);

  bytes->append(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
  for (int i = 0; i < pools.support_count; ++i) {
    const ember::GpuSupportPlane gp = ember::pack_support_plane(pools.supports[i]);
    bytes->append(reinterpret_cast<const char*>(&gp), sizeof(gp));
  }
  for (int i = 0; i < pools.edge_count; ++i) {
    const ember::GpuEdgePlane ge = ember::pack_edge_plane(pools.edges[i]);
    bytes->append(reinterpret_cast<const char*>(&ge), sizeof(ge));
  }
  for (int i = 0; i < out.poly_count; ++i) {
    LoadedExactPoly lp;
    lp.support_index = static_cast<std::int32_t>(out.polys[i].support_index);
    lp.bounds_begin = static_cast<std::int32_t>(out.polys[i].bounds_begin);
    lp.bounds_count = static_cast<std::int32_t>(out.polys[i].bounds_count);
    bytes->append(reinterpret_cast<const char*>(&lp), sizeof(lp));
  }
  for (int i = 0; i < out.bound_count; ++i) {
    const std::uint8_t bk = (out.bound_kind[i] == BoundKind::support) ? 1u : 0u;
    bytes->push_back(static_cast<char>(bk));
  }
  for (int i = 0; i < out.bound_count; ++i) {
    const std::int32_t bi = static_cast<std::int32_t>(out.bound_index[i]);
    bytes->append(reinterpret_cast<const char*>(&bi), sizeof(bi));
  }
  return true;
}

namespace detail_soup_parse {

inline bool parse_hex64(const char* s, std::size_t len, std::uint64_t* out) {
  if (len == 0 || len > 16 || out == nullptr) return false;
  std::uint64_t v = 0;
  for (std::size_t i = 0; i < len; ++i) {
    const char c = s[i];
    std::uint64_t d = 0;
    if (c >= '0' && c <= '9') d = static_cast<std::uint64_t>(c - '0');
    else if (c >= 'a' && c <= 'f') d = static_cast<std::uint64_t>(10 + (c - 'a'));
    else if (c >= 'A' && c <= 'F') d = static_cast<std::uint64_t>(10 + (c - 'A'));
    else return false;
    v = (v << 4) | d;
  }
  *out = v;
  return true;
}

template <int B>
inline bool parse_limbs_hex(const std::string& tok, BoundedInt<B>* out) {
  constexpr int kLimbs = BoundedInt<B>::limb_count;
  std::uint64_t raw[kLimbs];
  std::size_t pos = 0;
  for (int i = 0; i < kLimbs; ++i) {
    const std::size_t sep = tok.find(':', pos);
    const bool is_last = (i + 1 == kLimbs);
    if (is_last && sep != std::string::npos) return false;
    if (!is_last && sep == std::string::npos) return false;
    const std::size_t end = is_last ? tok.size() : sep;
    if (!parse_hex64(tok.data() + pos, end - pos, &raw[i])) return false;
    pos = end + 1;
  }
  return BoundedInt<B>::try_from_limbs(raw, kLimbs, *out);
}

inline void split_ws(const std::string& line, std::vector<std::string>* toks) {
  toks->clear();
  std::size_t i = 0;
  const std::size_t n = line.size();
  while (i < n) {
    while (i < n && (line[i] == ' ' || line[i] == '\t' || line[i] == '\r' || line[i] == '\n')) ++i;
    if (i >= n) break;
    const std::size_t s = i;
    while (i < n && line[i] != ' ' && line[i] != '\t' && line[i] != '\r' && line[i] != '\n') ++i;
    toks->emplace_back(line.data() + s, i - s);
  }
}

// Strict parser for transform origin in ember-soup 3 (accepts C99 hex floats %a and decimals;
// rejects inf/nan, leading/trailing whitespace, trailing garbage, and ERANGE).
inline bool parse_origin_double(const std::string& tok, double* out) {
  if (tok.empty() || out == nullptr) return false;
  if (tok[0] == ' ' || tok[0] == '\t' || tok[0] == '\r' || tok[0] == '\n') return false;
  for (char c : tok) {
    if (c == '\0') return false;
  }
  const char* s = tok.c_str();
  const char* p = (*s == '+' || *s == '-') ? (s + 1) : s;
  if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
    // Hex float must contain at least one hex digit and an exponent 'p'/'P'
    bool has_p = false;
    bool has_hex = false;
    for (const char* q = p + 2; *q != '\0'; ++q) {
      if (*q == 'p' || *q == 'P') { has_p = true; break; }
      if ((*q >= '0' && *q <= '9') || (*q >= 'a' && *q <= 'f') || (*q >= 'A' && *q <= 'F'))
        has_hex = true;
    }
    if (!has_p || !has_hex) return false;
  } else {
    return parse_double_strict(s, out);
  }
  errno = 0;
  char* end = nullptr;
  const double v = std::strtod(s, &end);
  if (end != s + tok.size()) return false;
  if (!std::isfinite(v)) return false;
  if (errno == ERANGE && v == 0.0) return false;
  *out = v;
  return true;
}

inline bool next_nonempty_line(const std::string& bytes, std::size_t* pos, std::string* line) {
  const std::size_t n = bytes.size();
  while (*pos < n) {
    const std::size_t start = *pos;
    std::size_t end = bytes.find('\n', start);
    if (end == std::string::npos) {
      end = n;
      *pos = n;
    } else {
      *pos = end + 1;
    }
    line->assign(bytes.data() + start, end - start);
    bool has_text = false;
    for (char c : *line) {
      if (c != ' ' && c != '\t' && c != '\r') {
        has_text = true;
        break;
      }
    }
    if (has_text) return true;
  }
  return false;
}

}  // namespace detail_soup_parse

inline bool read_exact_soup_binary(const std::string& bytes, int max_faces, LoadedExactSoup* out,
                                   std::string* err) {
  const auto fail = [err](const char* msg) {
    if (err != nullptr) *err = msg;
    return false;
  };
  if (out == nullptr) return fail("null output");
  if (bytes.size() < sizeof(ExactBinaryHeader)) return fail("binary soup truncated header");
  ExactBinaryHeader hdr;
  std::memcpy(&hdr, bytes.data(), sizeof(hdr));
  if (std::memcmp(hdr.magic, kExactBinaryMagic, 8) != 0) return fail("bad binary soup magic");

  Transform tr;
  tr.scale = hdr.scale;
  tr.origin[0] = hdr.origin[0];
  tr.origin[1] = hdr.origin[1];
  tr.origin[2] = hdr.origin[2];
  if (check_explicit(tr) != QuantizeError::ok) return fail("invalid transform in binary soup");
  if (hdr.faces_a < 0 || hdr.faces_b < 0 || hdr.n_supports < 0 || hdr.n_edges < 0 ||
      hdr.n_polys < 0 || hdr.n_bounds < 0)
    return fail("negative count in binary soup header");
  if (max_faces >= 0 && hdr.n_polys > max_faces) return fail("too many polygons in binary soup");

  const std::uint64_t expected_sz =
      static_cast<std::uint64_t>(sizeof(ExactBinaryHeader)) +
      static_cast<std::uint64_t>(hdr.n_supports) * sizeof(ember::GpuSupportPlane) +
      static_cast<std::uint64_t>(hdr.n_edges) * sizeof(ember::GpuEdgePlane) +
      static_cast<std::uint64_t>(hdr.n_polys) * sizeof(LoadedExactPoly) +
      static_cast<std::uint64_t>(hdr.n_bounds) * (sizeof(std::uint8_t) + sizeof(std::int32_t));
  if (static_cast<std::uint64_t>(bytes.size()) != expected_sz)
    return fail("binary soup byte length mismatch");

  std::size_t off = sizeof(ExactBinaryHeader);
  out->transform = tr;
  out->faces_a = hdr.faces_a;
  out->faces_b = hdr.faces_b;
  out->supports.clear();
  out->edges.clear();
  out->polys.clear();
  out->bound_kind.clear();
  out->bound_index.clear();
  out->supports.reserve(static_cast<std::size_t>(hdr.n_supports));
  out->edges.reserve(static_cast<std::size_t>(hdr.n_edges));
  out->polys.reserve(static_cast<std::size_t>(hdr.n_polys));
  out->bound_kind.reserve(static_cast<std::size_t>(hdr.n_bounds));
  out->bound_index.reserve(static_cast<std::size_t>(hdr.n_bounds));

  for (int i = 0; i < hdr.n_supports; ++i) {
    ember::GpuSupportPlane gp;
    std::memcpy(&gp, bytes.data() + off, sizeof(gp));
    off += sizeof(gp);
    Fallible<SupportPlane, PlaneEntryError> sp = ember::unpack_support_plane(gp);
    if (!sp.ok()) return fail("invalid support plane in binary soup");
    out->supports.push_back(sp.value());
  }
  for (int i = 0; i < hdr.n_edges; ++i) {
    ember::GpuEdgePlane ge;
    std::memcpy(&ge, bytes.data() + off, sizeof(ge));
    off += sizeof(ge);
    Fallible<EdgePlane, PlaneEntryError> ep = ember::unpack_edge_plane(ge);
    if (!ep.ok()) return fail("invalid edge plane in binary soup");
    out->edges.push_back(ep.value());
  }
  for (int i = 0; i < hdr.n_polys; ++i) {
    LoadedExactPoly lp;
    std::memcpy(&lp, bytes.data() + off, sizeof(lp));
    off += sizeof(lp);
    if (lp.support_index < 0 || lp.support_index >= hdr.n_supports || lp.bounds_count < 3 ||
        lp.bounds_begin < 0 || lp.bounds_begin > hdr.n_bounds ||
        lp.bounds_count > hdr.n_bounds - lp.bounds_begin)
      return fail("invalid polygon record in binary soup");
    out->polys.push_back(lp);
  }
  for (int i = 0; i < hdr.n_bounds; ++i) {
    const std::uint8_t bk = static_cast<std::uint8_t>(bytes[off++]);
    if (bk > 1u) return fail("invalid bound kind in binary soup");
    out->bound_kind.push_back((bk == 1u) ? BoundKind::support : BoundKind::edge);
  }
  for (int i = 0; i < hdr.n_bounds; ++i) {
    std::int32_t bi = 0;
    std::memcpy(&bi, bytes.data() + off, sizeof(bi));
    off += sizeof(bi);
    const int lim =
        (out->bound_kind[static_cast<std::size_t>(i)] == BoundKind::support) ? hdr.n_supports : hdr.n_edges;
    if (bi < 0 || bi >= lim) return fail("bound index out of range in binary soup");
    out->bound_index.push_back(static_cast<int>(bi));
  }
  return true;
}

inline bool read_exact_soup_text(const std::string& bytes, int max_faces, LoadedExactSoup* out,
                                 std::string* err) {
  const auto fail = [err](const char* msg) {
    if (err != nullptr) *err = msg;
    return false;
  };
  if (out == nullptr) return fail("null output");
  std::size_t pos = 0;
  std::string line;
  std::vector<std::string> toks;

  if (!detail_soup_parse::next_nonempty_line(bytes, &pos, &line)) return fail("empty soup file");
  detail_soup_parse::split_ws(line, &toks);
  if (toks.size() != 2 || toks[0] != "ember-soup" || toks[1] != "3")
    return fail("expected 'ember-soup 3' header");

  if (!detail_soup_parse::next_nonempty_line(bytes, &pos, &line)) return fail("missing transform line");
  detail_soup_parse::split_ws(line, &toks);
  if (toks.size() != 9 || toks[0] != "transform" || toks[1] != "scale" || toks[3] != "origin" ||
      toks[7] != "rounding" || toks[8] != "half_even")
    return fail("malformed transform line");
  Transform tr;
  long long sv = 0;
  if (!parse_i64_strict(toks[2].c_str(), &sv)) return fail("invalid transform scale");
  tr.scale = sv;
  for (int c = 0; c < 3; ++c) {
    if (!detail_soup_parse::parse_origin_double(toks[static_cast<std::size_t>(4 + c)],
                                                &tr.origin[c]))
      return fail("invalid transform origin");
  }
  if (check_explicit(tr) != QuantizeError::ok) return fail("transform out of range");

  if (!detail_soup_parse::next_nonempty_line(bytes, &pos, &line)) return fail("missing meshes line");
  detail_soup_parse::split_ws(line, &toks);
  long long fa = 0, fb = 0;
  if (toks.size() != 3 || toks[0] != "meshes" || !parse_i64_strict(toks[1].c_str(), &fa) ||
      !parse_i64_strict(toks[2].c_str(), &fb) || fa < 0 || fb < 0 || fa > 0x7fffffffLL ||
      fb > 0x7fffffffLL)
    return fail("malformed meshes line");

  if (!detail_soup_parse::next_nonempty_line(bytes, &pos, &line)) return fail("missing supports line");
  detail_soup_parse::split_ws(line, &toks);
  long long ns = 0;
  if (toks.size() != 2 || toks[0] != "supports" || !parse_i64_strict(toks[1].c_str(), &ns) ||
      ns < 0 || ns > 0x7fffffffLL)
    return fail("malformed supports header");

  out->transform = tr;
  out->faces_a = static_cast<int>(fa);
  out->faces_b = static_cast<int>(fb);
  out->supports.clear();
  out->edges.clear();
  out->polys.clear();
  out->bound_kind.clear();
  out->bound_index.clear();
  const std::size_t max_lines_est = bytes.size() / 16u + 1u;
  try {
    const std::size_t rs =
        (static_cast<std::size_t>(ns) < max_lines_est) ? static_cast<std::size_t>(ns) : max_lines_est;
    out->supports.reserve(rs);

    for (long long i = 0; i < ns; ++i) {
      if (!detail_soup_parse::next_nonempty_line(bytes, &pos, &line))
        return fail("unexpected EOF in supports");
      detail_soup_parse::split_ws(line, &toks);
      if (toks.size() != 4) return fail("malformed support plane line");
      ember::NormalComp a, b, c;
      ember::PlaneOffset d;
      if (!detail_soup_parse::parse_limbs_hex(toks[0], &a) ||
          !detail_soup_parse::parse_limbs_hex(toks[1], &b) ||
          !detail_soup_parse::parse_limbs_hex(toks[2], &c) ||
          !detail_soup_parse::parse_limbs_hex(toks[3], &d))
        return fail("invalid support plane coefficients");
      Fallible<SupportPlane, PlaneEntryError> sp = Entry::make_plane(a, b, c, d);
      if (!sp.ok()) return fail("support plane failed Entry::make_plane");
      out->supports.push_back(sp.value());
    }

    if (!detail_soup_parse::next_nonempty_line(bytes, &pos, &line)) return fail("missing edges line");
    detail_soup_parse::split_ws(line, &toks);
    long long ne = 0;
    if (toks.size() != 2 || toks[0] != "edges" || !parse_i64_strict(toks[1].c_str(), &ne) ||
        ne < 0 || ne > 0x7fffffffLL)
      return fail("malformed edges header");
    const std::size_t re =
        (static_cast<std::size_t>(ne) < max_lines_est) ? static_cast<std::size_t>(ne) : max_lines_est;
    out->edges.reserve(re);

    for (long long i = 0; i < ne; ++i) {
      if (!detail_soup_parse::next_nonempty_line(bytes, &pos, &line))
        return fail("unexpected EOF in edges");
      detail_soup_parse::split_ws(line, &toks);
      if (toks.size() != 5) return fail("malformed edge plane line");
      long long axis = -1;
      if (!parse_i64_strict(toks[0].c_str(), &axis) || axis < 0 || axis > 2)
        return fail("invalid edge plane axis");
      ember::EdgeNormalComp a, b, c;
      ember::EdgeOffset d;
      if (!detail_soup_parse::parse_limbs_hex(toks[1], &a) ||
          !detail_soup_parse::parse_limbs_hex(toks[2], &b) ||
          !detail_soup_parse::parse_limbs_hex(toks[3], &c) ||
          !detail_soup_parse::parse_limbs_hex(toks[4], &d))
        return fail("invalid edge plane coefficients");
      Fallible<EdgePlane, PlaneEntryError> ep = Entry::make_edge_plane(
          static_cast<std::int64_t>(a.raw_limb(0)), static_cast<std::int64_t>(b.raw_limb(0)),
          static_cast<std::int64_t>(c.raw_limb(0)), static_cast<std::int64_t>(d.raw_limb(0)),
          static_cast<int>(axis));
      if (!ep.ok()) return fail("edge plane failed Entry::make_edge_plane");
      out->edges.push_back(ep.value());
    }

    if (!detail_soup_parse::next_nonempty_line(bytes, &pos, &line))
      return fail("missing polygons line");
    detail_soup_parse::split_ws(line, &toks);
    long long np = 0;
    if (toks.size() != 2 || toks[0] != "polygons" || !parse_i64_strict(toks[1].c_str(), &np) ||
        np < 0 || np > 0x7fffffffLL)
      return fail("malformed polygons header");
    if (max_faces >= 0 && np > max_faces) return fail("too many polygons in soup");
    const std::size_t rp =
        (static_cast<std::size_t>(np) < max_lines_est) ? static_cast<std::size_t>(np) : max_lines_est;
    out->polys.reserve(rp);

    for (long long i = 0; i < np; ++i) {
      if (!detail_soup_parse::next_nonempty_line(bytes, &pos, &line))
        return fail("unexpected EOF in polygons");
      detail_soup_parse::split_ws(line, &toks);
      if (toks.size() < 2) return fail("malformed polygon line");
      long long sidx = -1, bcnt = -1;
      if (!parse_i64_strict(toks[0].c_str(), &sidx) || !parse_i64_strict(toks[1].c_str(), &bcnt) ||
          sidx < 0 || sidx >= ns || bcnt < 3 || bcnt > 0x7fffffffLL)
        return fail("invalid polygon header");
      if (toks.size() != static_cast<std::size_t>(2 + 2 * bcnt))
        return fail("polygon bound token count mismatch");
      if (out->bound_kind.size() > static_cast<std::size_t>(0x7fffffff) - static_cast<std::size_t>(bcnt))
        return fail("total bounds overflow");
      LoadedExactPoly lp;
      lp.support_index = static_cast<std::int32_t>(sidx);
      lp.bounds_begin = static_cast<std::int32_t>(out->bound_kind.size());
      lp.bounds_count = static_cast<std::int32_t>(bcnt);
      for (long long k = 0; k < bcnt; ++k) {
        const std::string& ks = toks[static_cast<std::size_t>(2 + 2 * k)];
        long long bidx = -1;
        if (!parse_i64_strict(toks[static_cast<std::size_t>(3 + 2 * k)].c_str(), &bidx))
          return fail("invalid polygon bound index");
        if (ks == "s") {
          if (bidx < 0 || bidx >= ns) return fail("support bound index out of range");
          out->bound_kind.push_back(BoundKind::support);
        } else if (ks == "e") {
          if (bidx < 0 || bidx >= ne) return fail("edge bound index out of range");
          out->bound_kind.push_back(BoundKind::edge);
        } else {
          return fail("invalid bound kind token");
        }
        out->bound_index.push_back(static_cast<int>(bidx));
      }
      out->polys.push_back(lp);
    }
    if (detail_soup_parse::next_nonempty_line(bytes, &pos, &line))
      return fail("unexpected trailing data in soup");
  } catch (const std::bad_alloc&) {
    return fail("out of memory while parsing soup");
  } catch (const std::length_error&) {
    return fail("length overflow while parsing soup");
  }
  return true;
}

inline bool read_exact_soup_file(const char* path, int max_faces, LoadedExactSoup* out,
                                 std::string* err) {
  const auto fail = [err](const char* msg) {
    if (err != nullptr) *err = msg;
    return false;
  };
  if (path == nullptr || out == nullptr) return fail("null argument");
  std::FILE* fp = std::fopen(path, "rb");
  if (fp == nullptr) return fail("failed to open soup file");
  std::string bytes;
  char chunk[16384];
  while (true) {
    const std::size_t n = std::fread(chunk, 1, sizeof(chunk), fp);
    if (n > 0) bytes.append(chunk, n);
    if (n < sizeof(chunk)) {
      if (std::ferror(fp)) {
        std::fclose(fp);
        return fail("read error on soup file");
      }
      break;
    }
  }
  std::fclose(fp);
  if (bytes.size() >= 8 && std::memcmp(bytes.data(), kExactBinaryMagic, 8) == 0) {
    return read_exact_soup_binary(bytes, max_faces, out, err);
  }
  return read_exact_soup_text(bytes, max_faces, out, err);
}

// 量子化済み三角形メッシュを LoadedExactSoup へ変換（--a-soup + --b 混合入力の共通化）。
inline bool triangle_mesh_to_exact_soup(const std::vector<ember::TriangleInput>& tris,
                                        const Transform& tr, LoadedExactSoup* out,
                                        std::string* err) {
  const auto fail = [err](const char* msg) {
    if (err != nullptr) *err = msg;
    return false;
  };
  if (out == nullptr) return fail("null output");
  if (tris.size() > static_cast<std::size_t>(0x7fffffff / 3))
    return fail("triangle count exceeds 32-bit bound index limit");
  out->transform = tr;
  out->faces_a = static_cast<int>(tris.size());
  out->faces_b = 0;
  out->supports.clear();
  out->edges.clear();
  out->polys.clear();
  out->bound_kind.clear();
  out->bound_index.clear();
  out->supports.reserve(tris.size());
  out->edges.reserve(tris.size() * 3u);
  out->polys.reserve(tris.size());
  out->bound_kind.reserve(tris.size() * 3u);
  out->bound_index.reserve(tris.size() * 3u);

  for (std::size_t i = 0; i < tris.size(); ++i) {
    const auto p0 = Entry::make_point(tris[i].v[0][0], tris[i].v[0][1], tris[i].v[0][2]);
    const auto p1 = Entry::make_point(tris[i].v[1][0], tris[i].v[1][1], tris[i].v[1][2]);
    const auto p2 = Entry::make_point(tris[i].v[2][0], tris[i].v[2][1], tris[i].v[2][2]);
    if (!p0.ok() || !p1.ok() || !p2.ok()) return fail("triangle vertex out of range");
    const auto tp = triangle_planes_from_points(p0.value(), p1.value(), p2.value());
    if (!tp.ok()) return fail("degenerate triangle");
    const int sidx = static_cast<int>(out->supports.size());
    out->supports.push_back(tp.value().support());
    const int bbegin = static_cast<int>(out->bound_kind.size());
    for (int e = 0; e < 3; ++e) {
      const int eidx = static_cast<int>(out->edges.size());
      out->edges.push_back(tp.value().edge(e));
      out->bound_kind.push_back(BoundKind::edge);
      out->bound_index.push_back(eidx);
    }
    LoadedExactPoly lp;
    lp.support_index = static_cast<std::int32_t>(sidx);
    lp.bounds_begin = static_cast<std::int32_t>(bbegin);
    lp.bounds_count = 3;
    out->polys.push_back(lp);
  }
  return true;
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_SOUP_IO_HPP
