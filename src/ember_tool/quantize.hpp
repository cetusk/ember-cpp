#ifndef EMBER_TOOL_QUANTIZE_HPP
#define EMBER_TOOL_QUANTIZE_HPP

// ---- 量子化（TOOL_DESIGN_PLAN 版8 §2）-----------------------------------------
//
// ★ ここは全部「私たちの解釈」である。論文が指定しているのは 26 ビット量子化の
//   解像度の説明であって、対称範囲を幅いっぱいに割り当てる規約ではない（SPEC.md §1.5）。
// ★ 厳密なのは【量子化後の入力】に対してである。原座標からの量子化は丸めであって厳密ではない。
// ★ FP の実行環境（丸め方向・FTZ/DAZ）の確認は fp_guard.hpp が【入口で】行う。ここでは行わない。

#include <cmath>
#include <cstdint>
#include <vector>

#include "ember_tool/core_types.hpp"
#include "ember/boolean.hpp"
#include "ember/geometry.hpp"

namespace ember_tool {

constexpr double kScaleMax = 2147483647.0;  // 2^31 - 1（★ 採用値。導出ではない）
constexpr int kMargin = 2;                  // ★ 余白は「s の側の逃げ」であって保証ではない

enum class QuantizeError : unsigned char {
  ok = 0,
  non_finite,        // o / r / t のいずれかが非有限、または sd が NaN
  scale_too_small,   // sd < 1
  out_of_range,      // 整数変換の前または後で範囲外
  degenerate,        // 量子化後に面積 0 の三角形になった
  bad_explicit       // 明示指定の s / o が範囲外
};

struct Transform {
  double origin[3];
  std::int64_t scale;
};

struct RawTri {
  double v[3][3];
};

// ★ 最近接・偶数丸め。std::nearbyint を使わない（丸めモードに依存させない）。
inline double round_half_even(double x) {
  if (!std::isfinite(x)) return x;
  const double f = std::floor(x);
  const double d = x - f;
  if (d > 0.5) return f + 1.0;
  if (d < 0.5) return f;
  // ちょうど中点: 偶数側へ
  const double half = f * 0.5;
  return (half == std::floor(half)) ? f : f + 1.0;
}

// 面から参照された頂点だけを対象にして AABB と r を求める。
// ★ 孤立頂点は入れない（1 個で s が不要に小さくなるのを防ぐ）。
struct Extent {
  bool any;        // 参照頂点が 1 つでもあったか
  double lo[3];
  double hi[3];
};

inline bool gather_extent(const std::vector<RawTri>& tris, Extent* e) {
  if (e == nullptr) return false;
  e->any = false;
  for (int c = 0; c < 3; ++c) {
    e->lo[c] = 0.0;
    e->hi[c] = 0.0;
  }
  // ★ 1 周目は有限性だけを見る（非有限が 1 つでもあれば、範囲を作らずに戻る）
  for (std::size_t i = 0; i < tris.size(); ++i)
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 3; ++c)
        if (!std::isfinite(tris[i].v[k][c])) return false;
  if (tris.empty()) return true;  // ★ 参照頂点 0 個（経路 (i)）
  // ★ 2 周目で範囲を取る。初期値は最初の頂点（軸ごとのずれを作らない）
  for (int c = 0; c < 3; ++c) {
    e->lo[c] = tris[0].v[0][c];
    e->hi[c] = tris[0].v[0][c];
  }
  for (std::size_t i = 0; i < tris.size(); ++i)
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 3; ++c) {
        const double x = tris[i].v[k][c];
        if (x < e->lo[c]) e->lo[c] = x;
        if (x > e->hi[c]) e->hi[c] = x;
      }
  e->any = true;
  return true;
}

// 自動導出。★ 3 経路（参照頂点 0 個 / r == 0 / 通常）に分け、零除算へ進まない。
inline QuantizeError derive_transform(const std::vector<RawTri>& a, const std::vector<RawTri>& b,
                                      Transform* t) {
  if (t == nullptr) return QuantizeError::bad_explicit;
  std::vector<RawTri> all;
  all.reserve(a.size() + b.size());
  for (std::size_t i = 0; i < a.size(); ++i) all.push_back(a[i]);
  for (std::size_t i = 0; i < b.size(); ++i) all.push_back(b[i]);

  Extent e;
  if (!gather_extent(all, &e)) return QuantizeError::non_finite;

  // 経路 (i): 参照頂点が 0 個。AABB を作らない。
  if (!e.any) {
    for (int c = 0; c < 3; ++c) t->origin[c] = 0.0;
    t->scale = 1;
    return QuantizeError::ok;
  }

  // 原点。★ lo*0.5 + hi*0.5（lo+hi も hi-lo も溢れ得るので、どちらも作らない）
  for (int c = 0; c < 3; ++c) {
    const double o = e.lo[c] * 0.5 + e.hi[c] * 0.5;
    if (!std::isfinite(o)) return QuantizeError::non_finite;
    t->origin[c] = o;
  }

  // r = max |fl(p - o)|。★ これがこの後スケールされる当の量である。
  double r = 0.0;
  for (std::size_t i = 0; i < all.size(); ++i)
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 3; ++c) {
        const double d = all[i].v[k][c] - t->origin[c];
        if (!std::isfinite(d)) return QuantizeError::non_finite;
        const double ad = (d < 0.0) ? -d : d;
        if (ad > r) r = ad;
      }
  if (!std::isfinite(r)) return QuantizeError::non_finite;

  // 経路 (ii): 全頂点が同一点。★ sd を計算しない。
  if (r == 0.0) {
    t->scale = 1;
    return QuantizeError::ok;
  }

  // 経路 (iii): 通常。★ 判定も飽和も binary64 のまま行う。
  const double limit = static_cast<double>(kCoordLimitV - 1 - kMargin);
  double sd = limit / r;
  if (std::isnan(sd)) return QuantizeError::non_finite;
  if (sd > kScaleMax) sd = kScaleMax;  // ★ +Inf もここで飽和する（拒否ではない）
  if (sd < 1.0) return QuantizeError::scale_too_small;
  t->scale = static_cast<std::int64_t>(std::floor(sd));
  if (t->scale < 1) return QuantizeError::scale_too_small;
  return QuantizeError::ok;
}

// 明示指定の検査。★ 経路 (i)〜(iii) には入らない。
inline QuantizeError check_explicit(const Transform& t) {
  for (int c = 0; c < 3; ++c)
    if (!std::isfinite(t.origin[c])) return QuantizeError::bad_explicit;
  if (t.scale < 1 || static_cast<double>(t.scale) > kScaleMax) return QuantizeError::bad_explicit;
  return QuantizeError::ok;
}

// 1 点の量子化。★ 整数へ変換する【前】に有限性と範囲を確かめる。
inline QuantizeError quantize_point(const Transform& t, const double p[3], std::int64_t q[3]) {
  const double hard = static_cast<double>(kCoordLimitV - 1);  // ★ 上界は V-1。余白は s 側だけ
  const double sd = static_cast<double>(t.scale);
  for (int c = 0; c < 3; ++c) {
    const double d = p[c] - t.origin[c];
    const double v = sd * d;
    if (!std::isfinite(v)) return QuantizeError::non_finite;
    if (v > hard || v < -hard) return QuantizeError::out_of_range;
    const double rq = round_half_even(v);
    if (!std::isfinite(rq)) return QuantizeError::non_finite;
    if (rq > hard || rq < -hard) return QuantizeError::out_of_range;  // ★ 変換後も見る
    q[c] = static_cast<std::int64_t>(rq);
  }
  return QuantizeError::ok;
}

// 量子化後に面積 0 か（3 点が同一直線上か）。★ 黙って捨てず、拒否のために見る。
inline bool is_degenerate(const ember::TriangleInput& t) {
  const std::int64_t ax = t.v[1][0] - t.v[0][0];
  const std::int64_t ay = t.v[1][1] - t.v[0][1];
  const std::int64_t az = t.v[1][2] - t.v[0][2];
  const std::int64_t bx = t.v[2][0] - t.v[0][0];
  const std::int64_t by = t.v[2][1] - t.v[0][1];
  const std::int64_t bz = t.v[2][2] - t.v[0][2];
  // ★ 成分は高々 2V なので、外積は 2 * (2V)^2 < 2^55 に収まる（V = 2^26-1）。int64 で足りる。
  const std::int64_t cx = ay * bz - az * by;
  const std::int64_t cy = az * bx - ax * bz;
  const std::int64_t cz = ax * by - ay * bx;
  return cx == 0 && cy == 0 && cz == 0;
}

// メッシュ 1 つを量子化する。★ 退化が 1 つでもあれば、その索引を返して拒否する。
inline QuantizeError quantize_mesh(const Transform& t, const std::vector<RawTri>& src,
                                   std::vector<ember::TriangleInput>* dst, int* bad_index) {
  if (dst == nullptr) return QuantizeError::bad_explicit;
  dst->clear();
  for (std::size_t i = 0; i < src.size(); ++i) {
    ember::TriangleInput out;
    for (int k = 0; k < 3; ++k) {
      std::int64_t q[3];
      const QuantizeError e = quantize_point(t, src[i].v[k], q);
      if (e != QuantizeError::ok) {
        if (bad_index != nullptr) *bad_index = static_cast<int>(i);
        return e;
      }
      for (int c = 0; c < 3; ++c) out.v[k][c] = q[c];
    }
    if (is_degenerate(out)) {
      if (bad_index != nullptr) *bad_index = static_cast<int>(i);
      return QuantizeError::degenerate;
    }
    dst->push_back(out);
  }
  return QuantizeError::ok;
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_QUANTIZE_HPP
