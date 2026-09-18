#ifndef EMBER_TOOL_ARENA_HPP
#define EMBER_TOOL_ARENA_HPP

// ---- 呼出側が所有する作業域（TOOL_DESIGN_PLAN 版8 §3）-------------------------
//
// ★ 動的確保をするのはここだけである。src/ember/*.hpp には持ち込まない。
// ★ ember::Fallible は success(const T&) がコピー構築で、value() が const T& しか返さない
//   （fallible.hpp:24-29, :64-67）。move 専用の所有型は入れられないので、
//   ここは【出力引数 ＋ 失敗理由の enum】で返す。
// ★ 出力の寿命は、平面プールが生存・不変・非再配置である期間だけ（boolean.hpp:26-28）。

#include <cstddef>
#include <cstdint>
#include <new>
#include <stdexcept>
#include <vector>

#include "ember_tool/core_types.hpp"
#include "ember/boolean.hpp"
#include "ember/geometry.hpp"

namespace ember_tool {

enum class ArenaError : unsigned char {
  bad_limits,     // max_faces が範囲外
  proto_failed,   // 器を埋める原型を作れない
  too_large,      // 導出上界を超える要求
  alloc_failed,   // 確保に失敗（bad_alloc / length_error）
  not_reserved    // 出力を確保する前に使おうとした
};

struct ArenaLimits {
  int max_faces;  // 初版は ember::kBoolMaxFaces（32）
};

// ★ 版8 §3.3 の導出（元三角形の辺数 3 に依存する。第 2 段で作り直す）
struct DerivedSizes {
  int m;             // 3(F-1)
  int leaves;        // 1 + m(m+1)/2
  int nodes;         // 1 + 2(leaves-1)
  int arena_bounds;  // 3 + (leaves-1)(m+7)
  int leaf_bounds;   // 3 + m
  long long poly_ub;   // F * leaves
  long long bound_ub;  // poly_ub * (3 + m)
};

inline bool derive_sizes(int f, DerivedSizes* out) {
  if (out == nullptr) return false;
  if (f < 1 || f > ember::kBoolMaxFaces) return false;
  const int m = 3 * (f - 1);
  const long long leaves = 1 + static_cast<long long>(m) * (m + 1) / 2;
  const long long nodes = 1 + 2 * (leaves - 1);
  const long long ab = 3 + (leaves - 1) * (static_cast<long long>(m) + 7);
  const long long poly_ub = static_cast<long long>(f) * leaves;
  const long long bound_ub = poly_ub * (3 + m);
  // ★ 器の索引は int なので、int へ収まることを確かめてから落とす
  if (leaves > 0x7fffffffLL || nodes > 0x7fffffffLL || ab > 0x7fffffffLL) return false;
  out->m = m;
  out->leaves = static_cast<int>(leaves);
  out->nodes = static_cast<int>(nodes);
  out->arena_bounds = static_cast<int>(ab);
  out->leaf_bounds = 3 + m;
  out->poly_ub = poly_ub;
  out->bound_ub = bound_ub;
  return true;
}

#ifdef EMBER_TOOL_TEST_FAULTS
// ★ 試験専用。次の reserve_output を必ず alloc_failed で落とす。
//   ★ 製品のビルドには入らない（CMake が ember_tool_tests にだけ定義する）。
inline bool& force_reserve_failure() {
  static bool f = false;
  return f;
}
#endif

class BooleanArena {
 public:
  BooleanArena() = default;
  BooleanArena(const BooleanArena&) = delete;
  BooleanArena& operator=(const BooleanArena&) = delete;
  BooleanArena(BooleanArena&&) = default;
  BooleanArena& operator=(BooleanArena&&) = default;

  // ★ 出力引数で返す（Fallible には入れられない）
  static bool create(const ArenaLimits& lim, BooleanArena* out, ArenaError* err);

  // 器を製品の構造体へ束ねる。★ reserve_output の【後】にもう一度呼ぶこと（版8 §3.4 の手順 4）。
  void bind(ember::PlanePools* pools, ember::BooleanWork* work, ember::OutputSoup* out);

  // 計数した分だけ確保し直す。★ 器の論理サイズは count+1、製品へ渡す容量は count そのもの。
  bool reserve_output(const ember::BooleanCounts& c, ArenaError* err);

  // ★ 確保に失敗したら、借用出力を無効化してから失敗を返すための後始末（版8 §3.4）。
  static void invalidate(ember::OutputSoup* out);

  const DerivedSizes& sizes() const { return sz_; }
  int max_faces() const { return max_faces_; }
  std::uint64_t generation() const { return generation_; }
  bool reserved() const { return reserved_; }

 private:
  int max_faces_ = 0;
  DerivedSizes sz_ = {};
  bool reserved_ = false;
  std::uint64_t generation_ = 0;

  // 平面プール
  std::vector<SupportPlane> sup_;
  std::vector<EdgePlane> edg_;
  // 面ごとの不変データ
  std::vector<BoundKind> fk_;
  std::vector<int> fi_;
  std::vector<CutPlaneRef> fer_;
  std::vector<PolygonBounds> fb_;
  std::vector<SoupFace> sf_;
  std::vector<std::int64_t> fdw_;
  // BSP
  std::vector<BspNode> nodes_;
  std::vector<BoundKind> bk_;
  std::vector<int> bi_;
  std::vector<VertexSlot> wv_;
  std::vector<signed char> wsgn_;
  // 葉の借用ビュー
  std::vector<BoundKind> lk_;
  std::vector<int> li_;
  // A5 の作業域（★ context_sane は容量を見ないので、ここで確保を保証する）
  std::vector<VertexSlot> pts_;
  std::vector<VertexSlot> verts_;
  std::vector<PathSegment> segs_;
  std::vector<std::int64_t> wbuf_;
  // 出力
  std::vector<ember::OutputPolygon> opolys_;
  std::vector<BoundKind> obk_;
  std::vector<int> obi_;
};

// A5 が要求する下限（SPEC 版0.10 §A5・boolean.hpp:93）
constexpr int kAuxReserve = 200;  // ★ 128 枠 + 呼出時空き 32 枠を満たす採用値（導出ではない）
constexpr int kPointsMin = 16;
constexpr int kSegsMin = 3;

namespace detail {

// 器を埋める原型（★ SupportPlane / EdgePlane は既定構築できない）。
// ★ 内部名前空間（detail_a6 など）には依存しない。公開入口だけを使う。
inline Fallible<SupportPlane, PlaneEntryError> proto_support() {
  BoundedInt<2> one, zero;
  if (!BoundedInt<2>::try_from_i64(1, one))
    return Fallible<SupportPlane, PlaneEntryError>::failure(PlaneEntryError::out_of_range);
  BoundedInt<28> d;
  if (!BoundedInt<28>::try_from_i64(0, d))
    return Fallible<SupportPlane, PlaneEntryError>::failure(PlaneEntryError::out_of_range);
  return Entry::make_plane(one, zero, zero, d);
}

inline Fallible<TrianglePlanes, PlaneFromPointsError> proto_triangle() {
  using F = Fallible<TrianglePlanes, PlaneFromPointsError>;
  auto p0 = Entry::make_point(0, 0, 0);
  auto p1 = Entry::make_point(8, 0, 0);
  auto p2 = Entry::make_point(0, 8, 0);
  if (!p0.ok() || !p1.ok() || !p2.ok()) return F::failure(PlaneFromPointsError::degenerate_points);
  return triangle_planes_from_points(p0.value(), p1.value(), p2.value());
}

}  // namespace detail

inline bool BooleanArena::create(const ArenaLimits& lim, BooleanArena* out, ArenaError* err) {
  const auto fail = [err](ArenaError e) {
    if (err != nullptr) *err = e;
    return false;
  };
  if (out == nullptr) return fail(ArenaError::bad_limits);
  if (lim.max_faces < 1 || lim.max_faces > ember::kBoolMaxFaces) return fail(ArenaError::bad_limits);
  DerivedSizes sz;
  if (!derive_sizes(lim.max_faces, &sz)) return fail(ArenaError::too_large);

  // ★ SupportPlane / EdgePlane は既定構築できないので、先に原型を作る
  Fallible<SupportPlane, PlaneEntryError> sp = detail::proto_support();
  if (!sp.ok()) return fail(ArenaError::proto_failed);
  Fallible<TrianglePlanes, PlaneFromPointsError> tp = detail::proto_triangle();
  if (!tp.ok()) return fail(ArenaError::proto_failed);
  const SupportPlane sproto = sp.value();
  const EdgePlane eproto = tp.value().edge(0);

  const int f = lim.max_faces;
  try {
    // 平面プール（★ +6 は箱の面、+kAuxReserve は A5 の補助枠。boolean.hpp:93 / SPEC 版0.10）
    out->sup_.assign(static_cast<std::size_t>(2 * f + 6 + kAuxReserve), sproto);
    out->edg_.assign(static_cast<std::size_t>(6 * f), eproto);
    // 面ごとの不変データ
    out->fk_.assign(static_cast<std::size_t>(3 * f), BoundKind::support);
    out->fi_.assign(static_cast<std::size_t>(3 * f), 0);
    CutPlaneRef ref0;
    ref0.kind = BoundKind::support;
    ref0.index = 0;
    ref0.index_neg = -1;  // ★ 誤用が見えるように -1（M1 が必ず上書きする原型）
    out->fer_.assign(static_cast<std::size_t>(3 * f), ref0);
    out->fb_.assign(static_cast<std::size_t>(f), PolygonBounds());
    out->sf_.assign(static_cast<std::size_t>(f), SoupFace());
    out->fdw_.assign(static_cast<std::size_t>(2 * f), 0);
    // BSP
    out->nodes_.assign(static_cast<std::size_t>(sz.nodes), BspNode());
    out->bk_.assign(static_cast<std::size_t>(sz.arena_bounds), BoundKind::support);
    out->bi_.assign(static_cast<std::size_t>(sz.arena_bounds), 0);
    out->wv_.assign(static_cast<std::size_t>(sz.leaf_bounds), VertexSlot());
    out->wsgn_.assign(static_cast<std::size_t>(sz.leaf_bounds), 0);
    // 葉の借用ビュー（★ アリーナと重ならない別実体）
    out->lk_.assign(static_cast<std::size_t>(sz.leaf_bounds), BoundKind::support);
    out->li_.assign(static_cast<std::size_t>(sz.leaf_bounds), 0);
    // ★ A5 の作業域。context_sane は容量を見ないので、ここで確保を保証する（版8 §3.3）
    out->pts_.assign(static_cast<std::size_t>(kPointsMin), VertexSlot());
    out->verts_.assign(static_cast<std::size_t>(sz.leaf_bounds), VertexSlot());
    out->segs_.assign(static_cast<std::size_t>(kSegsMin), PathSegment());
    out->wbuf_.assign(static_cast<std::size_t>(3 * ember::kBoolDim), 0);
    // 出力（★ 最初は空。reserve_output で数えた分に置き換える）
    out->opolys_.assign(1, ember::OutputPolygon());
    out->obk_.assign(1, BoundKind::support);
    out->obi_.assign(1, -1);
  } catch (const std::length_error&) {
    return fail(ArenaError::alloc_failed);
  } catch (const std::bad_alloc&) {
    return fail(ArenaError::alloc_failed);
  }
  out->max_faces_ = f;
  out->sz_ = sz;
  out->reserved_ = false;
  out->generation_ = 1;
  return true;
}

inline void BooleanArena::bind(ember::PlanePools* pools, ember::BooleanWork* work,
                               ember::OutputSoup* out) {
  BooleanArena* self = this;  // ★ const_cast はしない（const な器を束ねる用途は作らない）
  if (pools != nullptr) {
    pools->supports = self->sup_.data();
    pools->support_capacity = static_cast<int>(self->sup_.size());
    pools->support_count = 0;
    pools->edges = self->edg_.data();
    pools->edge_capacity = static_cast<int>(self->edg_.size());
    pools->edge_count = 0;
  }
  if (work != nullptr) {
    work->arena.nodes = self->nodes_.data();
    work->arena.node_capacity = static_cast<int>(self->nodes_.size());
    work->arena.node_count = 0;
    work->arena.bound_kind = self->bk_.data();
    work->arena.bound_index = self->bi_.data();
    work->arena.bound_capacity = static_cast<int>(self->bk_.size());
    work->arena.bound_count = 0;
    work->arena.work_vertices = self->wv_.data();
    work->arena.work_signs = self->wsgn_.data();
    work->arena.work_capacity = static_cast<int>(self->wv_.size());
    work->arena.max_depth = sz_.m;  // ★ 論理の上限。実スタック安全の証明ではない
    for (int i = 0; i < 5; ++i) work->arena.branch_counts[i] = 0;

    work->ws.points = self->pts_.data();
    work->ws.point_capacity = static_cast<int>(self->pts_.size());
    work->ws.vertices = self->verts_.data();
    work->ws.vertex_capacity = static_cast<int>(self->verts_.size());
    work->ws.segs = self->segs_.data();
    work->ws.seg_capacity = static_cast<int>(self->segs_.size());
    work->ws.w = self->wbuf_.data();
    work->ws.w_capacity = static_cast<int>(self->wbuf_.size());

    work->face_kind = self->fk_.data();
    work->face_index = self->fi_.data();
    work->face_edge_ref = self->fer_.data();
    work->face_bounds = self->fb_.data();
    work->soup_faces = self->sf_.data();
    work->face_dw = self->fdw_.data();
    work->face_capacity = max_faces_;
    work->leaf_kind = self->lk_.data();
    work->leaf_index = self->li_.data();
    work->leaf_capacity = static_cast<int>(self->lk_.size());
  }
  if (out != nullptr) {
    out->polys = self->opolys_.data();
    out->poly_capacity = static_cast<int>(self->opolys_.size());
    out->poly_count = 0;
    out->bound_kind = self->obk_.data();
    out->bound_index = self->obi_.data();
    out->bound_capacity = static_cast<int>(self->obk_.size());
    out->bound_count = 0;
  }
}

inline bool BooleanArena::reserve_output(const ember::BooleanCounts& c, ArenaError* err) {
  const auto fail = [err](ArenaError e) {
    if (err != nullptr) *err = e;
    return false;
  };
  if (c.poly_count < 0 || c.bound_count < 0) return fail(ArenaError::too_large);
  // ★ 導出上界を超えたら、製品か導出のどちらかが壊れている
  if (static_cast<long long>(c.poly_count) > sz_.poly_ub ||
      static_cast<long long>(c.bound_count) > sz_.bound_ub)
    return fail(ArenaError::too_large);
#ifdef EMBER_TOOL_TEST_FAULTS
  if (force_reserve_failure()) {
    reserved_ = false;
    return fail(ArenaError::alloc_failed);
  }
#endif
  try {
    // ★ 器の論理サイズは count + 1（空出力でも data() が非 null であること。boolean.hpp:142-147）
    opolys_.assign(static_cast<std::size_t>(c.poly_count) + 1, ember::OutputPolygon());
    obk_.assign(static_cast<std::size_t>(c.bound_count) + 1, BoundKind::support);
    obi_.assign(static_cast<std::size_t>(c.bound_count) + 1, -1);
  } catch (const std::length_error&) {
    reserved_ = false;
    return fail(ArenaError::alloc_failed);
  } catch (const std::bad_alloc&) {
    reserved_ = false;
    return fail(ArenaError::alloc_failed);
  }
  reserved_ = true;
  generation_ += 1;  // ★ 前の出力は失効した
  return true;
}

inline void BooleanArena::invalidate(ember::OutputSoup* out) {
  if (out == nullptr) return;
  out->polys = nullptr;
  out->poly_capacity = 0;
  out->poly_count = 0;
  out->bound_kind = nullptr;
  out->bound_index = nullptr;
  out->bound_capacity = 0;
  out->bound_count = 0;
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_ARENA_HPP
