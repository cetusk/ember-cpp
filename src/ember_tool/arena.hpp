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
#include <limits>
#include <new>
#include <stdexcept>
#include <vector>

#include "ember_tool/core_types.hpp"
#include "ember/boolean.hpp"
#include "ember/cells.hpp"
#include "ember/geometry.hpp"

namespace ember_tool {

enum class ArenaError : unsigned char {
  bad_limits,     // max_faces またはセル木 6 上限の二状態契約違反
  proto_failed,   // 器を埋める原型を作れない
  too_large,      // 導出上界を超える要求
  alloc_failed,   // 確保に失敗（bad_alloc / length_error）
  not_reserved    // 出力を確保する前に使おうとした
};

struct ArenaLimits {
  int max_faces;                 // 初版は ember::kBoolMaxFaces（32）
  // ★★ 第 2 段（セル木）の器（F3: 二状態）。
  //   6 上限がすべて 0 ならセル木を作らない（第 1 段と同じ器）。
  //   それ以外は ember::cell_limits_valid かつ max_leaf_fragments <= max_faces を要求し、
  //   一部だけ設定・負値・必須 4 上限の 0 は bad_limits で拒否する。
  //   ★ D は予約域の大きさを決めるので、確保の前に確定していること（設計案 §6-18）。
  int max_depth = 0;                  // D
  int max_cells = 0;                  // N（総セル数 = 2S + 1）
  int leaf_threshold = 0;             // L（葉の停止閾値。f <= L なら分割しない）
                                      // ★ 既定 0 は「空のセルだけ葉」＝常に分割を試みる。セル木を使うなら設定する
  int max_leaf_fragments = 0;         // 葉にしてよい面片数の上限（★ 作業域はこれで確保する）
  long long max_fragments_total = 0;  // 累積の面片数
  long long max_bounds_total = 0;     // 累積の境界数
  // ★ 第 2 段 U2: 面片あたりの境界数の上限 b。三角形だけなら 3。
  //   ★ 既定を 3 にしてあるので、旧来の `ArenaLimits lim; lim.max_faces = N;` は
  //     【従来と同じ器】を作る（三角形専用経路の互換）。
  int max_bounds_per_face = 3;
  // ★ Track G: セル木並列（1 パス葉実行）時にメイン側の BSP 作業域（nodes_/bk_/bi_）を
  //   事前確保せずワーカー適応作業域へ委ねる。既定 false で既存 whole_execute 互換を維持。
  bool defer_leaf_bsp = false;
  // ★ Iterated CSG（厳密スープ再入力）時の追加平面プール予約枠（既定 0 で既存動作完全互換）。
  int extra_supports = 0;
  int extra_edges = 0;
};

// ★★ 注意: ここで一般化したのは【容量の導出】だけである。
//   平面プール（`sup_` / `edg_`）は大域の元三角形の数に由来する大きさのままなので、
//   **b > 3 の器はまだ「一般の凸多角形セルを実際に流せる器」ではない**。
//   ★ 幾何を流す対照は `ember_a0_tests` 側（`a6_cell_general_leaf`）が持つ。
//
// ★ 第 2 段 U2 で【一般の凸多角形】へ拡げた導出。
//   ★ 元の版8 §3.3 は辺数 3 に固定だった。b = 3 を入れると【同じ値】になる
//     （m = 3(f-1)、leaf_bounds = 3+m、arena_bounds = 3+(leaves-1)(m+7)）。
//
// 記号（設計案 §2.2）:
//   f … このセルの面片数の上限        b … 面片あたりの境界数の上限
//   m … 1 つの面へ入り得る切断線の上限。m_t <= Σ_{o != t} b_o <= (f-1)·b
//   葉 <= 1 + m(m+1)/2、葉あたりの境界 <= b + m
//   アリーナの境界 <= b + (葉-1)(m + b + 4)
//   出力 <= f · 葉、出力の境界 <= (f · 葉)(b + m)
struct DerivedSizes {
  int f;             // 面片数の上限
  int b;             // 面あたりの境界数の上限
  int m;             // (f-1)b
  int leaves;        // 1 + m(m+1)/2
  int nodes;         // 1 + 2(leaves-1)
  int arena_bounds;  // b + (leaves-1)(m + b + 4)
  int leaf_bounds;   // b + m
  int face_bounds;   // f·b（面ごとの境界配列の総長。★ 第 2 段 U2 で追加）
  long long poly_ub;   // f · leaves
  long long bound_ub;  // poly_ub · (b + m)
};

// ★ 一般版。★ 積と和は【すべて long long で作り、int へ落とす前に検査する】。
// ★ 32 面固定の門は置かず、単一セル／葉とも算術溢れ検査で一貫して制限する。
inline bool derive_sizes_general(int f, int b, DerivedSizes* out) {
  if (out == nullptr) return false;
  if (f < 1) return false;
  if (b < 3) return false;  // ★ 多角形なので 3 未満は無い
  const long long kIntMax = 0x7fffffffLL;
  const long long lf = f, lb = b;
  if (lb > kIntMax / lf) return false;             // f·b の溢れ
  const long long face_bounds = lf * lb;
  const long long m = (lf - 1) * lb;                // <= f·b なので溢れない
  if (m > kIntMax) return false;                   // ★ 直前の f·b 検査より弱いので【到達しない】
  // 1 + m(m+1)/2
  if (m > 0 && (m + 1) > (2 * kIntMax) / m) return false;
  const long long leaves = 1 + m * (m + 1) / 2;
  if (leaves > kIntMax) return false;
  const long long nodes = 1 + 2 * (leaves - 1);
  if (nodes > kIntMax) return false;
  // ★ leaf_bounds = b + (f-1)b = f·b なので face_bounds と【恒等的に同じ】。
  //   ★ 別々に名前を持たせているのは意味が違うから（葉の境界／面ごとの境界配列）。
  //     ★ 試験でこの 2 つを比べても独立な 2 件にはならない。
  const long long leaf_bounds = lb + m;
  if (leaf_bounds > kIntMax) return false;          // ★ 上と同じ理由で【到達しない】
  const long long per = m + lb + 4;
  if (leaves > 1 && per > (kIntMax - lb) / (leaves - 1)) return false;
  const long long ab = lb + (leaves - 1) * per;
  if (ab > kIntMax) return false;
  // ★ 出力上界は long long のまま持つ（int へは落とさない）。溢れだけ見る。
  const long long kLLMax = 0x7fffffffffffffffLL;
  if (leaves > kLLMax / lf) return false;
  const long long poly_ub = lf * leaves;
  if (leaf_bounds > 0 && poly_ub > kLLMax / leaf_bounds) return false;
  const long long bound_ub = poly_ub * leaf_bounds;
  out->f = f;
  out->b = b;
  out->m = static_cast<int>(m);
  out->leaves = static_cast<int>(leaves);
  out->nodes = static_cast<int>(nodes);
  out->arena_bounds = static_cast<int>(ab);
  out->leaf_bounds = static_cast<int>(leaf_bounds);
  out->face_bounds = static_cast<int>(face_bounds);
  out->poly_ub = poly_ub;
  out->bound_ub = bound_ub;
  return true;
}

// ★ Track I-1: defer_leaf_bsp = true のセル木ワーカー適応拡張向け導出。
//   f * b が int に収まる範囲（高次数 CAD 極や深さ D=16..24）で O(f^3*b^3) 事前溢れを回避し、
//   ワーカー適応拡張の安全な実効上限（nodes <= 16M, arena_bounds <= 64M）を設定する。
inline bool derive_sizes_deferred(int f, int b, DerivedSizes* out) {
  if (out == nullptr) return false;
  if (f < 1 || b < 3) return false;
  const long long kIntMax = 0x7fffffffLL;
  const long long kLLMax = 0x7fffffffffffffffLL;
  const long long lf = f, lb = b;
  if (lb > kIntMax / lf) return false;
  const long long face_bounds = lf * lb;
  const long long m = (lf - 1) * lb;
  constexpr int kDeferredMaxLeaves = 8388608;
  constexpr int kDeferredMaxNodes = 16777216;
  constexpr int kDeferredMaxBounds = 67108864;
  out->f = f;
  out->b = b;
  out->m = static_cast<int>(m);
  out->leaves = kDeferredMaxLeaves;
  out->nodes = kDeferredMaxNodes;
  out->arena_bounds = kDeferredMaxBounds;
  out->leaf_bounds = static_cast<int>(face_bounds);
  out->face_bounds = static_cast<int>(face_bounds);
  const long long max_leaves_ll = static_cast<long long>(kDeferredMaxLeaves);
  const long long poly_ub =
      (lf > kLLMax / max_leaves_ll) ? kLLMax : (lf * max_leaves_ll);
  const long long bound_ub =
      (face_bounds > 0 && poly_ub > kLLMax / face_bounds) ? kLLMax : (poly_ub * face_bounds);
  out->poly_ub = poly_ub;
  out->bound_ub = bound_ub;
  return true;
}

// ★ 三角形専用の旧入口。★ 値は一般版の b = 3 と【同じ】である（互換の特殊化）。
inline bool derive_sizes(int f, DerivedSizes* out) { return derive_sizes_general(f, 3, out); }

// ★★ 出力の器は「件数 + 1」要素で確保し、**その大きさを int の容量として公開する**
//   （空出力でも data() が非 null であるため。boolean.hpp の公開配列の前提）。
//   したがって件数は **INT_MAX - 1 以下**でなければならない。
//   ★ これを見ないと、件数が INT_MAX のとき「件数 + 1」が int へ戻せず、
//     容量が処理系定義の値（典型的には負）になる。巨大確保が失敗することを安全条件にしない。
//   ★ 導出上界（poly_ub / bound_ub）とは【別の門】である。小さい器では上界の方が先に落ちるので、
//     この関数を直接呼ぶ対照で検査する（巨大な確保をしないで済む）。
inline bool output_counts_fit_capacity(const ember::BooleanCounts& c) {
  const int kMax = std::numeric_limits<int>::max();
  if (c.poly_count < 0 || c.bound_count < 0) return false;
  return c.poly_count <= kMax - 1 && c.bound_count <= kMax - 1;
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

  // 計数した分だけ確保し直す。★ 器の論理サイズは count+1（空出力でも data() が非 null）。
  // ★ bind が公開する容量も count+1 である。**count そのものへ絞るのは呼出側**
  //   （`run.hpp` の手順 4）。★ 絞らないと 1 枚ぶんの余白が残る。
  bool reserve_output(const ember::BooleanCounts& c, ArenaError* err);

  // ★ 確保に失敗したら、借用出力を無効化してから失敗を返すための後始末（版8 §3.4）。
  static void invalidate(ember::OutputSoup* out);

  const DerivedSizes& sizes() const { return sz_; }
  bool cells() const { return cells_; }
  bool defer_leaf_bsp() const { return defer_leaf_bsp_; }
  const ember::CellLimits& cell_limits() const { return climits_; }
  // ★ セル木の作業域を束ねる（★ reserve_output の後にも呼び直すこと）
  void bind_cells(ember::CellWork* cw);
  int max_faces() const { return max_faces_; }
  std::uint64_t generation() const { return generation_; }
  bool reserved() const { return reserved_; }

 private:
  int max_faces_ = 0;
  DerivedSizes sz_ = {};
  long long out_poly_ub_ = 0;   // ★ 出力上界（単一セルは sz_.poly_ub、セル木は最大葉数倍で導出）
  long long out_bound_ub_ = 0;  // ★ 出力境界上界（同上）
  bool reserved_ = false;
  std::uint64_t generation_ = 0;

  // 平面プール
  std::vector<SupportPlane> sup_;
  std::vector<EdgePlane> edg_;
  // 面ごとの不変データ
  std::vector<BoundKind> fk_;
  std::vector<int> fi_;
  std::vector<CutPlaneRef> fer_;
  std::vector<int> fbb_;   // ★ 第 2 段 U2: 面ごとの境界の前置和（F + 1 要素）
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
  // ★ 第 2 段（セル木）の器。★ cells_ が false なら空のまま
  bool cells_ = false;
  bool defer_leaf_bsp_ = false;
  ember::CellLimits climits_ = {};
  std::vector<SoupFace> cfrag_;
  std::vector<ember::FaceAabb> cfrag_aabb_;
  std::vector<BoundKind> cbk_;
  std::vector<int> cbi_;
  std::vector<CutPlaneRef> cbref_;
  std::vector<int> cleaf_;
  std::vector<ember::CellFrame> cframes_;
  std::vector<VertexSlot> csplit_v_;
  std::vector<signed char> csplit_s_;
  std::vector<VertexSlot> csel_v_;
  int cperm_base_ = 0;
  int cperm_slots_ = 0;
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
  if (lim.max_faces < 1 || lim.max_faces > ember::kBoolArithMaxFaces) return fail(ArenaError::bad_limits);
  if (lim.max_bounds_per_face < 3) return fail(ArenaError::bad_limits);
  if (lim.extra_supports < 0 || lim.extra_edges < 0) return fail(ArenaError::bad_limits);
  // ★★ セル木を使うなら、面あたりの境界は分割で増える（b <= 3 + D。設計案 §2.2）。
  //   葉の作業域は「葉の面片数の上限 max_leaf_fragments」と「b = 3 + D」で決まる
  //   （★ 葉閾値 L ではない。L は分割するかどうかの判断にだけ使う）。
  // ★★ F3: セル木 6 上限の二状態（全部 0 ＝ 使わない、それ以外は cell_limits_valid を要求）。
  const bool all_zero = lim.max_depth == 0 && lim.max_cells == 0 && lim.leaf_threshold == 0 &&
                        lim.max_leaf_fragments == 0 && lim.max_fragments_total == 0 &&
                        lim.max_bounds_total == 0;
  bool with_cells = false;
  int f_for_sizes = lim.max_faces;
  int b_for_sizes = lim.max_bounds_per_face;
  if (!all_zero) {
    // ★ 上限値の契約は `whole_execute` の入口と【同じ判定】を使う（ember::cell_limits_valid）
    ember::CellLimits cl;
    cl.max_depth = lim.max_depth;
    cl.max_cells = lim.max_cells;
    cl.leaf_threshold = lim.leaf_threshold;
    cl.max_leaf_fragments = lim.max_leaf_fragments;
    cl.max_fragments_total = lim.max_fragments_total;
    cl.max_bounds_total = lim.max_bounds_total;
    if (!ember::cell_limits_valid(cl)) return fail(ArenaError::bad_limits);
    if (lim.max_leaf_fragments > lim.max_faces) return fail(ArenaError::bad_limits);
    with_cells = true;
    f_for_sizes = lim.max_leaf_fragments;
    if (lim.max_bounds_per_face > std::numeric_limits<int>::max() - lim.max_depth)
      return fail(ArenaError::too_large);
    b_for_sizes = lim.max_bounds_per_face + lim.max_depth;
  }
  DerivedSizes sz;
  if (!derive_sizes_general(f_for_sizes, b_for_sizes, &sz)) {
    if (!(with_cells && lim.defer_leaf_bsp &&
          derive_sizes_deferred(f_for_sizes, b_for_sizes, &sz)))
      return fail(ArenaError::too_large);
  }

  // ★ SupportPlane / EdgePlane は既定構築できないので、先に原型を作る
  Fallible<SupportPlane, PlaneEntryError> sp = detail::proto_support();
  if (!sp.ok()) return fail(ArenaError::proto_failed);
  Fallible<TrianglePlanes, PlaneFromPointsError> tp = detail::proto_triangle();
  if (!tp.ok()) return fail(ArenaError::proto_failed);
  const SupportPlane sproto = sp.value();
  const EdgePlane eproto = tp.value().edge(0);

  const int f = lim.max_faces;
  const long long lf = f;
  long long perm_base_ll = 0;
  long long perm_slots_ll = 0;
  try {
    // 平面プール（★ +6 は箱の面、+kAuxReserve は A5 の補助枠。boolean.hpp:93 / SPEC 版0.10）
    // ★★ ここの 2f / 6f は【大域の元三角形の数】に由来する量である。
    //   U2 で一般化したのは【セルの面片数 f と境界数 b】であって、この 2 つとは別物なので、
    //   機械的に b 倍しない（セル木・予約域の段で作り直す。設計案 §2.2）。
    // ★★ セル木を使うなら supports = 2F + 6 + 6(D+1) + 2·S_max + kAuxReserve（§2.2）。
    //   ★ S_max は緩い上界として N − 1 を使う（★ 「葉が N 個だから」ではない）。
    long long sup_need = 2LL * lf + 6 + static_cast<long long>(lim.extra_supports) + kAuxReserve;
    if (with_cells) {
      const long long reserve = 6LL * (static_cast<long long>(lim.max_depth) + 1);
      perm_base_ll = 2LL * lf + 6 + static_cast<long long>(lim.extra_supports) + reserve;
      perm_slots_ll = 2LL * (static_cast<long long>(lim.max_cells) - 1);
      sup_need = perm_base_ll + perm_slots_ll + kAuxReserve;
    }
    if (sup_need > 0x7fffffffLL) return fail(ArenaError::too_large);
    const long long edg_need = 6LL * lf + static_cast<long long>(lim.extra_edges);
    const long long fdw_need = 2LL * lf;
    if (edg_need > 0x7fffffffLL || fdw_need > 0x7fffffffLL) return fail(ArenaError::too_large);
    out->sup_.assign(static_cast<std::size_t>(sup_need), sproto);
    out->edg_.assign(static_cast<std::size_t>(edg_need), eproto);
    // 面ごとの不変データ（★ U2: 3f ではなく【f·b】。b = 3 なら従来と同じ）
    // ★★ セル木を使うときは、根の組立て（boolean_build）が【3·max_faces】を要求する。
    //   ★ 葉の f·b だけで確保すると、根が入らない（f は葉の面片数であって F ではない）。
    long long face_bounds_need = sz.face_bounds;
    if (with_cells && 3LL * lf > face_bounds_need) face_bounds_need = 3LL * lf;
    if (face_bounds_need > 0x7fffffffLL) return fail(ArenaError::too_large);
    out->fk_.assign(static_cast<std::size_t>(face_bounds_need), BoundKind::support);
    out->fi_.assign(static_cast<std::size_t>(face_bounds_need), 0);
    CutPlaneRef ref0;
    ref0.kind = BoundKind::support;
    ref0.index = 0;
    ref0.index_neg = -1;  // ★ 誤用が見えるように -1（M1 が必ず上書きする原型）
    out->fer_.assign(static_cast<std::size_t>(face_bounds_need), ref0);
    // ★ 第 2 段 U2: 前置和は f + 1 要素。セル木時は根が三角形（3 本/面）なので 3 刻み、
    //   単一セル時は sz.b 刻みで初期化する（未初期化の値を読ませず、かつ fk_ 容量内に収める）。
    out->fbb_.assign(static_cast<std::size_t>(f) + 1, 0);
    const int fbb_stride = with_cells ? 3 : sz.b;
    for (int i = 0; i <= f; ++i) out->fbb_[static_cast<std::size_t>(i)] = fbb_stride * i;
    out->fb_.assign(static_cast<std::size_t>(f), PolygonBounds());
    out->sf_.assign(static_cast<std::size_t>(f), SoupFace());
    out->fdw_.assign(static_cast<std::size_t>(fdw_need), 0);
    // BSP（Track G: defer_leaf_bsp 指定のセル木ではメイン側の最悪理論上界確保を省き、
    //   葉ワーカーの適応作業域へ委ねる）
    const bool defer_bsp = with_cells && lim.defer_leaf_bsp;
    if (defer_bsp) {
      std::vector<BspNode>().swap(out->nodes_);
      std::vector<BoundKind>().swap(out->bk_);
      std::vector<int>().swap(out->bi_);
    } else {
      out->nodes_.assign(static_cast<std::size_t>(sz.nodes), BspNode());
      out->bk_.assign(static_cast<std::size_t>(sz.arena_bounds), BoundKind::support);
      out->bi_.assign(static_cast<std::size_t>(sz.arena_bounds), 0);
    }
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
    // ★★ セル木の器
    if (with_cells) {
      const long long ft = lim.max_fragments_total;
      const long long bt = lim.max_bounds_total;
      if (ft < 1 || bt < 1 || ft > 0x7fffffffLL || bt > 0x7fffffffLL)
        return fail(ArenaError::too_large);
      out->cfrag_.assign(static_cast<std::size_t>(ft), SoupFace());
      out->cfrag_aabb_.assign(static_cast<std::size_t>(ft), ember::aabb_unbounded());
      out->cbk_.assign(static_cast<std::size_t>(bt), BoundKind::support);
      out->cbi_.assign(static_cast<std::size_t>(bt), 0);
      CutPlaneRef cref0;
      cref0.kind = BoundKind::support;
      cref0.index = 0;
      cref0.index_neg = -1;
      out->cbref_.assign(static_cast<std::size_t>(bt), cref0);
      out->cleaf_.assign(static_cast<std::size_t>(lim.max_leaf_fragments) + 1, 0);
      out->cframes_.assign(static_cast<std::size_t>(lim.max_depth) + 2, ember::CellFrame());
      // ★ 分割・選択器の作業域は【面片の境界数】ぶん（b <= 3 + D）。葉の b + m と混同しない。
      const std::size_t bmax = static_cast<std::size_t>(b_for_sizes);
      out->csplit_v_.assign(bmax, VertexSlot());
      out->csplit_s_.assign(bmax, 0);
      out->csel_v_.assign(bmax, VertexSlot());
    }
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
  out->out_poly_ub_ = sz.poly_ub;
  out->out_bound_ub_ = sz.bound_ub;
  out->cells_ = with_cells;
  out->defer_leaf_bsp_ = with_cells && lim.defer_leaf_bsp;
  if (with_cells) {
    out->climits_.max_depth = lim.max_depth;
    out->climits_.max_cells = lim.max_cells;
    out->climits_.leaf_threshold = lim.leaf_threshold;
    out->climits_.max_leaf_fragments = lim.max_leaf_fragments;
    out->climits_.max_fragments_total = lim.max_fragments_total;
    out->climits_.max_bounds_total = lim.max_bounds_total;
    out->cperm_base_ = static_cast<int>(perm_base_ll);
    out->cperm_slots_ = static_cast<int>(perm_slots_ll);
    // ★ セル木モードの全葉出力上界: 二分木の葉数は最大 (max_cells + 1) / 2。
    //   1 葉分の上界（sz.poly_ub / sz.bound_ub）ではなく全葉合計の上界で reserve_output を検査する。
    const long long kLLMax = 0x7fffffffffffffffLL;
    const long long max_leaves = (static_cast<long long>(lim.max_cells) + 1) / 2;
    out->out_poly_ub_ =
        (sz.poly_ub > kLLMax / max_leaves) ? kLLMax : (max_leaves * sz.poly_ub);
    out->out_bound_ub_ =
        (sz.bound_ub > kLLMax / max_leaves) ? kLLMax : (max_leaves * sz.bound_ub);
  }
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
    work->arena.nodes = self->nodes_.empty() ? nullptr : self->nodes_.data();
    work->arena.node_capacity = static_cast<int>(self->nodes_.size());
    work->arena.node_count = 0;
    work->arena.bound_kind = self->bk_.empty() ? nullptr : self->bk_.data();
    work->arena.bound_index = self->bi_.empty() ? nullptr : self->bi_.data();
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
    work->face_bound_begin = self->fbb_.data();                         // ★ U2
    work->bound_capacity = static_cast<int>(self->fk_.size());          // ★ U2（＝ f·b）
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

inline void BooleanArena::bind_cells(ember::CellWork* cw) {
  if (cw == nullptr) return;
  BooleanArena* self = this;
  cw->frag = self->cfrag_.empty() ? nullptr : self->cfrag_.data();
  cw->frag_aabb = self->cfrag_aabb_.empty() ? nullptr : self->cfrag_aabb_.data();
  cw->frag_capacity = static_cast<int>(self->cfrag_.size());
  cw->bkind = self->cbk_.empty() ? nullptr : self->cbk_.data();
  cw->bindex = self->cbi_.empty() ? nullptr : self->cbi_.data();
  cw->bref = self->cbref_.empty() ? nullptr : self->cbref_.data();
  cw->bound_capacity = static_cast<int>(self->cbk_.size());
  cw->leaf_begin = self->cleaf_.empty() ? nullptr : self->cleaf_.data();
  cw->leaf_begin_capacity = static_cast<int>(self->cleaf_.size());
  cw->frames = self->cframes_.empty() ? nullptr : self->cframes_.data();
  cw->frame_capacity = static_cast<int>(self->cframes_.size());
  cw->split_vertices = self->csplit_v_.empty() ? nullptr : self->csplit_v_.data();
  cw->split_signs = self->csplit_s_.empty() ? nullptr : self->csplit_s_.data();
  cw->split_capacity = static_cast<int>(self->csplit_v_.size());
  cw->sel_vertices = self->csel_v_.empty() ? nullptr : self->csel_v_.data();
  cw->sel_capacity = static_cast<int>(self->csel_v_.size());
  // ★ 平面プールの配置は whole_execute が自分で決めるが、永久域の上限だけ渡す
  cw->reserve_base = 0;
  cw->reserve_slots = 0;
  cw->permanent_base = self->cperm_base_;
  cw->permanent_slots = self->cperm_slots_;
  cw->reserve_dirty = nullptr;
}

inline bool BooleanArena::reserve_output(const ember::BooleanCounts& c, ArenaError* err) {
  const auto fail = [err](ArenaError e) {
    if (err != nullptr) *err = e;
    return false;
  };
  if (c.poly_count < 0 || c.bound_count < 0) return fail(ArenaError::too_large);
  // ★ 「件数 + 1」が int の容量へ戻せること（★ 確保の【前】に見る）
  if (!output_counts_fit_capacity(c)) return fail(ArenaError::too_large);
  // ★ 導出上界を超えたら、製品か導出のどちらかが壊れている（セル木時は全葉合計の上界）
  if (static_cast<long long>(c.poly_count) > out_poly_ub_ ||
      static_cast<long long>(c.bound_count) > out_bound_ub_)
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
