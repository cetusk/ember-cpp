// A5 核: 指定経路による WNV の伝播と、表面終点の前後 WNV 集約（SPEC 版0.10）。
// - 自動経路生成・AABB 制限・再試行は含まない。核だけで A5 全体の完成ではない。
// - 点は既存の交点生成経路で作った【構成済み】の同次点を受け取る。任意の点差や新平面を作らない。
#ifndef EMBER_TRACE_HPP
#define EMBER_TRACE_HPP

#include <cstdint>

#include "bsp.hpp"

namespace ember {

// ============================================================================
// 公開契約（SPEC 版0.10。呼出側が守ること）
//
// (1) 平面索引の共通性・寿命・再配置禁止・索引の有効性は A4 から継承する。
//     soup / WNTV / 平面配列 / BSP は【読取り】。出力と作業域は入力と重ねない。
//     ★ 出力どうしも重ねない: out.w / out.wf / out.wb は【互いに重ならない】3 領域で、
//       それぞれ n 要素以上（共通の capacity で表す）。
//       表面終点のときも **out.w は途中 WNV の作業域として必須**である。
//       （wf と wb に同じ領域を渡すと、集約が同じ格納先へ二重に足されて誤る。
//        実行時にポインタの重なりは検査しない。）
//     ★ 失敗のときも ineligible のときも、出力は【部分結果】であり利用不可。
//     ★ CutPlaneRef::index_neg は A5 核では使わない（A4 の反転参照契約を持ち込まない）。
//
// (2) 点と区間
//     各区間は「線を定める 2 平面」「内部非正の制限 2 平面」「向き」を持つ。
//     端点は既存の交点生成経路で作った構成済みの同次点。
//     ★【呼出側の保証】点と区間平面の整合／隣接区間の共有端点が【同一点】であること
//       （近似座標で接続を判断しない）／区間が局所の適用領域内にあること／
//       全寄与面が soup に含まれること（箱外の未知の寄与を零としない）。
//     ★【この実装が検査するもの】横断点が有限区間の内側か（制限 2 平面で分類）／
//       多角形の内部か境界上か／開始点・中間点が多角形の閉領域上か／共面の重なり。
//     ★【呼出側保証で、この実装が検査しないもの】区間が正長であること／制限 2 平面が
//       内部非正の向きであること／隣接区間の共有端点の同一性。
//       （零長の区間を渡すと、両端が同じ点なので共面判定が誤って立つ。）
//     ★ SoupFace / SurfaceTarget の bounds が持つ edges / supports は、
//       PlaneArrays の配列と【同一】であること（この実装は PlaneArrays 側だけを引く）。
//
// (1b) 個数の範囲
//     soup.count >= 0、seg_count >= 1、dim >= 1。いずれも int の範囲に収まること。
//     索引の算術は加算を使わないので n <= INT_MAX でよい。
//
// (1c) 検査の順序（診断のため公開する）
//     区間ごとに: EEE の判定 → 線の退化 → 面ごとに
//     「開始点が閉領域上か」→「共面か（クリップ）」→「表面終点の面は飛ばす」
//     →「中間点・非表面の終点が閉領域上か」→「横断点」。
//     ★ 共面の判定は【表面終点の飛ばしより前】に置く（最終区間の共面を見逃さないため）。
//
// (3) 三平面組
//     各端点の三平面組に support を 1 枚以上含めること
//     （線に support を含むか、線が EE なら【両方の制限が support】）。
//     EEE は生成経路が無く unsupported_plane_triple を返す。
//     ★ make_test_plane は A5 核の正規入口ではない。核は構成済み平面だけを受ける。
//
// (4) WNV
//     次元 n >= 1 は全入力で共通。領域は呼出側所有で、容量は要素数で渡す。
//     成分は【検査つき int64】。飽和はしない。INT64_MIN を先に反転しない。
//     一時的な溢れも失敗（winding_overflow）。最終和だけが範囲内の入力の成功は保証しない。
//
// (5) 表面終点
//     経路の【最終点だけ】が表面でよい。非最終の端点はすべて非表面。
//     対象葉の支持平面で零・全境界で厳密負・そこで重なる全入力面の辺上でないことを確認する。
//     σref（最終区間の始点の対象支持平面に対する符号）が零なら接線的到達で ineligible。
//
// (6) A4 との接続
//     valid は【出力重複排除の印】であって、元入力の寄与を除く印ではない。
//     分類には元 soup を使い、対象自身・重複相手の寄与も数える。
//     対象葉の支持平面・境界・元入力 ID との対応は【呼出側】が渡す
//     （公開 BspNode/BspArena から借用ビューを組める。detail_a4 には依存しない）。
//
// (7) 失敗
//     失敗後の部分 WNV を使わない。全体 rollback 機構は持たない。
// ============================================================================

// 経路の【状態】（通常の幾何結果。失敗ではない）
enum class TraceStatus : unsigned char {
  traced,       // 1 つ以上の有効な横断があった
  no_crossing,  // 面と交わらない・平行離隔・共面離隔
  ineligible,   // 辺/頂点接触・多角形上の端点・共面の重なり。★ WNV 欄は利用不可
};

enum class TraceError : unsigned char {
  degenerate_line,           // 線を定める 2 平面が平行・同一
  // ★ 端点は呼出側が構成済みで渡すので、核はこの失敗を返す経路を持たない。
  //   端点生成の失敗は【呼出側の交点生成】で診断する。SPEC の整理は所有者判断待ち。
  no_unique_intersection,    // （現在は未使用。横断点の非一意は状態で表す）
  unsupported_plane_triple,  // EEE。生成経路が無い
  winding_overflow,          // 巻き数の加減算が範囲外
  insufficient_capacity,     // 出力・作業域の容量不足
  invalid_input,             // 個数・次元が契約の範囲外、または入力の整合が取れていない
                             // ★ 索引の有効性は呼出側の前提で、この実装は検査しない。
};

// 入力の面（局所 soup の 1 枚）。境界は A2 の有効な凸多角形契約を満たすこと。
struct SoupFace {
  PolygonBounds bounds;
  int support_index;       // pl.supports 上の索引
  const std::int64_t* dw;  // WNTV（n 成分）。Δw = wB - wF
  long long id;            // 全体で一意
};

struct Soup {
  const SoupFace* faces;
  int count;
  int dim;  // n >= 1
};

// 向き付きの有限区間。★ 線は端点とは別に保持する（A4 の Segment は流用しない）。
struct PathSegment {
  CutPlaneRef line_a, line_b;    // 線を定める 2 平面
  CutPlaneRef limit_a, limit_b;  // 内部非正の制限 2 平面
  VertexSlot start, end;         // 構成済みの端点（向きは start → end）
};

// 表面終点の対象（呼出側が A4 の葉から借用ビューで組む）
struct SurfaceTarget {
  int support_index;
  PolygonBounds bounds;
};

// 出力。★ out.w は【常に】要る（途中 WNV の作業域。非表面終点ではそれが結果）。
//   表面終点ではさらに wf / wb を書く。3 領域は互いに重ならず、各 n 要素以上。
struct TraceOut {
  std::int64_t* w;
  std::int64_t* wf;
  std::int64_t* wb;
  int capacity;  // 要素数。n 以上であること
};

namespace detail_a5 {

inline bool add_checked(std::int64_t a, std::int64_t b, std::int64_t* out) {
  // ★ 実行の【前】に検査する。飽和しない。
  if (b > 0 && a > INT64_MAX - b) return false;
  if (b < 0 && a < INT64_MIN - b) return false;
  *out = a + b;
  return true;
}

inline bool neg_checked(std::int64_t a, std::int64_t* out) {
  if (a == INT64_MIN) return false;  // ★ 先に検査してから反転する
  *out = -a;
  return true;
}

inline int classify_any(const HomogeneousPoint& h, const PlaneArrays& pl, BoundKind k, int idx) {
  return (k == BoundKind::edge) ? classify(h, pl.edges[idx]) : classify(h, pl.supports[idx]);
}

// 支持平面と、線を定める 1 枚（support / edge）の平行判定
inline bool parallel_to_support(const PlaneArrays& pl, int s_index, const CutPlaneRef& q) {
  if (q.kind == BoundKind::edge) return are_planes_parallel(pl.supports[s_index], pl.edges[q.index]);
  return are_planes_parallel(pl.supports[s_index], pl.supports[q.index]);
}

// 線を定める 2 平面どうしの平行判定（退化線の診断）
inline bool parallel_pair(const PlaneArrays& pl, const CutPlaneRef& a, const CutPlaneRef& b) {
  if (a.kind == BoundKind::edge) {
    if (b.kind == BoundKind::edge) return are_planes_parallel(pl.edges[a.index], pl.edges[b.index]);
    return are_planes_parallel(pl.supports[b.index], pl.edges[a.index]);
  }
  if (b.kind == BoundKind::edge) return are_planes_parallel(pl.supports[a.index], pl.edges[b.index]);
  return are_planes_parallel(pl.supports[a.index], pl.supports[b.index]);
}

// 支持平面 S を第一引数に固定した交点（A2）。★ EEE は呼ばない（呼出側で弾く）。
inline Fallible<HomogeneousPoint, IntersectError> meet_with_support(const SupportPlane& s,
                                                                    const PlaneArrays& pl,
                                                                    const CutPlaneRef& q2,
                                                                    const CutPlaneRef& q3) {
  if (q2.kind == BoundKind::edge) {
    if (q3.kind == BoundKind::edge)
      return intersect_support_bounds(s, pl.edges[q2.index], pl.edges[q3.index]);
    return intersect_support_bounds(s, pl.edges[q2.index], pl.supports[q3.index]);
  }
  if (q3.kind == BoundKind::edge)
    return intersect_support_bounds(s, pl.supports[q2.index], pl.edges[q3.index]);
  return intersect_support_bounds(s, pl.supports[q2.index], pl.supports[q3.index]);
}

// 点が多角形のどこにあるか。-1 = 厳密内部 / 0 = 境界上 / +1 = 外
inline int locate_in_polygon(const HomogeneousPoint& h, const PlaneArrays& pl,
                             const PolygonBounds& pb) {
  bool on_boundary = false;
  for (int i = 0; i < pb.count; ++i) {
    const int c = classify_any(h, pl, pb.kind[i], pb.index[i]);
    if (c > 0) return 1;
    if (c == 0) on_boundary = true;
  }
  return on_boundary ? 0 : -1;
}

}  // namespace detail_a5

// ---- A5 核 -------------------------------------------------------------------
//
// 経路 segs[0..seg_count) を順に評価し、w_ref から WNV を伝播する。
// target == nullptr なら非表面終点（out.w に結果）。
// target != nullptr なら【最終点だけ】が表面（out.wf / out.wb に結果）。
inline Fallible<TraceStatus, TraceError> trace_path(const Soup& soup, const PlaneArrays& pl,
                                                    const std::int64_t* w_ref,
                                                    const PathSegment* segs, int seg_count,
                                                    const SurfaceTarget* target,
                                                    const TraceOut& out,
                                                    const FaceAabb* face_aabbs = nullptr) {
  using F = Fallible<TraceStatus, TraceError>;
  namespace d5 = detail_a5;

  const int n = soup.dim;
  if (n < 1 || seg_count < 1 || soup.count < 0) return F::failure(TraceError::invalid_input);
  if (out.capacity < n) return F::failure(TraceError::insufficient_capacity);
  if (out.w == nullptr || w_ref == nullptr || segs == nullptr)
    return F::failure(TraceError::invalid_input);
  if (soup.count > 0 && soup.faces == nullptr) return F::failure(TraceError::invalid_input);
  if (target != nullptr && (out.wf == nullptr || out.wb == nullptr))
    return F::failure(TraceError::invalid_input);
  if (target != nullptr && target->bounds.count < 3) return F::failure(TraceError::invalid_input);
  // ★ 面の形の検査は入口でまとめて行う（WNV を書き換えた後に弾かない）
  for (int fi = 0; fi < soup.count; ++fi)
    if (soup.faces[fi].bounds.count < 3 || soup.faces[fi].dw == nullptr)
      return F::failure(TraceError::invalid_input);

  for (int k = 0; k < n; ++k) out.w[k] = w_ref[k];  // u ← 参照 WNV
  bool crossed = false;

  for (int i = 0; i < seg_count; ++i) {
    const PathSegment& sg = segs[i];
    if (!sg.start.written() || !sg.end.written()) return F::failure(TraceError::invalid_input);
    // (3) 三平面組: EEE は生成経路が無い（端点は 線 2 枚 ＋ 制限 1 枚）
    if (sg.line_a.kind == BoundKind::edge && sg.line_b.kind == BoundKind::edge &&
        (sg.limit_a.kind == BoundKind::edge || sg.limit_b.kind == BoundKind::edge))
      return F::failure(TraceError::unsupported_plane_triple);
    // 線の退化（★ 混合型の平行判定。これが無いと端点の非一意と区別できない）
    if (d5::parallel_pair(pl, sg.line_a, sg.line_b)) return F::failure(TraceError::degenerate_line);

    const bool last = (i == seg_count - 1);
    const FaceAabb seg_aabb = (face_aabbs != nullptr)
                                  ? aabb_union(point_aabb(sg.start.point()),
                                               point_aabb(sg.end.point()))
                                  : aabb_unbounded();
    for (int fi = 0; fi < soup.count; ++fi) {
      if (face_aabbs != nullptr && aabb_disjoint(seg_aabb, face_aabbs[fi])) continue;
      const SoupFace& f = soup.faces[fi];
      const SupportPlane& sf = pl.supports[f.support_index];

      const int s_start = classify(sg.start.point(), sf);
      const int s_end = classify(sg.end.point(), sf);

      // 厳密同側: 線分 [start, end] 上で支持平面の符号は不変かつ非零（交点なし）
      if ((s_start > 0 && s_end > 0) || (s_start < 0 && s_end < 0)) continue;

      // ★ 開始点が多角形の閉領域上なら不適格（表面終点の面でも先に見る）
      if (s_start == 0 && d5::locate_in_polygon(sg.start.point(), pl, f.bounds) <= 0)
        return F::success(TraceStatus::ineligible);

      // ★ 共面は、表面終点の飛ばしより【前】に見る
      //   （最終区間が面と共面で重なる場合を見逃さないため）。
      //   平行離隔と共面は、交点の非一意という戻り値だけでは区別できない（草案 §5）。
      if (s_start == 0 && s_end == 0) {
        // 共面。有限区間を多角形境界でクリップする。
        // ★ クリップ点は「対象 support ＋【対象と非平行な線平面】＋ 境界」から作る。
        //   任意に先頭を選ぶと正常な入力でも非一意になる。非退化線なら一方は必ず選べる。
        const bool par_a = d5::parallel_to_support(pl, f.support_index, sg.line_a);
        const bool par_b = d5::parallel_to_support(pl, f.support_index, sg.line_b);
        CutPlaneRef keep;
        if (!par_a) keep = sg.line_a;
        else if (!par_b) keep = sg.line_b;
        else return F::failure(TraceError::degenerate_line);  // 両方平行なら線が定義できない
        Segment seg;
        seg.state = SegState::segment;
        seg.a.assign(sg.start.point());
        seg.b.assign(sg.end.point());
        Fallible<int, BspError> cr = clip_segment_to_polygon(&seg, sf, pl, keep, f.bounds);
        // ★ 有効な入力ではここは失敗しない（非平行な線平面を選び、厳密異符号の交点は一意）。
        //   防御的な失敗であり「端点非一意」ではないので invalid_input を返す。
        if (!cr.ok()) return F::failure(TraceError::invalid_input);
        if (seg.state == SegState::empty) continue;  // 共面離隔 → 寄与なし
        return F::success(TraceStatus::ineligible);  // 点接触・正長重複
      }

      // 表面終点の面は途中寄与へ二重計上しない（D で扱う）
      if (last && target != nullptr && s_end == 0) continue;

      // 中間点・非表面の終点が多角形の閉領域上なら不適格
      if (s_end == 0 && d5::locate_in_polygon(sg.end.point(), pl, f.bounds) <= 0)
        return F::success(TraceStatus::ineligible);

      // 横断点 c（線 2 平面 ＋ 対象 support。support を第一引数に固定）
      Fallible<HomogeneousPoint, IntersectError> m =
          d5::meet_with_support(sf, pl, sg.line_a, sg.line_b);
      // ★ ここで非一意なのは「線が支持平面と平行で離れている」場合（共面は上で処理済み）。
      //   端点の非一意（失敗）と混ぜない。
      if (!m.ok()) continue;
      const HomogeneousPoint& c = m.value();

      // 有限区間の内側か（制限は内部非正）
      if (d5::classify_any(c, pl, sg.limit_a.kind, sg.limit_a.index) > 0) continue;
      if (d5::classify_any(c, pl, sg.limit_b.kind, sg.limit_b.index) > 0) continue;

      const int loc = d5::locate_in_polygon(c, pl, f.bounds);
      if (loc > 0) continue;                       // 多角形の外 → 寄与なし
      if (loc == 0) return F::success(TraceStatus::ineligible);  // 辺・頂点接触

      // 方向 σ（0 < t <= 1 かつ f(x) != 0 のとき sign<n, x-y> = sign f(x)）
      // ★ ここは防御。s_start == 0 なら横断点は始点と同一で、上の loc > 0 で既に抜けている
      //   （番人の対象にならない到達不能な枝である）。
      if (s_start == 0) return F::success(TraceStatus::ineligible);
      const int sigma = s_start;
      for (int k = 0; k < n; ++k) {
        std::int64_t term = f.dw[k];
        if (sigma < 0 && !d5::neg_checked(term, &term)) return F::failure(TraceError::winding_overflow);
        if (!d5::add_checked(out.w[k], term, &out.w[k]))
          return F::failure(TraceError::winding_overflow);
      }
      crossed = true;
    }
  }

  if (target == nullptr) return F::success(crossed ? TraceStatus::traced : TraceStatus::no_crossing);

  // ---- 表面終点 --------------------------------------------------------------
  const PathSegment& lastseg = segs[seg_count - 1];
  const SupportPlane& st = pl.supports[target->support_index];
  if (classify(lastseg.end.point(), st) != 0) return F::failure(TraceError::invalid_input);
  if (d5::locate_in_polygon(lastseg.end.point(), pl, target->bounds) != -1)
    return F::success(TraceStatus::ineligible);  // 対象の境界上・外

  const int sigma_ref = classify(lastseg.start.point(), st);
  if (sigma_ref == 0) return F::success(TraceStatus::ineligible);  // 接線的到達

  for (int k = 0; k < n; ++k) {
    out.wf[k] = out.w[k];
    out.wb[k] = out.w[k];
  }
  // ★ D が「空集合」と「和が 0」は別。到達面が 1 枚も無いのは対象と soup の整合不成立。
  const FaceAabb end_aabb =
      (face_aabbs != nullptr) ? point_aabb(lastseg.end.point()) : aabb_unbounded();
  int reached = 0;
  for (int fi = 0; fi < soup.count; ++fi) {
    if (face_aabbs != nullptr && aabb_disjoint(end_aabb, face_aabbs[fi])) continue;
    const SoupFace& f = soup.faces[fi];
    const SupportPlane& sf = pl.supports[f.support_index];
    if (classify(lastseg.end.point(), sf) != 0) continue;  // その面の上にない
    const int loc = d5::locate_in_polygon(lastseg.end.point(), pl, f.bounds);
    if (loc > 0) continue;                                   // その面の外
    if (loc == 0) return F::success(TraceStatus::ineligible);  // 辺・頂点の上
    const int sigma_f = classify(lastseg.start.point(), sf);
    if (sigma_f == 0) return F::success(TraceStatus::ineligible);
    ++reached;
    for (int k = 0; k < n; ++k) {
      std::int64_t term = f.dw[k];
      if (sigma_f < 0 && !d5::neg_checked(term, &term))
        return F::failure(TraceError::winding_overflow);
      // σref > 0 なら wB へ、σref < 0 なら wF へ D を足す
      std::int64_t* dst = (sigma_ref > 0) ? &out.wb[k] : &out.wf[k];
      if (!d5::add_checked(*dst, term, dst)) return F::failure(TraceError::winding_overflow);
    }
  }
  if (reached == 0) return F::failure(TraceError::invalid_input);  // 到達面が無い＝整合不成立
  return F::success(TraceStatus::traced);  // ★ D の和が 0 でも、到達面があれば traced
}

}  // namespace ember

#endif  // EMBER_TRACE_HPP
