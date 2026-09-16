// A3: 平面による分類と切断（SPEC 版0.8 §A3）。
// - 入力は A2 の有効な凸多角形と、support 種別の切断平面 Q。**両側を一度に**処理する。
// - 出力は境界の kind/index だけ。**平面の実体も origin 配列も書き出さない。**
//   旧境界の kind/index をそのまま写すので、**出力参照先でも同じ索引が同じ係数を指す**ことは
//   呼出側が保証する。
// - Q と -Q の実体は呼出側所有の supports へ先に置き、その索引を渡す。
// - 局所 BSP・AABB は範囲外。
#ifndef EMBER_SPLIT_HPP
#define EMBER_SPLIT_HPP

#include "polygon.hpp"

namespace ember {

namespace detail_a3 {
// ★ 索引の算術で溢れないようにする。i + n - 1 は n が大きいと int を超える
//   （SPEC 版0.8 の前提 n <= INT_MAX-1 でも 2n-2 になりうる）。加算を使わない。
inline int prev_index(int i, int n) { return (i == 0) ? (n - 1) : (i - 1); }
}  // namespace detail_a3

enum class PolygonCut : unsigned char { inside, outside, crossing, touching, coplanar };
enum class CutSide : unsigned char { negative, positive, both };
enum class SplitError : unsigned char {
  too_few_bounds,           // n < 3。個数だけを見る（凸性の検査ではない）
  insufficient_workspace,   // 作業容量 < n。計算の前に返す
  no_unique_intersection,   // 頂点列挙が失敗。全体を失敗にする
  insufficient_capacity,    // 片側でも出力容量が足りない。境界出力を変更しない
};

// 分類と必要数。★ 失敗した Fallible の value() からは読まない。ここで返す。
struct SplitInfo {
  bool valid;            // ★ 下の 4 つが確定しているか
  PolygonCut kind;       // 分類
  CutSide side;          // crossing なら both、それ以外は出る側
  int negative_bounds;   // 負側の必要な境界数（valid のときだけ意味を持つ）
  int positive_bounds;   // 正側の必要な境界数（同上）
};

// 呼出側が用意する作業領域。入力・出力・SplitInfo と重ならないこと。
// vertices は n 個以上の【構築済み】VertexSlot、signs は同数の符号格納域。
// ★ 呼出後の中身は未規定（A3 が上書きする）。
struct SplitWork {
  VertexSlot* vertices;
  signed char* signs;
  int capacity;
};

// 片側の境界出力。呼出側が所有する。
struct BoundOut {
  BoundKind* kind;
  int* index;
  int capacity;   // 頂点ではなく【境界】のスロット数
};

// 入力の前提（SPEC 版0.8 §A3）:
//   - in は A2 の有効な非空・有界・正面積の凸多角形（生成側が保証）。
//   - 個数・索引の算術が型の範囲を超えない。具体的には n <= INT_MAX - 1
//     （n + 1 を計算するため）。
//   - Q は support 種別。cut_index_negative は出力 supports 上の Q の索引、
//     cut_index_positive は -Q（negate_plane(Q)）の索引。
//
// 戻り値: 成功なら【書き込んだ側の数】。非空入力なので **1 か 2**（0 はない）。
//
// 失敗と出力の状態:
//   too_few_bounds / insufficient_workspace … 境界出力も作業領域も変更しない
//   no_unique_intersection                 … 境界出力は変更しない（作業領域は部分更新され得る）
//   insufficient_capacity                  … 両側の境界出力を変更しない。info は有効
// ★「出力不変」は境界配列のことで、入口で無効化する SplitInfo は含まない。
// ★ E3（SPEC 版0.9 §A4）: 切断平面の型で実体化する。
//   C は EdgePlane か SupportPlane に限る（BoundKindOf が特殊化されている型だけ）。
//   挿入する kind は BoundKindOf<C>::value、索引は対応する配列を指す。
//   従来の SupportPlane 呼出しと A3 の失敗契約は変わらない。
template <class C>
inline Fallible<int, SplitError> split_polygon(const SupportPlane& support,
                                               const PolygonBounds& in, const C& cut,
                                               int cut_index_negative, int cut_index_positive,
                                               const SplitWork& work, const BoundOut& out_neg,
                                               const BoundOut& out_pos, SplitInfo* info) {
  using F = Fallible<int, SplitError>;
  // ★ 入口で無効化する（これは「出力不変」の対象外）
  info->valid = false;
  info->kind = PolygonCut::inside;
  info->side = CutSide::negative;
  info->negative_bounds = 0;
  info->positive_bounds = 0;

  const int n = in.count;
  if (n < 3) return F::failure(SplitError::too_few_bounds);
  if (work.capacity < n) return F::failure(SplitError::insufficient_workspace);

  // 1. 頂点の列挙（A2）。ここまでの検査により、失敗理由は非一意だけになる。
  const Fallible<int, VertexEnumError> ev =
      enumerate_vertices(support, in, work.vertices, work.capacity);
  if (!ev.ok()) return F::failure(SplitError::no_unique_intersection);

  // 2. 各頂点を Q に対して分類（A0 の classify。積 B251・和 B254）
  int cnt_neg = 0, cnt_pos = 0, cnt_zero = 0;
  for (int i = 0; i < n; ++i) {
    const int s = classify(work.vertices[i].point(), cut);
    work.signs[i] = static_cast<signed char>(s < 0 ? -1 : (s > 0 ? 1 : 0));
    if (s < 0) ++cnt_neg;
    else if (s > 0) ++cnt_pos;
    else ++cnt_zero;
  }

  // 3. 分類と出る側
  PolygonCut kind;
  CutSide side;
  if (cnt_neg == n) { kind = PolygonCut::inside; side = CutSide::negative; }
  else if (cnt_pos == n) { kind = PolygonCut::outside; side = CutSide::positive; }
  else if (cnt_zero == n) { kind = PolygonCut::coplanar; side = CutSide::negative; }
  else if (cnt_neg > 0 && cnt_pos > 0) { kind = PolygonCut::crossing; side = CutSide::both; }
  else { kind = PolygonCut::touching; side = (cnt_neg > 0) ? CutSide::negative : CutSide::positive; }

  // 4. 両側の必要数。境界 i の端点は頂点 i-1 と頂点 i（A2 の固定順）。
  //    負側は少なくとも一方が負なら保持、正側は少なくとも一方が正なら保持。
  //    点だけ残る辺（(0,+) / (+,0) を負側で見る場合など）はこの規則で自然に落ちる。
  int need_neg = 0, need_pos = 0;
  if (kind == PolygonCut::crossing) {
    for (int i = 0; i < n; ++i) {
      const int a = work.signs[detail_a3::prev_index(i, n)], b = work.signs[i];
      if (a < 0 || b < 0) ++need_neg;
      if (a > 0 || b > 0) ++need_pos;
    }
    ++need_neg;  // 切断平面 Q
    ++need_pos;  // 反転した -Q
  } else if (side == CutSide::negative) {
    need_neg = n;
  } else {
    need_pos = n;
  }

  // 5. ここで info を有効化する（両容量の確認より前。不足時にも読めるようにするため）
  info->valid = true;
  info->kind = kind;
  info->side = side;
  info->negative_bounds = need_neg;
  info->positive_bounds = need_pos;

  // 6. 両側の容量を確認。片側でも足りなければ、境界出力を一切変更せずに失敗。
  if (out_neg.capacity < need_neg || out_pos.capacity < need_pos)
    return F::failure(SplitError::insufficient_capacity);

  // 7. 書き込み
  if (kind != PolygonCut::crossing) {
    const BoundOut& o = (side == CutSide::negative) ? out_neg : out_pos;
    for (int i = 0; i < n; ++i) {  // 元の並びをそのまま保つ
      o.kind[i] = in.kind[i];
      o.index[i] = in.index[i];
    }
    return F::success(1);
  }

  // crossing: 保持辺を元の巡回順で並べ、退出辺の直後に Q / -Q を 1 枚だけ入れる。
  // 出力の先頭は「保持された元の最小添字の辺」。
  for (int pass = 0; pass < 2; ++pass) {
    const bool negative_side = (pass == 0);
    const BoundOut& o = negative_side ? out_neg : out_pos;
    const int cut_index = negative_side ? cut_index_negative : cut_index_positive;
    int start = -1;
    for (int i = 0; i < n && start < 0; ++i) {
      const int a = work.signs[detail_a3::prev_index(i, n)], b = work.signs[i];
      const bool keep = negative_side ? (a < 0 || b < 0) : (a > 0 || b > 0);
      if (keep) start = i;
    }
    // crossing では両符号が現れるので、どちらの側にも保持辺が必ず 1 本以上ある
    // （必要数の算出でも need >= 2 になっている）。負の添字で走査しないよう基点を固める。
    int cursor = (start < 0) ? 0 : start;
    int w = 0;
    for (int k = 0; k < n; ++k) {
      // ★ 添字は加算で作らず、巻き戻しで進める（base + k が int を超えないようにする）
      const int i = cursor;
      ++cursor;
      if (cursor == n) cursor = 0;

      const int a = work.signs[detail_a3::prev_index(i, n)], b = work.signs[i];
      const bool keep = negative_side ? (a < 0 || b < 0) : (a > 0 || b > 0);
      if (!keep) continue;
      o.kind[w] = in.kind[i];
      o.index[w] = in.index[i];
      ++w;
      // 退出辺: 負側は終点符号 >= 0、正側は終点符号 <= 0（一意）
      const bool exit_edge = negative_side ? (b >= 0) : (b <= 0);
      if (exit_edge) {
        o.kind[w] = BoundKindOf<C>::value;
        o.index[w] = cut_index;
        ++w;
      }
    }
  }
  return F::success(2);
}

}  // namespace ember

#endif  // EMBER_SPLIT_HPP
