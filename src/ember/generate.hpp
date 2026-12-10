// A5 残件 R1〜R6: 有限候補の生成・参照点更新・A4 有効葉の分類接続。
// 契約: docs/SPEC.md 版0.12 と docs/A5_REMAINDER_DRAFT.md 版5（§15 > §14 > §13 > 本文の順で優先）。
//
// この層がやること:
//   R1 補助平面の検査付き入口（実体は Entry::make_plane。ここは索引の管理だけ）
//   R2 対象葉の内点候補（浮動小数点の重心ヒューリスティック ＋ 拡大・オフセットの代替）
//   R3 定義三平面の置換による向き付き経路（最大 3 区間）
//   R4 局所 AABB への切り詰めと、連結でない候補の棄却
//   R5 子箱への参照点更新（親 soup ・親 WNV で伝播）
//   R6 予算・失敗・診断と、A4 有効葉への接続
//
// ★ この層は動的確保をしない。平面・点・区間・WNV の領域はすべて呼出側が渡す。
// ★ 補助平面はすべて SupportPlane（全 S 構成）。EEE の生成経路は作らない。
// ★ 浮動小数点は候補を当てるためだけに使い、採否は厳密演算で決める。
#ifndef EMBER_GENERATE_HPP
#define EMBER_GENERATE_HPP

#include <cfenv>
#include <cfloat>
#include <cmath>
#include <climits>
#include <cstdint>
#include <limits>

#include "bsp.hpp"
#include "geometry.hpp"
#include "polygon.hpp"
#include "trace.hpp"

// ---- 静的ゲート（SPEC 版0.12「浮動小数点の契約」・草案 §15.2）--------------------
//
// ★ 「定義の有無」ではなく「値が非零か」で判定する。__FINITE_MATH_ONLY__ は
//   正常な構成でも 0 として定義されるので、defined だけで拒否してはいけない。
#if defined(__FAST_MATH__) && __FAST_MATH__
#error "ember: -ffast-math 系のビルドは strict binary64 契約に反する"
#endif
#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__
#error "ember: -ffinite-math-only は非有限の検査を消すため使えない"
#endif
#if defined(__NO_SIGNED_ZEROS__) && __NO_SIGNED_ZEROS__
#error "ember: -fno-signed-zeros は符号付き零の契約に反する"
#endif
#if defined(__RECIPROCAL_MATH__) && __RECIPROCAL_MATH__
#error "ember: -freciprocal-math は除算を逆数乗算へ置き換えるため使えない"
#endif
#if defined(__ASSOCIATIVE_MATH__) && __ASSOCIATIVE_MATH__
#error "ember: 再結合を許す最適化は評価順の契約に反する"
#endif
#if defined(__NO_TRAPPING_MATH__) && __NO_TRAPPING_MATH__
#error "ember: -fno-trapping-math は同伴最適化を伴うため使えない"
#endif
// ★ 処理系固有マクロは【存在を確かめてから】値を見る（持たない処理系を非準拠と断じない）。
#if defined(__GCC_IEC_559) && (__GCC_IEC_559 < 2)
#error "ember: IEEE 754 の意味論が損なわれた構成である"
#endif

namespace ember {

// ★ FLT_EVAL_METHOD は <cfloat> のマクロ。#if で書くと【未定義の処理系で 0 として通る】ので
//   static_assert で見る（未定義ならコンパイルが落ちる＝安全側）。-1（不定）も落ちる。
static_assert(FLT_EVAL_METHOD == 0, "ember: 浮動小数点の中間精度が binary64 でない（x87 等）");
static_assert(std::numeric_limits<double>::is_iec559, "ember: double が IEC 559 でない");
static_assert(std::numeric_limits<double>::radix == 2, "ember: double の基数が 2 でない");
static_assert(std::numeric_limits<double>::digits == 53, "ember: double の仮数が 53 ビットでない");
static_assert(std::numeric_limits<double>::min_exponent == -1021, "ember: min_exponent が -1021 でない");
static_assert(std::numeric_limits<double>::max_exponent == 1024, "ember: max_exponent が 1024 でない");
static_assert(sizeof(double) * CHAR_BIT == 64, "ember: double が 64 ビットでない");

// ---- 公開の状態・失敗 ---------------------------------------------------------

// 完了状態（成功側）。★ exhausted は「失敗」ではなく通常の完了である。
enum class Completion : unsigned char {
  classified,  // 対象葉の前後 WNV を出した
  propagated,  // 参照点と WNV を子へ渡せる形にした
  exhausted,   // 予算内で適格な候補が尽きた（出力は利用不可）
};

// 失敗（失敗だけを表す。成功を表す値を持たない）
enum class GenerationError : unsigned char {
  invalid_input,              // 契約違反の入力（箱の厚み零・次元不正・容量指定の矛盾など）
  insufficient_capacity,      // 呼出側の領域が足りない（計算前に返す）
  winding_overflow,           // WNV の検査付き加算が溢れた（候補変更で隠さない）
  internal_inconsistency,     // 正しく作ったはずの入力を核が拒んだ
  unsupported_fp_environment  // 準拠しない浮動小数点環境・呼出側保証の欠落
};

// 候補の棄却理由。★ 0 は「理由なし」ではなく列挙の先頭であり、
//   「未設定」は GenerationDiagnostics の有効フラグで区別する（SPEC 版0.12）。
enum class RejectReason : unsigned char {
  interior_outside,   // 内点候補が葉の外・境界上
  not_representable,  // 係数が入口の範囲に入らない
  non_unique,         // 三平面の交点が一意でない
  degenerate_segment, // 零長区間・向きを決められない制限
  box_disconnect,     // 箱で切り詰めると連結でなくなる
  trace_ineligible,   // 核が ineligible を返した（辺・頂点接触）
  surface_reference,  // 参照点候補が入力面の上にある
  budget_exhausted    // 予算を使い切った
};
constexpr int kRejectReasonCount = 8;

// 浮動小数点プローブの種別（診断の添字）
enum class FpProbe : unsigned char { rounding = 0, ftz = 1, daz = 2, single_rounding = 3 };
constexpr int kFpProbeCount = 4;

// ★ 非トラップ状態は標準では問い合わせられないので、呼出側の明示保証を必須入力にする。
//   これは状態を検証する印ではなく、呼出側の責任を表す（虚偽の保証は救済しない）。
enum class FpTrapAssurance : unsigned char {
  not_assured = 0,
  caller_guarantees_non_trapping = 1
};

// ---- 診断（任意）-------------------------------------------------------------
//
// ★ 探索結果・予算消費を変えない。null なら計装しない。非 null なら呼出しの入口で零初期化する。
// ★ 飽和は診断だけの規則（A5 生成層専用）。A4 の branch_counts（int・10^9 飽和・旗なし）も
//   WNV の飽和禁止も変えない。
struct GenerationDiagnostics {
  std::uint64_t fp_env_checks;
  std::uint64_t probe_runs[kFpProbeCount];
  std::uint64_t probe_failures[kFpProbeCount];
  std::uint64_t heuristic_candidates;   // 浮動小数点で作った丸め候補の数
  std::uint64_t interior_accepted;      // 厳密検査を通った内点の数
  std::uint64_t alternative_tries;      // 拡大・オフセットの代替候補の試行数
  std::uint64_t path_candidates;        // 経路候補の数
  std::uint64_t trace_calls;            // 核 trace_path を呼んだ回数
  std::uint64_t rejections[kRejectReasonCount];
  std::uint64_t published;              // 出力を公開した回数
  std::uint64_t valid_checks;           // ★ 本番の valid 判定へ到達した回数
  std::uint64_t invalid_excluded;       // ★ valid でないため出力候補から外した回数
  bool overflowed;                      // いずれかの計数が上限で飽和した

  bool has_last_error;                  // ★ 「未設定」と「値 0」を分ける有効フラグ
  GenerationError last_error;
  bool has_last_rejection;
  RejectReason last_rejection;

  bool has_rounded_candidate;           // 検査用ペイロード（真のときだけ読む）
  std::int64_t rounded[3];
  bool has_main_axis;
  int main_axis;
  bool has_last_scale;
  int last_k;
  std::int64_t last_offset_i;
};

inline void diag_reset(GenerationDiagnostics* d) {
  if (d == nullptr) return;
  d->fp_env_checks = 0;
  for (int i = 0; i < kFpProbeCount; ++i) { d->probe_runs[i] = 0; d->probe_failures[i] = 0; }
  d->heuristic_candidates = 0;
  d->interior_accepted = 0;
  d->alternative_tries = 0;
  d->path_candidates = 0;
  d->trace_calls = 0;
  for (int i = 0; i < kRejectReasonCount; ++i) d->rejections[i] = 0;
  d->published = 0;
  d->valid_checks = 0;
  d->invalid_excluded = 0;
  d->overflowed = false;
  d->has_last_error = false;
  d->last_error = GenerationError::invalid_input;
  d->has_last_rejection = false;
  d->last_rejection = RejectReason::interior_outside;
  d->has_rounded_candidate = false;
  d->rounded[0] = 0; d->rounded[1] = 0; d->rounded[2] = 0;
  d->has_main_axis = false;
  d->main_axis = 0;
  d->has_last_scale = false;
  d->last_k = 0;
  d->last_offset_i = 0;
}

namespace detail_a5g {

// 計数は上限で飽和し、飽和したことを旗で残す（0 に巻き戻さない）。
inline void bump(GenerationDiagnostics* d, std::uint64_t* slot) {
  if (d == nullptr) return;
  if (*slot == UINT64_MAX) { d->overflowed = true; return; }
  *slot += 1;
}

inline void note_reject(GenerationDiagnostics* d, RejectReason r) {
  if (d == nullptr) return;
  bump(d, &d->rejections[static_cast<int>(r)]);
  d->has_last_rejection = true;
  d->last_rejection = r;
}

// ★ Fallible は理由の照合式（has_error）しか公開しない（fallible.hpp）。
//   bsp.hpp の error_of と同じく、総当たりで写す。**容量不足を別の理由に化けさせない。**
inline GenerationError error_of_gen(const Fallible<bool, GenerationError>& r) {
  if (r.has_error(GenerationError::insufficient_capacity))
    return GenerationError::insufficient_capacity;
  if (r.has_error(GenerationError::unsupported_fp_environment))
    return GenerationError::unsupported_fp_environment;
  if (r.has_error(GenerationError::winding_overflow)) return GenerationError::winding_overflow;
  if (r.has_error(GenerationError::invalid_input)) return GenerationError::invalid_input;
  return GenerationError::internal_inconsistency;
}

inline void note_error(GenerationDiagnostics* d, GenerationError e) {
  if (d == nullptr) return;
  d->has_last_error = true;
  d->last_error = e;
}

}  // namespace detail_a5g

// ---- 浮動小数点層（草案 §13.1・§14.2〜14.4・§15.1）---------------------------
//
// ★ ここで使う演算は + − × ÷ と比較・符号だけ。pow / sqrt / fma / ldexp / memcpy は使わない。
// ★ 整数 → binary64 は【自前で】行う（処理系の変換丸めは規格上 implementation-defined）。
namespace detail_a5g {

// 符号なし多倍長（絶対値）の最上位ビット位置。零なら -1。
template <int B>
inline int top_bit_index(const BoundedInt<B>& mag) {
  for (int i = BoundedInt<B>::limb_count - 1; i >= 0; --i) {
    std::uint64_t w = mag.raw_limb(i);
    if (w == 0) continue;
    for (int b = 63; b >= 0; --b)
      if (((w >> b) & 1u) != 0) return i * 64 + b;
  }
  return -1;
}

// 絶対値の bit 番目（0 が最下位）。
template <int B>
inline int bit_at(const BoundedInt<B>& mag, int bit) {
  if (bit < 0 || bit >= BoundedInt<B>::limb_count * 64) return 0;
  return static_cast<int>((mag.raw_limb(bit / 64) >> (bit % 64)) & 1u);
}

// 下位 [0, bit) のいずれかが 1 か（同点判定の「捨てビットに端数があるか」）。
template <int B>
inline bool any_bit_below(const BoundedInt<B>& mag, int bit) {
  for (int i = 0; i < bit; ++i)
    if (bit_at(mag, i) != 0) return true;
  return false;
}

// 整数 → binary64（最近接・同点偶数）。★ 指数付与は 2.0 の反復乗算だけで作る。
//   1. 絶対値の上位 53 ビットを整数で取り出し、捨てビットから同点偶数で丸める。
//   2. 丸め上がりで 2^53 になったら、仮数を半分にして指数を 1 つ繰り上げる。
//   3. 仮数（<= 2^53）は double へ厳密に入る。あとは 2.0 を必要回数だけ掛ける。
//   4. 最後に符号を付ける。零は +0。
// ★ 入力は最大 B196 なので反復は高々 196 回（すべて正規域・厳密な 2 倍）。
template <int B>
inline double int_to_double(const BoundedInt<B>& v) {
  static_assert(B <= 196, "ember: int_to_double は B <= 196 を前提にする");
  if (v.is_zero()) return 0.0;
  const bool negative = (v.sign() < 0);
  const BoundedInt<B> mag = negative ? neg(v) : v;
  const int top = top_bit_index(mag);
  std::int64_t mantissa = 0;
  int exponent = 0;
  if (top < 53) {
    // 53 ビット以内。厳密に取り出せる。
    for (int i = top; i >= 0; --i) mantissa = (mantissa << 1) | bit_at(mag, i);
  } else {
    const int drop = top - 52;  // 捨てるビット数（下位 drop ビット）
    for (int i = top; i >= drop; --i) mantissa = (mantissa << 1) | bit_at(mag, i);
    const int half = bit_at(mag, drop - 1);
    const bool rest = any_bit_below(mag, drop - 1);
    if (half != 0 && (rest || (mantissa & 1) != 0)) {
      mantissa += 1;  // 最近接・同点偶数
      if (mantissa == (static_cast<std::int64_t>(1) << 53)) {
        mantissa >>= 1;  // 桁繰上がり。指数を 1 つ上げる
        exponent = drop + 1;
      } else {
        exponent = drop;
      }
    } else {
      exponent = drop;
    }
  }
  double r = static_cast<double>(mantissa);  // <= 2^53 なので厳密
  for (int i = 0; i < exponent; ++i) r = r * 2.0;  // 正規域の 2 倍は常に厳密
  return negative ? -r : r;
}

inline bool is_finite_double(double x) {
  const double inf = std::numeric_limits<double>::infinity();
  return (x == x) && (x < inf) && (x > -inf);  // NaN は x == x が偽
}

// ---- プローブ（草案 §15.1-5・§14.4）------------------------------------------
// ★ volatile は【入力にだけ】置き、検査式は 1 つの式として書く。
//   中間結果を volatile に落とすと丸めが強制され、常に合格する死んだ検査になる。

inline bool probe_rounding() { return std::fegetround() == FE_TONEAREST; }

inline bool probe_no_ftz() {  // 出力の flush（最小正規数 × 2^-52 = 最小非正規数）
  volatile double x = 0x1p-1022;
  volatile double y = 0x1p-52;
  return (x * y) == 0x1p-1074;  // ★ 非零ではなく【期待値そのもの】と比べる
}

inline bool probe_no_daz() {  // 入力の 0 扱い（非正規入力 × 2^1023 = 2^-51）
  volatile double d = 0x1p-1074;
  volatile double s = 0x1p1023;
  return (d * s) == 0x1p-51;  // ★ 同上
}

inline bool probe_no_single_rounding() {  // 積和が 1 回で丸まっていないか
  volatile double x = 0x1.0000002p0;  // 1 + 2^-27
  volatile double c = 0x1.0000004p0;  // 1 + 2^-26
  return (x * x - c) == 0.0;
}

}  // namespace detail_a5g

// ---- 共通データ（草案 §3・§13.2）---------------------------------------------

// 呼出側が所有する連続 S 配列。prefix は soup の支持平面（A4 の追加・反転を含む）。
// ★ この層（A5）は prefix を変更しない。呼出側が変更してよい範囲は下の契約で決める。
// ★★ 第 2 段のセル木が使う前提（★ 仕様への反映は【採用待ち】。設計案 §1.4b の契約 1〜5）:
//   1. この層（A5）の呼出し中は [0, prefix_count) を変更しない。
//   2. 生きている枠の参照定義（予約域のスロット）は、その枠が使っている間は変更しない。
//   3. 予約域のスロットを再利用して上書きしてよいのは、その枠を使い終えた後、この層の呼出しの外だけ。
//   4. 出力・面片・箱が指す恒久平面（面の支持・根の箱・永久域の分割平面）は変更しない。
//   5. prefix_count は呼出しの外でのみ増やしてよい。1 走査の中で減らさない。
struct PlaneStore {
  SupportPlane* planes;  // capacity 個ぶん構築済み
  int prefix_count;      // [0, prefix_count) は【この層の呼出し中は】変更禁止（上の注記）
  int used;              // [prefix_count, used) が今の補助平面
  int capacity;          // >= prefix_count + 128（草案 §13.2 の上界）
};

// 局所 AABB。面は内部非正の S として store 上に置く（箱ごとに係数を作り直さない）。
struct Box {
  std::int64_t lo[3];
  std::int64_t hi[3];
  int face[6];  // 0:x<=hi 1:x>=lo 2:y<=hi 3:y>=lo 4:z<=hi 5:z>=lo
};

// 構成済みの点と、それを定義する 3 枚の S（store 上の索引）。
// ★ 点から定義平面を逆算しない。生成側が保持する。
struct DefinedPoint {
  VertexSlot slot;
  int def[3];
};

// 有限の予算と再現性の種。★ 既定で無制限にしない（すべて呼出側必須）。
struct CandidateBudget {
  int interior_candidates;   // >= 1
  int reference_candidates;  // >= 1
  int path_candidates;       // >= 1
  int attempts_per_vertex;   // >= 1（統合案 §9 補足の「同一頂点へ割り当てる試行数」）
  std::uint64_t seed;
  int offset_limit;          // I: 1..2^31-1
  bool use_fp_heuristic;     // 明示的な無効化（不適合環境で暗黙に選ばない）
  FpTrapAssurance trap_assurance;
  // ★ 同一点定義 3 平面の選び直し（段 2）の追加予算。既定 0 ＝ 段 2 無効。
  //   どちらも 0 以上。どちらかが 0 なら段 2 に入らない。
  int basis_interior_candidates = 0;  // >= 0（段 2 の内点試行上限）
  int basis_path_candidates = 0;      // >= 0（段 2 の経路候補上限）
};

// 作業域。入力・出力とは重ならないこと（呼出側契約。実行時に重なりは検査しない）。
struct Workspace {
  PlaneStore store;
  VertexSlot* points;     // >= 16
  int point_capacity;
  VertexSlot* vertices;   // >= 対象葉の境界数 M
  int vertex_capacity;
  PathSegment* segs;      // >= 3
  int seg_capacity;
  std::int64_t* w;        // >= 3n（out.w / out.wf / out.wb）。w_ref は入力側が持つ
  int w_capacity;
};

// 1 つの局所問題。soup・平面配列・箱・既知参照点と WNV。
struct LocalContext {
  Soup soup;
  PlaneArrays pl;        // pl.supports は store.planes と同一であること
  Box box;
  DefinedPoint reference;  // 非表面の参照点
  const std::int64_t* w_ref;  // n 要素。読取り専用
  int dim;                    // n >= 1
  const FaceAabb* face_aabbs = nullptr;  // 任意: soup.count 要素の保守的整数 AABB（nullptr で無効）
};

// 葉の分類の結果。published が偽なら wf / wb を読まない。
struct LeafOutcome {
  bool published;
};

// 参照点更新の返却先。★ すべて【呼出側所有】で、生成層の作業域に依存しない。
//   defs は構築済みの 3 枚（原型で充填構築しておく）。ここへ【値】を写す。
//   したがって親の作業域を再利用しても、子は defs の値を別の配列へ登録できる。
struct ReferenceResult {
  VertexSlot point;      // 構成済みの点（値）
  SupportPlane* defs;    // 3 枚ぶんの構築済み領域（値を書き込む）
  std::int64_t* w;       // n 要素。伝播後の WNV
};

// 予算の残り。★ 診断（任意）とは独立に、本番の予算状態を返す。
struct BudgetState {
  int interior_left;
  int path_left;
  int reference_left;
};

namespace detail_a5g {

// ---- store の操作 -------------------------------------------------------------

inline int store_mark(const Workspace& ws) { return ws.store.used; }
// ★ 補助枠を使い切っているか。容量不足を「表現できない候補」と混ぜないために使う。
inline bool store_full(const Workspace& ws) { return ws.store.used >= ws.store.capacity; }
inline void store_rewind(Workspace* ws, int mark) {
  if (mark >= ws->store.prefix_count && mark <= ws->store.used) ws->store.used = mark;
}

// 末尾へ 1 枚置いて索引を返す。容量が足りなければ -1。
inline int store_push(Workspace* ws, const SupportPlane& p) {
  if (ws->store.used >= ws->store.capacity) return -1;
  const int at = ws->store.used;
  ws->store.planes[at] = p;  // ★ コピー代入（既定構築は要らない）
  ws->store.used = at + 1;
  return at;
}

inline int store_push_negated(Workspace* ws, int index) {
  if (index < 0 || index >= ws->store.used) return -1;
  return store_push(ws, negate_plane(ws->store.planes[index]));
}

// ---- 平面の作成（すべて Entry の検査付き入口を通す）----------------------------

// 整数の軸平面 sign*(X_axis - value) = 0。内部は sign>0 で X<=value、sign<0 で X>=value。
inline int push_axis_plane(Workspace* ws, int axis, std::int64_t value, int sign) {
  if (axis < 0 || axis > 2 || (sign != 1 && sign != -1)) return -1;
  Coord n[3];
  Coord d;
  Coord one;
  if (!Coord::try_from_i64(sign, one)) return -1;
  if (!Coord::try_from_i64(-sign * value, d)) return -1;
  for (int i = 0; i < 3; ++i) n[i] = Coord();
  n[axis] = one;
  Fallible<SupportPlane, PlaneEntryError> r = Entry::make_plane(n[0], n[1], n[2], d);
  if (!r.ok()) return -1;
  return store_push(ws, r.value());
}

// 有理の軸平面 den * X_axis - num = 0（den >= 1）。gcd 約分して構築する。表現できなければ -1。
inline int push_rational_axis_plane(Workspace* ws, int axis, std::int64_t num, std::int64_t den) {
  if (axis < 0 || axis > 2 || den < 1) return -1;
  if (num == std::numeric_limits<std::int64_t>::min()) return -1;
  std::int64_t rn = num;
  std::int64_t rd = den;
  if (rn == 0) {
    rd = 1;
  } else {
    std::uint64_t ua = (rn < 0) ? (static_cast<std::uint64_t>(0) - static_cast<std::uint64_t>(rn))
                                : static_cast<std::uint64_t>(rn);
    std::uint64_t ub = static_cast<std::uint64_t>(rd);
    while (ub != 0) {
      const std::uint64_t t = ua % ub;
      ua = ub;
      ub = t;
    }
    if (ua > 1) {
      rn /= static_cast<std::int64_t>(ua);
      rd /= static_cast<std::int64_t>(ua);
    }
  }
  BoundedInt<64> n[3];
  BoundedInt<64> d;
  if (!BoundedInt<64>::try_from_i64(rd, n[axis])) return -1;
  if (!BoundedInt<64>::try_from_i64(-rn, d)) return -1;
  Fallible<SupportPlane, PlaneEntryError> r = Entry::make_plane(n[0], n[1], n[2], d);
  if (!r.ok()) return -1;
  return store_push(ws, r.value());
}

// 有理点 h を通る軸平面 w*X_axis - u = 0（無約分）。表現できなければ -1。
inline int push_axis_plane_through(Workspace* ws, const HomogeneousPoint& h, int axis) {
  const HomoCoord* x[3] = {&h.x1(), &h.x2(), &h.x3()};
  HomoDenom w = h.x4();
  BoundedInt<168> n[3];
  for (int i = 0; i < 3; ++i) n[i] = BoundedInt<168>();
  n[axis] = w;
  BoundedInt<196> d = neg(*x[axis]);
  Fallible<SupportPlane, PlaneEntryError> r = Entry::make_plane(n[0], n[1], n[2], d);
  if (!r.ok()) return -1;
  return store_push(ws, r.value());
}

// edge を係数そのままで S へ昇格する（別 kind・別索引の別実体。元の edge と同一視しない）。
inline int push_promoted_edge(Workspace* ws, const EdgePlane& e) {
  Fallible<SupportPlane, PlaneEntryError> r = Entry::make_plane(e.a(), e.b(), e.c(), e.d());
  if (!r.ok()) return -1;
  return store_push(ws, r.value());
}

// 係数を 2^k 倍して定数項に +offset した平面。表現できなければ -1。
inline int push_scaled_offset(Workspace* ws, const SupportPlane& base, int k, std::int64_t offset) {
  if (k < 0 || k > 54 || offset < 1) return -1;
  BoundedInt<55> pow2;
  if (!BoundedInt<55>::try_from_i64(static_cast<std::int64_t>(1) << k, pow2)) return -1;
  BoundedInt<83> off;
  if (!BoundedInt<83>::try_from_i64(offset, off)) return -1;
  const BoundedInt<110> na = mul(base.a(), pow2);
  const BoundedInt<110> nb = mul(base.b(), pow2);
  const BoundedInt<110> nc = mul(base.c(), pow2);
  const BoundedInt<139> nd = add(mul(base.d(), pow2), off);
  Fallible<SupportPlane, PlaneEntryError> r = Entry::make_plane(na, nb, nc, nd);
  if (!r.ok()) return -1;
  return store_push(ws, r.value());
}

// 広い offset（i <= D）も受ける形。★ 乱数候補は int64 の範囲だが、指定注入では D まで使える。
inline int push_scaled_offset_wide(Workspace* ws, const SupportPlane& base, int k,
                                   const BoundedInt<83>& offset) {
  if (k < 0 || k > 54 || offset.sign() < 1) return -1;
  BoundedInt<55> pow2;
  if (!BoundedInt<55>::try_from_i64(static_cast<std::int64_t>(1) << k, pow2)) return -1;
  const BoundedInt<110> na = mul(base.a(), pow2);
  const BoundedInt<110> nb = mul(base.b(), pow2);
  const BoundedInt<110> nc = mul(base.c(), pow2);
  const BoundedInt<139> nd = add(mul(base.d(), pow2), offset);
  Fallible<SupportPlane, PlaneEntryError> r = Entry::make_plane(na, nb, nc, nd);
  if (!r.ok()) return -1;
  return store_push(ws, r.value());
}

// 与えた offset に対して N/D に収まる【最大の k】で置く。★ k が 1 つも無いことがある。
inline int push_scaled_offset_max_k(Workspace* ws, const SupportPlane& base, std::int64_t offset,
                                    int* out_k) {
  for (int k = 54; k >= 0; --k) {
    const int at = push_scaled_offset(ws, base, k, offset);
    if (at >= 0) {
      if (out_k != nullptr) *out_k = k;
      return at;
    }
  }
  return -1;
}

}  // namespace detail_a5g

// ---- 述語（公開 API だけで書く。detail の借用はしない）------------------------
namespace detail_a5g {

template <int B>
inline bool limbs_identical(const BoundedInt<B>& a, const BoundedInt<B>& b) {
  for (int i = 0; i < BoundedInt<B>::limb_count; ++i)
    if (a.raw_limb(i) != b.raw_limb(i)) return false;
  return true;
}

// 同次点の相等（ビット完全一致高速路 + 誤差上界付き FP 不等フィルタ + 厳密交差積）。
inline bool point_equal(const HomogeneousPoint& a, const HomogeneousPoint& b) {
  const bool same_w = limbs_identical(a.x4(), b.x4());
  if (same_w) {
    return limbs_identical(a.x1(), b.x1()) && limbs_identical(a.x2(), b.x2()) &&
           limbs_identical(a.x3(), b.x3());
  }
  const double aw = detail_fp_filter::to_double_no_cancel(a.x4());
  const double bw = detail_fp_filter::to_double_no_cancel(b.x4());
  const HomoCoord* pa[3] = {&a.x1(), &a.x2(), &a.x3()};
  const HomoCoord* pb[3] = {&b.x1(), &b.x2(), &b.x3()};
  for (int i = 0; i < 3; ++i) {
    const double lhs = detail_fp_filter::to_double_no_cancel(*pa[i]) * bw;
    const double rhs = detail_fp_filter::to_double_no_cancel(*pb[i]) * aw;
    const double diff = lhs - rhs;
    const double err = (detail_fp_filter::dabs(lhs) + detail_fp_filter::dabs(rhs)) * 1e-12;
    if (diff > err || diff < -err) return false;
    const BoundedInt<364> l = mul(*pa[i], b.x4());
    const BoundedInt<364> r = mul(*pb[i], a.x4());
    if (compare(l, r) != 0) return false;
  }
  return true;
}

inline int classify_bound(const HomogeneousPoint& h, const PlaneArrays& pl, BoundKind k, int idx) {
  return (k == BoundKind::edge) ? classify(h, pl.edges[idx]) : classify(h, pl.supports[idx]);
}

// 多角形の内外: -1 厳密内部 / 0 境界上 / +1 外（境界はすべて内部非正）。
inline int locate_in_bounds(const HomogeneousPoint& h, const PlaneArrays& pl,
                            const PolygonBounds& b) {
  bool on_boundary = false;
  for (int i = 0; i < b.count; ++i) {
    const int s = classify_bound(h, pl, b.kind[i], b.index[i]);
    if (s > 0) return 1;
    if (s == 0) on_boundary = true;
  }
  return on_boundary ? 0 : -1;
}

// 箱の内外: -1 厳密内部 / 0 面上 / +1 外。
inline int locate_in_box(const HomogeneousPoint& h, const PlaneStore& st, const Box& box) {
  bool on_face = false;
  for (int i = 0; i < 6; ++i) {
    const int s = classify(h, st.planes[box.face[i]]);
    if (s > 0) return 1;
    if (s == 0) on_face = true;
  }
  return on_face ? 0 : -1;
}

// 入力面（soup の面）の上にあるか。★ 支持平面の残差が零で、かつ多角形の内部・境界にある場合。
inline bool on_input_face(const LocalContext& ctx, const HomogeneousPoint& h) {
  for (int i = 0; i < ctx.soup.count; ++i) {
    const SoupFace& f = ctx.soup.faces[i];
    if (classify(h, ctx.pl.supports[f.support_index]) != 0) continue;
    if (locate_in_bounds(h, ctx.pl, f.bounds) <= 0) return true;
  }
  return false;
}

// 3 枚の S から点を作って書き込む。失敗は「一意でない」。
inline bool make_point(Workspace* ws, int i0, int i1, int i2, VertexSlot* out) {
  const PlaneStore& st = ws->store;
  if (i0 < 0 || i1 < 0 || i2 < 0) return false;
  if (i0 >= st.used || i1 >= st.used || i2 >= st.used) return false;
  Fallible<HomogeneousPoint, IntersectError> r =
      intersect_3_planes(st.planes[i0], st.planes[i1], st.planes[i2]);
  if (!r.ok()) return false;
  out->assign(r.value());
  return true;
}

// ---- 候補列（処理系差の入らない 64 ビット線形合同法）----------------------------
struct Rng {
  std::uint64_t state;
};
inline void rng_seed(Rng* r, std::uint64_t seed) { r->state = seed; }
inline std::uint64_t rng_next(Rng* r) {
  r->state = r->state * 6364136223846793005ull + 1442695040888963407ull;
  return r->state;
}
// 1 <= i <= I（偏りは許す。均一分布・全数探索は保証しない）
inline std::int64_t rng_offset(Rng* r, int limit) {
  const std::uint64_t u = rng_next(r);
  return 1 + static_cast<std::int64_t>(u % static_cast<std::uint64_t>(limit));
}

// ---- 浮動小数点の環境確認（呼出しごと・演算するスレッドで・最初の FP 演算より前）----
inline Fallible<bool, GenerationError> fp_environment_ok(const CandidateBudget& budget,
                                                         GenerationDiagnostics* diag) {
  using F = Fallible<bool, GenerationError>;
  // ★ 無効化されているときは FP 演算もプローブも実施しない（sticky フラグの副作用も出ない）。
  if (!budget.use_fp_heuristic) return F::success(false);
  bump(diag, diag == nullptr ? nullptr : &diag->fp_env_checks);
  // 1. 非トラップは呼出側の明示保証。★ 算術プローブより前に見る。
  if (budget.trap_assurance != FpTrapAssurance::caller_guarantees_non_trapping) {
    note_error(diag, GenerationError::unsupported_fp_environment);
    return F::failure(GenerationError::unsupported_fp_environment);
  }
  // 2. 丸め方向（算術ではない）
  const int ri = static_cast<int>(FpProbe::rounding);
  bump(diag, diag == nullptr ? nullptr : &diag->probe_runs[ri]);
  if (!probe_rounding()) {
    bump(diag, diag == nullptr ? nullptr : &diag->probe_failures[ri]);
    note_error(diag, GenerationError::unsupported_fp_environment);
    return F::failure(GenerationError::unsupported_fp_environment);
  }
  // 3. 算術プローブ
  struct ProbeEntry {
    FpProbe id;
    bool (*run)();
  };
  const ProbeEntry probes[3] = {{FpProbe::ftz, &probe_no_ftz},
                                {FpProbe::daz, &probe_no_daz},
                                {FpProbe::single_rounding, &probe_no_single_rounding}};
  for (int i = 0; i < 3; ++i) {
    const int slot = static_cast<int>(probes[i].id);
    bump(diag, diag == nullptr ? nullptr : &diag->probe_runs[slot]);
    if (!probes[i].run()) {
      bump(diag, diag == nullptr ? nullptr : &diag->probe_failures[slot]);
      note_error(diag, GenerationError::unsupported_fp_environment);
      return F::failure(GenerationError::unsupported_fp_environment);
    }
  }
  return F::success(true);
}

// 最終の整数丸め: 同点は 0 から遠ざける。範囲外・非有限は偽（整数化しない）。
// ★ V = 2^26-1 < 2^53 なので (double)V は厳密。NaN は比較がすべて偽になる形で弾く。
inline bool round_away_from_zero(double x, std::int64_t* out) {
  if (!is_finite_double(x)) return false;
  const double limit = static_cast<double>(kCoordLimitV);  // V < 2^53 なので厳密
  // ★ 順序は「FP で丸める → 丸め結果を FP 側で範囲確認 → 整数化」（統合案 §13.1-6）。
  //   丸めは std::round 相当（同点を 0 から遠ざける。§14.2 が許した意味論）。
  //   ★ 整数キャストは【範囲確認の後】にしか置かない。
  const double r = std::round(x);
  if (!is_finite_double(r)) return false;
  if (!(r >= -limit && r <= limit)) return false;
  *out = static_cast<std::int64_t>(r);  // ここでは |r| <= V < 2^53
  return true;
}

}  // namespace detail_a5g

// ---- R2: 対象葉の内点候補（草案 §4・§13.1.4-6）--------------------------------
namespace detail_a5g {

// 厳密な法線の絶対値最大成分（同点は x,y,z 順）。
inline int main_axis_of(const SupportPlane& s) {
  const NormalComp* c[3] = {&s.a(), &s.b(), &s.c()};
  NormalComp mag[3];
  for (int i = 0; i < 3; ++i) mag[i] = (c[i]->sign() < 0) ? neg(*c[i]) : *c[i];
  int best = 0;
  for (int i = 1; i < 3; ++i)
    if (compare(mag[i], mag[best]) > 0) best = i;  // ★ 同点は先に見た軸（x,y,z 順）を残す
  return best;
}

// 同次点の近似座標（分母非零を先に確かめ、丸めた分子/分母を 1 回だけ割る）。
inline bool approx_coords(const HomogeneousPoint& h, double* out3) {
  if (h.x4().is_zero()) return false;
  const double w = int_to_double(h.x4());
  if (!is_finite_double(w) || w == 0.0) return false;
  const HomoCoord* x[3] = {&h.x1(), &h.x2(), &h.x3()};
  for (int i = 0; i < 3; ++i) {
    const double num = int_to_double(*x[i]);
    if (!is_finite_double(num)) return false;
    out3[i] = num / w;
    if (!is_finite_double(out3[i])) return false;
  }
  return true;
}

// fan 三角形による面積重心（評価順を固定する。草案 §13.1.4-5）。
// 主軸 k を除く 2 座標を x,y,z の昇順で (u,v) とする。
inline bool centroid_candidate(const VertexSlot* verts, int m, int main_axis, double* out3) {
  if (m < 3) return false;
  int ua = 0, va = 0;
  {
    int got = 0;
    for (int i = 0; i < 3; ++i) {
      if (i == main_axis) continue;
      if (got == 0) ua = i; else va = i;
      ++got;
    }
  }
  double p[3];
  double v0[3];
  if (!verts[0].written() || !approx_coords(verts[0].point(), v0)) return false;
  double acc_w = 0.0;
  double acc[3] = {0.0, 0.0, 0.0};
  double vj[3], vn[3];
  for (int j = 1; j + 1 < m; ++j) {
    if (!verts[j].written() || !verts[j + 1].written()) return false;
    if (!approx_coords(verts[j].point(), vj)) return false;
    if (!approx_coords(verts[j + 1].point(), vn)) return false;
    const double a = (vj[ua] - v0[ua]) * (vn[va] - v0[va]) - (vj[va] - v0[va]) * (vn[ua] - v0[ua]);
    if (!is_finite_double(a)) return false;
    acc_w = acc_w + a;
    for (int q = 0; q < 3; ++q) acc[q] = acc[q] + a * ((v0[q] + vj[q]) + vn[q]);
  }
  if (!is_finite_double(acc_w) || acc_w == 0.0) return false;
  for (int q = 0; q < 3; ++q) {
    if (!is_finite_double(acc[q])) return false;
    p[q] = acc[q] / (3.0 * acc_w);
    if (!is_finite_double(p[q])) return false;
    out3[q] = p[q];
  }
  return true;
}

// 候補点が葉の厳密内部か（支持平面上・全境界が厳密負）。
inline bool is_strict_interior(const HomogeneousPoint& h, const PlaneArrays& pl,
                               const SupportPlane& support, const PolygonBounds& bounds) {
  if (classify(h, support) != 0) return false;
  return locate_in_bounds(h, pl, bounds) < 0;
}

// 内点探索の状態。★ 予算の範囲で【次の内点へ進める】ようにする（統合案 §6・§8）。
struct InteriorSearch {
  int stage;    // 0: 整数丸め重心、1: 有理丸め重心（薄片フォールバック）、2: 拡大・オフセットの代替
  int rat_idx;  // stage 1 で試す有理分母の添字 (0..1)
  int vertex;   // stage 2 で見ている境界の位置
  int attempt;  // その境界で何回目か
  double c3[3]; // stage 0 で算出した有効重心（stage 1 用）
};
inline void interior_search_init(InteriorSearch* st) {
  st->stage = 0;
  st->rat_idx = 0;
  st->vertex = 0;
  st->attempt = 0;
  st->c3[0] = 0.0;
  st->c3[1] = 0.0;
  st->c3[2] = 0.0;
}

// R2 本体。成功したら out に点と定義三平面（全 S）を書く。
// ★ 状態 st を持ち回すと、同じ予算・乱数列の続きから【次の内点】を返す。
// 手順: 1. 安価な浮動小数点の重心 → 軸線 2 枚 ＋ 支持 S の交点
//       2. 隣接境界 2 枚を S へ昇格し、拡大・正オフセットして交点を作る
inline Fallible<bool, GenerationError> interior_point(const LocalContext& ctx,
                                                      int support_index,
                                                      const PolygonBounds& bounds,
                                                      const CandidateBudget& budget,
                                                      Workspace* ws, Rng* rng,
                                                      GenerationDiagnostics* diag,
                                                      DefinedPoint* out, int* budget_left,
                                                      InteriorSearch* st) {
  using F = Fallible<bool, GenerationError>;
  const SupportPlane& support = ws->store.planes[support_index];
  if (ws->vertex_capacity < bounds.count) {
    note_error(diag, GenerationError::insufficient_capacity);
    return F::failure(GenerationError::insufficient_capacity);
  }
  Fallible<int, VertexEnumError> vr =
      enumerate_vertices(support, bounds, ws->vertices, ws->vertex_capacity);
  if (!vr.ok()) {
    note_error(diag, GenerationError::invalid_input);
    return F::failure(GenerationError::invalid_input);
  }
  const int m = vr.value();
  const int axis = main_axis_of(support);
  if (diag != nullptr) { diag->has_main_axis = true; diag->main_axis = axis; }

  // ---- 段 0: 安価な候補（無効化されていれば飛ばす）--------------------------
  if (st->stage == 0) {
    st->stage = 2;
    Fallible<bool, GenerationError> fp = fp_environment_ok(budget, diag);
    if (!fp.ok()) return F::failure(error_of_gen(fp));
    if (fp.value() && *budget_left > 0) {
      // ★ FP の試行は成否によらず 1 件消費する（零面積・非有限の棄却も含む。統合案 §13.1-5）。
      *budget_left -= 1;
      bump(diag, diag == nullptr ? nullptr : &diag->heuristic_candidates);
      double c3[3];
      std::int64_t r3[3];
      bool ok = centroid_candidate(ws->vertices, m, axis, c3);
      if (ok)
        for (int i = 0; i < 3 && ok; ++i) ok = round_away_from_zero(c3[i], &r3[i]);
      if (!ok) {
        note_reject(diag, RejectReason::not_representable);
      } else {
        if (diag != nullptr) {
          diag->has_rounded_candidate = true;
          for (int i = 0; i < 3; ++i) diag->rounded[i] = r3[i];
        }
        const int mark = store_mark(*ws);
        int def[3] = {support_index, -1, -1};
        int slot = 1;
        bool built = true;
        for (int i = 0; i < 3 && built; ++i) {
          if (i == axis) continue;
          const int at = push_axis_plane(ws, i, r3[i], 1);
          if (at < 0) built = false; else def[slot++] = at;
        }
        if (!built) {
          if (store_full(*ws)) {  // ★ 枠切れを「表現できない候補」に化けさせない
            note_error(diag, GenerationError::insufficient_capacity);
            return F::failure(GenerationError::insufficient_capacity);
          }
          note_reject(diag, RejectReason::not_representable);
        } else if (!make_point(ws, def[0], def[1], def[2], &out->slot)) {
          note_reject(diag, RejectReason::non_unique);
          if (budget.basis_path_candidates > 0) {
            for (int i = 0; i < 3; ++i) st->c3[i] = c3[i];
            st->stage = 1;
          }
        } else if (!is_strict_interior(out->slot.point(), ctx.pl, support, bounds)) {
          note_reject(diag, RejectReason::interior_outside);
          if (budget.basis_path_candidates > 0) {
            for (int i = 0; i < 3; ++i) st->c3[i] = c3[i];
            st->stage = 1;
          }
        } else {
          for (int i = 0; i < 3; ++i) out->def[i] = def[i];
          bump(diag, diag == nullptr ? nullptr : &diag->interior_accepted);
          return F::success(true);
        }
        store_rewind(ws, mark);
      }
    }
  }

  // ---- 段 0b: 有理丸め重心（段 2 有効時のみ。薄片で整数丸めが葉外に落ちた場合の代替候補）--
  while (st->stage == 1 && *budget_left > 0) {
    static const std::int64_t kRatDens[2] = {256, 65536};
    if (st->rat_idx >= 2) {
      st->stage = 2;
      break;
    }
    const std::int64_t den = kRatDens[st->rat_idx++];
    if (st->rat_idx >= 2) st->stage = 2;
    *budget_left -= 1;
    bump(diag, diag == nullptr ? nullptr : &diag->alternative_tries);
    const double d_den = static_cast<double>(den);
    const double lim = static_cast<double>(kCoordLimitV) * d_den;
    std::int64_t num[3] = {0, 0, 0};
    bool ok = true;
    for (int i = 0; i < 3 && ok; ++i) {
      if (i == axis) continue;
      const double sd = st->c3[i] * d_den;
      if (!is_finite_double(sd)) {
        ok = false;
      } else {
        const double sr = std::round(sd);
        if (!is_finite_double(sr) || !(sr >= -lim && sr <= lim)) ok = false;
        else num[i] = static_cast<std::int64_t>(sr);
      }
    }
    if (!ok) {
      note_reject(diag, RejectReason::not_representable);
      continue;
    }
    const int mark = store_mark(*ws);
    int def[3] = {support_index, -1, -1};
    int slot = 1;
    bool built = true;
    for (int i = 0; i < 3 && built; ++i) {
      if (i == axis) continue;
      const int at = push_rational_axis_plane(ws, i, num[i], den);
      if (at < 0) built = false; else def[slot++] = at;
    }
    if (!built) {
      if (store_full(*ws)) {
        note_error(diag, GenerationError::insufficient_capacity);
        return F::failure(GenerationError::insufficient_capacity);
      }
      note_reject(diag, RejectReason::not_representable);
      store_rewind(ws, mark);
      continue;
    }
    if (!make_point(ws, def[0], def[1], def[2], &out->slot)) {
      note_reject(diag, RejectReason::non_unique);
      store_rewind(ws, mark);
      continue;
    }
    if (!is_strict_interior(out->slot.point(), ctx.pl, support, bounds)) {
      note_reject(diag, RejectReason::interior_outside);
      store_rewind(ws, mark);
      continue;
    }
    for (int i = 0; i < 3; ++i) out->def[i] = def[i];
    bump(diag, diag == nullptr ? nullptr : &diag->interior_accepted);
    return F::success(true);
  }

  // ---- 段 1: 隣接境界 2 枚を昇格 → 拡大・正オフセット → 交点 ----------------
  while (st->vertex < bounds.count && *budget_left > 0) {
    if (st->attempt >= budget.attempts_per_vertex) {
      st->attempt = 0;
      st->vertex += 1;
      continue;
    }
    const int i0 = st->vertex;
    const int i1 = (st->vertex + 1 == bounds.count) ? 0 : st->vertex + 1;
    const int attempt = st->attempt;
    st->attempt += 1;
    // 各境界で最初は (1,1)、その後は seed から作る
    const std::int64_t off0 = (attempt == 0) ? 1 : rng_offset(rng, budget.offset_limit);
    const std::int64_t off1 = (attempt == 0) ? 1 : rng_offset(rng, budget.offset_limit);
    bump(diag, diag == nullptr ? nullptr : &diag->alternative_tries);
    *budget_left -= 1;
    const int mark = store_mark(*ws);
    int base[2] = {-1, -1};
    bool built = true;
    const int idx[2] = {i0, i1};
    for (int t = 0; t < 2 && built; ++t) {
      const int bi = bounds.index[idx[t]];
      if (bounds.kind[idx[t]] == BoundKind::edge)
        base[t] = push_promoted_edge(ws, ctx.pl.edges[bi]);
      else
        base[t] = store_push(ws, ctx.pl.supports[bi]);
      if (base[t] < 0) built = false;
    }
    int scaled[2] = {-1, -1};
    const std::int64_t offs[2] = {off0, off1};
    int k_used[2] = {-1, -1};
    for (int t = 0; t < 2 && built; ++t) {
      scaled[t] = push_scaled_offset_max_k(ws, ws->store.planes[base[t]], offs[t], &k_used[t]);
      if (scaled[t] < 0) built = false;
    }
    if (built && diag != nullptr) {
      diag->has_last_scale = true;
      diag->last_k = k_used[0];        // ★ 1 枚目の k（2 枚目で上書きしない）
      diag->last_offset_i = offs[0];
    }
    if (!built) {
      if (store_full(*ws)) {  // ★ 同上
        note_error(diag, GenerationError::insufficient_capacity);
        return F::failure(GenerationError::insufficient_capacity);
      }
      note_reject(diag, RejectReason::not_representable);
    } else if (!make_point(ws, support_index, scaled[0], scaled[1], &out->slot)) {
      note_reject(diag, RejectReason::non_unique);
    } else if (!is_strict_interior(out->slot.point(), ctx.pl, support, bounds)) {
      note_reject(diag, RejectReason::interior_outside);
    } else {
      out->def[0] = support_index;
      out->def[1] = scaled[0];
      out->def[2] = scaled[1];
      bump(diag, diag == nullptr ? nullptr : &diag->interior_accepted);
      return F::success(true);
    }
    store_rewind(ws, mark);
  }
  if (*budget_left <= 0) note_reject(diag, RejectReason::budget_exhausted);
  else note_reject(diag, RejectReason::interior_outside);  // 候補が尽きた（予算ではない）
  return F::success(false);
}

}  // namespace detail_a5g

// ---- R3: 定義三平面の置換による向き付き経路（草案 §5）--------------------------
namespace detail_a5g {

inline CutPlaneRef support_ref(int index) {
  CutPlaneRef r;
  r.kind = BoundKind::support;
  r.index = index;
  r.index_neg = -1;  // ★ A5 核は index_neg を使わない（誤用が見えるように -1 を置く）
  return r;
}

// 制限の向きを決める。pin 側で残差 0、other 側で厳密負になるように、必要なら反転を置く。
// 戻り値は store 索引。決められなければ -1。
inline int orient_limit(Workspace* ws, int plane_index, const HomogeneousPoint& pin,
                        const HomogeneousPoint& other) {
  const PlaneStore& st = ws->store;
  if (classify(pin, st.planes[plane_index]) != 0) return -1;
  const int so = classify(other, st.planes[plane_index]);
  if (so == 0) return -1;  // 両端で零 → 正長の区間を区切れない
  if (so < 0) return plane_index;
  const int at = store_push_negated(ws, plane_index);
  if (at < 0) return -1;
  return at;
}

// 置換列 (r0,r1,r2) → (s0,r1,r2) → (s0,s1,r2) → (s0,s1,s2) の 3 区間を作る。
// ★ 宣言する線・制限と、端点を作った三平面を一致させる（核が見るのは宣言側）。
inline bool build_path(Workspace* ws, const DefinedPoint& ref, const DefinedPoint& tgt,
                       const int* order_r, const int* order_s, GenerationDiagnostics* diag,
                       int* out_count) {
  if (ws->seg_capacity < 3 || ws->point_capacity < 2) return false;
  const int r[3] = {ref.def[order_r[0]], ref.def[order_r[1]], ref.def[order_r[2]]};
  const int s[3] = {tgt.def[order_s[0]], tgt.def[order_s[1]], tgt.def[order_s[2]]};

  // 中間点 P1 = (s0, r1, r2)、P2 = (s0, s1, r2)
  if (!make_point(ws, s[0], r[1], r[2], &ws->points[0])) {
    note_reject(diag, RejectReason::non_unique);
    return false;
  }
  if (!make_point(ws, s[0], s[1], r[2], &ws->points[1])) {
    note_reject(diag, RejectReason::non_unique);
    return false;
  }
  const HomogeneousPoint* pt[4] = {&ref.slot.point(), &ws->points[0].point(),
                                   &ws->points[1].point(), &tgt.slot.point()};
  const int line_a[3] = {r[1], s[0], s[0]};
  const int line_b[3] = {r[2], r[2], s[1]};
  const int out_plane[3] = {r[0], r[1], r[2]};
  const int in_plane[3] = {s[0], s[1], s[2]};

  for (int k = 0; k < 3; ++k) {
    if (point_equal(*pt[k], *pt[k + 1])) {  // 零長は区切れない
      note_reject(diag, RejectReason::degenerate_segment);
      return false;
    }
    const int la = orient_limit(ws, out_plane[k], *pt[k], *pt[k + 1]);
    const int lb = orient_limit(ws, in_plane[k], *pt[k + 1], *pt[k]);
    if (la < 0 || lb < 0) {
      note_reject(diag, RejectReason::degenerate_segment);
      return false;
    }
    PathSegment& sg = ws->segs[k];
    sg.line_a = support_ref(line_a[k]);
    sg.line_b = support_ref(line_b[k]);
    sg.limit_a = support_ref(la);
    sg.limit_b = support_ref(lb);
    sg.start.assign(*pt[k]);
    sg.end.assign(*pt[k + 1]);
  }
  *out_count = 3;
  return true;
}

// ---- R4: 局所 AABB への切り詰め（草案 §6）-------------------------------------
//
// ★ 箱面は既に store にある実体を参照する（面ごとに新しい係数を作らない）。
// ★ 切り詰めたあと「参照点から対象点まで連結した正長区間列」でなければ棄却する。
//   箱外の迂回で横断した面の寄与が局所 soup に含まれる保証が無いため、
//   飛び離れた切断片へ同じ WNV を引き継がない。
inline bool clip_path_to_box(const LocalContext& ctx, Workspace* ws, int seg_count,
                             const HomogeneousPoint& origin_start,
                             const HomogeneousPoint& origin_end, GenerationDiagnostics* diag) {
  if (ws->point_capacity < 4) return false;
  for (int i = 0; i < seg_count; ++i) {
    PathSegment& sg = ws->segs[i];
    for (int f = 0; f < 6; ++f) {
      const int fi = ctx.box.face[f];
      const SupportPlane& face = ws->store.planes[fi];
      const int sa = classify(sg.start.point(), face);
      const int sb = classify(sg.end.point(), face);
      if (sa <= 0 && sb <= 0) continue;
      if (sa > 0 && sb > 0) {  // 区間まるごと箱の外
        note_reject(diag, RejectReason::box_disconnect);
        return false;
      }
      if (!make_point(ws, sg.line_a.index, sg.line_b.index, fi, &ws->points[2])) {
        note_reject(diag, RejectReason::non_unique);
        return false;
      }
      const HomogeneousPoint cut = ws->points[2].point();
      if (sa > 0) {
        sg.start.assign(cut);
        sg.limit_a = support_ref(fi);
      } else {
        sg.end.assign(cut);
        sg.limit_b = support_ref(fi);
      }
    }
    if (point_equal(sg.start.point(), sg.end.point())) {  // 点だけになった
      note_reject(diag, RejectReason::box_disconnect);
      return false;
    }
  }
  // 連結と端点の保存（厳密一致でのみ認める）
  if (!point_equal(ws->segs[0].start.point(), origin_start) ||
      !point_equal(ws->segs[seg_count - 1].end.point(), origin_end)) {
    note_reject(diag, RejectReason::box_disconnect);
    return false;
  }
  for (int i = 0; i + 1 < seg_count; ++i) {
    if (!point_equal(ws->segs[i].end.point(), ws->segs[i + 1].start.point())) {
      note_reject(diag, RejectReason::box_disconnect);
      return false;
    }
  }
  return true;
}

// 置換列の構築＋局所箱内判定を一括実行する高速経路。
// ★ 隣接 2 区間の線は非平行で交点が P1/P2 に一意確定するため、P1/P2（または端点）が箱外なら
//   clip_path_to_box は必ず box_disconnect で棄却される。逆に全 4 点が箱内なら凸性により
//   クリップは一切発生しない。一時枠残量が 6 未満の極端境界時は従来の 2 段呼びへ倒す。
inline bool build_path_in_box(const LocalContext& ctx, Workspace* ws, const DefinedPoint& ref,
                              const DefinedPoint& tgt, const int* order_r, const int* order_s,
                              GenerationDiagnostics* diag, int* out_count) {
  if (ws->store.capacity - ws->store.used < 6) {
    return build_path(ws, ref, tgt, order_r, order_s, diag, out_count) &&
           clip_path_to_box(ctx, ws, *out_count, ctx.reference.slot.point(), tgt.slot.point(),
                            diag);
  }
  if (ws->seg_capacity < 3 || ws->point_capacity < 4) return false;
  const int r[3] = {ref.def[order_r[0]], ref.def[order_r[1]], ref.def[order_r[2]]};
  const int s[3] = {tgt.def[order_s[0]], tgt.def[order_s[1]], tgt.def[order_s[2]]};

  if (!make_point(ws, s[0], r[1], r[2], &ws->points[0])) {
    note_reject(diag, RejectReason::non_unique);
    return false;
  }
  if (!make_point(ws, s[0], s[1], r[2], &ws->points[1])) {
    note_reject(diag, RejectReason::non_unique);
    return false;
  }
  const HomogeneousPoint* pt[4] = {&ref.slot.point(), &ws->points[0].point(),
                                   &ws->points[1].point(), &tgt.slot.point()};
  for (int k = 0; k < 3; ++k) {
    if (point_equal(*pt[k], *pt[k + 1])) {
      note_reject(diag, RejectReason::degenerate_segment);
      return false;
    }
  }
  // 全 4 点が箱内にあるか検査（P1/P2 を先に見て箱外なら orient_limit とクリップを全省略）
  if (locate_in_box(*pt[1], ws->store, ctx.box) > 0 ||
      locate_in_box(*pt[2], ws->store, ctx.box) > 0 ||
      locate_in_box(*pt[0], ws->store, ctx.box) > 0 ||
      locate_in_box(*pt[3], ws->store, ctx.box) > 0) {
    note_reject(diag, RejectReason::box_disconnect);
    return false;
  }
  const int line_a[3] = {r[1], s[0], s[0]};
  const int line_b[3] = {r[2], r[2], s[1]};
  const int out_plane[3] = {r[0], r[1], r[2]};
  const int in_plane[3] = {s[0], s[1], s[2]};
  for (int k = 0; k < 3; ++k) {
    const int la = orient_limit(ws, out_plane[k], *pt[k], *pt[k + 1]);
    const int lb = orient_limit(ws, in_plane[k], *pt[k + 1], *pt[k]);
    if (la < 0 || lb < 0) {
      note_reject(diag, RejectReason::degenerate_segment);
      return false;
    }
    PathSegment& sg = ws->segs[k];
    sg.line_a = support_ref(line_a[k]);
    sg.line_b = support_ref(line_b[k]);
    sg.limit_a = support_ref(la);
    sg.limit_b = support_ref(lb);
    sg.start.assign(*pt[k]);
    sg.end.assign(*pt[k + 1]);
  }
  *out_count = 3;
  return true;
}

// 3 要素の順列（辞書順）
inline void permutation_of(int idx, int* out3) {
  static const int table[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2},
                                  {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
  for (int i = 0; i < 3; ++i) out3[i] = table[idx][i];
}

}  // namespace detail_a5g

namespace detail_a5g {

// 座標 axis が等しいか（同一分母高速路 + 誤差上界付き FP 不等フィルタ + 厳密交差積）。
inline bool coord_equal(const HomogeneousPoint& a, const HomogeneousPoint& b, int axis) {
  const HomoCoord* pa[3] = {&a.x1(), &a.x2(), &a.x3()};
  const HomoCoord* pb[3] = {&b.x1(), &b.x2(), &b.x3()};
  if (limbs_identical(a.x4(), b.x4())) return limbs_identical(*pa[axis], *pb[axis]);
  const double lhs = detail_fp_filter::to_double_no_cancel(*pa[axis]) *
                     detail_fp_filter::to_double_no_cancel(b.x4());
  const double rhs = detail_fp_filter::to_double_no_cancel(*pb[axis]) *
                     detail_fp_filter::to_double_no_cancel(a.x4());
  const double diff = lhs - rhs;
  const double err = (detail_fp_filter::dabs(lhs) + detail_fp_filter::dabs(rhs)) * 1e-12;
  if (diff > err || diff < -err) return false;
  const BoundedInt<364> l = mul(*pa[axis], b.x4());
  const BoundedInt<364> r = mul(*pb[axis], a.x4());
  return compare(l, r) == 0;
}

// 軸平行平面の軸番号（0=x, 1=y, 2=z）。軸平行でなければ -1。
inline int plane_axis(const SupportPlane& p) {
  const bool nz0 = !p.a().is_zero();
  const bool nz1 = !p.b().is_zero();
  const bool nz2 = !p.c().is_zero();
  if (nz0 && !nz1 && !nz2) return 0;
  if (!nz0 && nz1 && !nz2) return 1;
  if (!nz0 && !nz1 && nz2) return 2;
  return -1;
}

inline const NormalComp& axis_normal_comp(const SupportPlane& p, int axis) {
  return (axis == 0) ? p.a() : ((axis == 1) ? p.b() : p.c());
}

inline bool axis_abs_normal_equal(const SupportPlane& ri, int ai, const SupportPlane& rj, int aj) {
  const NormalComp& ni = axis_normal_comp(ri, ai);
  const NormalComp& nj = axis_normal_comp(rj, aj);
  const NormalComp abs_i = ni.is_negative_raw() ? neg(ni) : ni;
  const NormalComp abs_j = nj.is_negative_raw() ? neg(nj) : nj;
  return compare(abs_i, abs_j) == 0;
}

inline std::int64_t gcd_i64(std::int64_t a, std::int64_t b) {
  std::uint64_t ua = (a < 0) ? (static_cast<std::uint64_t>(0) - static_cast<std::uint64_t>(a))
                             : static_cast<std::uint64_t>(a);
  std::uint64_t ub = (b < 0) ? (static_cast<std::uint64_t>(0) - static_cast<std::uint64_t>(b))
                             : static_cast<std::uint64_t>(b);
  while (ub != 0) {
    const std::uint64_t t = ua % ub;
    ua = ub;
    ub = t;
  }
  return static_cast<std::int64_t>(ua);
}

// ---- 安価な軸経路（草案 §5「安価な軸経路が作れる場合は先に試す」・§6）-----------
//
// 指定した軸順（axis_order[0..order_len-1]）で両端の座標を組み替える。
// 各区間の線は動かさない 2 軸平面、制限は動かす軸の始値・終値の軸平面。
// ★ 端点の軸平面が表現できなければ作れない（無約分の w が N を超える場合）。
// ★ out_not_representable が非 null なら、軸平面の表現不能で落ちたとき true を返す。
inline bool build_axis_path_order(Workspace* ws, const DefinedPoint& ref, const DefinedPoint& tgt,
                                  const int* axis_order, int order_len,
                                  GenerationDiagnostics* diag, int* out_count,
                                  bool* out_not_representable = nullptr) {
  if (out_not_representable != nullptr) *out_not_representable = false;
  if (ws->seg_capacity < 3 || ws->point_capacity < 8) {
    // ★ 係数の表現ではなく作業域の不足。公開入口の capacity_ok が先に弾く（ここは防御）。
    note_error(diag, GenerationError::insufficient_capacity);
    return false;
  }
  const HomogeneousPoint p = ref.slot.point();
  const HomogeneousPoint q = tgt.slot.point();
  int pa[3], qa[3];
  for (int a = 0; a < 3; ++a) {
    pa[a] = push_axis_plane_through(ws, p, a);
    if (pa[a] < 0) {
      if (out_not_representable != nullptr && !store_full(*ws)) *out_not_representable = true;
      note_reject(diag, RejectReason::not_representable);
      return false;
    }
    // ★ 動かさない軸の終点側は要らない（作れないだけで軸経路を諦めない）
    qa[a] = -1;
    if (!coord_equal(p, q, a)) {
      qa[a] = push_axis_plane_through(ws, q, a);
      if (qa[a] < 0) {
        if (out_not_representable != nullptr && !store_full(*ws)) *out_not_representable = true;
        note_reject(diag, RejectReason::not_representable);
        return false;
      }
    }
  }
  int cur[3] = {pa[0], pa[1], pa[2]};
  int count = 0;
  HomogeneousPoint here = p;
  for (int idx = 0; idx < order_len; ++idx) {
    const int a = axis_order[idx];
    if (a < 0 || a > 2) return false;
    if (coord_equal(here, q, a)) continue;  // その軸は動かさない
    int nxt[3] = {cur[0], cur[1], cur[2]};
    nxt[a] = qa[a];
    if (count >= ws->seg_capacity) {
      note_reject(diag, RejectReason::degenerate_segment);
      return false;
    }
    if (!make_point(ws, nxt[0], nxt[1], nxt[2], &ws->points[4 + count])) {
      note_reject(diag, RejectReason::non_unique);
      return false;
    }
    const HomogeneousPoint next = ws->points[4 + count].point();
    if (point_equal(here, next)) {
      note_reject(diag, RejectReason::degenerate_segment);
      return false;
    }
    const int la = orient_limit(ws, pa[a], here, next);   // 始点で零、終点で負
    const int lb = orient_limit(ws, qa[a], next, here);   // 終点で零、始点で負
    if (la < 0 || lb < 0) {
      note_reject(diag, RejectReason::degenerate_segment);
      return false;
    }
    int line[2];
    int at = 0;
    for (int b = 0; b < 3; ++b)
      if (b != a) line[at++] = cur[b];
    PathSegment& sg = ws->segs[count];
    sg.line_a = support_ref(line[0]);
    sg.line_b = support_ref(line[1]);
    sg.limit_a = support_ref(la);
    sg.limit_b = support_ref(lb);
    sg.start.assign(here);
    sg.end.assign(next);
    here = next;
    cur[a] = qa[a];
    ++count;
  }
  if (count == 0) {  // 2 点が同じ
    note_reject(diag, RejectReason::degenerate_segment);
    return false;
  }
  if (!point_equal(here, q)) {  // 最後が対象点に一致しない（防御）
    note_reject(diag, RejectReason::degenerate_segment);
    return false;
  }
  *out_count = count;
  return true;
}

inline bool build_axis_path(Workspace* ws, const DefinedPoint& ref, const DefinedPoint& tgt,
                            GenerationDiagnostics* diag, int* out_count) {
  const int order[3] = {0, 1, 2};
  return build_axis_path_order(ws, ref, tgt, order, 3, diag, out_count);
}

}  // namespace detail_a5g

// ---- 共通の検査と核の呼出し ---------------------------------------------------
namespace detail_a5g {

inline bool budget_sane(const CandidateBudget& b) {
  if (b.interior_candidates < 1 || b.reference_candidates < 1 || b.path_candidates < 1) return false;
  if (b.attempts_per_vertex < 1) return false;
  if (b.offset_limit < 1 || b.offset_limit > 2147483647) return false;
  if (b.basis_interior_candidates < 0 || b.basis_path_candidates < 0) return false;
  return true;
}

inline bool context_sane(const LocalContext& ctx, const Workspace& ws) {
  if (ctx.dim < 1 || ctx.dim != ctx.soup.dim) return false;  // 核は soup.dim を n として使う
  if (ctx.soup.count < 0 || (ctx.soup.count > 0 && ctx.soup.faces == nullptr)) return false;
  if (ctx.w_ref == nullptr) return false;
  if (ws.store.planes == nullptr || ws.store.planes != ctx.pl.supports) return false;
  if (ws.store.prefix_count < 0 || ws.store.used < ws.store.prefix_count) return false;
  if (ws.store.used > ws.store.capacity) return false;
  for (int i = 0; i < 3; ++i) {
    if (ctx.box.lo[i] >= ctx.box.hi[i]) return false;  // 零厚の箱は入力不整合
    // ★ 座標の範囲も見る。見ないと -sign*value の符号付き溢れ（未定義動作）や
    //   hi-lo の溢れ・零除算へ進む。
    if (ctx.box.lo[i] < -kCoordLimitV || ctx.box.lo[i] > kCoordLimitV) return false;
    if (ctx.box.hi[i] < -kCoordLimitV || ctx.box.hi[i] > kCoordLimitV) return false;
  }
  for (int i = 0; i < 6; ++i)
    if (ctx.box.face[i] < 0 || ctx.box.face[i] >= ws.store.used) return false;
  if (!ctx.reference.slot.written()) return false;
  // ★ 参照点の定義三平面の索引も見る（箱の面だけ見て、こちらを見ないのは非対称）
  for (int i = 0; i < 3; ++i)
    if (ctx.reference.def[i] < 0 || ctx.reference.def[i] >= ws.store.used) return false;
  return true;
}

// 補助平面の同時予約の上界（草案 §13.2: 104 枚 ＋ 段 2 の参照点代替定義平面 1 枚を 128 枚に収める）。
constexpr int kAuxPlaneReserve = 128;
// ★ 1 回の呼出しが同時に使う一時枠の上界（導出）。
//   段 1 — 内点: 昇格 2 ＋ 拡大 2 = 4／軸経路: 軸平面 6 ＋ 制限の反転 6 = 12／置換: 制限の反転 6。
//   段 2a/2b — 内点: 4 ＋ 代替定義平面 1 ＋ 制限の反転 6 以下 = 11（軸経路は回さない）。
//   段 2c（箱内部中継点）— 中継定義 3 ＋ (参照伝播の軸経路 12 ＝ 計 15、または内点 4 ＋ 軸経路 12 ＝ 計 19)。
//   ★ 軸経路と置換は同じ反復の中で巻き戻すので同時には生きない。よって同時上界は 19 <= 32。
//   余裕をみて 32 とする。**残容量がこれを下回るなら、計算の前に容量不足とする。**
constexpr int kCallScratchReserve = 32;

// 容量は要素数で見る。★ 掛け算の前に割り算で上限を見る（積を作ってから検査しない）。
inline bool capacity_ok(const Workspace& ws, int n, int bounds_count) {
  // ★ 補助枠は【総枠】で見る（prefix の後ろに 128 枚。統合案 §13.2 の S0+128）。
  //   箱面・参照の定義も補助領域に載るので、「入口時点の追加の空き」で見てはいけない。
  if (ws.store.capacity - ws.store.prefix_count < kAuxPlaneReserve) return false;
  // ★ そのうえで【この呼出しに要る一時枠】が残っていることを見る。
  //   残り 1 枚でも入口を通すと、途中の push 失敗が「表現できない候補」に化ける。
  if (ws.store.capacity - ws.store.used < kCallScratchReserve) return false;
  if (n < 1) return false;
  if (n > 2147483647 / 3) return false;  // 3n を作る前に見る
  if (ws.w == nullptr || ws.w_capacity < 3 * n) return false;
  if (ws.segs == nullptr || ws.seg_capacity < 3) return false;
  if (ws.points == nullptr || ws.point_capacity < 16) return false;
  if (bounds_count > 0 && (ws.vertices == nullptr || ws.vertex_capacity < bounds_count)) return false;
  return true;
}

inline Fallible<TraceStatus, TraceError> run_trace(const LocalContext& ctx, Workspace* ws,
                                                   int seg_count, const SurfaceTarget* target,
                                                   GenerationDiagnostics* diag) {
  TraceOut out;
  out.w = ws->w;
  out.wf = ws->w + ctx.dim;
  out.wb = ws->w + 2 * ctx.dim;
  out.capacity = ctx.dim;
  bump(diag, diag == nullptr ? nullptr : &diag->trace_calls);
  return trace_path(ctx.soup, ctx.pl, ctx.w_ref, ws->segs, seg_count, target, out, ctx.face_aabbs);
}

// 核の失敗を生成層の失敗へ写す。★ 正しく作った入力を拒まれたら生成側の不整合とする。
//   degenerate_line / unsupported_plane_triple / no_unique_intersection は
//   生成側が作らないはずの形なので internal_inconsistency へ寄せる。
inline GenerationError map_trace_error(const Fallible<TraceStatus, TraceError>& r) {
  if (r.has_error(TraceError::winding_overflow)) return GenerationError::winding_overflow;
  if (r.has_error(TraceError::insufficient_capacity))
    return GenerationError::insufficient_capacity;
  if (r.has_error(TraceError::invalid_input)) return GenerationError::invalid_input;
  return GenerationError::internal_inconsistency;
}

}  // namespace detail_a5g

// ---- R6: 経路候補の評価（生成でも注入でも【同じ道】を通る）---------------------
namespace detail_a5g {

// 予算の残りを返す（★ 異常終了でも観測できるように、失敗の直前にも呼ぶ）。
inline void report_budget(BudgetState* out, int interior_left, int path_left) {
  if (out == nullptr) return;
  out->interior_left = interior_left;
  out->path_left = path_left;
}

// 経路候補を 1 本消費する（計数と予算を同じ場所で動かす。注入でも生成でも同じ道）。
inline void consume_path_candidate(GenerationDiagnostics* diag, int* path_left) {
  bump(diag, diag == nullptr ? nullptr : &diag->path_candidates);
  *path_left -= 1;
}

// 1 本の経路候補を本番の規則で評価する。
//  戻り値: true = 公開した / false = 不適格などで次の候補へ
inline Fallible<bool, GenerationError> evaluate_path(const LocalContext& ctx, Workspace* ws,
                                                     int seg_count, const SurfaceTarget* target,
                                                     std::int64_t* out_a, std::int64_t* out_b,
                                                     GenerationDiagnostics* diag,
                                                     bool count_publish = true) {
  using F = Fallible<bool, GenerationError>;
  Fallible<TraceStatus, TraceError> tr = run_trace(ctx, ws, seg_count, target, diag);
  if (!tr.ok()) {
    const GenerationError ge = map_trace_error(tr);
    note_error(diag, ge);
    return F::failure(ge);
  }
  if (tr.value() == TraceStatus::ineligible) {
    note_reject(diag, RejectReason::trace_ineligible);
    return F::success(false);
  }
  if (target != nullptr) {
    for (int k = 0; k < ctx.dim; ++k) {
      out_a[k] = ws->w[ctx.dim + k];      // wf
      out_b[k] = ws->w[2 * ctx.dim + k];  // wb
    }
  } else {
    for (int k = 0; k < ctx.dim; ++k) out_a[k] = ws->w[k];
  }
  if (count_publish) bump(diag, diag == nullptr ? nullptr : &diag->published);
  return F::success(true);
}

// 段 2c 用前方宣言（定義は下の R5 節）
inline Fallible<bool, GenerationError> try_reference_candidate(
    const LocalContext& ctx, const Box& child, const CandidateBudget& budget, Workspace* ws,
    const int* def3, GenerationDiagnostics* diag, ReferenceResult* out, int* path_budget,
    bool count_publish = true);

// 箱の軸方向分点 ((4-k)*lo + k*hi)/4 (k in {1,2,3}) を通る厳密軸平面を積む。
// ★ 分母は gcd 縮約後に {1,2,4}、分子絶対値は <= 4V < 2^28 なので常に表現可能。
inline int push_box_fraction_plane(Workspace* ws, int axis, std::int64_t lo, std::int64_t hi,
                                   int k) {
  if (axis < 0 || axis > 2 || k < 1 || k > 3) return -1;
  const std::int64_t num = (4 - k) * lo + k * hi;
  const std::int64_t g = gcd_i64(num, 4);
  if (g <= 0) return -1;
  const std::int64_t rnum = num / g;
  const std::int64_t rden = 4 / g;
  BoundedInt<4> n[3];
  if (!BoundedInt<4>::try_from_i64(rden, n[axis])) return -1;
  BoundedInt<29> d;
  if (!BoundedInt<29>::try_from_i64(-rnum, d)) return -1;
  Fallible<SupportPlane, PlaneEntryError> mp = Entry::make_plane(n[0], n[1], n[2], d);
  if (!mp.ok()) return -1;
  return store_push(ws, mp.value());
}

}  // namespace detail_a5g

// ---- R6: A4 有効葉の分類（前後 WNV の出力）------------------------------------
//
// leaf_valid は A4 の葉の印（出力重複排除の印であって、寄与を除く印ではない）。
// ★ 到達計数は【本番の valid 判定の直前】で増やす。呼出しを省いて 0 を得る形にしない。
// ★ 予算の残りは out_budget に返す（診断が null でも観測できる）。
//   段 2（同一点定義 3 平面）を有効にした場合でも、out_budget は段 1 の残量を返し、
//   diag の計数欄は段 1 + 段 2 の合算になる（V6_REVIEW §3.3）。
// out_interior（任意）: 採用した内点を呼出側所有の器へ写す。★ 診断ではなく製品の出口である
//   （診断を切っても同じ値が得られる。公開したときだけ書く）。
inline Fallible<Completion, GenerationError> classify_leaf(
    const LocalContext& ctx, const CandidateBudget& budget, int leaf_support_index,
    const PolygonBounds& leaf_bounds, bool leaf_valid, Workspace* ws, LeafOutcome* outcome,
    std::int64_t* out_wf, std::int64_t* out_wb, BudgetState* out_budget,
    VertexSlot* out_interior, GenerationDiagnostics* diag) {
  namespace d = detail_a5g;
  using F = Fallible<Completion, GenerationError>;
  diag_reset(diag);
  if (outcome != nullptr) outcome->published = false;
  if (out_budget != nullptr) {
    out_budget->interior_left = budget.interior_candidates;
    out_budget->path_left = budget.path_candidates;
    out_budget->reference_left = budget.reference_candidates;
  }
  if (ws == nullptr || outcome == nullptr || out_wf == nullptr || out_wb == nullptr ||
      !d::budget_sane(budget) || !d::context_sane(ctx, *ws)) {
    d::note_error(diag, GenerationError::invalid_input);
    return F::failure(GenerationError::invalid_input);
  }
  if (!d::capacity_ok(*ws, ctx.dim, leaf_bounds.count)) {
    d::note_error(diag, GenerationError::insufficient_capacity);
    return F::failure(GenerationError::insufficient_capacity);
  }
  if (leaf_support_index < 0 || leaf_support_index >= ws->store.used) {
    d::note_error(diag, GenerationError::invalid_input);
    return F::failure(GenerationError::invalid_input);
  }
  // ★ 本番の valid 判定（到達を数えてから分岐する）
  d::bump(diag, diag == nullptr ? nullptr : &diag->valid_checks);
  if (!leaf_valid) {
    d::bump(diag, diag == nullptr ? nullptr : &diag->invalid_excluded);
    return F::success(Completion::classified);  // 出力候補にしない（published は偽のまま）
  }

  SurfaceTarget target;
  target.support_index = leaf_support_index;
  target.bounds = leaf_bounds;

  d::Rng rng;
  d::rng_seed(&rng, budget.seed);
  const int base_mark = d::store_mark(*ws);
  int interior_left = budget.interior_candidates;
  int path_left = budget.path_candidates;
  d::InteriorSearch search;
  d::interior_search_init(&search);

  // ★ 内点ごとに経路を探し、尽きたら【次の内点へ進む】（統合案 §6・§8）。
  while (interior_left > 0 && path_left > 0) {
    // ★ 内点が押す平面もこの反復のものなので、【生成の前】に印を取る
    //   （後で取ると、採らなかった内点の平面が積み上がって補助枠を食い潰す）。
    const int interior_mark = d::store_mark(*ws);
    DefinedPoint target_point;
    Fallible<bool, GenerationError> ip =
        d::interior_point(ctx, leaf_support_index, leaf_bounds, budget, ws, &rng, diag,
                          &target_point, &interior_left, &search);
    if (!ip.ok()) {
      const GenerationError ge = d::error_of_gen(ip);
      d::note_error(diag, ge);
      d::report_budget(out_budget, interior_left, path_left);
      d::store_rewind(ws, base_mark);
      return F::failure(ge);
    }
    if (!ip.value()) break;  // 内点候補が尽きた

    // 1. 安価な軸経路を動く軸の異なる順列（1 / 2 / 6 通り）で先に試す
    //    （表現不能なら即座に打ち切って 36 置換へ落ちる）
    {
      int moving[3] = {0, 0, 0};
      int nm = 0;
      for (int a = 0; a < 3; ++a)
        if (!d::coord_equal(ctx.reference.slot.point(), target_point.slot.point(), a))
          moving[nm++] = a;
      int axis_orders[6][3] = {};
      int n_orders = 0;
      int order_len = nm;
      if (nm == 0) {
        axis_orders[0][0] = 0;
        axis_orders[0][1] = 1;
        axis_orders[0][2] = 2;
        n_orders = 1;
        order_len = 3;
      } else if (nm == 1) {
        axis_orders[0][0] = moving[0];
        n_orders = 1;
      } else if (nm == 2) {
        axis_orders[0][0] = moving[0];
        axis_orders[0][1] = moving[1];
        axis_orders[1][0] = moving[1];
        axis_orders[1][1] = moving[0];
        n_orders = 2;
      } else {
        for (int p = 0; p < 6; ++p) d::permutation_of(p, axis_orders[p]);
        n_orders = 6;
      }
      for (int oi = 0; oi < n_orders && path_left > 0; ++oi) {
        d::consume_path_candidate(diag, &path_left);
        const int mark = d::store_mark(*ws);
        int seg_count = 0;
        bool not_repr = false;
        bool built = d::build_axis_path_order(ws, ctx.reference, target_point, axis_orders[oi],
                                              order_len, diag, &seg_count, &not_repr);
        if (built)
          built = d::clip_path_to_box(ctx, ws, seg_count, ctx.reference.slot.point(),
                                      target_point.slot.point(), diag);
        if (!built && d::store_full(*ws)) {
          d::note_error(diag, GenerationError::insufficient_capacity);
          d::report_budget(out_budget, interior_left, path_left);
          d::store_rewind(ws, base_mark);
          return F::failure(GenerationError::insufficient_capacity);
        }
        if (built) {
          Fallible<bool, GenerationError> ev =
              d::evaluate_path(ctx, ws, seg_count, &target, out_wf, out_wb, diag);
          if (!ev.ok()) {  // ★ 異常終了でも一時枠を回収し、消費済みの予算を返す
            const GenerationError ge = d::error_of_gen(ev);
            d::report_budget(out_budget, interior_left, path_left);
            d::store_rewind(ws, base_mark);
            return F::failure(ge);
          }
          if (ev.value()) {
            outcome->published = true;
            // ★ 採用した内点を呼出側の器へ写す（診断の有無に依らない製品の出口）。
            //   HomogeneousPoint は値型なので、この後の巻き戻しでも壊れない。
            if (out_interior != nullptr && target_point.slot.written())
              out_interior->assign(target_point.slot.point());
            if (out_budget != nullptr) {
              out_budget->interior_left = interior_left;
              out_budget->path_left = path_left;
            }
            d::store_rewind(ws, base_mark);
            return F::success(Completion::classified);
          }
        }
        d::store_rewind(ws, mark);
        if (!built && not_repr) break;
      }
    }

    // 2. 定義三平面の置換（36 順列）
    for (int pr = 0; pr < 6 && path_left > 0; ++pr) {
      for (int ps = 0; ps < 6 && path_left > 0; ++ps) {
        int order_r[3], order_s[3];
        d::permutation_of(pr, order_r);
        d::permutation_of(ps, order_s);
        d::consume_path_candidate(diag, &path_left);
        const int mark = d::store_mark(*ws);
        int seg_count = 0;
        if (!d::build_path_in_box(ctx, ws, ctx.reference, target_point, order_r, order_s, diag,
                                  &seg_count)) {
          if (d::store_full(*ws)) {
            d::note_error(diag, GenerationError::insufficient_capacity);
            d::report_budget(out_budget, interior_left, path_left);
            d::store_rewind(ws, base_mark);
            return F::failure(GenerationError::insufficient_capacity);
          }
          d::store_rewind(ws, mark);
          continue;
        }
        Fallible<bool, GenerationError> ev =
            d::evaluate_path(ctx, ws, seg_count, &target, out_wf, out_wb, diag);
        if (!ev.ok()) {
          const GenerationError ge = d::error_of_gen(ev);
          d::report_budget(out_budget, interior_left, path_left);
          d::store_rewind(ws, base_mark);
          return F::failure(ge);
        }
        if (ev.value()) {
          outcome->published = true;
          // ★ 採用した内点を呼出側の器へ写す（診断の有無に依らない製品の出口）。
          //   HomogeneousPoint は値型なので、この後の巻き戻しでも壊れない。
          if (out_interior != nullptr && target_point.slot.written())
            out_interior->assign(target_point.slot.point());
          if (out_budget != nullptr) {
            out_budget->interior_left = interior_left;
            out_budget->path_left = path_left;
          }
          d::store_rewind(ws, base_mark);
          return F::success(Completion::classified);
        }
        d::store_rewind(ws, mark);
      }
    }
    d::store_rewind(ws, interior_mark);  // この内点では作れなかった → 次の内点へ
  }
  d::store_rewind(ws, base_mark);
  d::note_reject(diag, RejectReason::budget_exhausted);

  // ★ 段 2（同一点定義 3 平面の選び直し）: 段 1 が exhausted かつ両予算が正のときだけ入る。
  //   BudgetState は常に段 1 の残量を返す。診断の計数欄は段 1 + 段 2 の合算になる。
  if (budget.basis_interior_candidates > 0 && budget.basis_path_candidates > 0) {
    const int s1_interior_left = interior_left;
    const int s1_path_left = path_left;
    d::Rng rng2;
    d::rng_seed(&rng2, budget.seed);
    d::InteriorSearch search2;
    d::interior_search_init(&search2);
    int b_interior_left = budget.basis_interior_candidates;
    int b_path_left = budget.basis_path_candidates;

    // 固定順:
    //   Pass 2a: 組 (0,1),(0,2),(1,2) × 固定係数 6 組 = 18 平面 × 3 構成 × 6 順 = 324 件/内点
    //   Pass 2b: 扁平箱向け（軸平行かつ法線等長の組のみ）箱アスペクト比由来の最大 6 組 × 3 構成 × 6 順（重複排除）
    const int pairs[3][3] = {{0, 1, 2}, {0, 2, 1}, {1, 2, 0}};
    const std::int64_t fixed_coeffs[6][2] = {{1, 1}, {1, -1}, {2, 1}, {2, -1}, {1, 2}, {1, -2}};
    // alt_ref.def = {r_i, r_k, p'} に対し c1=(r_k,r_i,p'), c2=(r_i,r_k,p'), c3=(r_i,p',r_k)
    const int cfg_orders[3][3] = {{1, 0, 2}, {0, 1, 2}, {0, 2, 1}};

    // Pass 2b 用の箱アスペクト比係数表を事前構築（参照点と箱だけで決まる決定的列）
    std::int64_t aspect_coeffs[3][6][2] = {};
    int aspect_count[3] = {0, 0, 0};
    for (int pi = 0; pi < 3; ++pi) {
      const SupportPlane& ri = ws->store.planes[ctx.reference.def[pairs[pi][0]]];
      const SupportPlane& rj = ws->store.planes[ctx.reference.def[pairs[pi][1]]];
      const int ai = d::plane_axis(ri);
      const int aj = d::plane_axis(rj);
      if (ai < 0 || aj < 0 || ai == aj || !d::axis_abs_normal_equal(ri, ai, rj, aj)) continue;
      const std::int64_t li_raw = ctx.box.hi[ai] - ctx.box.lo[ai];
      const std::int64_t lj_raw = ctx.box.hi[aj] - ctx.box.lo[aj];
      const std::int64_t g0 = d::gcd_i64(li_raw, lj_raw);
      if (g0 <= 0) continue;
      const std::int64_t li = li_raw / g0;
      const std::int64_t lj = lj_raw / g0;
      const std::int64_t cands[3][2] = {{lj, li}, {lj, 2 * li}, {2 * lj, li}};
      for (int ci = 0; ci < 3; ++ci) {
        const std::int64_t g = d::gcd_i64(cands[ci][0], cands[ci][1]);
        if (g <= 0) continue;
        const std::int64_t a = cands[ci][0] / g;
        const std::int64_t b = cands[ci][1] / g;
        // Pass 2a の固定比 (1,1),(2,1),(1,2) と重複する組は省く
        if ((a == 1 && b == 1) || (a == 2 && b == 1) || (a == 1 && b == 2)) continue;
        bool dup = false;
        for (int e = 0; e < aspect_count[pi]; e += 2)
          if (aspect_coeffs[pi][e][0] == a && aspect_coeffs[pi][e][1] == b) { dup = true; break; }
        if (dup) continue;
        aspect_coeffs[pi][aspect_count[pi]][0] = a;
        aspect_coeffs[pi][aspect_count[pi]][1] = b;
        aspect_coeffs[pi][aspect_count[pi] + 1][0] = a;
        aspect_coeffs[pi][aspect_count[pi] + 1][1] = -b;
        aspect_count[pi] += 2;
      }
    }

    while (b_interior_left > 0 && b_path_left > 0) {
      const int interior_mark = d::store_mark(*ws);
      DefinedPoint target_point;
      Fallible<bool, GenerationError> ip =
          d::interior_point(ctx, leaf_support_index, leaf_bounds, budget, ws, &rng2, diag,
                            &target_point, &b_interior_left, &search2);
      if (!ip.ok()) {
        const GenerationError ge = d::error_of_gen(ip);
        d::note_error(diag, ge);
        d::report_budget(out_budget, s1_interior_left, s1_path_left);
        d::store_rewind(ws, base_mark);
        return F::failure(ge);
      }
      if (!ip.value()) break;

      for (int phase = 0; phase < 2 && b_path_left > 0; ++phase) {
        for (int pi = 0; pi < 3 && b_path_left > 0; ++pi) {
          const int idx_i = pairs[pi][0];
          const int idx_j = pairs[pi][1];
          const int idx_k = pairs[pi][2];
          const int def_i = ctx.reference.def[idx_i];
          const int def_j = ctx.reference.def[idx_j];
          const int def_k = ctx.reference.def[idx_k];
          const int ncoeff = (phase == 0) ? 6 : aspect_count[pi];
          for (int ci = 0; ci < ncoeff && b_path_left > 0; ++ci) {
            const std::int64_t ca_v = (phase == 0) ? fixed_coeffs[ci][0] : aspect_coeffs[pi][ci][0];
            const std::int64_t cb_v = (phase == 0) ? fixed_coeffs[ci][1] : aspect_coeffs[pi][ci][1];
            const int plane_mark = d::store_mark(*ws);
            const SupportPlane& ri = ws->store.planes[def_i];
            const SupportPlane& rj = ws->store.planes[def_j];
            BoundedInt<28> ca, cb;
            if (!BoundedInt<28>::try_from_i64(ca_v, ca) ||
                !BoundedInt<28>::try_from_i64(cb_v, cb)) {
              d::note_error(diag, GenerationError::internal_inconsistency);
              d::report_budget(out_budget, s1_interior_left, s1_path_left);
              d::store_rewind(ws, base_mark);
              return F::failure(GenerationError::internal_inconsistency);
            }
            // ★ 幅の上界: mul(B55, B28)=B83 の和で B84 (<=168)、mul(B83, B28)=B111 の和で B112 (<=196)
            const BoundedInt<84> nx = add(mul(ri.a(), ca), mul(rj.a(), cb));
            const BoundedInt<84> ny = add(mul(ri.b(), ca), mul(rj.b(), cb));
            const BoundedInt<84> nz = add(mul(ri.c(), ca), mul(rj.c(), cb));
            const BoundedInt<112> dd = add(mul(ri.d(), ca), mul(rj.d(), cb));
            Fallible<SupportPlane, PlaneEntryError> mp = Entry::make_plane(nx, ny, nz, dd);
            if (!mp.ok()) {
              if (mp.has_error(PlaneEntryError::degenerate_plane)) {
                d::note_error(diag, GenerationError::internal_inconsistency);
                d::report_budget(out_budget, s1_interior_left, s1_path_left);
                d::store_rewind(ws, base_mark);
                return F::failure(GenerationError::internal_inconsistency);
              }
              // out_of_range → not_representable（段 2 の経路予算は消費しない）
              d::note_reject(diag, RejectReason::not_representable);
              d::store_rewind(ws, plane_mark);
              continue;
            }
            const int p_idx = d::store_push(ws, mp.value());
            if (p_idx < 0) {
              d::note_error(diag, GenerationError::insufficient_capacity);
              d::report_budget(out_budget, s1_interior_left, s1_path_left);
              d::store_rewind(ws, base_mark);
              return F::failure(GenerationError::insufficient_capacity);
            }
            // 同一点と独立性の厳密検査（代数条件に反したら internal_inconsistency）
            VertexSlot check_pt;
            if (!d::make_point(ws, def_i, def_k, p_idx, &check_pt) ||
                !d::point_equal(check_pt.point(), ctx.reference.slot.point())) {
              d::note_error(diag, GenerationError::internal_inconsistency);
              d::report_budget(out_budget, s1_interior_left, s1_path_left);
              d::store_rewind(ws, base_mark);
              return F::failure(GenerationError::internal_inconsistency);
            }
            DefinedPoint alt_ref = ctx.reference;
            alt_ref.def[0] = def_i;
            alt_ref.def[1] = def_k;
            alt_ref.def[2] = p_idx;

            for (int c = 0; c < 3 && b_path_left > 0; ++c) {
              for (int ps = 0; ps < 6 && b_path_left > 0; ++ps) {
                int order_s[3];
                d::permutation_of(ps, order_s);
                d::consume_path_candidate(diag, &b_path_left);
                const int mark = d::store_mark(*ws);
                int seg_count = 0;
                if (!d::build_path_in_box(ctx, ws, alt_ref, target_point, cfg_orders[c], order_s,
                                          diag, &seg_count)) {
                  if (d::store_full(*ws)) {
                    d::note_error(diag, GenerationError::insufficient_capacity);
                    d::report_budget(out_budget, s1_interior_left, s1_path_left);
                    d::store_rewind(ws, base_mark);
                    return F::failure(GenerationError::insufficient_capacity);
                  }
                  d::store_rewind(ws, mark);
                  continue;
                }
                Fallible<bool, GenerationError> ev =
                    d::evaluate_path(ctx, ws, seg_count, &target, out_wf, out_wb, diag);
                if (!ev.ok()) {
                  const GenerationError ge = d::error_of_gen(ev);
                  d::report_budget(out_budget, s1_interior_left, s1_path_left);
                  d::store_rewind(ws, base_mark);
                  return F::failure(ge);
                }
                if (ev.value()) {
                  outcome->published = true;
                  if (out_interior != nullptr && target_point.slot.written())
                    out_interior->assign(target_point.slot.point());
                  d::report_budget(out_budget, s1_interior_left, s1_path_left);
                  d::store_rewind(ws, base_mark);
                  return F::success(Completion::classified);
                }
                d::store_rewind(ws, mark);
              }
            }
            d::store_rewind(ws, plane_mark);
          }
        }
      }
      d::store_rewind(ws, interior_mark);
    }

    d::store_rewind(ws, base_mark);

    // ★ 段 2c（箱内部の厳密中継点フォールバック）:
    //   Pass 2a/2b で分類できず段 2 経路予算が残っているとき（2 段伝播なので 2 以上）、分割平面から
    //   離れた箱内部の厳密有理点（分母 1/2/4）へ WNV を 1 段伝播し、そこを局所参照点として葉を分類する。
    //   ★ 一時枠は全て base_mark へ巻き戻す（ctx・PlaneStore 前置は不変、count/fill 決定的）。
    //   ★ 中継段の try_reference_candidate では count_publish=false を渡し、diag->published を汚さない。
    constexpr int kRelayMaxDim = 16;
    if (b_path_left >= 2 && ctx.dim <= kRelayMaxDim) {
      static const int kRelayFrac[9][3] = {
        {2, 2, 2},
        {1, 1, 1}, {3, 1, 1}, {1, 3, 1}, {1, 1, 3},
        {3, 3, 1}, {3, 1, 3}, {1, 3, 3}, {3, 3, 3}
      };
      for (int ri = 0; ri < 9 && b_path_left >= 2; ++ri) {
        const int relay_mark = d::store_mark(*ws);
        int m_def[3] = {-1, -1, -1};
        bool m_built = true;
        for (int a = 0; a < 3 && m_built; ++a) {
          m_def[a] = d::push_box_fraction_plane(ws, a, ctx.box.lo[a], ctx.box.hi[a],
                                                kRelayFrac[ri][a]);
          if (m_def[a] < 0) m_built = false;
        }
        if (!m_built) {
          if (d::store_full(*ws)) {
            d::note_error(diag, GenerationError::insufficient_capacity);
            d::report_budget(out_budget, s1_interior_left, s1_path_left);
            d::store_rewind(ws, base_mark);
            return F::failure(GenerationError::insufficient_capacity);
          }
          d::store_rewind(ws, relay_mark);
          continue;
        }
        const int m_after_def = d::store_mark(*ws);
        const SupportPlane proto_ref = ws->store.planes[ctx.reference.def[0]];
        SupportPlane defs_tmp[3] = {proto_ref, proto_ref, proto_ref};
        std::int64_t w_relay[kRelayMaxDim] = {};
        ReferenceResult ref_res;
        ref_res.defs = defs_tmp;
        ref_res.w = w_relay;
        Fallible<bool, GenerationError> r_prop =
            d::try_reference_candidate(ctx, ctx.box, budget, ws, m_def, diag, &ref_res,
                                       &b_path_left, /*count_publish=*/false);
        if (!r_prop.ok()) {
          const GenerationError ge = d::error_of_gen(r_prop);
          d::report_budget(out_budget, s1_interior_left, s1_path_left);
          d::store_rewind(ws, base_mark);
          return F::failure(ge);
        }
        d::store_rewind(ws, m_after_def);
        if (!r_prop.value() || !ref_res.point.written()) {
          d::store_rewind(ws, relay_mark);
          continue;
        }
        if (b_path_left <= 0) {
          d::store_rewind(ws, relay_mark);
          break;
        }

        LocalContext relay_ctx = ctx;
        relay_ctx.reference.slot.assign(ref_res.point.point());
        for (int a = 0; a < 3; ++a) relay_ctx.reference.def[a] = m_def[a];
        relay_ctx.w_ref = w_relay;

        d::Rng rng3;
        d::rng_seed(&rng3, budget.seed);
        d::InteriorSearch search3;
        d::interior_search_init(&search3);
        int r_int_left = (budget.basis_interior_candidates < 4) ? budget.basis_interior_candidates : 4;
        int r_path_left = (b_path_left < 148) ? b_path_left : 148;
        b_path_left -= r_path_left;

        while (r_int_left > 0 && r_path_left > 0) {
          const int r_int_mark = d::store_mark(*ws);
          DefinedPoint target_point;
          Fallible<bool, GenerationError> ip =
              d::interior_point(relay_ctx, leaf_support_index, leaf_bounds, budget, ws, &rng3,
                                diag, &target_point, &r_int_left, &search3);
          if (!ip.ok()) {
            const GenerationError ge = d::error_of_gen(ip);
            d::note_error(diag, ge);
            d::report_budget(out_budget, s1_interior_left, s1_path_left);
            d::store_rewind(ws, base_mark);
            return F::failure(ge);
          }
          if (!ip.value()) break;

          {
            int moving[3] = {0, 0, 0};
            int nm = 0;
            for (int a = 0; a < 3; ++a)
              if (!d::coord_equal(relay_ctx.reference.slot.point(), target_point.slot.point(), a))
                moving[nm++] = a;
            int axis_orders[6][3] = {};
            int n_orders = 0;
            int order_len = nm;
            if (nm == 0) {
              axis_orders[0][0] = 0;
              axis_orders[0][1] = 1;
              axis_orders[0][2] = 2;
              n_orders = 1;
              order_len = 3;
            } else if (nm == 1) {
              axis_orders[0][0] = moving[0];
              n_orders = 1;
            } else if (nm == 2) {
              axis_orders[0][0] = moving[0];
              axis_orders[0][1] = moving[1];
              axis_orders[1][0] = moving[1];
              axis_orders[1][1] = moving[0];
              n_orders = 2;
            } else {
              for (int p = 0; p < 6; ++p) d::permutation_of(p, axis_orders[p]);
              n_orders = 6;
            }
            for (int oi = 0; oi < n_orders && r_path_left > 0; ++oi) {
              d::consume_path_candidate(diag, &r_path_left);
              const int mark = d::store_mark(*ws);
              int seg_count = 0;
              bool not_repr = false;
              bool built = d::build_axis_path_order(ws, relay_ctx.reference, target_point,
                                                    axis_orders[oi], order_len, diag, &seg_count,
                                                    &not_repr);
              if (built)
                built = d::clip_path_to_box(relay_ctx, ws, seg_count,
                                            relay_ctx.reference.slot.point(),
                                            target_point.slot.point(), diag);
              if (!built && d::store_full(*ws)) {
                d::note_error(diag, GenerationError::insufficient_capacity);
                d::report_budget(out_budget, s1_interior_left, s1_path_left);
                d::store_rewind(ws, base_mark);
                return F::failure(GenerationError::insufficient_capacity);
              }
              if (built) {
                Fallible<bool, GenerationError> ev =
                    d::evaluate_path(relay_ctx, ws, seg_count, &target, out_wf, out_wb, diag);
                if (!ev.ok()) {
                  const GenerationError ge = d::error_of_gen(ev);
                  d::report_budget(out_budget, s1_interior_left, s1_path_left);
                  d::store_rewind(ws, base_mark);
                  return F::failure(ge);
                }
                if (ev.value()) {
                  outcome->published = true;
                  if (out_interior != nullptr && target_point.slot.written())
                    out_interior->assign(target_point.slot.point());
                  d::report_budget(out_budget, s1_interior_left, s1_path_left);
                  d::store_rewind(ws, base_mark);
                  return F::success(Completion::classified);
                }
              }
              d::store_rewind(ws, mark);
              if (!built && not_repr) break;
            }
          }

          for (int pr = 0; pr < 6 && r_path_left > 0; ++pr) {
            for (int ps = 0; ps < 6 && r_path_left > 0; ++ps) {
              int order_r[3], order_s[3];
              d::permutation_of(pr, order_r);
              d::permutation_of(ps, order_s);
              d::consume_path_candidate(diag, &r_path_left);
              const int mark = d::store_mark(*ws);
              int seg_count = 0;
              if (!d::build_path_in_box(relay_ctx, ws, relay_ctx.reference, target_point, order_r,
                                        order_s, diag, &seg_count)) {
                if (d::store_full(*ws)) {
                  d::note_error(diag, GenerationError::insufficient_capacity);
                  d::report_budget(out_budget, s1_interior_left, s1_path_left);
                  d::store_rewind(ws, base_mark);
                  return F::failure(GenerationError::insufficient_capacity);
                }
                d::store_rewind(ws, mark);
                continue;
              }
              Fallible<bool, GenerationError> ev =
                  d::evaluate_path(relay_ctx, ws, seg_count, &target, out_wf, out_wb, diag);
              if (!ev.ok()) {
                const GenerationError ge = d::error_of_gen(ev);
                d::report_budget(out_budget, s1_interior_left, s1_path_left);
                d::store_rewind(ws, base_mark);
                return F::failure(ge);
              }
              if (ev.value()) {
                outcome->published = true;
                if (out_interior != nullptr && target_point.slot.written())
                  out_interior->assign(target_point.slot.point());
                d::report_budget(out_budget, s1_interior_left, s1_path_left);
                d::store_rewind(ws, base_mark);
                return F::success(Completion::classified);
              }
              d::store_rewind(ws, mark);
            }
          }
          d::store_rewind(ws, r_int_mark);
        }
        b_path_left += r_path_left;
        d::store_rewind(ws, relay_mark);
      }
    }

    d::report_budget(out_budget, s1_interior_left, s1_path_left);
    d::store_rewind(ws, base_mark);
    d::note_reject(diag, RejectReason::budget_exhausted);
    return F::success(Completion::exhausted);
  }

  if (out_budget != nullptr) {
    out_budget->interior_left = interior_left;
    out_budget->path_left = path_left;
  }
  return F::success(Completion::exhausted);
}

// ---- 呼出側が用意した経路候補列を、本番の評価・予算・公開処理へ通す --------------
//
// ★ T10-R（統合案 §13.3）のための入口である。試験専用の探索ループを別に作らないために、
//   経路の【出どころ】だけを差し替え、評価・予算消費・公開はここで共通にする。
struct InjectedPath {
  const PathSegment* segs;
  int seg_count;
};

inline Fallible<Completion, GenerationError> propagate_with_paths(
    const LocalContext& ctx, const CandidateBudget& budget, const InjectedPath* paths,
    int path_count, Workspace* ws, std::int64_t* out_w, bool* out_published,
    BudgetState* out_budget, GenerationDiagnostics* diag) {
  namespace d = detail_a5g;
  using F = Fallible<Completion, GenerationError>;
  diag_reset(diag);
  if (out_published != nullptr) *out_published = false;
  if (out_budget != nullptr) {
    out_budget->interior_left = budget.interior_candidates;
    out_budget->path_left = budget.path_candidates;
    out_budget->reference_left = budget.reference_candidates;
  }
  if (ws == nullptr || out_w == nullptr || out_published == nullptr || paths == nullptr ||
      path_count < 1 || !d::budget_sane(budget) || !d::context_sane(ctx, *ws)) {
    d::note_error(diag, GenerationError::invalid_input);
    return F::failure(GenerationError::invalid_input);
  }
  if (!d::capacity_ok(*ws, ctx.dim, 0)) {
    d::note_error(diag, GenerationError::insufficient_capacity);
    return F::failure(GenerationError::insufficient_capacity);
  }
  int path_left = budget.path_candidates;
  for (int i = 0; i < path_count && path_left > 0; ++i) {
    if (paths[i].segs == nullptr || paths[i].seg_count < 1 ||
        paths[i].seg_count > ws->seg_capacity) {
      d::note_error(diag, GenerationError::invalid_input);
      if (out_budget != nullptr) out_budget->path_left = path_left;  // ★ 消費済みを返す
      return F::failure(GenerationError::invalid_input);
    }
    d::consume_path_candidate(diag, &path_left);
    for (int k = 0; k < paths[i].seg_count; ++k) ws->segs[k] = paths[i].segs[k];
    Fallible<bool, GenerationError> ev =
        d::evaluate_path(ctx, ws, paths[i].seg_count, nullptr, out_w, nullptr, diag);
    if (!ev.ok()) {
      const GenerationError ge = d::error_of_gen(ev);
      if (out_budget != nullptr) out_budget->path_left = path_left;
      return F::failure(ge);
    }
    if (ev.value()) {
      *out_published = true;
      if (out_budget != nullptr) out_budget->path_left = path_left;
      return F::success(Completion::propagated);
    }
  }
  if (out_budget != nullptr) out_budget->path_left = path_left;
  d::note_reject(diag, RejectReason::budget_exhausted);
  return F::success(Completion::exhausted);
}

// ---- R5: 子箱への参照点更新（草案 §7）-----------------------------------------
//
// ★ 伝播に使うのは【親箱の局所 soup と親の参照 WNV】である。
//   子 soup だけでは親参照から子へ至る途中の寄与が欠け得る。経路も親箱内へ制限する。
namespace detail_a5g {

// ★ R4: 軸経路が箱角・箱辺上の接触で全滅したとき、ctx.reference を通る 3D 空間対角線
//   (p1 = a1*r_x ± b1*r_y, p2 = a2*r_x ± b2*r_z) で箱内部へ直接抜ける代替参照経路を試す。
//   同時一時枠: p1, p2 (2) + build_path 制限反転 (最大 6) = 最大 8 枚（呼出元の 3 枚と合わせ <= 11 <= 32）。
inline Fallible<bool, GenerationError> try_reference_diagonal_escape(
    const LocalContext& ctx, const DefinedPoint& tgt, const int* orig_def3, Workspace* ws,
    GenerationDiagnostics* diag, ReferenceResult* out, int* path_budget, bool count_publish) {
  using F = Fallible<bool, GenerationError>;
  int r_by_axis[3] = {-1, -1, -1};
  int t_by_axis[3] = {-1, -1, -1};
  for (int i = 0; i < 3; ++i) {
    const int ra = plane_axis(ws->store.planes[ctx.reference.def[i]]);
    const int ta = plane_axis(ws->store.planes[tgt.def[i]]);
    if (ra < 0 || ta < 0 || r_by_axis[ra] >= 0 || t_by_axis[ta] >= 0) return F::success(false);
    r_by_axis[ra] = ctx.reference.def[i];
    t_by_axis[ta] = tgt.def[i];
  }
  DefinedPoint tgt_sorted;
  tgt_sorted.slot.assign(tgt.slot.point());
  for (int a = 0; a < 3; ++a) tgt_sorted.def[a] = t_by_axis[a];

  // スケール組 0: 箱アスペクト比（3 軸の法線絶対値が等しいときのみ）、スケール組 1: 単位 (1,1)
  std::int64_t scales[2][4] = {};  // {a1, b1, a2, b2}
  int n_scales = 0;
  const SupportPlane& rx_p = ws->store.planes[r_by_axis[0]];
  const SupportPlane& ry_p = ws->store.planes[r_by_axis[1]];
  const SupportPlane& rz_p = ws->store.planes[r_by_axis[2]];
  if (axis_abs_normal_equal(rx_p, 0, ry_p, 1) && axis_abs_normal_equal(rx_p, 0, rz_p, 2)) {
    const std::int64_t lx = ctx.box.hi[0] - ctx.box.lo[0];
    const std::int64_t ly = ctx.box.hi[1] - ctx.box.lo[1];
    const std::int64_t lz = ctx.box.hi[2] - ctx.box.lo[2];
    const std::int64_t g1 = gcd_i64(lx, ly);
    const std::int64_t g2 = gcd_i64(lx, lz);
    if (g1 > 0 && g2 > 0) {
      scales[0][0] = ly / g1; scales[0][1] = lx / g1;
      scales[0][2] = lz / g2; scales[0][3] = lx / g2;
      n_scales = 1;
    }
  }
  if (n_scales == 0 ||
      !(scales[0][0] == 1 && scales[0][1] == 1 && scales[0][2] == 1 && scales[0][3] == 1)) {
    scales[n_scales][0] = 1; scales[n_scales][1] = 1;
    scales[n_scales][2] = 1; scales[n_scales][3] = 1;
    ++n_scales;
  }

  static const int kSigns[4][2] = {{1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
  // r = {r_x, p1, p2} に対し、任意の (tx, ty, tz) の大小順で P1/P2 が箱内となる 4 順列
  static const int kOrderR[3] = {0, 1, 2};
  static const int kOrdersS[4][3] = {{0, 1, 2}, {1, 0, 2}, {1, 2, 0}, {2, 1, 0}};

  int path_left = *path_budget;
  int esc_left = (path_left < 32) ? path_left : 32;
  const int esc_mark = store_mark(*ws);

  for (int si = 0; si < n_scales && path_left > 0 && esc_left > 0; ++si) {
    for (int sgn = 0; sgn < 4 && path_left > 0 && esc_left > 0; ++sgn) {
      const int pair_mark = store_mark(*ws);
      const SupportPlane& rx = ws->store.planes[r_by_axis[0]];
      const SupportPlane& ry = ws->store.planes[r_by_axis[1]];
      const SupportPlane& rz = ws->store.planes[r_by_axis[2]];
      BoundedInt<28> a1, b1, a2, b2;
      if (!BoundedInt<28>::try_from_i64(scales[si][0], a1) ||
          !BoundedInt<28>::try_from_i64(static_cast<std::int64_t>(kSigns[sgn][0]) * scales[si][1], b1) ||
          !BoundedInt<28>::try_from_i64(scales[si][2], a2) ||
          !BoundedInt<28>::try_from_i64(static_cast<std::int64_t>(kSigns[sgn][1]) * scales[si][3], b2)) {
        store_rewind(ws, pair_mark);
        continue;
      }
      Fallible<SupportPlane, PlaneEntryError> mp1 = Entry::make_plane(
          add(mul(rx.a(), a1), mul(ry.a(), b1)),
          add(mul(rx.b(), a1), mul(ry.b(), b1)),
          add(mul(rx.c(), a1), mul(ry.c(), b1)),
          add(mul(rx.d(), a1), mul(ry.d(), b1)));
      if (!mp1.ok()) {
        note_reject(diag, RejectReason::not_representable);
        store_rewind(ws, pair_mark);
        continue;
      }
      Fallible<SupportPlane, PlaneEntryError> mp2 = Entry::make_plane(
          add(mul(rx.a(), a2), mul(rz.a(), b2)),
          add(mul(rx.b(), a2), mul(rz.b(), b2)),
          add(mul(rx.c(), a2), mul(rz.c(), b2)),
          add(mul(rx.d(), a2), mul(rz.d(), b2)));
      if (!mp2.ok()) {
        note_reject(diag, RejectReason::not_representable);
        store_rewind(ws, pair_mark);
        continue;
      }
      const int p1_idx = store_push(ws, mp1.value());
      const int p2_idx = (p1_idx >= 0) ? store_push(ws, mp2.value()) : -1;
      if (p1_idx < 0 || p2_idx < 0) {
        note_error(diag, GenerationError::insufficient_capacity);
        store_rewind(ws, esc_mark);
        *path_budget = path_left;
        return F::failure(GenerationError::insufficient_capacity);
      }
      VertexSlot chk;
      if (!make_point(ws, r_by_axis[0], p1_idx, p2_idx, &chk) ||
          !point_equal(chk.point(), ctx.reference.slot.point())) {
        note_error(diag, GenerationError::internal_inconsistency);
        store_rewind(ws, esc_mark);
        *path_budget = path_left;
        return F::failure(GenerationError::internal_inconsistency);
      }
      DefinedPoint alt_ref = ctx.reference;
      alt_ref.def[0] = r_by_axis[0];
      alt_ref.def[1] = p1_idx;
      alt_ref.def[2] = p2_idx;

      for (int os = 0; os < 4 && path_left > 0 && esc_left > 0; ++os) {
        consume_path_candidate(diag, &path_left);
        --esc_left;
        const int mark = store_mark(*ws);
        int seg_count = 0;
        if (!build_path_in_box(ctx, ws, alt_ref, tgt_sorted, kOrderR, kOrdersS[os], diag,
                               &seg_count)) {
          if (store_full(*ws)) {
            note_error(diag, GenerationError::insufficient_capacity);
            store_rewind(ws, esc_mark);
            *path_budget = path_left;
            return F::failure(GenerationError::insufficient_capacity);
          }
          store_rewind(ws, mark);
          continue;
        }
        Fallible<bool, GenerationError> ev =
            evaluate_path(ctx, ws, seg_count, nullptr, out->w, nullptr, diag, count_publish);
        if (!ev.ok()) {
          store_rewind(ws, esc_mark);
          *path_budget = path_left;
          return F::failure(error_of_gen(ev));
        }
        if (ev.value()) {
          out->point.assign(tgt.slot.point());
          for (int i = 0; i < 3; ++i) out->defs[i] = ws->store.planes[orig_def3[i]];
          store_rewind(ws, esc_mark);
          *path_budget = path_left;
          return F::success(true);
        }
        store_rewind(ws, mark);
      }
      store_rewind(ws, pair_mark);
    }
  }
  store_rewind(ws, esc_mark);
  *path_budget = path_left;
  return F::success(false);
}

// 候補点を 1 つ試す。成功したら out_point / out_w を書いて true。
// ★ 成功したら【呼出側所有の領域へ値を写して】返す。store の索引は返さない
//   （親 scratch を再利用しても子が別の配列へ登録できるようにする。統合案 §13.2）。
inline Fallible<bool, GenerationError> try_reference_candidate(
    const LocalContext& ctx, const Box& child, const CandidateBudget& budget, Workspace* ws,
    const int* def3, GenerationDiagnostics* diag, ReferenceResult* out, int* path_budget,
    bool count_publish) {
  using F = Fallible<bool, GenerationError>;
  VertexSlot cand;
  if (!make_point(ws, def3[0], def3[1], def3[2], &cand)) {
    note_reject(diag, RejectReason::non_unique);
    return F::success(false);
  }
  if (locate_in_box(cand.point(), ws->store, child) > 0) {
    note_reject(diag, RejectReason::interior_outside);
    return F::success(false);
  }
  if (on_input_face(ctx, cand.point())) {  // 箱の境界上は許すが、入力面の上は許さない
    note_reject(diag, RejectReason::surface_reference);
    return F::success(false);
  }
  DefinedPoint tgt;
  tgt.slot.assign(cand.point());
  for (int i = 0; i < 3; ++i) tgt.def[i] = def3[i];

  int path_left = *path_budget;
  // ★ 軸経路を動く軸の異なる順列（1 / 2 / 6 通り）で試す。
  //   両端がすべて軸平行平面で定義され、軸平面が表現できた場合は、36 置換の build_path は
  //   これらと重複するか non_unique / degenerate_segment にしかならないため省略する。
  int moving[3] = {0, 0, 0};
  int nm = 0;
  for (int a = 0; a < 3; ++a)
    if (!coord_equal(ctx.reference.slot.point(), cand.point(), a)) moving[nm++] = a;
  if (nm == 0) {
    note_reject(diag, RejectReason::degenerate_segment);
    *path_budget = path_left;
    return F::success(false);
  }
  int axis_orders[6][3] = {};
  int n_orders = 0;
  if (nm == 1) {
    axis_orders[0][0] = moving[0];
    n_orders = 1;
  } else if (nm == 2) {
    axis_orders[0][0] = moving[0]; axis_orders[0][1] = moving[1];
    axis_orders[1][0] = moving[1]; axis_orders[1][1] = moving[0];
    n_orders = 2;
  } else {
    for (int p = 0; p < 6; ++p) permutation_of(p, axis_orders[p]);
    n_orders = 6;
  }

  bool all_axis_defs = true;
  for (int i = 0; i < 3; ++i) {
    if (plane_axis(ws->store.planes[ctx.reference.def[i]]) < 0 ||
        plane_axis(ws->store.planes[tgt.def[i]]) < 0) {
      all_axis_defs = false;
      break;
    }
  }

  bool axis_repr_ok = true;
  for (int oi = 0; oi < n_orders && path_left > 0; ++oi) {
    consume_path_candidate(diag, &path_left);
    const int mark = store_mark(*ws);
    int seg_count = 0;
    bool not_repr = false;
    bool built = build_axis_path_order(ws, ctx.reference, tgt, axis_orders[oi], nm, diag,
                                       &seg_count, &not_repr);
    if (built)
      built = clip_path_to_box(ctx, ws, seg_count, ctx.reference.slot.point(), cand.point(), diag);
    if (!built && store_full(*ws)) {
      note_error(diag, GenerationError::insufficient_capacity);
      *path_budget = path_left;
      return F::failure(GenerationError::insufficient_capacity);
    }
    if (built) {
      Fallible<bool, GenerationError> ev =
          evaluate_path(ctx, ws, seg_count, nullptr, out->w, nullptr, diag, count_publish);
      if (!ev.ok()) {
        *path_budget = path_left;  // ★ 消費済みの予算を書き戻す
        return F::failure(error_of_gen(ev));
      }
      if (ev.value()) {
        out->point.assign(cand.point());
        for (int i = 0; i < 3; ++i) out->defs[i] = ws->store.planes[def3[i]];  // ★ 値を写す
        *path_budget = path_left;
        return F::success(true);
      }
      store_rewind(ws, mark);
    } else {
      store_rewind(ws, mark);
      if (not_repr) {
        axis_repr_ok = false;
        break;
      }
    }
  }
  if (all_axis_defs && axis_repr_ok) {
    if (path_left > 0 && budget.basis_path_candidates > 0) {
      Fallible<bool, GenerationError> esc = try_reference_diagonal_escape(
          ctx, tgt, def3, ws, diag, out, &path_left, count_publish);
      *path_budget = path_left;
      if (!esc.ok()) return F::failure(error_of_gen(esc));
      if (esc.value()) return F::success(true);
    }
    if (path_left <= 0) note_reject(diag, RejectReason::budget_exhausted);
    *path_budget = path_left;
    return F::success(false);
  }
  for (int pr = 0; pr < 6 && path_left > 0; ++pr) {
    for (int ps = 0; ps < 6 && path_left > 0; ++ps) {
      int order_r[3], order_s[3];
      permutation_of(pr, order_r);
      permutation_of(ps, order_s);
      consume_path_candidate(diag, &path_left);
      const int mark = store_mark(*ws);
      int seg_count = 0;
      if (!build_path_in_box(ctx, ws, ctx.reference, tgt, order_r, order_s, diag, &seg_count)) {
        if (store_full(*ws)) {
          note_error(diag, GenerationError::insufficient_capacity);
          *path_budget = path_left;
          return F::failure(GenerationError::insufficient_capacity);
        }
        store_rewind(ws, mark);
        continue;
      }
      Fallible<bool, GenerationError> ev =
          evaluate_path(ctx, ws, seg_count, nullptr, out->w, nullptr, diag, count_publish);
      if (!ev.ok()) {
        *path_budget = path_left;  // ★ 消費済みの予算を書き戻す
        return F::failure(error_of_gen(ev));
      }
      if (!ev.value()) {
        store_rewind(ws, mark);
        continue;
      }
      // traced / no_crossing のどちらも out.w が伝播後の WNV である
      out->point.assign(cand.point());
      // ★ 定義 3 枚は【値】を呼出側所有の配列へ写して返す（store の索引は返さない）
      for (int i = 0; i < 3; ++i) out->defs[i] = ws->store.planes[def3[i]];
      *path_budget = path_left;
      return F::success(true);
    }
  }
  note_reject(diag, RejectReason::budget_exhausted);
  *path_budget = path_left;
  return F::success(false);
}

}  // namespace detail_a5g

inline Fallible<Completion, GenerationError> update_reference(
    const LocalContext& ctx, const Box& child, const CandidateBudget& budget, Workspace* ws,
    ReferenceResult* out, BudgetState* out_budget, GenerationDiagnostics* diag) {
  namespace d = detail_a5g;
  using F = Fallible<Completion, GenerationError>;
  diag_reset(diag);
  if (out_budget != nullptr) {
    out_budget->interior_left = budget.interior_candidates;
    out_budget->path_left = budget.path_candidates;
    out_budget->reference_left = budget.reference_candidates;
  }
  if (ws == nullptr || out == nullptr || out->defs == nullptr || out->w == nullptr ||
      !d::budget_sane(budget) || !d::context_sane(ctx, *ws)) {
    d::note_error(diag, GenerationError::invalid_input);
    return F::failure(GenerationError::invalid_input);
  }
  if (!d::capacity_ok(*ws, ctx.dim, 0)) {
    d::note_error(diag, GenerationError::insufficient_capacity);
    return F::failure(GenerationError::insufficient_capacity);
  }
  for (int i = 0; i < 3; ++i)
    if (child.lo[i] >= child.hi[i] || child.lo[i] < -kCoordLimitV ||
        child.lo[i] > kCoordLimitV || child.hi[i] < -kCoordLimitV ||
        child.hi[i] > kCoordLimitV) {
      d::note_error(diag, GenerationError::invalid_input);
      return F::failure(GenerationError::invalid_input);
    }
  for (int i = 0; i < 6; ++i)
    if (child.face[i] < 0 || child.face[i] >= ws->store.used) {
      d::note_error(diag, GenerationError::invalid_input);
      return F::failure(GenerationError::invalid_input);
    }

  // 1. 今の参照点が子箱に属し、入力面の上でなければそのまま維持する
  const HomogeneousPoint& cur = ctx.reference.slot.point();
  if (d::locate_in_box(cur, ws->store, child) <= 0 && !d::on_input_face(ctx, cur)) {
    for (int k = 0; k < ctx.dim; ++k) out->w[k] = ctx.w_ref[k];
    out->point.assign(cur);
    // ★ 維持でも同じ返却契約（値所有）で返す
    for (int i = 0; i < 3; ++i) out->defs[i] = ws->store.planes[ctx.reference.def[i]];
    d::bump(diag, diag == nullptr ? nullptr : &diag->published);
    return F::success(Completion::propagated);
  }

  d::Rng rng;
  d::rng_seed(&rng, budget.seed);
  int left = budget.reference_candidates;
  int path_left = budget.path_candidates;  // ★ 候補をまたいで持ち回す（満額へ戻さない）
  const int base_mark = d::store_mark(*ws);  // ★ 異常終了でもここへ戻す

  // 2. 射影候補（EMBER §4.2.2）。★ 有理参照では軸平面が表現できないことがある。
  if (left > 0) {
    left -= 1;
    const int mark = d::store_mark(*ws);
    int def3[3] = {-1, -1, -1};
    bool built = true;
    for (int axis = 0; axis < 3 && built; ++axis) {
      // 子箱の範囲外なら面へ寄せる（整数の軸平面）。範囲内なら今の座標を通す軸平面。
      const int lo_face = child.face[2 * axis + 1];
      const int hi_face = child.face[2 * axis];
      const int s_lo = classify(cur, ws->store.planes[lo_face]);
      const int s_hi = classify(cur, ws->store.planes[hi_face]);
      int at = -1;
      if (s_lo > 0) at = d::push_axis_plane(ws, axis, child.lo[axis], 1);
      else if (s_hi > 0) at = d::push_axis_plane(ws, axis, child.hi[axis], 1);
      else at = d::push_axis_plane_through(ws, cur, axis);
      if (at < 0) built = false; else def3[axis] = at;
    }
    if (!built) {
      if (d::store_full(*ws)) {  // ★ 枠切れは棄却ではなく容量不足
        d::note_error(diag, GenerationError::insufficient_capacity);
        if (out_budget != nullptr) {
          out_budget->reference_left = left;
          out_budget->path_left = path_left;
        }
        d::store_rewind(ws, base_mark);
        return F::failure(GenerationError::insufficient_capacity);
      }
      d::note_reject(diag, RejectReason::not_representable);
      d::store_rewind(ws, mark);
    } else {
      Fallible<bool, GenerationError> r =
          d::try_reference_candidate(ctx, child, budget, ws, def3, diag, out, &path_left);
      if (!r.ok()) {  // ★ 異常終了でも一時枠を回収し、消費済みの予算を返す
        const GenerationError ge = d::error_of_gen(r);
        if (out_budget != nullptr) {
          out_budget->reference_left = left;
          out_budget->path_left = path_left;
        }
        d::store_rewind(ws, base_mark);
        return F::failure(ge);
      }
      if (r.value()) {
        if (out_budget != nullptr) {
          out_budget->reference_left = left;
          out_budget->path_left = path_left;
        }
        d::store_rewind(ws, mark);  // ★ 返却は値所有なので、成功でも一時枠を回収する
        return F::success(Completion::propagated);
      }
      d::store_rewind(ws, mark);
    }
  }

  // 3. 子箱の中の整数候補列（seed と予算で有限に回す）
  while (left > 0 && path_left > 0) {
    left -= 1;
    const int mark = d::store_mark(*ws);
    int def3[3] = {-1, -1, -1};
    bool built = true;
    for (int axis = 0; axis < 3 && built; ++axis) {
      const std::int64_t span = child.hi[axis] - child.lo[axis] + 1;
      const std::uint64_t u = d::rng_next(&rng);
      const std::int64_t v =
          child.lo[axis] + static_cast<std::int64_t>(u % static_cast<std::uint64_t>(span));
      const int at = d::push_axis_plane(ws, axis, v, 1);
      if (at < 0) built = false; else def3[axis] = at;
    }
    if (!built) {
      if (d::store_full(*ws)) {  // ★ 同上
        d::note_error(diag, GenerationError::insufficient_capacity);
        if (out_budget != nullptr) {
          out_budget->reference_left = left;
          out_budget->path_left = path_left;
        }
        d::store_rewind(ws, base_mark);
        return F::failure(GenerationError::insufficient_capacity);
      }
      d::note_reject(diag, RejectReason::not_representable);
      d::store_rewind(ws, mark);
      continue;
    }
    Fallible<bool, GenerationError> r =
        d::try_reference_candidate(ctx, child, budget, ws, def3, diag, out, &path_left);
    if (!r.ok()) {
      const GenerationError ge = d::error_of_gen(r);
      if (out_budget != nullptr) {
        out_budget->reference_left = left;
        out_budget->path_left = path_left;
      }
      d::store_rewind(ws, base_mark);
      return F::failure(ge);
    }
    if (r.value()) {
      if (out_budget != nullptr) {
        out_budget->reference_left = left;
        out_budget->path_left = path_left;
      }
      d::store_rewind(ws, mark);  // ★ 同上（成功・失敗で scratch の扱いを揃える）
      return F::success(Completion::propagated);
    }
    d::store_rewind(ws, mark);
  }
  if (out_budget != nullptr) {
    out_budget->reference_left = left;
    out_budget->path_left = path_left;
  }
  d::note_reject(diag, RejectReason::budget_exhausted);
  return F::success(Completion::exhausted);
}


}  // namespace ember

#endif  // EMBER_GENERATE_HPP
