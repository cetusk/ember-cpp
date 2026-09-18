#ifndef EMBER_TOOL_FP_GUARD_HPP
#define EMBER_TOOL_FP_GUARD_HPP

// ---- FP 実行条件の確認（TOOL_DESIGN_PLAN 版8 §6.3）----------------------------
//
// ★ 確認する位置は【プログラムの入口】である。CLI 引数の strtod と OBJ の strtod を含む、
//   最初の対象 FP 処理より【前】に行う。量子化の直前では遅すぎる。
// ★ 非トラップの前提も、算術のプローブより前に成立させる（SPEC.md:50）。
// ★ これは【量子化という新しい FP 経路】に対する確認である。
//   コアの「FP を明示的に無効にした整数経路」へ実行時プローブを新設するものではない。
// ★ 検出できること／できないことを分けて書く（§6.3）。
//     検出する : 丸め方向が最近接でない / FTZ・DAZ が有効
//     検出しない: 縮約（ビルド条件で止める）、x87 拡張精度、再結合・逆数置換などの非準拠最適化

#include <cfenv>
#include <cmath>

namespace ember_tool {

enum class FpEnvError : unsigned char { ok = 0, rounding_not_nearest, subnormal_flushed };

// 丸め方向が最近接であること。★ fegetround が使える処理系ではそれを見る。
// ★ 加えて、値そのもので確かめる（マクロだけを信用しない）。
inline bool rounding_is_nearest() {
#if defined(FE_TONEAREST)
  if (std::fegetround() != FE_TONEAREST) return false;
#endif
  // ★ 片側だけでは足りない（1 + 2^-53 == 1 は 0 方向・-inf 方向でも真）。両側を見る。
  volatile double one = 1.0;
  volatile double eps = 0x1p-53;
  const double up = one + eps;      // 上方向丸めなら 1 + 2^-52 になる
  if (up != 1.0) return false;
  volatile double one2 = 1.0;
  volatile double eps2 = 0x1p-54;
  const double down = one2 - eps2;  // 下方向・0 方向丸めなら 1 - 2^-53 になる
  return down == 1.0;
}

// FTZ / DAZ が無効であること。★ p - o が非正規化数になり得るので、有効だと整数座標が変わる。
inline bool subnormals_preserved() {
  volatile double tiny = 0x1p-1022;  // 最小の正規化数
  volatile double half = 0.5;
  const double sub = tiny * half;    // 非正規化数（FTZ が有効なら 0 になる）
  if (sub == 0.0) return false;
  volatile double s2 = sub;
  const double back = s2 + 0.0;      // DAZ が有効なら 0 として扱われる
  return back != 0.0;
}

inline FpEnvError check_fp_environment() {
  if (!rounding_is_nearest()) return FpEnvError::rounding_not_nearest;
  if (!subnormals_preserved()) return FpEnvError::subnormal_flushed;
  return FpEnvError::ok;
}

inline const char* name_of(FpEnvError e) {
  switch (e) {
    case FpEnvError::ok: return "ok";
    case FpEnvError::rounding_not_nearest: return "rounding_not_nearest";
    case FpEnvError::subnormal_flushed: return "subnormal_flushed";
  }
  return "unknown";
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_FP_GUARD_HPP
