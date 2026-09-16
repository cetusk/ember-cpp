#!/usr/bin/env bash
# EA-12(a): 縮小変換のコンパイル失敗と、その負の対照。
# 停止理由の識別: 失敗側の診断に当該 static_assert のメッセージが含まれることまで確認する
#（無関係なエラーで落ちた場合を合格にしない）。
# 縮小は 2 種: 251->128（肢数も減る）と 251->250（同じ 4 肢内。CR-3）。
set -u
if [ $# -ne 2 ]; then
  echo "usage: $0 <CXX> <SRC_DIR>"
  exit 2
fi
CXX="$1"
SRC_DIR="$2"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

inc="$SRC_DIR/src"
expect_fail() {
  local src="$1" tag="$2"
  if "$CXX" -std=c++17 -c "$src" -I "$inc" -o "$TMP/$tag.o" 2> "$TMP/$tag.log"; then
    echo "FAIL: $src が誤ってコンパイルできた"
    exit 1
  fi
  if ! grep -q "narrowing BoundedInt conversion is forbidden" "$TMP/$tag.log"; then
    echo "FAIL: $src の診断に期待した static_assert メッセージが無い（別理由の失敗を合格にしない）"
    cat "$TMP/$tag.log"
    exit 1
  fi
}

expect_fail "$SRC_DIR/tests/compile_fail/narrowing_fail.cpp" fail1
expect_fail "$SRC_DIR/tests/compile_fail/narrowing_fail_same_limbs.cpp" fail2

# 負の対照: 正しい幅ならコンパイルできる
if ! "$CXX" -std=c++17 -c "$SRC_DIR/tests/compile_fail/narrowing_ok.cpp" -I "$inc" -o "$TMP/ok.o" \
     2> "$TMP/ok.log"; then
  echo "FAIL: narrowing_ok.cpp がコンパイルできない"
  cat "$TMP/ok.log"
  exit 1
fi
# ---- A5 の静的 FP ゲート（SPEC 版0.12・草案 §15.2）----------------------------
#
# ★ 受入表の言い方を固定する: 「コンパイル成功を期待」と「指定診断によるコンパイル失敗を期待」。
#   用語（正の対照 / 負の対照）だけを合否の根拠にしない。
# ★ 失敗の理由は【製品固有の #error 文】で照合する（旗名だけだと、未対応オプションの診断に
#   同じ旗名が含まれた場合も合格になってしまう）。
gate_src="$SRC_DIR/tests/compile_fail/fp_gate_include.cpp"

# 1. コンパイル成功を期待する（準拠構成）。
#    ★ 既定の旗で通ることは strict ビルドの認定ではない。縮約の禁止などのビルド条件は別に要る。
if ! "$CXX" -std=c++17 -ffp-contract=off -c "$gate_src" -I "$inc" -o "$TMP/gate_ok.o" \
     2> "$TMP/gate_ok.log"; then
  echo "FAIL: 準拠構成（-ffp-contract=off）で fp_gate_include.cpp がコンパイルできない"
  cat "$TMP/gate_ok.log"
  exit 1
fi

# 2. 指定診断によるコンパイル失敗を期待する（製品固有の文言まで照合する）
gate_expect_fail() {
  local flag="$1" tag="$2" msg="$3"
  if "$CXX" -std=c++17 "$flag" -c "$gate_src" -I "$inc" -o "$TMP/$tag.o" 2> "$TMP/$tag.log"; then
    echo "FAIL: $flag を付けても通ってしまった（静的ゲートが効いていない）"
    exit 1
  fi
  if ! grep -qF "$msg" "$TMP/$tag.log"; then
    echo "FAIL: $flag の診断に ember 固有の #error 文が無い（別理由の失敗を合格にしない）"
    cat "$TMP/$tag.log"
    exit 1
  fi
}

# 3. マクロで表されるかを見る補助。
#    ★ 前処理の【終了値を先に確かめて】から判定する（前処理そのものの失敗を
#      「マクロが無い」と取り違えると、検出できない条件を黙って skip してしまう）。
macro_defined() {
  local flag="$1" macro="$2" tag="$3"
  if ! "$CXX" -dM -E -x c++ "$flag" /dev/null > "$TMP/$tag.mac" 2> "$TMP/$tag.macerr"; then
    echo "FAIL: 前処理そのものが失敗した（$flag）。skip と区別する"
    cat "$TMP/$tag.macerr"
    exit 1
  fi
  # ★ 値まで見る（値 0 の定義を「定義あり」と取り違えない。製品は #if defined(X) && X で判定する）
  grep -qE "define[[:space:]]+$macro[[:space:]]+[1-9]" "$TMP/$tag.mac"
}

gate_expect_fail "-ffast-math" gate_fast \
  "ember: -ffast-math 系のビルドは strict binary64 契約に反する"
gate_expect_fail "-ffinite-math-only" gate_finite \
  "ember: -ffinite-math-only は非有限の検査を消すため使えない"

gate_count=2
if macro_defined "-fno-signed-zeros" "__NO_SIGNED_ZEROS__" m_szero; then
  gate_expect_fail "-fno-signed-zeros" gate_szero \
    "ember: -fno-signed-zeros は符号付き零の契約に反する"
  gate_count=$((gate_count + 1))
else
  echo "注記: この処理系は -fno-signed-zeros を定義済みマクロで表さない（静的には弾けない。未検証）"
fi
if macro_defined "-freciprocal-math" "__RECIPROCAL_MATH__" m_recip; then
  gate_expect_fail "-freciprocal-math" gate_recip \
    "ember: -freciprocal-math は除算を逆数乗算へ置き換えるため使えない"
  gate_count=$((gate_count + 1))
else
  echo "注記: この処理系は -freciprocal-math を定義済みマクロで表さない（静的には弾けない。未検証）"
fi

echo "compile_fail 試験: OK（縮小 2 種 ＋ FP 静的ゲート ${gate_count} 種の固有診断と、成功側の対照を確認）"
exit 0
