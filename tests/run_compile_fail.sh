#!/usr/bin/env bash
# EA-12(a): 縮小変換のコンパイル失敗と、その負の対照。
# 停止理由の識別: 失敗側の診断に当該 static_assert のメッセージが含まれることまで確認する
#（無関係なエラーで落ちた場合を合格にしない）。
# 縮小は 2 種: 251->128（肢数も減る）と 251->250（同じ 4 肢内。CR-3）。
set -u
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
echo "compile_fail 試験: OK（2 種の縮小の失敗理由と負の対照を確認）"
exit 0
