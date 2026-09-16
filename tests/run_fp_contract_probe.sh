#!/usr/bin/env bash
# 積和の単一丸め（縮約）の異常対照。★ 別ビルドと実行の許可が要る。既定の試験には入れない。
#
# 使い方: bash tests/run_fp_contract_probe.sh <CXX> <SRC_DIR>
#
# ★ 縮約が実際に起きるには【最適化も要る】。この台本が使う条件を固定して明示する:
#     -O2 -ffp-contract=fast -mfma
#   （最適化なしでは縮約されないことがあり、そのときは「対照不成立」であって非対応ではない）
#
# 終了値:
#   0  … 縮約のあるビルドでプローブが偽を返した（＝検出できた）
#   11 … **原因未確定の対照不成立**（プローブが真のまま／異常終了／縮約が起きたか不明）
#   20 … skip: 縮約用の【オプションが使えない】ことを、素のビルドとの差で確かめた場合だけ
#   1  … FAIL: 素のビルドが通らない等、製品側の問題
#   2  … 使い方の誤り（引数の個数）
set -u
if [ $# -ne 2 ]; then
  echo "usage: $0 <CXX> <SRC_DIR>"
  exit 2
fi
CXX="$1"
SRC_DIR="$2"
if ! TMP="$(mktemp -d)"; then
  echo "対照不成立（原因未確定）: 一時ディレクトリを作れない"
  exit 11
fi
trap 'rm -rf "$TMP"' EXIT

src="$SRC_DIR/tests/fp_contract_probe.cpp"
inc="$SRC_DIR/src"

# 0. まず【素の条件】で通ることを確かめる。ここが落ちるなら製品側の問題である。
if ! "$CXX" -std=c++17 -I "$inc" -O2 "$src" -o "$TMP/plain" 2> "$TMP/plain.log"; then
  echo "FAIL: 素の条件（-O2 のみ）でビルドできない。縮約の可否とは無関係の問題である"
  cat "$TMP/plain.log"
  exit 1
fi

# 0b. ★ 陽性対照: 縮約【なし】ならプローブは真（11）を返すはず。
#     ここを確かめないと、検出器が常に偽を返す壊れ方を「検出できた」と誤って合格にしてしまう。
"$TMP/plain"
plain_code=$?
if [ "$plain_code" -ne 11 ]; then
  echo "対照不成立（原因未確定）: 縮約なしのビルドでプローブが真を返さない（終了値 $plain_code）"
  echo "  検出器そのものが働いていない恐れがある"
  exit 11
fi

# 1. 縮約を有効にしてビルドする。★ 素が通って【これだけ】落ちるなら、オプション非対応と断定できる。
if ! "$CXX" -std=c++17 -I "$inc" -O2 -ffp-contract=fast -mfma "$src" -o "$TMP/fpc" \
     2> "$TMP/build.log"; then
  echo "skip: 素の条件は通るが -ffp-contract=fast -mfma が使えない（対照を実行できない）"
  cat "$TMP/build.log"
  exit 20
fi

# 2. 実行する。★ SIGILL だけで「FMA 非対応」と断定しない（原因未確定の不成立として扱う）。
"$TMP/fpc"
code=$?
case "$code" in
  10) echo "OK: 縮約のあるビルドで probe_no_single_rounding が偽を返した（検出できた）"
      exit 0;;
  11) echo "対照不成立（原因未確定）: プローブが真のまま。縮約が起きなかったのか、"
      echo "  検出器が働かなかったのかは、この台本では区別できない"
      exit 11;;
  *)  echo "対照不成立（原因未確定）: 想定外の終了値 $code（異常終了を skip にも FAIL にも寄せない）"
      exit 11;;
esac
