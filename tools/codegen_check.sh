#!/usr/bin/env bash
# C4: 生成コード確認の【材料収集】（BENCH_SPEC 版2.3 §5.5、BENCH_REVIEW CG-1〜CG-3・§13 対応）。
#
# ★ 対象ベンチを【実行しない】。逆アセンブルとファイル検査だけを行う（CG-1）。
# ★ 出力先は新規ディレクトリーのみ。既存を削除も上書きもしない（CG-2）。
# ★ すべての外部コマンドの結果は【独立した代入】で受け、終了コードを【親シェルで】判定する（CG-3）。
#    さらに §13-2 に従い、**開いた後の書込み失敗**も検出する:
#      出力は変数に組み立て、1 回で書き、**書込み後のバイト数を期待値と照合**する。
#      表示の打切りは外部コマンドを使わないが、**失敗経路が無いわけではない**
#      （read/printf も失敗し得る。§14-2）。組み立てが欠けた後で期待長を決めると
#      保存後のサイズ照合では検出できない。この限界は記録に明記する。
# ★ 抽出（§13-1）: run_loop だけでなく、計時領域（bench::Counters::measure の実体）・
#    run_throughput・t_op*/c_op*/c_min・main を対象にする。
#    抽出が空なら、そこから数えた値は 0 ではなく **「未評価(N/A)」** と表示する。
# ★ 合否は判定しない。判定は人が行い、NOTE-template.md を埋めて記録にする。
#
# 使い方:
#   tools/codegen_check.sh <ベンチのバイナリ> <出力ディレクトリー（新規）> [構成ログ]
#                          [--disasm=<保存済み逆アセンブル>] [--inject=K]
#     --disasm を渡すと **再逆アセンブルを省き**、その保存物を入力にする（§13-1）。
#     --inject=grep_error|stat_error|write_error|short_write は収集器自身の負の対照用。
#
# 終了コード: 0=材料をすべて集めた / 90=前提の問題 / 91=収集の失敗
set -u
export LC_ALL=C   # ${#var} をバイト数として扱い、stat のバイト数と比較できるようにする

INJECT=""
DISASM_IN=""
ARGS=()
for a in "$@"; do
  case "$a" in
    --inject=*)  INJECT="${a#--inject=}" ;;
    --disasm=*)  DISASM_IN="${a#--disasm=}" ;;
    *)           ARGS+=("$a") ;;
  esac
done

fail() { echo "[収集失敗] $*" >&2; exit 91; }
pre()  { echo "[前提の問題] $*" >&2; exit 90; }

BIN="${ARGS[0]:?ベンチのバイナリを指定}"
OUT="${ARGS[1]:?出力ディレクトリー（新規）を指定}"
CFGLOG="${ARGS[2]:-}"

# ---- 外部コマンドは独立代入で受け、親で判定する（CG-3）----------------------
RC_LAST=0
CAP=""
capture() { CAP="$("$@" 2>/dev/null)"; RC_LAST=$?; return 0; }
search()  { capture grep "$@"
            if [ "$RC_LAST" -ge 2 ]; then fail "検索に失敗しました（grep rc=$RC_LAST）: $*"; fi
            return 0; }

# 表示の打切りは bash だけで行う（外部プロセスは使わない）。
# ★ ただし read/printf も失敗し得るため「失敗経路が無い」とは言えない（§14-2）。
first_lines() {
  local s="$1" n="$2" i=0 line
  [ -z "$s" ] && return 0
  while IFS= read -r line; do
    if [ "$i" -ge "$n" ]; then printf '…（以下省略）\n'; return 0; fi
    printf '%s\n' "$line"
    i=$((i + 1))
  done <<< "$s"
  return 0
}

# 書込み: 1 回で書き、**書込み後のバイト数を照合**する（開いた後の失敗も検出。§13-2）
write_checked() {
  local path="$1" content="$2" want got
  want=${#content}
  # 負の対照。★ これは【短縮した文字列によるサイズ不一致】の検査であり、
  #   実 I/O の部分書込みや書込みエラーを注入した試験ではない（§14-2）。
  if [ "$INJECT" = "short_write" ]; then content="${content:0:10}"; fi
  printf '%s' "$content" > "$path" || fail "書込みに失敗しました: $path"
  capture stat -c %s "$path"
  [ "$RC_LAST" -eq 0 ] || fail "書込み後のサイズを取れません: $path"
  got="$CAP"
  [ "$got" = "$want" ] || fail "書込みが不完全です: $path（$got バイト / 期待 $want バイト）"
}

[ -f "$BIN" ] || pre "バイナリがありません: $BIN"
[ -r "$BIN" ] || pre "バイナリを読めません: $BIN"
for t in objdump c++filt sha256sum stat date awk; do
  command -v "$t" > /dev/null || pre "$t がありません"
done
if [ -n "$DISASM_IN" ]; then
  [ -f "$DISASM_IN" ] || pre "保存済み逆アセンブルがありません: $DISASM_IN"
  [ -r "$DISASM_IN" ] || pre "保存済み逆アセンブルを読めません: $DISASM_IN"
fi

# ---- 出力先: 新規ディレクトリーのみ ----------------------------------------
[ -L "$OUT" ] && pre "出力先がシンボリックリンクです: $OUT"
[ -e "$OUT" ] && pre "出力先が既に存在します（削除も上書きもしません）: $OUT"
capture dirname "$OUT"; [ "$RC_LAST" -eq 0 ] || pre "出力先の親を求められません"
OUT_PARENT="$CAP"
[ -d "$OUT_PARENT" ] || pre "出力先の親がありません: $OUT_PARENT"
[ -w "$OUT_PARENT" ] || pre "出力先の親に書けません: $OUT_PARENT"
mkdir "$OUT" || pre "出力先を作成できません（競合の可能性）: $OUT"

WRITE_DIR="$OUT"
[ "$INJECT" = "write_error" ] && WRITE_DIR="$OUT/no-such-subdir"

# ---- 主たる識別情報 ---------------------------------------------------------
capture date -u +%Y-%m-%dT%H:%M:%SZ; [ "$RC_LAST" -eq 0 ] || fail "date に失敗しました"
NOW="$CAP"
capture sha256sum "$BIN"; [ "$RC_LAST" -eq 0 ] || fail "バイナリのハッシュを取れません"
BIN_HASH="$CAP"
STAT_TARGET="$BIN"
[ "$INJECT" = "stat_error" ] && STAT_TARGET="$OUT/no-such-file-for-injection"
capture stat -c %s "$STAT_TARGET"; [ "$RC_LAST" -eq 0 ] || fail "サイズを取れません: $STAT_TARGET"
BIN_SIZE="$CAP"
capture stat -c %y "$STAT_TARGET"; [ "$RC_LAST" -eq 0 ] || fail "更新時刻を取れません: $STAT_TARGET"
BIN_MTIME="$CAP"

FP_LINE="（未取得。構成ログを第 3 引数で渡すと読み取ります）"
CFG_HASH=""
if [ -n "$CFGLOG" ]; then
  if [ -r "$CFGLOG" ]; then
    capture sha256sum "$CFGLOG"; [ "$RC_LAST" -eq 0 ] || fail "構成ログのハッシュを取れません"
    CFG_HASH="$CAP"
    search -m1 "指紋" "$CFGLOG"
    if [ "$RC_LAST" -eq 0 ]; then FP_LINE="$CAP"; else FP_LINE="（構成ログに指紋の行がありません）"; fi
  else
    FP_LINE="（構成ログを読めません: $CFGLOG）"
  fi
fi

IDENT="== C4 の材料収集 $NOW
== ★ 対象ベンチは【実行していない】。逆アセンブルとファイル検査のみ。"
[ -n "$INJECT" ] && IDENT="$IDENT
== ★ 負の対照の注入: $INJECT"
[ -n "$DISASM_IN" ] && IDENT="$IDENT
== 入力: 保存済み逆アセンブルを再利用（再逆アセンブルしない）: $DISASM_IN"
IDENT="$IDENT

-- 主たる識別情報
$BIN_HASH
サイズ: $BIN_SIZE バイト
更新時刻: $BIN_MTIME

-- 指紋（補助識別子。構成ログから読み取る。ベンチは起動しない）"
[ -n "$CFG_HASH" ] && IDENT="$IDENT
構成ログ: $CFGLOG
$CFG_HASH"
IDENT="$IDENT
$FP_LINE

※ 指紋は構成時に作られ陳腐化し得る。対応の主たる根拠はバイナリの SHA-256。
"
write_checked "$WRITE_DIR/00-identity.txt" "$IDENT"

# ---- 逆アセンブル（保存物があれば再利用。§13-1） ---------------------------
DISASM="$OUT/10-disasm.txt"
if [ -n "$DISASM_IN" ]; then
  capture sha256sum "$DISASM_IN"; [ "$RC_LAST" -eq 0 ] || fail "入力逆アセンブルのハッシュを取れません"
  DISASM_IN_HASH="$CAP"
  cp "$DISASM_IN" "$DISASM" || fail "入力逆アセンブルを複製できません"
  capture sha256sum "$DISASM"; [ "$RC_LAST" -eq 0 ] || fail "複製後のハッシュを取れません"
  DISASM_COPY_HASH="$CAP"
  # 入力・複製後のハッシュを記録に追記する（BENCH_REVIEW §14-1）
  write_checked "$OUT/01-disasm-provenance.txt" "== 入力逆アセンブルの由来
入力: $DISASM_IN
$DISASM_IN_HASH
複製後: $DISASM
$DISASM_COPY_HASH
対象バイナリ:
$BIN_HASH
※ 再逆アセンブルはしていない。上の 2 つのハッシュが一致することを確認すること。
"
else
  objdump -d --no-show-raw-insn "$BIN" > "$OUT/10-disasm.raw" || fail "objdump に失敗しました"
  [ -s "$OUT/10-disasm.raw" ] || fail "逆アセンブルが空です"
  c++filt < "$OUT/10-disasm.raw" > "$DISASM" || fail "c++filt に失敗しました"
  rm -f "$OUT/10-disasm.raw" || fail "中間ファイルを削除できません"
fi
[ -s "$DISASM" ] || fail "逆アセンブルが空です"

SEARCH_SRC="$DISASM"
[ "$INJECT" = "grep_error" ] && SEARCH_SRC="$OUT/no-such-file-for-injection"

# ---- 抽出: 計時領域から API までの経路を追えるようにする（§13-1） ----------
# 対象の見出しパターン（部分一致）
EXTRACT_PAT='run_loop|run_throughput|Counters::measure|::t_op|::c_op|::c_min|^main$|<main>'
awk -v pat="$EXTRACT_PAT" '
  /^[0-9a-f]+ <.*>:/ {
    name = $0; sub(/^[0-9a-f]+ </, "", name); sub(/>:$/, "", name)
    inblk = (name ~ pat) ? 1 : 0
    if (inblk) print "\n===== " name " ====="
  }
  inblk { print }
' "$DISASM" > "$OUT/20-regions.txt" || fail "領域の抽出に失敗しました"

search -c -E "^===== " "$OUT/20-regions.txt"; N_REGIONS="$CAP"
REGIONS_EMPTY=0
[ ! -s "$OUT/20-regions.txt" ] && REGIONS_EMPTY=1

# 抽出が空なら、そこから数えた値は 0 ではなく「未評価(N/A)」（§13-1）
if [ "$REGIONS_EMPTY" -eq 1 ]; then
  N_IMUL="未評価(N/A)"; N_MULX="未評価(N/A)"; N_ADC="未評価(N/A)"
else
  search -c "imul" "$OUT/20-regions.txt"; N_IMUL="$CAP"
  search -c "mulx" "$OUT/20-regions.txt"; N_MULX="$CAP"
  search -c "adc"  "$OUT/20-regions.txt"; N_ADC="$CAP"
fi

search -E "^===== " "$OUT/20-regions.txt"; REGION_NAMES="$CAP"; REGION_RC="$RC_LAST"
search -E "<(ember::)?(plane_from_points|are_planes_parallel|evaluate_at_integer_point|intersect_3_planes|classify)" "$SEARCH_SRC"
SYMS="$CAP"; SYMS_RC="$RC_LAST"
search -nE "call[[:space:]]+\*" "$OUT/20-regions.txt"; INDIRECT="$CAP"; INDIRECT_RC="$RC_LAST"
search -nE "g_sink" "$DISASM"; SINK="$CAP"; SINK_RC="$RC_LAST"

EV="== 以下は【証拠の候補】であり、これ自体は確認の結論ではない
== 抜粋が空でも「無い」とは限らない（インライン化・記号の消失・命名の違い）
== 未一致（検索 rc=1）とエラー（rc>=2）は区別している。エラーなら収集自体が失敗する。
== ★ 命令の出現数は【抽出領域全体の合計】であり、演算ごとの命令数でも実行回数でもない。
== ★ 書込みはサイズ照合まで行うが、文字列組み立て（read/printf）の失敗は検出できない。
== 追うべき経路（§13-1）:
     計時領域（Counters::measure の実体） → 反復ループ（run_throughput/run_loop）
     → t_op*<false> → API 本体／インライン算術 → 全成分の畳込み → sink
   ★ main の事前検証や非計時経路を、計時中の API 評価の証拠にしない。

-- 抽出した領域（$N_REGIONS 件、検索 rc=$REGION_RC）
$(first_lines "$REGION_NAMES" 40)

-- 対象 API のシンボル（インライン化されていれば出ない。検索 rc=$SYMS_RC）
$(first_lines "$SYMS" 40)

-- 間接呼出し（抽出領域内。検索 rc=$INDIRECT_RC）
$(first_lines "$INDIRECT" 20)

-- 命令の出現数（抽出領域内。抽出が空なら未評価）
  imul: $N_IMUL / mulx: $N_MULX / adc: $N_ADC

-- sink（g_sink）への参照（検索 rc=$SINK_RC）
$(first_lines "$SINK" 10)
"
write_checked "$OUT/30-evidence.txt" "$EV"

NOTE='# C4 生成コード確認の記録（人が埋める）

## 対象（主たる識別情報）

- バイナリ SHA-256: <00-identity.txt から転記>
- ビルド条件: <構成・フラグ・コンパイラと版・構成の実行時刻>
- ベンチの指紋（補助識別子）: <構成ログから転記>

## 追った経路（§13-1）

計時領域（Counters::measure） → 反復ループ → t_op*<false> → API 本体 → 全成分の畳込み → sink

| 段 | 確認した内容 | 根拠（アドレス・命令） |
|---|---|---|
| 計時領域 | | |
| 反復ループ | | |
| t_op*<false> | | |
| API 本体 | | |
| 全成分の畳込み | | |
| sink | | |

## 演算ごと（機械の抜粋を貼るだけにしない）

| 演算 | API 本体がループ内にあるか | 全出力の計算が残っているか | 簡約・移動が無いか | sink 書き込み |
|---|---|---|---|---|
| B-OP1 | | | | |
| B-OP2 | | | | |
| B-OP3 | | | | |
| B-OP4 | | | | |
| B-OP5 | | | | |

## テンプレート化・ループ分離の影響

- 計時版（Count=false）で計数が消えているか:
- 間接呼出しは残っているか / インライン化されたか:
- run_loop の分離でループ構造が変わっていないか:

## 確認できなかったこと

-

## 署名

- 確認者:
- 日時（UTC）:
'
write_checked "$OUT/NOTE-template.md" "$NOTE"

echo "材料を集めました: $OUT"
echo "  収集物: 00-identity.txt / 10-disasm.txt / 20-regions.txt / 30-evidence.txt / NOTE-template.md"
echo "  ★ 対象ベンチは実行していません。"
echo "  ★ 判定は人が行い、NOTE-template.md を埋めて記録にしてください。"
exit 0
