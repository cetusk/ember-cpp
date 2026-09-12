#!/usr/bin/env bash
# A0 変異試験（CODE_REVIEW §4 の証拠要件、RR-1 の判定器修正、F-1・F-2 の修正を反映）。
#
# 使い方:
#   tests/run_mutation_tests.sh <出力ディレクトリー> [CXX]   通常の変異試験
#   tests/run_mutation_tests.sh --self-check                 判定器・出力先検査の自己診断
#   tests/run_mutation_tests.sh --negative-controls [CXX]    本番経路の負の対照（F-1・F-2）
#
# ★ 安全性（F-2）: 本スクリプトは【自身が mktemp で作った作業領域以外を一切削除しない】。
#    出力先は「存在しない」か「空のディレクトリー」だけを受け付け、非空・シンボリックリンク・
#    通常ファイルは拒否する。古いログの再利用は「非空を拒否する」ことで防ぐ。
#
# ★ 判定（RR-1）: 「終了コードが非零なら kill」は誤り。構成失敗・ビルド失敗・起動失敗・
#    診断のない異常終了はすべて【基盤エラー】であって検出ではない。kill には次をすべて要求する:
#      (1) 構成成功 (2) ビルド成功 (3) シグナルでない終了 (4) 終了コード 1（試験由来）
#      (5) 末尾の集計行 `failures = N` が存在し N > 0
#      (6) その変異に対して【期待する検出箇所】がログに現れる
#
# ★ 失敗の伝播（F-1）: pipefail を有効にし、パイプを使う出力は避け、自己診断・証拠保存・
#    編集・復元・diff の終了コードをその場で確認して直ちに止める。
set -u
set -o pipefail

# ---- 判定器（RR-1）。純関数として切り出し、自己診断で負の対照を回す -------------

# classify_outcome <configure_rc> <build_rc> <run_rc> <log> <expect_regex>
#   出力: "KILLED" / "SURVIVED" / "INFRA:<理由>"
classify_outcome() {
  local crc="$1" brc="$2" rrc="$3" log="$4" expect="$5"
  [ "$crc" -ne 0 ] && { echo "INFRA:configure"; return; }
  [ "$brc" -ne 0 ] && { echo "INFRA:build"; return; }
  # bash は「シグナルで死んだ子」を 128+signo で返す。126/127 は起動不能。
  [ "$rrc" -ge 126 ] && [ "$rrc" -le 127 ] && { echo "INFRA:launch"; return; }
  [ "$rrc" -gt 128 ] && { echo "INFRA:abnormal_signal"; return; }
  [ -f "$log" ] || { echo "INFRA:no_log"; return; }
  local summary
  summary="$(grep -E '^failures = [0-9]+$' "$log" | tail -1)" || true
  [ -z "$summary" ] && { echo "INFRA:no_summary"; return; }
  local n="${summary##* }"
  if [ "$rrc" -eq 0 ]; then
    [ "$n" -eq 0 ] && { echo "SURVIVED"; return; }
    echo "INFRA:inconsistent_zero_rc"; return
  fi
  if [ "$rrc" -eq 1 ]; then
    [ "$n" -le 0 ] && { echo "INFRA:inconsistent_nonzero_rc"; return; }
    if ! grep -Eq "$expect" "$log"; then echo "INFRA:unexpected_detection"; return; fi
    echo "KILLED"; return
  fi
  echo "INFRA:unexpected_rc_$rrc"
}

# ---- 出力先の検査（F-2）。削除は一切しない ------------------------------------

# validate_output_dir <path>
#   出力: "OK:create" / "OK:empty" / "REJECT:<理由>"
#   ★ 「空である」と確認できたときだけ受理する。列挙できない場合は【空とみなさず拒否】する
#     （§14.1。書込・探索は可能でも一覧を読めない出力先で既存ログを上書きしないため）。
validate_output_dir() {
  local p="$1"
  [ -z "$p" ] && { echo "REJECT:empty_path"; return; }
  # シンボリックリンクは実体が何であれ拒否（リンク先を書き換える事故を防ぐ）
  [ -L "$p" ] && { echo "REJECT:symlink"; return; }
  if [ ! -e "$p" ]; then
    local parent; parent="$(dirname "$p")"
    [ -d "$parent" ] || { echo "REJECT:parent_missing"; return; }
    [ -w "$parent" ] || { echo "REJECT:parent_not_writable"; return; }
    echo "OK:create"; return
  fi
  [ -d "$p" ] || { echo "REJECT:not_a_directory"; return; }
  [ -w "$p" ] || { echo "REJECT:not_writable"; return; }
  [ -x "$p" ] || { echo "REJECT:not_searchable"; return; }
  [ -r "$p" ] || { echo "REJECT:not_readable"; return; }   # 一覧を読めない = 空と判定できない
  # 非空は拒否する（削除しない）。find の終了コードを保持し、列挙失敗は空と扱わない。
  local n rc
  n="$(find "$p" -mindepth 1 -maxdepth 1 -print -quit 2>/dev/null)"
  rc=$?
  [ "$rc" -ne 0 ] && { echo "REJECT:scan_failed"; return; }
  [ -n "$n" ] && { echo "REJECT:not_empty"; return; }
  echo "OK:empty"
}

# ---- 自己診断: 判定器と出力先検査の負の対照（実ビルドを伴わない） --------------

self_check() {
  local err=0 tmp
  # 試験用フック: 本番経路で「自己診断の失敗が実行を止めるか」を検査するために使う（F-1）
  if [ "${EMBER_MUTATION_SELFTEST_FORCE_FAIL:-0}" = "1" ]; then
    echo "SELF-CHECK FAIL: 試験用フック EMBER_MUTATION_SELFTEST_FORCE_FAIL により強制失敗"
    return 1
  fi
  tmp="$(mktemp -d)" || { echo "SELF-CHECK FAIL: mktemp"; return 1; }

  printf 'CHECK FAIL x.cpp:1: got == want\nfailures = 3\n' > "$tmp/detect.log" || err=1
  printf 'failures = 0\n' > "$tmp/green.log" || err=1
  printf 'CHECK FAIL x.cpp:1: something else\nfailures = 2\n' > "$tmp/other.log" || err=1
  printf 'partial output without summary\n' > "$tmp/partial.log" || err=1
  local cases=(
    "1   0   0   $tmp/detect.log  got.==.want  INFRA:configure"
    "0   1   0   $tmp/detect.log  got.==.want  INFRA:build"
    "0   0   127 $tmp/detect.log  got.==.want  INFRA:launch"
    "0   0   134 $tmp/detect.log  got.==.want  INFRA:abnormal_signal"
    "0   0   1   $tmp/missing.log got.==.want  INFRA:no_log"
    "0   0   1   $tmp/partial.log got.==.want  INFRA:no_summary"
    "0   0   1   $tmp/other.log   got.==.want  INFRA:unexpected_detection"
    "0   0   0   $tmp/detect.log  got.==.want  INFRA:inconsistent_zero_rc"
    "0   0   1   $tmp/green.log   got.==.want  INFRA:inconsistent_nonzero_rc"
    "0   0   0   $tmp/green.log   got.==.want  SURVIVED"
    "0   0   1   $tmp/detect.log  got.==.want  KILLED"
  )
  local c got
  for c in "${cases[@]}"; do
    # shellcheck disable=SC2086
    set -- $c
    got="$(classify_outcome "$1" "$2" "$3" "$4" "$5")"
    if [ "$got" != "$6" ]; then
      echo "SELF-CHECK FAIL: classify_outcome($1,$2,$3,$(basename "$4")) 期待=$6 実際=$got"
      err=1
    fi
  done

  # 出力先検査（F-2）。実体を作って判定させ、既存物がバイト不変であることも確認する。
  mkdir -p "$tmp/nonempty" "$tmp/empty" "$tmp/linktarget" || err=1
  printf 'precious data\n' > "$tmp/nonempty/keep.txt" || err=1
  local before after
  before="$(sha256sum "$tmp/nonempty/keep.txt" | cut -d' ' -f1)" || err=1
  printf 'regular file\n' > "$tmp/afile" || err=1
  ln -s "$tmp/linktarget" "$tmp/alink" || err=1
  local ocases=(
    "$tmp/nonempty      REJECT:not_empty"
    "$tmp/afile         REJECT:not_a_directory"
    "$tmp/alink         REJECT:symlink"
    "$tmp/empty         OK:empty"
    "$tmp/brandnew      OK:create"
    "$tmp/no/such/deep  REJECT:parent_missing"
  )
  for c in "${ocases[@]}"; do
    # shellcheck disable=SC2086
    set -- $c
    got="$(validate_output_dir "$1")"
    if [ "$got" != "$2" ]; then
      echo "SELF-CHECK FAIL: validate_output_dir($(basename "$1")) 期待=$2 実際=$got"
      err=1
    fi
  done
  # 一覧を読めない出力先（0300: 書込・探索可、読取不可）は空と判定しない（§14.1）
  if [ "$(id -u)" -eq 0 ]; then
    echo "== 注記: root のため権限による列挙失敗の検査は実施していない（未実行として扱う）"
  else
    mkdir -p "$tmp/unreadable" || err=1
    printf 'existing report\n' > "$tmp/unreadable/report.txt" || err=1
    local ub ua
    ub="$(sha256sum "$tmp/unreadable/report.txt" | cut -d' ' -f1)" || err=1
    chmod 0300 "$tmp/unreadable" || err=1
    got="$(validate_output_dir "$tmp/unreadable")"
    chmod 0700 "$tmp/unreadable" || err=1
    ua="$(sha256sum "$tmp/unreadable/report.txt" | cut -d' ' -f1)" || err=1
    case "$got" in
      REJECT:not_readable|REJECT:scan_failed) ;;
      *) echo "SELF-CHECK FAIL: 一覧読取不可の出力先を拒否しない 実際=$got"; err=1 ;;
    esac
    [ "$ub" = "$ua" ] || { echo "SELF-CHECK FAIL: 検査で既存 report.txt が変化した"; err=1; }
    ocases+=("unreadable $got")  # 件数に数える
  fi
  after="$(sha256sum "$tmp/nonempty/keep.txt" | cut -d' ' -f1)" || err=1
  if [ "$before" != "$after" ]; then
    echo "SELF-CHECK FAIL: 検査の過程で既存ファイルが変化した"
    err=1
  fi

  rm -rf "$tmp"  # 自身が mktemp で作った領域のみ削除
  if [ "$err" -ne 0 ]; then echo "== 自己診断: 失敗"; return 1; fi
  echo "== 自己診断: 判定器 ${#cases[@]} 件 + 出力先検査 ${#ocases[@]} 件すべて期待どおり"
  return 0
}

# ---- 本番経路の負の対照（F-1・F-2）--------------------------------------------

negative_controls() {
  local self cxx tmp err=0
  self="$(cd "$(dirname "$0")" && pwd)/$(basename "$0")"
  cxx="${1:-g++}"
  tmp="$(mktemp -d)" || return 1
  mkdir -p "$tmp/bin" || return 1
  # 呼ばれたら印を残す模擬 cmake（実ビルドはしない）
  cat > "$tmp/bin/cmake" << STUB
#!/usr/bin/env bash
echo invoked >> "$tmp/cmake-invoked"
exit 1
STUB
  chmod +x "$tmp/bin/cmake" || return 1

  # NC-1（F-1）: 自己診断が失敗したら、構成を一度も起動せずに止まること
  rm -f "$tmp/cmake-invoked"
  EMBER_MUTATION_SELFTEST_FORCE_FAIL=1 PATH="$tmp/bin:$PATH" \
    bash "$self" "$tmp/out-nc1" "$cxx" > "$tmp/nc1.log" 2>&1
  local rc=$?
  if [ "$rc" -eq 0 ]; then echo "NC-1 FAIL: 自己診断失敗なのに成功終了した"; err=1; fi
  if [ -f "$tmp/cmake-invoked" ]; then
    echo "NC-1 FAIL: 自己診断失敗後に構成が起動した"; err=1
  fi
  if ! grep -q "自己診断" "$tmp/nc1.log"; then echo "NC-1 FAIL: 停止理由が記録されていない"; err=1; fi

  # NC-2（F-2）: 非空の出力先は拒否し、その中身がバイト不変であること
  mkdir -p "$tmp/precious/ember" || return 1
  printf 'header contents\n' > "$tmp/precious/ember/bounded_int.hpp" || return 1
  local h_before h_after
  h_before="$(find "$tmp/precious" -type f -exec sha256sum {} + | sort | sha256sum)" || return 1
  rm -f "$tmp/cmake-invoked"
  PATH="$tmp/bin:$PATH" bash "$self" "$tmp/precious" "$cxx" > "$tmp/nc2.log" 2>&1
  rc=$?
  h_after="$(find "$tmp/precious" -type f -exec sha256sum {} + | sort | sha256sum)" || return 1
  if [ "$rc" -eq 0 ]; then echo "NC-2 FAIL: 非空の出力先を受理した"; err=1; fi
  if [ "$h_before" != "$h_after" ]; then echo "NC-2 FAIL: 既存ファイルが変化した"; err=1; fi
  if [ -f "$tmp/cmake-invoked" ]; then echo "NC-2 FAIL: 拒否後に構成が起動した"; err=1; fi

  # NC-3（F-2）: シンボリックリンクの出力先は拒否し、リンク先が不変であること
  ln -s "$tmp/precious" "$tmp/link-to-precious" || return 1
  PATH="$tmp/bin:$PATH" bash "$self" "$tmp/link-to-precious" "$cxx" > "$tmp/nc3.log" 2>&1
  rc=$?
  h_after="$(find "$tmp/precious" -type f -exec sha256sum {} + | sort | sha256sum)" || return 1
  if [ "$rc" -eq 0 ]; then echo "NC-3 FAIL: シンボリックリンクの出力先を受理した"; err=1; fi
  if [ "$h_before" != "$h_after" ]; then echo "NC-3 FAIL: リンク先が変化した"; err=1; fi

  # NC-4（F-2）: 通常ファイルの出力先は拒否し、内容が不変であること
  printf 'not a directory\n' > "$tmp/afile" || return 1
  h_before="$(sha256sum "$tmp/afile" | cut -d' ' -f1)" || return 1
  PATH="$tmp/bin:$PATH" bash "$self" "$tmp/afile" "$cxx" > "$tmp/nc4.log" 2>&1
  rc=$?
  h_after="$(sha256sum "$tmp/afile" | cut -d' ' -f1)" || return 1
  if [ "$rc" -eq 0 ]; then echo "NC-4 FAIL: 通常ファイルの出力先を受理した"; err=1; fi
  if [ "$h_before" != "$h_after" ]; then echo "NC-4 FAIL: 既存ファイルが変化した"; err=1; fi

  # NC-5（§14.1）: 一覧を読めない非空の出力先（0300）を拒否し、既存 report.txt を上書きしない
  if [ "$(id -u)" -eq 0 ]; then
    echo "NC-5: root のため未実行（権限による列挙失敗を再現できない）"
  else
    mkdir -p "$tmp/unreadable-out" || return 1
    printf 'PRECIOUS EXISTING REPORT\n' > "$tmp/unreadable-out/report.txt" || return 1
    local rb ra
    rb="$(sha256sum "$tmp/unreadable-out/report.txt" | cut -d' ' -f1)" || return 1
    chmod 0300 "$tmp/unreadable-out" || return 1
    rm -f "$tmp/cmake-invoked"
    PATH="$tmp/bin:$PATH" bash "$self" "$tmp/unreadable-out" "$cxx" > "$tmp/nc5.log" 2>&1
    rc=$?
    chmod 0700 "$tmp/unreadable-out" || return 1
    ra="$(sha256sum "$tmp/unreadable-out/report.txt" | cut -d' ' -f1)" || return 1
    if [ "$rc" -eq 0 ]; then echo "NC-5 FAIL: 一覧読取不可の出力先を受理した"; err=1; fi
    if [ "$rb" != "$ra" ]; then echo "NC-5 FAIL: 既存 report.txt が上書きされた"; err=1; fi
    if ! grep -qE "REJECT:(not_readable|scan_failed)" "$tmp/nc5.log"; then
      echo "NC-5 FAIL: 期待した拒否理由が記録されていない"; err=1
    fi
    if [ -f "$tmp/cmake-invoked" ]; then echo "NC-5 FAIL: 拒否後に構成が起動した"; err=1; fi
  fi

  rm -rf "$tmp"
  if [ "$err" -ne 0 ]; then echo "== 負の対照: 失敗"; return 1; fi
  echo "== 負の対照 NC-1〜NC-5: すべて期待どおり（自己診断失敗で構成を起動しない／"\
"非空・リンク・通常ファイル・一覧読取不可の出力先を拒否し既存物はバイト不変）"
  return 0
}

case "${1:-}" in
  --self-check) self_check; exit $? ;;
  --negative-controls) shift; negative_controls "$@"; exit $? ;;
esac

# ---- 通常の変異試験 ----------------------------------------------------------

OUT="${1:?出力ディレクトリーを指定（--self-check / --negative-controls も可）}"
CXX="${2:-g++}"
SRC_DIR="$(cd "$(dirname "$0")/.." && pwd)" || exit 90
WORK="$(mktemp -d)" || exit 90
# 削除するのは自身が作った WORK のみ（F-2）
trap 'rm -rf "$WORK"' EXIT

# 出力先の検査（削除は行わない。F-2）
OUT_VERDICT="$(validate_output_dir "$OUT")"
case "$OUT_VERDICT" in
  OK:create)
    mkdir -p "$OUT" || { echo "出力先を作成できない: $OUT" >&2; exit 90; } ;;
  OK:empty) ;;
  *)
    {
      echo "出力先を拒否しました: $OUT ($OUT_VERDICT)"
      echo "本スクリプトは既存の内容を削除しません。空の新しいパスを指定してください。"
    } >&2
    exit 90 ;;
esac

REPORT="$OUT/report.txt"
# 排他的作成（§14.1）: 検査の後に同名ファイルが現れても切り詰めない。
if ! ( set -o noclobber; : > "$REPORT" ) 2>/dev/null; then
  echo "報告ファイルを新規作成できない（既存または書込不可）: $REPORT" >&2
  exit 90
fi

# パイプを使わずに標準出力と報告書の両方へ書き、書き込み失敗を検出する（F-1）
log() {
  printf '%s\n' "$*"
  printf '%s\n' "$*" >> "$REPORT" || { printf 'report への書き込みに失敗\n' >&2; exit 90; }
}
die() { log "== 基盤エラーで中止: $*"; exit 90; }

MANIFEST=(
  CMakeLists.txt
  src/ember/bounded_int.hpp src/ember/fallible.hpp src/ember/geometry.hpp
  tests/gmp_oracle.hpp tests/test_main.cpp
  tests/compile_fail/narrowing_fail.cpp tests/compile_fail/narrowing_fail_same_limbs.cpp
  tests/compile_fail/narrowing_ok.cpp
  tests/run_compile_fail.sh tests/run_mutation_tests.sh
)

log "== A0 変異試験 $(date -u +%Y-%m-%dT%H:%M:%SZ) CXX=$CXX"
log "== 出力先: $OUT ($OUT_VERDICT)"

# 自己診断（失敗したらここで止める。パイプを介さず成否を確認する。F-1）
SELF_OUT=""
if ! SELF_OUT="$(self_check 2>&1)"; then
  log "== 自己診断の出力:"
  log "$SELF_OUT"
  die "自己診断に失敗したため、構成・ビルドを開始しない"
fi
log "== 自己診断の出力:"
log "$SELF_OUT"

log "== 基準ソースの SHA-256（全 ${#MANIFEST[@]} ファイル）"
HASHES="$(cd "$SRC_DIR" && sha256sum "${MANIFEST[@]}")" || die "ハッシュの取得に失敗"
log "$HASHES"

cp -r "$SRC_DIR/src" "$SRC_DIR/tests" "$SRC_DIR/CMakeLists.txt" "$WORK/" || die "複製に失敗"
cp -r "$WORK/src" "$WORK/src.pristine" || die "基準の退避に失敗"

STAGE_CRC=0; STAGE_BRC=0; STAGE_RRC=0
build_and_run() {
  local tag="$1"
  rm -rf "$WORK/build" || die "$tag: 作業ビルド領域の消去に失敗"
  cmake -S "$WORK" -B "$WORK/build" -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_COMPILER="$CXX" \
    > "$OUT/$tag-configure.log" 2>&1
  STAGE_CRC=$?
  if [ "$STAGE_CRC" -ne 0 ]; then STAGE_BRC=0; STAGE_RRC=0; return 0; fi
  cmake --build "$WORK/build" -j8 > "$OUT/$tag-build.log" 2>&1
  STAGE_BRC=$?
  if [ "$STAGE_BRC" -ne 0 ]; then STAGE_RRC=0; return 0; fi
  if [ ! -x "$WORK/build/ember_a0_tests" ]; then STAGE_BRC=1; STAGE_RRC=0; return 0; fi
  "$WORK/build/ember_a0_tests" > "$OUT/$tag-run.log" 2>&1
  STAGE_RRC=$?
  return 0
}

apply_mutation() {  # file from to
  python3 - "$1" "$2" "$3" << 'PYEOF'
import sys
path, frm, to = sys.argv[1], sys.argv[2], sys.argv[3]
s = open(path).read()
if s.count(frm) != 1:
    sys.stderr.write(f"置換対象が一意でない: {path}: {s.count(frm)} 件\n")
    sys.exit(1)
open(path, "w").write(s.replace(frm, to))
PYEOF
}

build_and_run baseline-before
verdict="$(classify_outcome "$STAGE_CRC" "$STAGE_BRC" "$STAGE_RRC" "$OUT/baseline-before-run.log" '.')"
log "baseline-before: 構成=$STAGE_CRC ビルド=$STAGE_BRC 実行=$STAGE_RRC 判定=$verdict (期待: SURVIVED=緑)"
[ "$verdict" = "SURVIVED" ] || die "変異前の基準試験が緑でない（$verdict）"

failed=0
run_mutant() {
  local name="$1" file="$2" from="$3" to="$4" expect="$5"
  local applied_err
  applied_err="$(apply_mutation "$WORK/$file" "$from" "$to" 2>&1)" || die "$name: 変異の適用に失敗: $applied_err"
  # diff は「差分あり = 終了 1」を期待する。0（差分なし）も 2 以上（エラー）も基盤エラー。
  diff -u "$WORK/src.pristine/${file#src/}" "$WORK/$file" > "$OUT/$name.diff"
  local drc=$?
  [ "$drc" -eq 1 ] || die "$name: diff の終了コードが $drc（期待 1 = 差分あり）"
  [ -s "$OUT/$name.diff" ] || die "$name: 変異の diff が空"
  build_and_run "$name"
  local v; v="$(classify_outcome "$STAGE_CRC" "$STAGE_BRC" "$STAGE_RRC" "$OUT/$name-run.log" "$expect")"
  local detected="-"
  if [ -f "$OUT/$name-run.log" ]; then
    detected="$(grep -c 'CHECK FAIL\|SENTINEL FAIL' "$OUT/$name-run.log")" || detected=0
  fi
  log "$name: 構成=$STAGE_CRC ビルド=$STAGE_BRC 実行=$STAGE_RRC 検出=$detected 判定=$v"
  case "$v" in
    KILLED) ;;
    SURVIVED) log "$name: ★ 変異が生き残った（試験の検出力不足）"; failed=1 ;;
    *)       log "$name: ★ 基盤エラー（検出ではない。kill と数えない）"; failed=1 ;;
  esac
  rm -rf "$WORK/src" || die "$name: 復元前の消去に失敗"
  cp -r "$WORK/src.pristine" "$WORK/src" || die "$name: 復元に失敗"
}

run_mutant m1_drop_x4sign src/ember/geometry.hpp \
  "return total.sign() * h.x4().sign();" "return total.sign();" \
  'CHECK FAIL.*got == want'
run_mutant m2_zeronormal_as_oor src/ember/geometry.hpp \
  "if (nx == 0 && ny == 0 && nz == 0) return F::failure(PlaneEntryError::degenerate_plane);" \
  "if (nx == 0 && ny == 0 && nz == 0) return F::failure(PlaneEntryError::out_of_range);" \
  'CHECK FAIL.*has_error\(PlaneEntryError::degenerate_plane\)'
run_mutant m3_drop_carry_lo src/ember/bounded_int.hpp \
  "hi = p11 + (mid >> 32) + (carry_mid << 32) + c_lo;" \
  "hi = p11 + (mid >> 32) + (carry_mid << 32);" \
  'CHECK FAIL.*mul\(a, c\)'
run_mutant m4_numerator_sign src/ember/geometry.hpp \
  "BoundedInt<196> y = add(sub(mul(p1.d(), ac23), mul(p2.d(), ac13)), mul(p3.d(), ac12));" \
  "BoundedInt<196> y = sub(sub(mul(p2.d(), ac13), mul(p1.d(), ac23)), mul(p3.d(), ac12));" \
  'CHECK FAIL.*mpq_cmp'
run_mutant m5_zero_test_low_limb src/ember/bounded_int.hpp \
  "      if (limb_[i] != 0) return false;" \
  "      if (limb_[0] != 0) return false;" \
  'CHECK FAIL.*v\.is_zero\(\)'

build_and_run baseline-after
verdict="$(classify_outcome "$STAGE_CRC" "$STAGE_BRC" "$STAGE_RRC" "$OUT/baseline-after-run.log" '.')"
log "baseline-after: 構成=$STAGE_CRC ビルド=$STAGE_BRC 実行=$STAGE_RRC 判定=$verdict (期待: SURVIVED=緑)"
[ "$verdict" = "SURVIVED" ] || { log "== 結果: 失敗（復元後の基準試験が緑でない）"; exit 1; }

if [ "$failed" -ne 0 ]; then
  log "== 結果: 失敗（生存変異または基盤エラーあり）"
  exit 1
fi
log "== 結果: 全変異を KILLED と判定（期待する検出箇所まで一致）。基準は前後とも緑"
exit 0
