#!/bin/bash
# ---- ember-bool の端から端まで（TOOL_DESIGN_PLAN 版8 §9）------------------------
#
# ★ この実行主体は【自分の名簿】を持ち、自分の照合成立を計数・印字し、0 なら自分を失敗させる。
#   その失敗は ctest の非零になり、既存の出口門（g01〜g03）がそのまま拾う。
# ★ 名前は既存と衝突しないよう cli_ を前置する（連結後に g07 が重複を見る）。
# ★ 使用: run_tool_cli.sh <ember_bool のパス> <fixtures のディレクトリー>
set -uo pipefail

BIN=${1:?usage: run_tool_cli.sh <ember_bool> <fixtures-dir>}
FIX=${2:?usage: run_tool_cli.sh <ember_bool> <fixtures-dir>}
WORK=$(mktemp -d) || { echo "cli: 作業ディレクトリーを作れない"; exit 2; }
trap 'rm -rf "$WORK"' EXIT

failures=0
declare -A count
bump() { count[$1]=$(( ${count[$1]:-0} + 1 )); }
check() { # $1=説明 $2=実際 $3=期待
  if [ "$2" != "$3" ]; then
    failures=$(( failures + 1 ))
    echo "CHECK FAIL: $1: got=$2 want=$3"
    return 1
  fi
  return 0
}
run() { "$BIN" "$@" > "$WORK/stdout.txt" 2> "$WORK/stderr.txt"; echo $?; }

A=$FIX/box_a.obj
B=$FIX/box_b.obj

# ---- 正常: 3 演算 -------------------------------------------------------------
for op in unite intersect subtract; do
  rc=$(run --op "$op" --a "$A" --b "$B" --out "$WORK/$op.soup" --report "$WORK/$op.txt")
  if check "op=$op exit" "$rc" "0"; then
    if [ -s "$WORK/$op.soup" ]; then bump "cli_op_$op"; else
      failures=$(( failures + 1 )); echo "CHECK FAIL: op=$op: 出力が空"
    fi
  fi
done

# ★ 正常な空（積）は成功であり、出力にも polygons 0 が入る
if grep -qx 'polygons 0' "$WORK/intersect.soup"; then bump "cli_empty_is_success"; else
  failures=$(( failures + 1 )); echo "CHECK FAIL: 積の出力に polygons 0 が無い"
fi

# ★ 決定性: 2 回実行して --out がバイト単位で同一
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/u2.soup")
if check "決定性の 2 回目 exit" "$rc" "0"; then
  if cmp -s "$WORK/unite.soup" "$WORK/u2.soup"; then bump "cli_deterministic"; else
    failures=$(( failures + 1 )); echo "CHECK FAIL: 2 回の出力が一致しない"
  fi
fi

# ★ --dry-run は何も書かない
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/never.soup" --dry-run)
if check "dry-run exit" "$rc" "0"; then
  if [ ! -e "$WORK/never.soup" ]; then bump "cli_dry_run_writes_nothing"; else
    failures=$(( failures + 1 )); echo "CHECK FAIL: --dry-run が出力を作った"
  fi
fi

# ★ 近似 export
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/x.soup" --export-obj "$WORK/x.obj")
if check "export exit" "$rc" "0"; then
  if [ -s "$WORK/x.obj" ] && grep -q 'staged rounding' "$WORK/x.obj"; then
    bump "cli_export_obj"
  else
    failures=$(( failures + 1 )); echo "CHECK FAIL: 近似 export が作られていない"
  fi
fi

# ---- 異常: 入口で拒否する ------------------------------------------------------
rc=$(run --op bogus --a "$A" --b "$B" --out "$WORK/n.soup")
check "不正な --op" "$rc" "1" && bump "cli_bad_op"

rc=$(run --op unite --a "$A" --b "$B" --out "$A")
check "--out が入力と同じ" "$rc" "1" && bump "cli_out_is_input"

rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/c.soup" --report "$WORK/c.soup")
check "書込み先どうしの衝突" "$rc" "1" && bump "cli_write_targets_collide"

# ★ dangling symlink（未存在の --out を指すリンクを --report に与える）
ln -s "$WORK/result.soup" "$WORK/link_report"
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/result.soup" --report "$WORK/link_report")
check "dangling symlink" "$rc" "1" && bump "cli_dangling_symlink"

# ★ --dry-run と --export-obj の同時指定
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/d.soup" --dry-run --export-obj "$WORK/d.obj")
check "dry-run と export の同時指定" "$rc" "1" && bump "cli_dry_run_with_export"

# ★ 明示指定の値域（s = 0）
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/s0.soup" \
         --quantize-scale 0 --quantize-origin 0 0 0)
check "明示 s=0" "$rc" "1" && bump "cli_explicit_scale_zero"

# ★ 明示指定の片方だけ
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/s1.soup" --quantize-scale 1)
check "明示の片方だけ" "$rc" "1" && bump "cli_explicit_half"

# ★ OBJ のサブセット外
rc=$(run --op unite --a "$FIX/bad_attr.obj" --b "$B" --out "$WORK/e1.soup")
check "属性参照" "$rc" "2" && bump "cli_reject_attr_ref"
rc=$(run --op unite --a "$FIX/bad_vn.obj" --b "$B" --out "$WORK/e2.soup")
check "vn の行" "$rc" "2" && bump "cli_reject_vn_line"

# ★ 退化した三角形
rc=$(run --op unite --a "$FIX/degenerate.obj" --b "$B" --out "$WORK/e3.soup")
check "退化" "$rc" "3" && bump "cli_reject_degenerate"

# ★ TN13: 照会そのものの失敗（ELOOP）。★ 未存在（ENOENT）と分けて拒否する。
#   ★ chmod に頼らないので root でも同じ結果になる。
ln -s "$WORK/loop_b" "$WORK/loop_a"
ln -s "$WORK/loop_a" "$WORK/loop_b"
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/loop_a")
if check "ELOOP の終了値" "$rc" "1"; then
  if grep -q 'path_probe_failed' "$WORK/stderr.txt"; then bump "cli_path_probe_failed"; else
    failures=$(( failures + 1 )); echo "CHECK FAIL: path_probe_failed の診断が無い"
  fi
fi
# ★ 保存の前に拒否していること: --out に与えた loop_a は【リンクのまま】で、
#   通常ファイルになっておらず、一時ファイルも残っていない。
if [ ! -f "$WORK/loop_a" ] && [ -L "$WORK/loop_a" ] \
   && [ -z "$(find "$WORK" -maxdepth 1 -name '.ember-bool.tmp.*' -print -quit)" ]; then
  bump "cli_probe_failed_before_save"
else
  failures=$(( failures + 1 )); echo "CHECK FAIL: 照会失敗なのに出力または一時ファイルができた"
fi

# ★ R5: 読取りエラー（ディレクトリーを --a に与えると fgetc が EOF＋ferror になる）
mkdir -p "$WORK/asinput"
rc=$(run --op unite --a "$WORK/asinput" --b "$B" --out "$WORK/rd.soup")
if check "読取りエラーの終了値" "$rc" "2"; then
  if grep -q 'read_failed' "$WORK/stderr.txt" && [ ! -e "$WORK/rd.soup" ]; then
    bump "cli_read_failed_unpublished"
  else
    failures=$(( failures + 1 )); echo "CHECK FAIL: read_failed の診断か未公開が合わない"
  fi
fi

# ★ 総面数 33（初版の制限）。33 面目で止め、「33 or more」と表示する
rc=$(run --op unite --a "$FIX/faces33.obj" --b "$B" --out "$WORK/e4.soup")
if check "33 面" "$rc" "4"; then
  if grep -q '33 or more' "$WORK/stderr.txt"; then bump "cli_too_many_faces"; else
    failures=$(( failures + 1 )); echo "CHECK FAIL: 33 面の表示が無い"
  fi
fi

# ★ --a と --b が同じ実体でも拒否しない（A ∪ A は正当な入力）
rc=$(run --op unite --a "$A" --b "$A" --out "$WORK/aa.soup")
check "A ∪ A は拒否しない" "$rc" "0" && bump "cli_same_input_allowed"

# ---- 保存の失敗: rename が失敗する形（★ 故障注入の旗を使わない）-----------------
#   --out に「既存の空でないディレクトリー」を与えると、一時ファイルは作れて
#   rename が EISDIR / ENOTEMPTY で失敗する。★ 旧出力は無傷。
mkdir -p "$WORK/asdir" && echo x > "$WORK/asdir/keep"
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/asdir")
if check "rename 失敗の終了値" "$rc" "12"; then
  if grep -q 'not_published' "$WORK/stderr.txt" && [ -s "$WORK/asdir/keep" ]; then
    bump "cli_rename_failure_not_published"
  else
    failures=$(( failures + 1 )); echo "CHECK FAIL: rename 失敗の診断か旧実体が壊れている"
  fi
fi

# ---- 副次出力の失敗（★ 主出力は公開済み）--------------------------------------
#   ★ --report に【既存のディレクトリー】を与える。fopen(dir, "wb") は EISDIR で失敗する。
#   ★ chmod 555 は root では効かないので使わない（root 実行でも同じ結果になる形にする）。
mkdir -p "$WORK/reportdir"
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/side.soup" --report "$WORK/reportdir")
if check "副次出力の失敗の終了値" "$rc" "12"; then
  if grep -q 'published_but_side_output_failed' "$WORK/stderr.txt" && [ -s "$WORK/side.soup" ] \
     && [ -d "$WORK/reportdir" ]; then
    bump "cli_side_output_failed_after_publish"
  else
    failures=$(( failures + 1 )); echo "CHECK FAIL: 副次出力の診断か主出力の公開が合わない"
  fi
fi

# ★ --dry-run の報告失敗は【主出力未公開】である
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/dr.soup" --dry-run --report "$WORK/reportdir")
if check "dry-run の報告失敗の終了値" "$rc" "12"; then
  if grep -q 'dry_run_report_failed' "$WORK/stderr.txt" && [ ! -e "$WORK/dr.soup" ]; then
    bump "cli_dry_run_report_failed"
  else
    failures=$(( failures + 1 )); echo "CHECK FAIL: dry-run の報告失敗の診断か公開状態が合わない"
  fi
fi

# ---- R7: 標準出力への書込み／最終 flush の失敗 ---------------------------------
#   ★ --report を省くと報告は標準出力へ出る。/dev/full へ向けると必ず失敗する。
#   ★ root でも同じ結果になる（権限ではなくデバイスの性質）。
if [ -w /dev/full ]; then
  # 通常実行: 主出力は【公開済み】
  "$BIN" --op unite --a "$A" --b "$B" --out "$WORK/so.soup" > /dev/full 2> "$WORK/stderr.txt"
  rc=$?
  if check "stdout 失敗の終了値（通常）" "$rc" "12"; then
    if grep -q 'published_but_side_output_failed' "$WORK/stderr.txt" && [ -s "$WORK/so.soup" ]; then
      bump "cli_stdout_failed_after_publish"
    else
      failures=$(( failures + 1 )); echo "CHECK FAIL: stdout 失敗の診断か主出力の公開が合わない"
    fi
  fi
  # --dry-run: 主出力は【未公開】
  "$BIN" --op unite --a "$A" --b "$B" --out "$WORK/sd.soup" --dry-run > /dev/full 2> "$WORK/stderr.txt"
  rc=$?
  if check "stdout 失敗の終了値（dry-run）" "$rc" "12"; then
    if grep -q 'dry_run_report_failed' "$WORK/stderr.txt" && [ ! -e "$WORK/sd.soup" ]; then
      bump "cli_stdout_failed_dry_run"
    else
      failures=$(( failures + 1 )); echo "CHECK FAIL: dry-run の stdout 失敗の診断か公開状態が合わない"
    fi
  fi
else
  failures=$(( failures + 1 ))
  echo "CHECK FAIL: /dev/full が使えない（R7 の対照を実施できない。前提不成立）"
fi

# ---- 名簿（★ この実行主体が自分で照合する）-------------------------------------
required=(
  cli_op_unite cli_op_intersect cli_op_subtract
  cli_empty_is_success cli_deterministic cli_dry_run_writes_nothing cli_export_obj
  cli_bad_op cli_out_is_input cli_write_targets_collide cli_dangling_symlink
  cli_dry_run_with_export cli_explicit_scale_zero cli_explicit_half
  cli_reject_attr_ref cli_reject_vn_line cli_reject_degenerate
  cli_too_many_faces cli_same_input_allowed
  cli_path_probe_failed cli_probe_failed_before_save cli_read_failed_unpublished
  cli_stdout_failed_after_publish cli_stdout_failed_dry_run
  cli_rename_failure_not_published cli_side_output_failed_after_publish
  cli_dry_run_report_failed
)
for k in "${!count[@]}"; do printf '%-32s %d\n' "$k" "${count[$k]}"; done
for name in "${required[@]}"; do
  if [ "${count[$name]:-0}" -le 0 ]; then
    failures=$(( failures + 1 ))
    echo "SENTINEL FAIL: $name == 0"
  fi
done
echo "failures = $failures"
[ "$failures" = "0" ] || exit 1
exit 0
