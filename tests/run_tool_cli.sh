#!/bin/bash
# ---- ember-bool の端から端まで（TOOL_DESIGN_PLAN 版8 §9）------------------------
#
# ★ この実行主体は【自分の名簿】を持ち、自分の照合成立を計数・印字し、0 なら自分を失敗させる。
#   その失敗は ctest の非零になり、既存の出口門（g01〜g03）がそのまま拾う。
# ★ 名前は既存と衝突しないよう cli_ を前置する（連結後に g07 が重複を見る）。
# ★ 使用: run_tool_cli.sh <ember_bool のパス> <fixtures のディレクトリー>
set -uo pipefail
export LC_ALL=C   # ★ 外部コマンドの文言に依存する判定を作らないが、念のため固定する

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
#   ★ 前提の判定は【言語に依存させない】。strerror(ELOOP) は "Too many levels of symbolic links" で
#     部分文字列 "loop" を含まないので、メッセージ照合は使わない。
#   ★ 輪のリンクは -L が真・-e が偽になる（-e はリンクを【辿る】側なので失敗する）。
#     ★ ここで errno の値は観測していない。errno == ELOOP であることの根拠は
#       「輪を自分で構成した」という【構成の側】にある。
# ★ 読み取りの【成否】と【本文】を分けて取る。
#   $(cat f; echo X) は cat の終了値を echo の終了値で上書きするので、
#   読取り失敗を隠し、両方が失敗したときに「一致した」ことになってしまう。
#   ★ 代入の終了値はコマンド置換の終了値なので、if で直接見られる。
read_ok=0
can_read() {        # $1: パス。★ 【読めたかどうかだけ】を read_ok に入れる道具。
  #   ★ 本文は返さない。$(…) は末尾改行を全部落とすので、全文一致の材料にできない
  #     （「keep-body」「keep-body\n」「keep-body\n\n」が同値になってしまう）。
  #   ★ 全文一致は下の same_file（cmp）が受け持つ。役割を混ぜない。
  if cat -- "$1" > /dev/null; then read_ok=1; else read_ok=0; fi
}
same_file() {       # $1 $2: 2 つのパス。出力: same / diff / error
  #   ★ 「違う」と「比べられなかった」を分ける（cmp は差異 1・エラー 2 以上）。
  local rc=0
  cmp -s -- "$1" "$2" || rc=$?
  case "$rc" in 0) printf 'same\n';; 1) printf 'diff\n';; *) printf 'error\n';; esac
  return 0
}

prep_ok=1
ln -s "$WORK/loop_b" "$WORK/loop_a" || prep_ok=0
ln -s "$WORK/loop_a" "$WORK/loop_b" || prep_ok=0
if [ "$prep_ok" = "1" ]; then
  [ -L "$WORK/loop_a" ] || prep_ok=0
  [ -L "$WORK/loop_b" ] || prep_ok=0
  [ -e "$WORK/loop_a" ] && prep_ok=0
  # ★ 実際に読めないこと（読めてしまったら前提不成立）
  if cat "$WORK/loop_a" > /dev/null 2>&1; then prep_ok=0; fi
  # ★ lstat(2) は成功し、stat(2)（-L）は失敗すること。
  #   ★ これは【errno == ELOOP の直接の観測ではない】。
  #     stat -L の失敗は errno を返さないので、ここで言えるのは
  #     「リンクを辿る側だけが失敗する状態になっている」までである。
  #     ELOOP であることの根拠は、輪を自分で作ったという【構成の側】にある（静的な根拠）。
  #   ★ 製品が ELOOP を ENOENT と取り違えていないことは、
  #     診断 path_probe_failed（dangling ではない）で別に見る。
  # ★ 道具の不在は【前提不成立】として揃えて扱う（readlink 側と扱いを変えない）。
  for tool in stat readlink cmp; do
    if ! command -v "$tool" > /dev/null 2>&1; then
      echo "CHECK FAIL: $tool コマンドが無く ELOOP の前提を確かめられない"; prep_ok=0
    fi
  done
  if [ "$prep_ok" = "1" ]; then
    stat -- "$WORK/loop_a" > /dev/null 2>&1 || prep_ok=0        # lstat は成功
    if stat -L -- "$WORK/loop_a" > /dev/null 2>&1; then prep_ok=0; fi  # stat は失敗
  fi
  # ★ 両リンクの行先を【生の出力のままファイルへ】取る。
  #   ★ $(readlink …) は末尾改行を落とすので、比較の材料に使わない（cmp で全文比較する）。
  #   ★ 取得の成否と、行先の内容の一致は【別々に】見る。
  readlink -- "$WORK/loop_a" > "$WORK/link_a0" || prep_ok=0
  readlink -- "$WORK/loop_b" > "$WORK/link_b0" || prep_ok=0
  printf '%s\n' "$WORK/loop_b" > "$WORK/link_a.expect" || prep_ok=0
  printf '%s\n' "$WORK/loop_a" > "$WORK/link_b.expect" || prep_ok=0
  [ "$(same_file "$WORK/link_a0" "$WORK/link_a.expect")" = "same" ] || prep_ok=0
  [ "$(same_file "$WORK/link_b0" "$WORK/link_b.expect")" = "same" ] || prep_ok=0
fi

# ★ 旧出力の保持を【意味のある形】で見る:
#   --out には【既存の通常ファイル】を、--report に輪のリンクを与える。
#   照会が失敗するので、製品は何も書かずに拒否しなければならない。
#   ★ 基準の中身は【製品が絶対に出さない文字列】にする。製品自身の出力を基準にすると、
#     「書かなかった」と「同じ内容で上書きした」を区別できない（同じ引数なら出力は同一）。
#   ★ --out は製品が読まないので、正しい soup である必要はない。
KEEP_BODY='SENTINEL-OLD-DO-NOT-OVERWRITE'
printf '%s\n' "$KEEP_BODY" > "$WORK/keepme.soup"   || prep_ok=0
printf '%s\n' "$KEEP_BODY" > "$WORK/keepme.expect" || prep_ok=0
[ -f "$WORK/keepme.soup" ] || prep_ok=0
# ★ 取得の【成否】と【全文一致】を別々に検査する。全文一致は末尾改行まで含めて見る。
can_read "$WORK/keepme.soup"
[ "$read_ok" = "1" ] || prep_ok=0
[ "$(same_file "$WORK/keepme.soup" "$WORK/keepme.expect")" = "same" ] || prep_ok=0

if [ "$prep_ok" != "1" ]; then
  failures=$(( failures + 1 )); echo "CHECK FAIL: ELOOP の前提を用意できない（前提不成立）"
else
  # ★ ELOOP は --report で代表させる。照会は --out / --export-obj / --report を
  #   同じ writes ループで回すので（tools/ember_bool_main.cpp）、経路は共通である。
  #   ★ 「--out 側も見ている」とは主張しない。
  rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/keepme.soup" --report "$WORK/loop_a")
  if check "ELOOP の終了値" "$rc" "1"; then
    # ★ dangling（ENOENT）ではなく【照会そのものの失敗】であること
    if grep -q 'path_probe_failed' "$WORK/stderr.txt"; then bump "cli_path_probe_failed"; else
      failures=$(( failures + 1 )); echo "CHECK FAIL: path_probe_failed の診断が無い"
    fi
  fi
  # ★ 保存の前に拒否していること:
  #   (1) 旧出力（keepme.soup）が全文で無傷
  #   (2) リンクとその行き先がリンクのまま（通常ファイルになっていない）
  #   (3) 一時ファイルが残っていない（find の終了値も見る）
  # ★ find_rc は【前提の確認】であって検出器ではない。$WORK は必ず存在するので
  #   通常は 0 になる。find 自体が壊れていれば tmp_left の空を信用できない、という意味。
  tmp_left=$(find "$WORK" -maxdepth 1 -name '.ember-bool.tmp.*' -print 2>/dev/null)
  find_rc=$?
  # ★ 取得の成否と全文一致を別々に見る（読めなくなっていたら、それも変更である）
  can_read "$WORK/keepme.soup"
  keep_ok="$read_ok"
  keep_state=$(same_file "$WORK/keepme.soup" "$WORK/keepme.expect")
  # ★ リンクの行先も前後で一致していること（リンクのままかどうかだけでは足りない）。
  #   ★ 取得の成否（ra_ok / rb_ok）と、前後の全文一致（link_a_state / link_b_state）を分ける。
  #   ★ 生の出力をファイルへ取り、cmp で比べる（末尾改行まで含める）。
  ra_ok=1; rb_ok=1
  readlink -- "$WORK/loop_a" > "$WORK/link_a1" || ra_ok=0
  readlink -- "$WORK/loop_b" > "$WORK/link_b1" || rb_ok=0
  link_a_state=$(same_file "$WORK/link_a1" "$WORK/link_a0")
  link_b_state=$(same_file "$WORK/link_b1" "$WORK/link_b0")
  if [ "$keep_ok" = "1" ] && [ "$keep_state" = "same" ] \
     && [ "$ra_ok" = "1" ] && [ "$rb_ok" = "1" ] \
     && [ "$link_a_state" = "same" ] && [ "$link_b_state" = "same" ] \
     && [ ! -f "$WORK/loop_a" ] && [ -L "$WORK/loop_a" ] \
     && [ ! -f "$WORK/loop_b" ] && [ -L "$WORK/loop_b" ] \
     && [ "$find_rc" = "0" ] && [ -z "$tmp_left" ]; then
    bump "cli_probe_failed_before_save"
  else
    failures=$(( failures + 1 ))
    echo "CHECK FAIL: 照会失敗なのに旧出力・リンク・一時ファイルのいずれかが変わった（"\
"keep_ok=$keep_ok keep_state=$keep_state ra_ok=$ra_ok rb_ok=$rb_ok "\
"link_a=$link_a_state link_b=$link_b_state）"
  fi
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

# ★ --max-faces 32 で 33 面目を止め、「33 or more (limit 32)」と表示する
rc=$(run --op unite --a "$FIX/faces33.obj" --b "$B" --out "$WORK/e4.soup" --max-faces 32)
if check "33 面 (--max-faces 32)" "$rc" "4"; then
  if grep -q '33 or more (limit 32)' "$WORK/stderr.txt"; then bump "cli_too_many_faces"; else
    failures=$(( failures + 1 )); echo "CHECK FAIL: 33 面の表示が無い"
  fi
fi

# ★ --max-faces / --leaf-threshold / --max-depth の不正値・重複拒否
rc1=$(run --op unite --a "$A" --b "$B" --out "$WORK/mf0.soup" --max-faces 0)
rc2=$(run --op unite --a "$A" --b "$B" --out "$WORK/mf2.soup" --max-faces 32 --max-faces 32)
if check "--max-faces 0" "$rc1" "1" && check "--max-faces 重複" "$rc2" "1"; then
  bump "cli_bad_max_faces"
fi
rc1=$(run --op unite --a "$A" --b "$B" --out "$WORK/lt0.soup" --leaf-threshold 0)
rc2=$(run --op unite --a "$A" --b "$B" --out "$WORK/md0.soup" --max-depth 0)
rc3=$(run --op unite --a "$A" --b "$B" --out "$WORK/md61.soup" --max-depth 61)
if check "--leaf-threshold 0" "$rc1" "1" && check "--max-depth 0" "$rc2" "1" && check "--max-depth 61" "$rc3" "1"; then
  bump "cli_bad_cell_opts"
fi
rc1=$(run --op unite --a "$A" --b "$B" --out "$WORK/th0.soup" --threads 0)
rc2=$(run --op unite --a "$A" --b "$B" --out "$WORK/thneg.soup" --threads -1)
rc3=$(run --op unite --a "$A" --b "$B" --out "$WORK/th257.soup" --threads 257)
rc4=$(run --op unite --a "$A" --b "$B" --out "$WORK/thabc.soup" --threads abc)
rc5=$(run --op unite --a "$A" --b "$B" --out "$WORK/thdup.soup" --threads 1 --threads 2)
rc6=$(run --op unite --a "$A" --b "$B" --out "$WORK/thmiss.soup" --threads)
if check "--threads 0" "$rc1" "1" && check "--threads -1" "$rc2" "1" \
   && check "--threads 257" "$rc3" "1" && check "--threads abc" "$rc4" "1" \
   && check "--threads 重複" "$rc5" "1" && check "--threads 欠損" "$rc6" "1"; then
  bump "cli_bad_threads"
fi

# ---- 一般サイズ（> 32 面・セル木自動切替）の端から端まで -------------------------
# 48 面の細分箱 [0,8]^3 と 12 面の箱 [4,12]^3（計 60 面 > 既定 L=25）
{
  for ix in 0 1 2; do
    for iy in 0 1 2; do
      for iz in 0 1 2; do
        printf 'v %d %d %d\n' $((ix*4)) $((iy*4)) $((iz*4))
      done
    done
  done
  for iy in 0 1; do for iz in 0 1; do
    a=$((1 + iy*3 + iz)); b=$((1 + iy*3 + iz + 1)); c=$((1 + (iy+1)*3 + iz + 1)); d=$((1 + (iy+1)*3 + iz))
    printf 'f %d %d %d\nf %d %d %d\n' "$a" "$b" "$c" "$a" "$c" "$d"
    a=$((1 + 18 + iy*3 + iz)); b=$((1 + 18 + (iy+1)*3 + iz)); c=$((1 + 18 + (iy+1)*3 + iz + 1)); d=$((1 + 18 + iy*3 + iz + 1))
    printf 'f %d %d %d\nf %d %d %d\n' "$a" "$b" "$c" "$a" "$c" "$d"
  done; done
  for ix in 0 1; do for iz in 0 1; do
    a=$((1 + ix*9 + iz)); b=$((1 + (ix+1)*9 + iz)); c=$((1 + (ix+1)*9 + iz + 1)); d=$((1 + ix*9 + iz + 1))
    printf 'f %d %d %d\nf %d %d %d\n' "$a" "$b" "$c" "$a" "$c" "$d"
    a=$((1 + ix*9 + 6 + iz)); b=$((1 + ix*9 + 6 + iz + 1)); c=$((1 + (ix+1)*9 + 6 + iz + 1)); d=$((1 + (ix+1)*9 + 6 + iz))
    printf 'f %d %d %d\nf %d %d %d\n' "$a" "$b" "$c" "$a" "$c" "$d"
  done; done
  for ix in 0 1; do for iy in 0 1; do
    a=$((1 + ix*9 + iy*3)); b=$((1 + ix*9 + (iy+1)*3)); c=$((1 + (ix+1)*9 + (iy+1)*3)); d=$((1 + (ix+1)*9 + iy*3))
    printf 'f %d %d %d\nf %d %d %d\n' "$a" "$b" "$c" "$a" "$c" "$d"
    a=$((1 + ix*9 + iy*3 + 2)); b=$((1 + (ix+1)*9 + iy*3 + 2)); c=$((1 + (ix+1)*9 + (iy+1)*3 + 2)); d=$((1 + ix*9 + (iy+1)*3 + 2))
    printf 'f %d %d %d\nf %d %d %d\n' "$a" "$b" "$c" "$a" "$c" "$d"
  done; done
} > "$WORK/subbox_a.obj"

cat > "$WORK/subbox_b.obj" <<'EOF'
v 4 4 4
v 4 4 12
v 4 12 12
v 4 12 4
v 12 4 4
v 12 12 4
v 12 12 12
v 12 4 12
f 1 2 3
f 1 3 4
f 5 6 7
f 5 7 8
f 1 5 8
f 1 8 2
f 4 3 7
f 4 7 6
f 1 4 6
f 1 6 5
f 2 8 7
f 2 7 3
EOF

gt32_ok=1
for op in unite intersect subtract; do
  rc=$(run --op "$op" --a "$WORK/subbox_a.obj" --b "$WORK/subbox_b.obj" \
           --out "$WORK/gt32_$op.soup" --report "$WORK/gt32_$op.txt")
  if ! check "60面 op=$op exit" "$rc" "0"; then gt32_ok=0; continue; fi
  if [ ! -s "$WORK/gt32_$op.soup" ] \
     || ! grep -qx 'meshes 48 12' "$WORK/gt32_$op.soup" \
     || grep -qx 'polygons 0' "$WORK/gt32_$op.soup" \
     || ! grep -qE '^splits [1-9][0-9]*$' "$WORK/gt32_$op.txt"; then
    failures=$(( failures + 1 ))
    echo "CHECK FAIL: 60面 op=$op の出力またはセル木分割報告が不正"
    gt32_ok=0
  fi
done
if [ "$gt32_ok" = "1" ]; then bump "cli_general_gt32_ops"; fi

# ★ 60 面セル木経路の決定性（2 回目がバイト単位で同一）
rc=$(run --op unite --a "$WORK/subbox_a.obj" --b "$WORK/subbox_b.obj" --out "$WORK/gt32_u2.soup")
if check "60面 決定性の 2 回目 exit" "$rc" "0"; then
  if cmp -s "$WORK/gt32_unite.soup" "$WORK/gt32_u2.soup"; then
    bump "cli_general_gt32_deterministic"
  else
    failures=$(( failures + 1 )); echo "CHECK FAIL: 60面 2 回の出力が一致しない"
  fi
fi

# ★ 60 面セル木経路の並列決定性（--threads 1/2/4 で 3 演算ともバイト単位で同一・--dry-run も一致）
par_ok=1
for op in unite intersect subtract; do
  for th in 1 2 4; do
    rc=$(run --op "$op" --a "$WORK/subbox_a.obj" --b "$WORK/subbox_b.obj" \
             --out "$WORK/gt32_t${th}_$op.soup" --threads "$th")
    if ! check "60面 op=$op threads=$th exit" "$rc" "0"; then par_ok=0; continue; fi
    if ! cmp -s "$WORK/gt32_$op.soup" "$WORK/gt32_t${th}_$op.soup"; then
      failures=$(( failures + 1 ))
      echo "CHECK FAIL: 60面 op=$op threads=$th の出力が既定実行と一致しない"
      par_ok=0
    fi
  done
done
rc_d1=$(run --op unite --a "$WORK/subbox_a.obj" --b "$WORK/subbox_b.obj" \
            --out "$WORK/gt32_dry1.soup" --dry-run --report "$WORK/gt32_dry1.txt" --threads 1)
rc_d4=$(run --op unite --a "$WORK/subbox_a.obj" --b "$WORK/subbox_b.obj" \
            --out "$WORK/gt32_dry4.soup" --dry-run --report "$WORK/gt32_dry4.txt" --threads 4)
if check "60面 dry-run threads=1 exit" "$rc_d1" "0" \
   && check "60面 dry-run threads=4 exit" "$rc_d4" "0"; then
  if [ -e "$WORK/gt32_dry1.soup" ] || [ -e "$WORK/gt32_dry4.soup" ] \
     || [ ! -s "$WORK/gt32_dry1.txt" ] \
     || ! cmp -s "$WORK/gt32_unite.txt" "$WORK/gt32_dry1.txt" \
     || ! cmp -s "$WORK/gt32_dry1.txt" "$WORK/gt32_dry4.txt"; then
    failures=$(( failures + 1 ))
    echo "CHECK FAIL: 60面 --dry-run threads=1/4 の未書出しまたは報告一致が不正"
    par_ok=0
  fi
else
  par_ok=0
fi
if [ "$par_ok" = "1" ]; then bump "cli_general_gt32_parallel_deterministic"; fi

# ★ Track H: --assume-nsi / --assume-nnc の不正引数拒否
bad_assume_ok=1
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/bad_nnc.soup" --assume-nnc)
if ! check "--assume-nnc 単独拒否" "$rc" "1" || [ -e "$WORK/bad_nnc.soup" ]; then bad_assume_ok=0; fi
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/bad_nsi2.soup" --assume-nsi --assume-nsi)
if ! check "--assume-nsi 重複拒否" "$rc" "1" || [ -e "$WORK/bad_nsi2.soup" ]; then bad_assume_ok=0; fi
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/bad_nnc2.soup" --assume-nsi --assume-nnc --assume-nnc)
if ! check "--assume-nnc 重複拒否" "$rc" "1" || [ -e "$WORK/bad_nnc2.soup" ]; then bad_assume_ok=0; fi
if [ "$bad_assume_ok" = "1" ]; then bump "cli_bad_assume_flags"; fi

# ★ Track H: --assume-nsi / --assume-nnc の 3 演算バイト完全一致と early_discarded 報告
assume_ok=1
for op in unite intersect subtract; do
  rc1=$(run --op "$op" --a "$WORK/subbox_a.obj" --b "$WORK/subbox_b.obj" \
            --out "$WORK/gt32_nsi_$op.soup" --assume-nsi --report "$WORK/gt32_nsi_$op.txt")
  rc2=$(run --op "$op" --a "$WORK/subbox_a.obj" --b "$WORK/subbox_b.obj" \
            --out "$WORK/gt32_nnc_$op.soup" --assume-nsi --assume-nnc --threads 2)
  if ! check "60面 op=$op --assume-nsi exit" "$rc1" "0" \
     || ! check "60面 op=$op --assume-nsi --assume-nnc exit" "$rc2" "0"; then
    assume_ok=0
    continue
  fi
  if ! cmp -s "$WORK/gt32_$op.soup" "$WORK/gt32_nsi_$op.soup" \
     || ! cmp -s "$WORK/gt32_$op.soup" "$WORK/gt32_nnc_$op.soup" \
     || ! grep -qE '^early_discarded [0-9]+$' "$WORK/gt32_nsi_$op.txt"; then
    failures=$(( failures + 1 ))
    echo "CHECK FAIL: 60面 op=$op --assume-nsi/--assume-nnc の一致または early_discarded 報告が不正"
    assume_ok=0
  fi
done
if [ "$assume_ok" = "1" ]; then bump "cli_assume_nsi_nnc_exact"; fi

# ★ 60 面セル木経路の近似 export
rc=$(run --op unite --a "$WORK/subbox_a.obj" --b "$WORK/subbox_b.obj" \
         --out "$WORK/gt32_x.soup" --export-obj "$WORK/gt32_x.obj")
if check "60面 export exit" "$rc" "0"; then
  if [ -s "$WORK/gt32_x.obj" ] && grep -q 'staged rounding' "$WORK/gt32_x.obj"; then
    bump "cli_general_gt32_export_obj"
  else
    failures=$(( failures + 1 )); echo "CHECK FAIL: 60面 近似 export が作られていない"
  fi
fi

# ★ --max-faces 59 で 60 面目を拒否
rc=$(run --op unite --a "$WORK/subbox_a.obj" --b "$WORK/subbox_b.obj" \
         --out "$WORK/gt32_lim.soup" --max-faces 59)
if check "60面 (--max-faces 59)" "$rc" "4"; then
  if grep -q '60 or more (limit 59)' "$WORK/stderr.txt" && [ ! -e "$WORK/gt32_lim.soup" ]; then
    bump "cli_max_faces_custom_limit"
  else
    failures=$(( failures + 1 )); echo "CHECK FAIL: --max-faces 59 の表示または未公開が不正"
  fi
fi

# ★ --a と --b が同じ実体でも拒否しない（A ∪ A は正当な入力）
rc=$(run --op unite --a "$A" --b "$A" --out "$WORK/aa.soup")
check "A ∪ A は拒否しない" "$rc" "0" && bump "cli_same_input_allowed"

# ---- 保存の失敗: rename が失敗する形（★ 故障注入の旗を使わない）-----------------
#   --out に「既存の空でないディレクトリー」を与えると、一時ファイルは作れて
#   rename が EISDIR / ENOTEMPTY で失敗する。★ 旧出力は無傷。
KEEP2_BODY='keep-body'
mkdir -p "$WORK/asdir" && printf '%s\n' "$KEEP2_BODY" > "$WORK/asdir/keep"
printf '%s\n' "$KEEP2_BODY" > "$WORK/asdir-keep.expect"
rc=$(run --op unite --a "$A" --b "$B" --out "$WORK/asdir")
if check "rename 失敗の終了値" "$rc" "12"; then
  # ★ 段が rename（=4）であること。一時作成の失敗（=0）で代替合格しない。
  #   ★ 4 は src/ember_tool/soup_io.hpp の enum SaveStage の並び
  #     （create_temp=0, write=1, fsync_file=2, close_file=3, rename=4, fsync_dir=5）による。
  #   ★ 旧内容は全文で一致していること。
  # ★ 取得の【成否】と【全文一致】を別々に。$(cat …; echo X) は読取り失敗を隠し、
  #   $(cat …) だけでは末尾改行の違いを見落とす。
  can_read "$WORK/asdir/keep"
  keep2_ok="$read_ok"
  keep2_state=$(same_file "$WORK/asdir/keep" "$WORK/asdir-keep.expect")
  if grep -q 'not_published' "$WORK/stderr.txt" && grep -q 'stage=4' "$WORK/stderr.txt" \
     && [ "$keep2_ok" = "1" ] && [ "$keep2_state" = "same" ]; then
    bump "cli_rename_failure_not_published"
  else
    failures=$(( failures + 1 ))
    echo "CHECK FAIL: rename 失敗の段・診断・旧内容のいずれかが合わない"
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

# ---- 新規 CLI 機能: 反復 CSG (--a-soup / --binary-out)・Binary STL・三角形化 OBJ・多入力 (--mesh / xor) ----
rc1=$(run --op unite --a "$A" --b "$B" --out "$WORK/step1.esoup" --binary-out --export-obj "$WORK/tri.obj" --triangulate --export-stl "$WORK/out.stl")
rc2=$(run --op subtract --a-soup "$WORK/step1.esoup" --b "$B" --out "$WORK/step2.soup")
rc_dry_stl=$(run --op unite --a "$A" --b "$B" --out "$WORK/drystl.soup" --export-stl "$WORK/drystl.stl" --dry-run)
if check "反復 CSG step1 (--binary-out + --export-stl + --triangulate)" "$rc1" "0" \
   && check "反復 CSG step2 (--a-soup)" "$rc2" "0" \
   && check "--dry-run + --export-stl 拒否" "$rc_dry_stl" "1" \
   && [ -s "$WORK/step1.esoup" ] && [ -s "$WORK/step2.soup" ] \
   && [ -s "$WORK/tri.obj" ] && [ -s "$WORK/out.stl" ]; then
  bump "cli_iterated_soup_stl_triangulate"
else
  failures=$(( failures + 1 )); echo "CHECK FAIL: 反復 CSG / binary-out / export-stl / triangulate のいずれかが失敗"
fi

rc_m3=$(run --op unite --mesh "$A" --mesh "$B" --mesh "$B" --out "$WORK/m3.soup")
rc_xor=$(run --op xor --a "$A" --b "$B" --out "$WORK/xor.soup")
rc_mbad=$(run --op unite --mesh "$A" --a "$B" --out "$WORK/mbad.soup")
if check "多入力 --mesh x3" "$rc_m3" "0" \
   && check "--op xor" "$rc_xor" "0" \
   && check "--mesh と --a 混在拒否" "$rc_mbad" "1" \
   && [ -s "$WORK/m3.soup" ] && [ -s "$WORK/xor.soup" ]; then
  bump "cli_multi_mesh_and_xor"
else
  failures=$(( failures + 1 )); echo "CHECK FAIL: 多入力 --mesh / --op xor のいずれかが失敗"
fi

# ---- EMBER §6 厳密スープ再入力 詳細番人（--a-soup / --b-soup / 並列決定性 / 変換不一致 / dry-run）----
cat > "$WORK/box_c.obj" <<'EOF'
v 0.2 0.2 0.2
v 1.2 0.2 0.2
v 1.2 1.2 0.2
v 0.2 1.2 0.2
v 0.2 0.2 1.2
v 1.2 0.2 1.2
v 1.2 1.2 1.2
v 0.2 1.2 1.2
f 1 3 2
f 1 4 3
f 5 6 7
f 5 7 8
f 1 2 6
f 1 6 5
f 3 4 8
f 3 8 7
f 1 5 8
f 1 8 4
f 2 3 7
f 2 7 6
EOF

# Step 1: OBJ + OBJ (explicit transform) -> s_step1.soup
rc=$(run --op unite --a "$A" --b "$WORK/box_c.obj" --out "$WORK/s_step1.soup" \
         --quantize-scale 1000 --quantize-origin 0 0 0)
if check "soup step1 exit" "$rc" "0"; then
  # Step 2: --a-soup + --b (inherits transform) -> s_step2.soup
  rc=$(run --op subtract --a-soup "$WORK/s_step1.soup" --b "$B" --out "$WORK/s_step2.soup" \
           --export-obj "$WORK/s_step2.obj")
  if check "soup step2 (--a-soup + --b) exit" "$rc" "0"; then
    # Step 3: --a + --b-soup (explicit matching transform) -> s_step3.soup
    rc=$(run --op unite --a "$A" --b-soup "$WORK/s_step2.soup" --out "$WORK/s_step3.soup" \
             --quantize-scale 1000 --quantize-origin 0 0 0)
    if check "soup step3 (--a + --b-soup) exit" "$rc" "0" && [ -s "$WORK/s_step3.soup" ] && [ -s "$WORK/s_step2.obj" ]; then
      bump "cli_soup_reinput_iterated"
    else
      failures=$(( failures + 1 )); echo "CHECK FAIL: soup iterated CSG failed"
    fi
  fi
fi

# Soup + Soup
rc=$(run --op intersect --a-soup "$WORK/s_step1.soup" --b-soup "$WORK/s_step2.soup" --out "$WORK/both_soup.soup")
if check "soup+soup exit" "$rc" "0" && [ -s "$WORK/both_soup.soup" ]; then
  bump "cli_soup_both_inputs"
else
  failures=$(( failures + 1 )); echo "CHECK FAIL: --a-soup + --b-soup failed"
fi

# Parallel cell-tree bit-identity with soup input
rc1=$(run --op subtract --a-soup "$WORK/s_step1.soup" --b "$WORK/box_c.obj" \
          --leaf-threshold 8 --threads 1 --out "$WORK/soup_p1.soup")
rc2=$(run --op subtract --a-soup "$WORK/s_step1.soup" --b "$WORK/box_c.obj" \
          --leaf-threshold 8 --threads 2 --out "$WORK/soup_p2.soup")
if check "soup parallel t=1" "$rc1" "0" && check "soup parallel t=2" "$rc2" "0"; then
  if cmp -s "$WORK/soup_p1.soup" "$WORK/soup_p2.soup"; then
    bump "cli_soup_parallel_deterministic"
  else
    failures=$(( failures + 1 )); echo "CHECK FAIL: soup t=1 and t=2 differ"
  fi
fi

# Mutual exclusion & corrupt soup
rc_ma=$(run --op unite --a "$A" --a-soup "$WORK/s_step1.soup" --b "$B" --out "$WORK/bad_ma.soup")
rc_mb=$(run --op unite --a "$A" --b "$B" --b-soup "$WORK/s_step1.soup" --out "$WORK/bad_mb.soup")
printf 'not-a-soup\n' > "$WORK/corrupt.soup"
rc_cor=$(run --op unite --a-soup "$WORK/corrupt.soup" --b "$B" --out "$WORK/bad_cor.soup")
if check "mutual excl a" "$rc_ma" "1" && check "mutual excl b" "$rc_mb" "1" && check "corrupt soup" "$rc_cor" "2"; then
  bump "cli_soup_bad_args"
fi

# Transform mismatch (soup+soup and soup+explicit)
rc_s2=$(run --op unite --a "$A" --b "$B" --out "$WORK/other_scale.soup" \
            --quantize-scale 2000 --quantize-origin 0 0 0)
rc_mm1=$(run --op unite --a-soup "$WORK/s_step1.soup" --b-soup "$WORK/other_scale.soup" --out "$WORK/mm1.soup")
rc_mm2=$(run --op unite --a-soup "$WORK/s_step1.soup" --b "$B" --out "$WORK/mm2.soup" \
             --quantize-scale 2000 --quantize-origin 0 0 0)
if check "other_scale build" "$rc_s2" "0" && check "soup+soup mismatch" "$rc_mm1" "3" && check "soup+explicit mismatch" "$rc_mm2" "3"; then
  bump "cli_soup_transform_mismatch"
fi

# Soup dry-run writes nothing
rc_dr=$(run --op unite --a-soup "$WORK/s_step1.soup" --b "$B" --out "$WORK/soup_never.soup" --dry-run)
if check "soup dry-run exit" "$rc_dr" "0" && [ ! -e "$WORK/soup_never.soup" ]; then
  bump "cli_soup_dry_run"
else
  failures=$(( failures + 1 )); echo "CHECK FAIL: soup dry-run wrote output"
fi

# ---- 名簿（★ この実行主体が自分で照合する）-------------------------------------
required=(
  cli_op_unite cli_op_intersect cli_op_subtract
  cli_empty_is_success cli_deterministic cli_dry_run_writes_nothing cli_export_obj
  cli_bad_op cli_out_is_input cli_write_targets_collide cli_dangling_symlink
  cli_dry_run_with_export cli_explicit_scale_zero cli_explicit_half
  cli_reject_attr_ref cli_reject_vn_line cli_reject_degenerate
  cli_too_many_faces cli_bad_max_faces cli_bad_cell_opts cli_bad_threads
  cli_general_gt32_ops cli_general_gt32_deterministic
  cli_general_gt32_parallel_deterministic
  cli_bad_assume_flags cli_assume_nsi_nnc_exact
  cli_general_gt32_export_obj cli_max_faces_custom_limit
  cli_same_input_allowed
  cli_path_probe_failed cli_probe_failed_before_save cli_read_failed_unpublished
  cli_stdout_failed_after_publish cli_stdout_failed_dry_run
  cli_rename_failure_not_published cli_side_output_failed_after_publish
  cli_dry_run_report_failed
  cli_iterated_soup_stl_triangulate cli_multi_mesh_and_xor
  cli_soup_reinput_iterated cli_soup_both_inputs cli_soup_parallel_deterministic
  cli_soup_bad_args cli_soup_transform_mismatch cli_soup_dry_run
)
# ★ 空の連想配列 + set -u は、古い bash（4.4 未満）で unbound variable になる。
if [ "${#count[@]}" -gt 0 ]; then
  for k in "${!count[@]}"; do printf '%-32s %d\n' "$k" "${count[$k]}"; done
fi
# ★ 名簿そのものが縮んでいないこと（名簿を空にすれば無検査で緑になる）
if [ "${#required[@]}" -lt 45 ]; then
  failures=$(( failures + 1 ))
  echo "ROSTER FAIL: required の件数 ${#required[@]} < 45"
fi
for name in "${required[@]}"; do
  if [ "${count[$name]:-0}" -le 0 ]; then
    failures=$(( failures + 1 ))
    echo "SENTINEL FAIL: $name == 0"
  fi
done
echo "failures = $failures"
[ "$failures" = "0" ] || exit 1
exit 0
