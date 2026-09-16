#!/usr/bin/env bash
# C5: ベンチの機構を壊した負の対照（docs/BENCH_C5_PLAN.md 版4）。
#
# ★ リポジトリを変更しない。一時領域へ複製して変異させる。
# ★ 出力先は新規のみ。削除も上書きもしない。
# ★ 各段（複製・変異・構成・ビルド・実行）の【終了コードを別々に記録する】。
# ★ 【基盤失敗】と【検出】を区別する。ビルドが落ちたものを「検出」と数えない。
# ★ 判定の自己診断を先に回す。失敗したら実作業を始めない。
#
# 使い方:
#   tests/run_bench_mutation_tests.sh <出力ディレクトリー（新規）> [--self-check] [--only=ID]
#
# 終了コード: 0=すべて期待どおり / 2=期待と違う結果あり / 90=前提の問題 / 91=基盤失敗
set -u
export LC_ALL=C

OUT=""; SELF_CHECK=0; ONLY=""
for a in "$@"; do
  case "$a" in
    --self-check) SELF_CHECK=1 ;;
    --only=*)     ONLY="${a#--only=}" ;;
    *)            OUT="$a" ;;
  esac
done

pre()  { echo "[前提の問題] $*" >&2; exit 90; }
note() { printf '%s\n' "$*"; }

# ---- 判定を純関数に切り出す（自己診断できるようにする）----------------------
#
# 期待と実際から評決を出す。★ ここが誤っていれば全部の結論が誤る。
#   引数: 期待rc / 実rc / 準備rc / 構成rc / ビルドrc / 無変異時のrc / 期待診断（改行区切りで複数）/ 実出力
# 評決:
#   DETECTED  期待どおりに検出（rc も【すべての】必須診断も一致）
#   SURVIVED  ★ 壊したのに、無変異のときと同じ結果になった（検査が拾えていない）
#   NOPRE     ★ 変異の【前提】が成立していない（例: 退化注入が効いていない）。
#             検査の見逃しではないので、生存件数に混ぜない（BENCH_REVIEW §21）
#   INFRA     準備・構成・ビルドの失敗（検出とは数えない）
#   MISMATCH  落ちたが理由が違う
#
# ★ want_pat は改行区切りで複数指定でき、【すべて】一致しなければ DETECTED にしない
#    （M-8b を「終了 0 だけ」で検出扱いにしないため。BENCH_REVIEW §20）
classify_outcome() {
  local want_rc="$1" got_rc="$2" prep_rc="$3" cfg_rc="$4" bld_rc="$5" base_rc="$6"
  local pre_pat="$7" want_pat="$8" out="$9"
  local pat grc miss=0

  # --- 段1: 基盤失敗を【最初に】区別する（検出とは数えない）---
  if [ "$cfg_rc" != "0" ] || [ "$bld_rc" != "0" ]; then echo "INFRA:build"; return 0; fi
  if [ "$prep_rc" != "0" ]; then echo "INFRA:prepare"; return 0; fi

  # --- 段2: 変異の【前提】が成立しているか（★ rc の判定より先。BENCH_REVIEW §22）---
  #     版 21 は rc の不一致を先に見ていたため、M-8a で「注入なし・終了 0」が
  #     前提を確かめる前に SURVIVED になっていた。M-8b だけ NOPRE に届いていた。
  if [ -n "$pre_pat" ]; then
    printf '%s' "$out" | grep -qE "$pre_pat"; grc=$?
    if [ "$grc" -ge 2 ]; then echo "INFRA:grep(rc=$grc)"; return 0; fi
    if [ "$grc" != "0" ]; then echo "NOPRE:前提の診断が出ていない"; return 0; fi
  fi

  # --- 段3: 終了コード ---
  if [ "$got_rc" != "$want_rc" ]; then
    if [ "$got_rc" = "$base_rc" ]; then echo "SURVIVED:rc=$got_rc(無変異と同じ)"; return 0; fi
    echo "MISMATCH:rc=$got_rc(期待 $want_rc)"; return 0
  fi

  # --- 段4: 必須診断（【すべて】一致が要る）---
  if [ -n "$want_pat" ]; then
    while IFS= read -r pat; do
      [ -z "$pat" ] && continue
      printf '%s' "$out" | grep -qE "$pat"; grc=$?
      if [ "$grc" -ge 2 ]; then echo "INFRA:grep(rc=$grc)"; return 0; fi
      [ "$grc" = "0" ] || miss=1
    done <<< "$want_pat"
    if [ "$miss" != "0" ]; then
      if [ "$got_rc" = "$base_rc" ]; then echo "SURVIVED:診断が揃わない(rc は無変異と同じ)"; return 0; fi
      echo "MISMATCH:診断不一致"; return 0
    fi
  fi
  echo "DETECTED"
}

# ---- 判定器の自己診断（実作業の前に必ず回す）--------------------------------
self_check() {
  local ng=0 n=0
  chk() { n=$((n+1)); [ "$2" = "$3" ] || { ng=$((ng+1)); printf '  ★ NG %-46s 期待 %s / 実際 %s\n' "$1" "$2" "$3"; return; }
          printf '  OK    %-46s = %s\n' "$1" "$3"; }
  note "== 判定の自己診断 =="
  # 基盤失敗が検出に化けないこと（最重要。旧ドライバーの RR-1 と同じ罠）
  chk "構成が落ちたら INFRA"        "INFRA:build" "$(classify_outcome 3 3 0 1 0 0 '' '' '')"
  chk "ビルドが落ちたら INFRA"      "INFRA:build" "$(classify_outcome 3 3 0 0 1 0 '' '' '')"
  chk "ビルド失敗は rc 一致でも INFRA" "INFRA:build" "$(classify_outcome 3 3 0 0 2 0 '' 'X' 'X')"
  chk "★ 準備（複製・setcap）失敗は INFRA" "INFRA:prepare" "$(classify_outcome 3 3 1 0 0 0 '' '' '')"
  # 正常な検出
  chk "期待 rc と一致し診断も一致"  "DETECTED"    "$(classify_outcome 3 3 0 0 0 0 '' 'ふが' 'ほげふが')"
  chk "診断の指定なしで rc 一致"    "DETECTED"    "$(classify_outcome 2 2 0 0 0 0 '' '' '')"
  chk "★ 複数診断が【すべて】一致"  "DETECTED"    "$(classify_outcome 0 0 0 0 0 3 '' "$(printf '%b' 'あ\nい')" 'あとい')"
  chk "★ 複数診断の【一部】しか一致しない" "SURVIVED:診断が揃わない(rc は無変異と同じ)" "$(classify_outcome 0 0 0 0 0 0 '' "$(printf '%b' 'あ\nい')" 'あだけ')"
  # ★ 生存（無変異と同じ結果）
  chk "★ 壊したのに無変異と同じ rc" "SURVIVED:rc=0(無変異と同じ)" "$(classify_outcome 3 0 0 0 0 0 '' '' '')"
  chk "★ M-8b: 注入ありで C1 到達なら検出" "DETECTED" "$(classify_outcome 0 0 0 0 0 3 '' "$(printf '%b' '失敗 [1-9][0-9]* 件\n\[C2\]')" '[C1] 失敗 1 件 / [C2] 呼出し回数')"
  chk "★ M-8b 注入なし = 前提不成立" "NOPRE:前提の診断が出ていない" "$(classify_outcome 0 0 0 0 0 0 '失敗 1 件' '失敗 1 件' '失敗 0 件（合格）')"
  chk "★ M-8a 注入なし = 前提不成立（生存にしない）" "NOPRE:前提の診断が出ていない" "$(classify_outcome 2 0 0 0 0 0 '失敗 1 件' '失敗 1 件' '失敗 0 件（合格）')"
  chk "★ 前提より先に基盤失敗を見る" "INFRA:build" "$(classify_outcome 2 0 0 0 1 0 '失敗 1 件' '失敗 1 件' '失敗 0 件（合格）')"
  chk "★ 前提が成立し診断も揃えば検出" "DETECTED" "$(classify_outcome 0 0 0 0 0 3 '失敗 1 件' '失敗 1 件' '[C1] 失敗 1 件')"
  chk "★ grep の検索エラーは INFRA"   "INFRA:grep(rc=2)" "$(classify_outcome 3 3 0 0 0 0 '' '[' 'x')"
  # 取り違え
  chk "落ちたが診断が違う"          "MISMATCH:診断不一致"   "$(classify_outcome 3 3 0 0 0 0 '' 'ふが' 'ほげ')"
  chk "別の異常終了と取り違えない"  "MISMATCH:rc=90(期待 2)" "$(classify_outcome 2 90 0 0 0 0 '' '' '')"
  note ""
  note "  $n 件中 $ng 件が不一致"
  [ "$ng" -eq 0 ] || { echo "  ★ 判定器が壊れている。実作業を始めない。"; return 3; }
  return 0
}

if [ "$SELF_CHECK" = "1" ]; then self_check; exit $?; fi

# ---- 前提 -------------------------------------------------------------------
[ -n "$OUT" ] || pre "出力ディレクトリー（新規）を指定してください"
[ -e "$OUT" ] && pre "出力先が既に存在します（新規のみ）: $OUT"
SRC_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
[ -f "$SRC_ROOT/bench/a0_bench.cpp" ] || pre "ベンチのソースがありません"
# ★ setcap は実行しなくなったので必須コマンドから外す（BENCH_REVIEW §21）
for t in cmake g++ python3 sha256sum diff; do command -v "$t" > /dev/null || pre "$t がありません"; done

# 判定の自己診断を先に回す（失敗したら実作業を始めない）
self_check || exit 3
note ""

mkdir -p "$OUT" || pre "出力先を作れません: $OUT"
REPORT="$OUT/report.txt"
set -o noclobber; : > "$REPORT" || pre "報告を作れません"; set +o noclobber

# ---- 報告の保存（★ 失敗したら【その場で止める】。BENCH_REVIEW §23）-----------
#
# 版21 の説明は誤っていた。旧コードの `| tee -a "$REPORT"` では
# **tee 自身がパイプラインの最後**なので、その失敗は終了コードに現れる。
# 本当の問題は **その終了コードを確認せず処理を続けたこと**である。
#
# 版23 の方針: **報告に書けない状態で後続の変異・構成・ビルドへ進まない。**
# 共通関数の中で終了 91 にする（フラグを立てて末尾まで走らせるのをやめた）。
say() {
  # ★ 【保存を先に試す】。保存できない結果を画面に出さない（BENCH_REVIEW §24）。
  #    版23 は画面へ出してから保存していたため、保存されなかった評決が画面に残った。
  if ! printf '%s\n' "$*" >> "$REPORT" 2>/dev/null; then
    printf '[基盤失敗] 報告を保存できません: %s\n' "$REPORT" >&2
    printf '[基盤失敗] 報告の保存に失敗した。結果は信用しない。ここで停止する。\n' >&2
    exit 91
  fi
  printf '%s\n' "$*"
  return 0
}

# ---- 変異の定義 -------------------------------------------------------------
# 各変異: ID|壊すもの|検査|期待rc|必須診断（\n 区切りで複数。【すべて】一致が要る）
#   検査: count-calls / self-check-judges / codegen
# ★ M-8b を「終了 0 だけ」で検出扱いにしない（BENCH_REVIEW §20）。
#    退化注入が効いていること（C1 が失敗 1 件を報告）と、
#    C1 を素通りして C2 に到達したことの【両方】を要求する。
#    注入が無ければ「失敗 0 件（合格）」になり、必須診断が揃わず SURVIVED になる。
MUTATIONS=(
  "M-1|対象演算|codegen|0|"
  "M-2|反復ループ|count-calls|3|★ 不一致"
  "M-3|全出力の消費|codegen|0|"
  "M-4|最適化除去の防止|codegen|0|"
  "M-5|計時経路の純度|codegen|0|"
  "M-6|入力の多様性|codegen|0|"
  "M-7|区間の定義|codegen|0|"
  "M-8a|C1 が働くか|count-calls|2|\[C1\] 全レコードの成功確認 → 失敗 [1-9][0-9]* 件\n★ 基盤失敗"
  "M-8b|C1 を外すと見逃すか|count-calls|0|\[C1\] 全レコードの成功確認 → 失敗 [1-9][0-9]* 件\n\[C2\] 呼出し回数の確認"
  "M-9|判定器そのもの|self-check-judges|3|件が不一致\n判定器が期待どおりに動いていません"
)

# 無変異のときの終了コード（SURVIVED の判定に使う）
base_rc_for() {
  case "$1" in
    count-calls)       echo 0 ;;
    self-check-judges) echo 0 ;;
    codegen)           echo 0 ;;
    *)                 echo 0 ;;
  esac
}

# 変異の適用（python3。失敗したら必ず非 0 を返す）
apply_mutation() {
  local id="$1" dir="$2"
  python3 - "$id" "$dir" << 'PYEOF'
import io, sys
mid, d = sys.argv[1], sys.argv[2]
B = d + "/bench/a0_bench.cpp"
H = d + "/bench/harness.hpp"

def edit(path, old, new, must=True):
    s = io.open(path, encoding='utf-8').read()
    if old not in s:
        if must:
            print("変異点が見つかりません: " + old[:60], file=sys.stderr); sys.exit(1)
        return
    io.open(path, 'w', encoding='utf-8').write(s.replace(old, new, 1))

if mid == "M-1":   # API 呼出しを消して定数を返す
    edit(B, "  auto v = intersect_3_planes(r.a, r.b, r.c);\n  return v.ok() ? fold_homo(v.value()) : ~0ULL;",
            "  (void)r;\n  return 12345ULL;")
elif mid == "M-3":  # 畳込みを 1 成分だけにする
    edit(B, "return fold(h.x1()) ^ fold(h.x2()) ^ fold(h.x3()) ^ fold(h.x4());",
            "return fold(h.x1());")
elif mid == "M-4":  # sink への書込みを消す
    edit(B, "  g_sink ^= acc;", "  (void)acc;")
elif mid == "M-5":  # 計時側に計数版を使う
    edit(B, "{\"B-OP4 intersect_3_planes\", t_op4<false>, c_op4<false>, c_min<false>, t_op4<true>,",
            "{\"B-OP4 intersect_3_planes\", t_op4<true>, c_op4<false>, c_min<false>, t_op4<true>,")
elif mid == "M-6":  # 添字を定数に固定
    edit(B, "                                       static_cast<std::uint64_t>(u)) & mask;",
            "                                       static_cast<std::uint64_t>(u)) & 0;")
elif mid == "M-2":  # 内側ループを 1 回だけにする
    edit(B, "    for (int u = 0; u < unroll; ++u) {", "    for (int u = 0; u < 1; ++u) {")
elif mid == "M-7":  # 区間の読取り順序を戻す（MSR を最外側に）
    edit(H, """    if (!read_tc(t0v, where)) return false;
    if (::clock_gettime(CLOCK_MONOTONIC, &w0) != 0)
      return fail(where, "clock_gettime(開始)", std::strerror(errno));
    if (!read_group(&g0, where)) return false;""",
            """    if (!read_group(&g0, where)) return false;
    if (::clock_gettime(CLOCK_MONOTONIC, &w0) != 0)
      return fail(where, "clock_gettime(開始)", std::strerror(errno));
    if (!read_tc(t0v, where)) return false;""")
    edit(H, """    if (!read_group(&g1, where)) return false;
    if (::clock_gettime(CLOCK_MONOTONIC, &w1) != 0)
      return fail(where, "clock_gettime(終了)", std::strerror(errno));
    if (!read_tc(t1v, where)) return false;""",
            """    if (!read_tc(t1v, where)) return false;
    if (::clock_gettime(CLOCK_MONOTONIC, &w1) != 0)
      return fail(where, "clock_gettime(終了)", std::strerror(errno));
    if (!read_group(&g1, where)) return false;""")
elif mid in ("M-8a", "M-8b"):
    # prepare の【後】に退化レコードを注入する（準備段階の拒否と取り違えないため）
    edit(B, """  // --- C1: 全レコードが成功する組か（計測不要） ---""",
            """  // ★ C5 M-8: prepare の後に退化レコードを注入する（準備段階の拒否ではない）
  {
    ember::SupportPlane deg = in.r4[0].a;
    in.r4[0].b = deg;  // 同一平面 3 枚 → 交点が一意に定まらない
    in.r4[0].c = deg;
    in.r4[0].a = deg;
  }

  // --- C1: 全レコードが成功する組か（計測不要） ---""")
    if mid == "M-8b":   # さらに C1 を無効化する
        edit(B, "    if (fails != 0) return 2;", "    if (false) return 2;")
elif mid == "M-9":  # 判定器を常に合格にする
    edit(B, "  return {spread <= kSpreadLimit, spread};", "  return {true, spread};")
    edit(B, "  return {(pa > 0 && pb > 0 && rel <= kRelLimit && rel >= -kRelLimit), rel};",
            "  return {true, rel};")
else:
    print("未知の変異: " + mid, file=sys.stderr); sys.exit(1)
print("変異を適用しました: " + mid)
PYEOF
}

# ---- 実行 -------------------------------------------------------------------
say "== C5 ベンチ変異検査 =="
say "日時: $(date -Iseconds)"
say "リポジトリ: $SRC_ROOT"
say "★ リポジトリは変更しない。一時領域に複製して変異させる。"
say ""

n_det=0; n_surv=0; n_infra=0; n_mis=0; n_manual=0; n_pre=0; MATCHED=0
for m in "${MUTATIONS[@]}"; do
  IFS='|' read -r ID WHAT CHECK WANT_RC WANT_PAT <<< "$m"
  [ -n "$ONLY" ] && [ "$ONLY" != "$ID" ] && continue

  MATCHED=$((MATCHED+1))
  D="$OUT/$ID"
  mkdir -p "$D" || { say "[基盤失敗] 出力先を作れません: $D"; n_infra=$((n_infra+1)); continue; }
  W="$D/work"
  # 複製（★ リポジトリには触れない）
  mkdir -p "$W" && cp -r "$SRC_ROOT/src" "$SRC_ROOT/bench" "$SRC_ROOT/tests" "$SRC_ROOT/tools" \
       "$SRC_ROOT/CMakeLists.txt" "$W/" 2>/dev/null
  COPY_RC=$?
  # ★ 複製に失敗したら以降へ進まない（旧版は継続していた）
  if [ "$COPY_RC" != "0" ]; then
    say "$(printf '%-5s %-22s → INFRA:copy（複製rc=%s）' "$ID" "$WHAT" "$COPY_RC")"
    n_infra=$((n_infra+1)); continue
  fi

  apply_mutation "$ID" "$W" > "$D/01-mutate.log" 2>&1; MUT_RC=$?
  # 変異の差分を残す。★ 保存の失敗も基盤失敗にする（diff は差がある=1 が正常）
  diff -ru "$SRC_ROOT/bench" "$W/bench" > "$D/02-diff.txt" 2>/dev/null; DIFF_RC=$?
  if [ "$DIFF_RC" -ge 2 ]; then
    say "$(printf '%-5s %-22s → INFRA:diff（rc=%s）' "$ID" "$WHAT" "$DIFF_RC")"
    n_infra=$((n_infra+1)); continue
  fi

  CFG_RC=1; BLD_RC=1; RUN_RC=999; OUTTXT=""
  if [ "$MUT_RC" = "0" ]; then
    cmake -S "$W" -B "$D/cmake" -DCMAKE_BUILD_TYPE=Release -DEMBER_BUILD_BENCH=ON \
      > "$D/03-configure.log" 2>&1; CFG_RC=$?
    if [ "$CFG_RC" = "0" ]; then
      # ★ -j1: 1 コア承認に合わせる（コメントは【必ず別行に置く】。
      #    行末に置くとリダイレクトと終了コード取得までコメント化される。BENCH_REVIEW §21）
      cmake --build "$D/cmake" -j1 --target ember_a0_bench > "$D/04-build.log" 2>&1; BLD_RC=$?
    fi
  fi

  PREP_RC=0
  if [ "$CFG_RC" = "0" ] && [ "$BLD_RC" = "0" ]; then
    BUILT="$D/cmake/ember_a0_bench"
    # ★ 実行ごとに【専用の】一時領域を作る（固定パスの使い回しをしない。§20）
    RUNDIR="$(mktemp -d "/tmp/c5mut-$ID-XXXXXX" 2>/dev/null)" || PREP_RC=10
    BIN="$RUNDIR/ember_a0_bench"
    if [ "$PREP_RC" = "0" ]; then cp "$BUILT" "$BIN" || PREP_RC=11; fi
    if [ "$PREP_RC" = "0" ]; then chmod +x "$BIN" || PREP_RC=12; fi
    # ★ 実行するバイナリが、ビルドしたものと同一であることをハッシュで照合する
    if [ "$PREP_RC" = "0" ]; then
      # ★ パイプは最後のコマンドの終了コードしか返さない。sha256sum 自体の rc を取る。
      H_BUILT_RAW="$(sha256sum "$BUILT" 2>/dev/null)"; RC_A=$?
      H_RUN_RAW="$(sha256sum "$BIN" 2>/dev/null)";     RC_B=$?
      if [ "$RC_A" != "0" ] || [ "$RC_B" != "0" ]; then
        PREP_RC=15
      else
        H_BUILT="${H_BUILT_RAW%% *}"; H_RUN="${H_RUN_RAW%% *}"
        # ★ 保存の失敗も判定へ届かせる
        if ! echo "built=$H_BUILT run=$H_RUN" > "$D/06-binhash.txt"; then PREP_RC=16
        elif [ -z "$H_BUILT" ] || [ "$H_BUILT" != "$H_RUN" ]; then PREP_RC=13; fi
      fi
    fi
    # ★ PMU を使わない検査に setcap は要らない。今回は全検査が非 PMU なので行わない。
    if ! { echo "PREP_RC=$PREP_RC"; echo "RUNDIR=$RUNDIR"
           echo "setcap: 行わない（全検査が非 PMU）"; } > "$D/06-prepare.log"; then
      [ "$PREP_RC" = "0" ] && PREP_RC=17
    fi

    if [ "$PREP_RC" = "0" ]; then
      case "$CHECK" in
        count-calls)       "$BIN" --count-calls > "$D/05-run.log" 2>&1; RUN_RC=$? ;;
        self-check-judges) "$BIN" --self-check-judges > "$D/05-run.log" 2>&1; RUN_RC=$? ;;
        codegen)
          bash "$SRC_ROOT/tools/codegen_check.sh" "$BUILT" "$D/codegen" \
               "$D/03-configure.log" > "$D/05-run.log" 2>&1; RUN_RC=$? ;;
      esac
      OUTTXT="$(cat "$D/05-run.log" 2>/dev/null)" || PREP_RC=14
    fi
    rm -rf "$RUNDIR"
  fi

  BASE_RC="$(base_rc_for "$CHECK")"
  # ★ M-8 は「退化注入が効いていること」が変異の前提。効いていなければ前提不成立。
  #    環境変数ではなく【明示の引数】にして、自己診断と本番の条件を揃える。
  case "$ID" in
    M-8a|M-8b) PRE_PAT='\[C1\] 全レコードの成功確認 → 失敗 1 件' ;;
    *)         PRE_PAT='' ;;
  esac
  V="$(classify_outcome "$WANT_RC" "$RUN_RC" "${PREP_RC:-0}" "$CFG_RC" "$BLD_RC" "$BASE_RC" \
       "$PRE_PAT" "$(printf '%b' "$WANT_PAT")" "$OUTTXT")"
  [ "$MUT_RC" != "0" ] && V="INFRA:mutate"
  [ "$COPY_RC" != "0" ] && V="INFRA:copy"
  # 生成コード確認は機械で合否を出さない（人が読む）
  if [ "$CHECK" = "codegen" ] && [ "${V%%:*}" = "DETECTED" ]; then V="MANUAL:未読（材料は $D/codegen）"; fi

  case "${V%%:*}" in
    DETECTED) n_det=$((n_det+1)) ;;
    MANUAL)   n_manual=$((n_manual+1)) ;;
    INFRA)    n_infra=$((n_infra+1)) ;;
    MISMATCH) n_mis=$((n_mis+1)) ;;
    SURVIVED) n_surv=$((n_surv+1)) ;;
    NOPRE)    n_pre=$((n_pre+1)) ;;
  esac

  say "$(printf '%-5s %-22s 検査=%-18s 複製rc=%s 変異rc=%s 構成rc=%s ビルドrc=%s 準備rc=%s 実行rc=%-4s → %s' \
    "$ID" "$WHAT" "$CHECK" "$COPY_RC" "$MUT_RC" "$CFG_RC" "$BLD_RC" "${PREP_RC:-0}" "$RUN_RC" "$V")"
done

say ""
say "== 集計 =="
say "  検出（期待どおり）: $n_det"
say "  ★ 生存（壊したのに無変異と同じ結果）: $n_surv"
say "  ★ 前提不成立（変異が効いていない。生存ではない）: $n_pre"
say "  未読（人が生成コードを読む）: $n_manual"
say "  期待と違う: $n_mis"
say "  基盤失敗（検出とは数えない）: $n_infra"
say ""
say "★ 「未読」は検出ではない。人が生成コードを読むまで結論を出さない。"
say "★ 基盤失敗は検出ではない。"

# ★ 不正な --only で 0 件成功にしない
if [ "$MATCHED" = "0" ]; then
  say "[前提の問題] --only=$ONLY に一致する変異がありません（実施 0 件）"
  exit 90
fi
[ "$n_mis" = "0" ] && [ "$n_infra" = "0" ] && [ "$n_surv" = "0" ] && [ "$n_pre" = "0" ] || exit 2
exit 0
