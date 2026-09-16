// A5-R1〜R6 の静的ゲート対照（SPEC 版0.12・草案 §15.2）。
// ★ このファイル自体は正常な構成でコンパイルできること（「コンパイル成功を期待」する側）。
//   非準拠の旗（-ffast-math など）を付けると generate.hpp の #error で落ちること（「指定診断による
//   コンパイル失敗を期待」する側）を、run_compile_fail.sh が同じソースで確かめる。
#include "ember/generate.hpp"

int main() {
  ember::GenerationDiagnostics d;
  ember::diag_reset(&d);
  return d.overflowed ? 1 : 0;
}
