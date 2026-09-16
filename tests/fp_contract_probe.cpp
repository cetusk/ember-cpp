// 積和の単一丸め（縮約）の異常対照。★ 別ビルドが要るので、既定の試験には入れない。
//
// 使い方（実行には別途の許可が要る）:
//   g++ -std=c++17 -I src -ffp-contract=fast -mfma tests/fp_contract_probe.cpp -o /tmp/fpc
//   /tmp/fpc     → 10 なら「縮約を検出した」、11 なら「縮約があるのに検出できなかった」
//
// ★ generate.hpp は静的ゲートで -ffast-math 系を拒否するが、-ffp-contract=fast は
//   定義済みマクロに現れないので通る。だからこそ実行時プローブで見る必要がある。
#include "ember/generate.hpp"

int main() {
  // 縮約のあるビルドでは probe_no_single_rounding() が偽になるはず。
  return ember::detail_a5g::probe_no_single_rounding() ? 11 : 10;
}
