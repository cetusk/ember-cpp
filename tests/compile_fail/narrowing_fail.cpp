// EA-12(a): 縮小変換はコンパイルエラーになること（ARITHMETIC_BOUNDS §7）。
// このファイルは「コンパイルに失敗する」ことが期待値であり、ビルド対象に含めない。
#include "ember/bounded_int.hpp"

int main() {
  ember::BoundedInt<196> x;
  ember::BoundedInt<55> a;
  ember::BoundedInt<128> bad = ember::mul(x, a);  // 251 -> 128 の縮小: static_assert で失敗
  (void)bad;
  return 0;
}
