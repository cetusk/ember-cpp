// EA-12(a) 追補（CODE_REVIEW CR-3）: 同じ肢数（4 肢）内での縮小 251 -> 250 も
// コンパイルエラーになること。肢数だけを比較する変異はこの試験が検出する。
#include "ember/bounded_int.hpp"

int main() {
  ember::BoundedInt<251> x;
  ember::BoundedInt<250> bad = x;  // 同肢数でも B の縮小: static_assert で失敗
  (void)bad;
  return 0;
}
