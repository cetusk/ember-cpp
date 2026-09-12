// EA-12(a) の負の対照: 幅を正しく受ければ同型のコードはコンパイルできる。
#include "ember/bounded_int.hpp"

int main() {
  ember::BoundedInt<196> x;
  ember::BoundedInt<55> a;
  ember::BoundedInt<251> good = ember::mul(x, a);
  ember::BoundedInt<256> wider = good;  // 拡大は可
  (void)wider;
  return 0;
}
