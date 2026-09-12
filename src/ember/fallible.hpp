// 失敗し得る結果の器（SPEC 版0.4 §2.3〜2.4、ARITHMETIC_BOUNDS 版3 §9、CODE_REVIEW CR-1/CR-3）。
// - E は【失敗理由だけ】を列挙する enum（成功を表す値を持たない）。したがって
//   failure() から成功状態を偽造することは構造的にできない（CR-1 の対応。
//   assert に頼らず、新たな停止契約も追加しない）。
// - 通常の入力エラーは失敗結果として返す（プロセスを停止しない）。
// - 失敗結果への value() は契約違反であり、リリースビルドでも std::abort() で停止する
//   （停止前に固有の診断メッセージを stderr へ出す）。
// - 失敗時は T を構成しない（格納域はゼロ初期化の生バイトのままで、API 上到達不能）。
//   コピー・代入・破棄も構成状態に従う。
#ifndef EMBER_FALLIBLE_HPP
#define EMBER_FALLIBLE_HPP

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>

namespace ember {

template <class T, class E>
class Fallible {
 public:
  static Fallible success(const T& v) {
    Fallible f;
    f.ok_ = true;
    ::new (static_cast<void*>(f.storage_)) T(v);
    return f;
  }
  // E に「成功」を表す値が存在しないため、この生成器で成功状態は作れない
  static Fallible failure(E e) {
    Fallible f;
    f.ok_ = false;
    f.error_ = e;
    return f;
  }

  Fallible(const Fallible& o) : ok_(o.ok_), error_(o.error_) {
    if (ok_)
      ::new (static_cast<void*>(storage_)) T(*o.ptr());
    else
      std::memset(storage_, 0, sizeof(storage_));
  }
  Fallible& operator=(const Fallible& o) {
    if (this == &o) return *this;
    if (ok_) ptr()->~T();
    ok_ = o.ok_;
    error_ = o.error_;
    if (o.ok_)
      ::new (static_cast<void*>(storage_)) T(*o.ptr());
    else
      std::memset(storage_, 0, sizeof(storage_));
    return *this;
  }
  ~Fallible() {
    if (ok_) ptr()->~T();
  }

  bool ok() const { return ok_; }
  // 成功・失敗のどちらでも呼べる観測（誤用経路を作らないため、失敗理由は照合式で返す）
  bool has_error(E e) const { return !ok_ && error_ == e; }

  // 成功時のみ。失敗結果への呼び出しは契約違反 → リリースでも停止（R5）。
  const T& value() const {
    if (!ok_) contract_violation();
    return *ptr();
  }

 private:
  Fallible() : ok_(false), error_() { std::memset(storage_, 0, sizeof(storage_)); }

  [[noreturn]] static void contract_violation() {
    // 停止位置を識別する固有診断（EA-12 は本文まで照合し、別理由の abort と区別する）
    std::fputs("ember: contract violation: value() on failed result\n", stderr);
    std::fflush(stderr);
    assert(false && "ember: value() on failed result");
    std::abort();
  }

  const T* ptr() const { return std::launder(reinterpret_cast<const T*>(storage_)); }
  T* ptr() { return std::launder(reinterpret_cast<T*>(storage_)); }

  bool ok_;
  E error_;  // 失敗時のみ意味を持つ（成功時は既定値のまま、観測手段なし）
  alignas(T) unsigned char storage_[sizeof(T)];
};

}  // namespace ember

#endif  // EMBER_FALLIBLE_HPP
