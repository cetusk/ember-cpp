// A0 ベンチ骨格 版3（BENCH_SPEC 版2、BENCH_REVIEW §8 に対応）。
//
// 版2 → 版3 の変更:
//   §8.2 V-1: 区間順序を MSR 最内側に（harness）。空区間を【複数回・前後・反復数別】に測り、
//              生値を主に保存する。【一律差引きはしない】。補正は条件を満たすときだけ参考値。
//   §8.3 V-2: スループット経路の合否を「反復数感度・再現性」に変更し、
//              U の線形性は【診断のみ】。レイテンシ経路は §4.2 の確認が済むまで【測らない】。
//   §8.4:     最小対照を追加（対象・入力畳込み対照・最小対照の 3 値を出す）。
//              実 API 呼出し回数の確認モード（--count-calls）。
//              生成コード記録は【指紋の一致】を要求。CLI は全桁消費を検査。
//              判定を 4 区分（基盤失敗 / 除去確認済み / 診断不一致 / 手動未実施）に分ける。
//
// 旧: 版2（BR-1〜BR-5 対応）。
//
// 版1 からの変更:
//   BR-1: 準備で成功を確認した【その組】を入力レコードとして保存し、測定・対照で共通に使う。
//         測定前に全レコードを 1 度ずつ実行して失敗 0 を確認する（失敗を数値に畳まない）。
//   BR-2: 対照は対象と同じ読出し・同じ間接呼出し・同じ畳込みを行い、API 呼出しだけを置換する。
//         畳込みは API 出力の【全成分】を消費する（未使用成分の計算が消えないように）。
//   BR-3: 性能値の出力を明示的にゲートする。生成コードの手動確認を記録したファイルを
//         指定しない限り、性能値は出さない。verify-only の成功範囲と未確認項目を必ず表示する。
//   BR-4: CPU・反復数・入力数・オプション値を演算前に検査し、準備の再試行を有界にする。
//   BR-5: 区間の入れ子（カウンター区間 ⊇ 壁時計区間）を明示し、区間の固定費を実測して報告する。
//         閾値は【仮の診断閾値】であり、不一致だけで「演算が消えた」と断定しない。
//
// ★ 算術コアには計装を入れない。ここは独立ターゲット（EMBER_BUILD_BENCH、既定 OFF）。
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "ember/geometry.hpp"
#include "harness.hpp"

using namespace ember;

namespace {

// ---- 設定（報告の先頭に全部出す。BENCH_SPEC §8） ---------------------------
struct Config {
  int cpu = 0;
  std::uint64_t iters = 200000;
  int inputs = 1024;
  bool verify_only = true;          // 既定は検証のみ（BR-3）
  const char* codegen_note = nullptr;  // 生成コード確認の記録（性能値を出すための必須条件）
};

constexpr int kMinInputs = 8;          // 準備・測定が 3 枚窓を使うため
constexpr int kMaxInputs = 1 << 20;
constexpr std::uint64_t kMaxIters = (1ULL << 40);  // iters*10*3 が溢れない範囲

// ---- 決定的な擬似乱数 -------------------------------------------------------
class Rng {
 public:
  explicit Rng(std::uint64_t seed) : s_(seed ? seed : 1) {}
  std::uint64_t next() {
    std::uint64_t x = s_;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    s_ = x;
    return x * 0x2545F4914F6CDD1DULL;
  }
  std::int64_t range(std::int64_t lo, std::int64_t hi) {
    return lo + static_cast<std::int64_t>(next() % static_cast<std::uint64_t>(hi - lo + 1));
  }

 private:
  std::uint64_t s_;
};

// ---- 畳込み: API 出力の【全成分】を消費する（BR-2） ------------------------
template <int B>
inline std::uint64_t fold(const BoundedInt<B>& v) {
  std::uint64_t a = 0;
  for (int i = 0; i < BoundedInt<B>::limb_count; ++i) a ^= v.raw_limb(i);
  return a;
}
inline std::uint64_t fold_bool(bool v) { return static_cast<std::uint64_t>(v); }
inline std::uint64_t fold_int(int v) { return static_cast<std::uint64_t>(v + 2); }
inline std::uint64_t fold_plane(const SupportPlane& p) {
  return fold(p.a()) ^ fold(p.b()) ^ fold(p.c()) ^ fold(p.d());  // 全 4 成分
}
inline std::uint64_t fold_homo(const HomogeneousPoint& h) {
  return fold(h.x1()) ^ fold(h.x2()) ^ fold(h.x3()) ^ fold(h.x4());  // 全 4 成分
}
inline std::uint64_t fold_point(const QuantizedPoint& p) {
  return fold(p.x()) ^ fold(p.y()) ^ fold(p.z());
}

// ---- 入力レコード（BR-1: 成功を確認した【その組】を保存する） ---------------
struct Rec1 { QuantizedPoint p, q, r; };                 // OP1: 非退化が確認済み
struct Rec2 { SupportPlane a, b; };                      // OP2
struct Rec3 { SupportPlane s; QuantizedPoint p; };       // OP3
struct Rec4 { SupportPlane a, b, c; };                   // OP4: 交点が存在することが確認済み
struct Rec5 { HomogeneousPoint h; SupportPlane s; };     // OP5

struct Inputs {
  std::vector<Rec1> r1;
  std::vector<Rec2> r2;
  std::vector<Rec3> r3;
  std::vector<Rec4> r4;
  std::vector<Rec5> r5;
  long tried_planes = 0, rejected_planes = 0;
  long tried_inter = 0, rejected_inter = 0;
};

// 準備。再試行は有界（BR-4）。失敗したら false。
bool prepare(const Config& cfg, Inputs* in, std::string* err) {
  Rng rng(0x9E3779B97F4A7C15ULL);
  const std::int64_t V = kCoordLimitV;
  const long max_attempts = static_cast<long>(cfg.inputs) * 1000 + 10000;

  auto rnd_point = [&]() {
    for (;;) {
      auto r = Entry::make_point(rng.range(-V, V), rng.range(-V, V), rng.range(-V, V));
      if (r.ok()) return r.value();  // 生成範囲は契約内なので必ず成功する
    }
  };

  // OP1 用: 非退化の三点組
  in->r1.reserve(static_cast<size_t>(cfg.inputs));
  {
    long attempts = 0;
    while (static_cast<int>(in->r1.size()) < cfg.inputs) {
      if (++attempts > max_attempts) { *err = "OP1 入力の準備が上限に達した"; return false; }
      QuantizedPoint a = rnd_point(), b = rnd_point(), c = rnd_point();
      ++in->tried_planes;
      if (!plane_from_points(a, b, c).ok()) { ++in->rejected_planes; continue; }
      in->r1.push_back(Rec1{a, b, c});
    }
  }

  // 平面の在庫（OP1 と同じ経路で作る）
  std::vector<SupportPlane> planes;
  planes.reserve(static_cast<size_t>(cfg.inputs) * 3);
  {
    long attempts = 0;
    while (planes.size() < static_cast<size_t>(cfg.inputs) * 3) {
      if (++attempts > max_attempts * 3) { *err = "平面在庫の準備が上限に達した"; return false; }
      auto r = plane_from_points(rnd_point(), rnd_point(), rnd_point());
      ++in->tried_planes;
      if (!r.ok()) { ++in->rejected_planes; continue; }
      planes.push_back(r.value());
    }
  }

  // OP2 / OP3
  in->r2.reserve(static_cast<size_t>(cfg.inputs));
  in->r3.reserve(static_cast<size_t>(cfg.inputs));
  for (int i = 0; i < cfg.inputs; ++i) {
    in->r2.push_back(Rec2{planes[static_cast<size_t>(i)], planes[static_cast<size_t>(i) + 1]});
    in->r3.push_back(Rec3{planes[static_cast<size_t>(i)], rnd_point()});
  }

  // OP4 用: 交点が存在する三平面組（確認した【その組】を保存）
  in->r4.reserve(static_cast<size_t>(cfg.inputs));
  in->r5.reserve(static_cast<size_t>(cfg.inputs));
  {
    long attempts = 0;
    size_t j = 0;
    while (static_cast<int>(in->r4.size()) < cfg.inputs) {
      if (++attempts > max_attempts) { *err = "OP4 入力の準備が上限に達した"; return false; }
      if (j + 3 > planes.size()) {
        // 在庫を使い切ったら作り足す（有界）
        auto r = plane_from_points(rnd_point(), rnd_point(), rnd_point());
        ++in->tried_planes;
        if (!r.ok()) { ++in->rejected_planes; continue; }
        planes.push_back(r.value());
        continue;
      }
      const SupportPlane& a = planes[j];
      const SupportPlane& b = planes[j + 1];
      const SupportPlane& c = planes[j + 2];
      ++in->tried_inter;
      auto h = intersect_3_planes(a, b, c);
      j += 1;  // 窓を 1 ずつ滑らせる（在庫を無駄にしない）
      if (!h.ok()) { ++in->rejected_inter; continue; }
      in->r4.push_back(Rec4{a, b, c});
      in->r5.push_back(Rec5{h.value(), planes[(j + 5) % planes.size()]});
    }
  }
  return true;
}

// ---- sink -------------------------------------------------------------------
volatile std::uint64_t g_sink = 0;

// ---- 対象／対照（BENCH_SPEC §4.4）--------------------------------------------
// ★ 対照は「API 呼出しだけを抜いた同一処理」ではない。
//    対象は API 出力を、入力畳込み対照は入力そのものを畳み込む（量も対象も違う）。
//    最小対照（定数の畳込み）と合わせ、3 値で挟んで報告する。
// Count=true の実体は API 呼出し回数を数える（計時しない別モード用。C2）。
std::uint64_t g_calls = 0;

template <bool Count>
std::uint64_t t_op1(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec1& r = in.r1[static_cast<size_t>(i)];
  auto v = plane_from_points(r.p, r.q, r.r);
  return v.ok() ? fold_plane(v.value()) : ~0ULL;  // 失敗は目立つ値（事前検証で 0 件）
}
template <bool Count>
std::uint64_t c_op1(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec1& r = in.r1[static_cast<size_t>(i)];
  return fold_point(r.p) ^ fold_point(r.q) ^ fold_point(r.r);
}
template <bool Count>
std::uint64_t t_op2(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec2& r = in.r2[static_cast<size_t>(i)];
  return fold_bool(are_planes_parallel(r.a, r.b));
}
template <bool Count>
std::uint64_t c_op2(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec2& r = in.r2[static_cast<size_t>(i)];
  return fold_plane(r.a) ^ fold_plane(r.b);
}
template <bool Count>
std::uint64_t t_op3(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec3& r = in.r3[static_cast<size_t>(i)];
  return fold(evaluate_at_integer_point(r.s, r.p));
}
template <bool Count>
std::uint64_t c_op3(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec3& r = in.r3[static_cast<size_t>(i)];
  return fold_plane(r.s) ^ fold_point(r.p);
}
template <bool Count>
std::uint64_t t_op4(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec4& r = in.r4[static_cast<size_t>(i)];
  auto v = intersect_3_planes(r.a, r.b, r.c);
  return v.ok() ? fold_homo(v.value()) : ~0ULL;
}
template <bool Count>
std::uint64_t c_op4(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec4& r = in.r4[static_cast<size_t>(i)];
  return fold_plane(r.a) ^ fold_plane(r.b) ^ fold_plane(r.c);
}
template <bool Count>
std::uint64_t t_op5(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec5& r = in.r5[static_cast<size_t>(i)];
  return fold_int(classify(r.h, r.s));
}
template <bool Count>
std::uint64_t c_op5(const Inputs& in, int i) {
  if (Count) ++g_calls;
  const Rec5& r = in.r5[static_cast<size_t>(i)];
  return fold_homo(r.h) ^ fold_plane(r.s);
}
// 最小対照: レコードは読まず、定数を畳み込むだけ（ループ＋間接呼出しの下限）
template <bool Count>
std::uint64_t c_min(const Inputs&, int i) {
  if (Count) ++g_calls;
  return static_cast<std::uint64_t>(i) ^ 0x9E3779B97F4A7C15ULL;
}

using OpFn = std::uint64_t (*)(const Inputs&, int);

struct Target {
  const char* name;
  OpFn target, control, min_control;      // 計時用（数えない）
  OpFn target_c, control_c, min_control_c;  // 呼出し回数の確認用
};
const Target kTargets[] = {
    {"B-OP1 plane_from_points", t_op1<false>, c_op1<false>, c_min<false>, t_op1<true>,
     c_op1<true>, c_min<true>},
    {"B-OP2 are_planes_parallel", t_op2<false>, c_op2<false>, c_min<false>, t_op2<true>,
     c_op2<true>, c_min<true>},
    {"B-OP3 evaluate_at_integer_point", t_op3<false>, c_op3<false>, c_min<false>, t_op3<true>,
     c_op3<true>, c_min<true>},
    {"B-OP4 intersect_3_planes", t_op4<false>, c_op4<false>, c_min<false>, t_op4<true>,
     c_op4<true>, c_min<true>},
    {"B-OP5 classify", t_op5<false>, c_op5<false>, c_min<false>, t_op5<true>, c_op5<true>,
     c_min<true>},
};

// ---- 測定の単位 -------------------------------------------------------------
struct LoopResult {
  bench::Region region;
  std::uint64_t ops = 0;
};

// ループ本体。【計測から分離】する（BENCH_REVIEW §9-1）。
// 非計時モード（--count-calls）はこれだけを呼び、PMU も時計も通さない。
void run_loop(const Config& cfg, const Inputs& in, int unroll, OpFn fn) {
  const std::uint64_t iters = cfg.iters;
  const int mask = cfg.inputs - 1;
  std::uint64_t acc = 0;
  for (std::uint64_t i = 0; i < iters; ++i) {
    for (int u = 0; u < unroll; ++u) {
      const int idx = static_cast<int>(i * static_cast<std::uint64_t>(unroll) +
                                       static_cast<std::uint64_t>(u)) & mask;
      acc ^= fn(in, idx);
    }
  }
  g_sink ^= acc;
}

bool run_throughput(bench::Counters& c, const Config& cfg, const Inputs& in, int unroll, OpFn fn,
                    const char* where, LoopResult* out) {
  auto work = [&]() -> bool {
    run_loop(cfg, in, unroll, fn);
    return true;
  };
  if (!c.measure(where, work, &out->region)) return false;
  out->ops = cfg.iters * static_cast<std::uint64_t>(unroll);
  return true;
}

double per_op_aperf(const LoopResult& r) {
  return static_cast<double>(r.region.d_aperf) / static_cast<double>(r.ops);
}

// 中央値（コピーして並べ替える。試験・計測補助なので確保してよい）
double median(std::vector<double> v) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return (n % 2) ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

// ---- 判定器（BENCH_C5_PLAN §2.1）-------------------------------------------
//
// ★ 本番の判定経路と自己診断は【同じ関数】を使う。
//    判定を本番側に書き写すと、自己診断は「写した側」しか検査しない。
// ★ 純関数にする（I/O も PMU も計時も持たない）ので、自己診断は計測なしで回せる。

constexpr double kSpreadLimit = 0.10;  // 再現性の幅の上限
constexpr double kRelLimit = 0.10;     // 反復数感度の相対差の上限

struct Verdict {
  bool ok;        // 合格か
  double metric;  // 判定に使った量（再現性=幅、反復数感度=相対差）
};

// 再現性: 幅 = (最大 - 最小) / 中央値。3 値未満は判定不能として不合格。
Verdict judge_reproducibility(std::vector<double> reps) {
  if (reps.size() < 3) return {false, 1.0};
  std::sort(reps.begin(), reps.end());
  const double med = median(reps);
  const double spread = (med > 0) ? (reps.back() - reps.front()) / med : 1.0;
  return {spread <= kSpreadLimit, spread};
}

// 反復数感度: 相対差 = (pb - pa) / pa。非正の値は判定不能として不合格。
Verdict judge_iteration_sensitivity(double pa, double pb) {
  const double rel = (pa > 0) ? (pb - pa) / pa : 1.0;
  return {(pa > 0 && pb > 0 && rel <= kRelLimit && rel >= -kRelLimit), rel};
}

// ---- CLI の厳密な解釈（BENCH_REVIEW §8.4: 全桁を消費したか確かめる） --------
bool parse_u64(const char* s, std::uint64_t* out) {
  if (!s || !*s) return false;
  char* end = nullptr;
  errno = 0;
  unsigned long long v = std::strtoull(s, &end, 10);
  if (errno != 0 || !end || *end != '\0') return false;
  *out = static_cast<std::uint64_t>(v);
  return true;
}
bool parse_int(const char* s, int* out) {
  std::uint64_t v = 0;
  if (!parse_u64(s, &v) || v > 0x7fffffffULL) return false;
  *out = static_cast<int>(v);
  return true;
}

#ifndef EMBER_BENCH_FINGERPRINT
#define EMBER_BENCH_FINGERPRINT "unknown"
#endif

// ---- 判定器の自己診断（BENCH_C5_PLAN §2.1、C5 の M-9 の前提）----------------
//
// ★ 本番と【同じ判定関数】に【固定の診断入力】を通す。
// ★ 計測も PMU も時計も使わない。純関数だけを呼ぶ。
// ★ 「判定器を常に合格にする」変異を入れると、期待が【不合格】の行が合格になり落ちる。
//    逆に「常に不合格」にすると、期待が【合格】の行が落ちる。どちらの向きも拾う。

struct JudgeCase {
  const char* name;
  bool want_ok;     // 正しい判定器が返すべき答え
  double want_pct;  // 判定に使う量（%）。表示と突合に使う
};

int run_self_check_judges() {
  std::printf("\n== 判定器の自己診断（本番と同じ関数・固定入力・計測なし）\n");
  std::printf("   再現性の幅 = (最大 - 最小) / 中央値、上限 %.0f%%\n", kSpreadLimit * 100.0);
  std::printf("   反復数感度の相対差 = (x10 - x1) / x1、上限 ±%.0f%%\n", kRelLimit * 100.0);

  int ng = 0, n = 0;
  auto chk = [&](const char* kind, const JudgeCase& c, const Verdict& got) {
    ++n;
    const double pct = got.metric * 100.0;
    // 量の突合は表示桁（小数 3 桁）で行う。判定だけでなく【量そのもの】も検査する。
    const bool ok_val = (std::fabs(pct - c.want_pct) < 5e-4);
    const bool ok_ver = (got.ok == c.want_ok);
    if (!ok_val || !ok_ver) ++ng;
    std::printf("   [%s] %-30s 判定 %s（期待 %s）／ 量 %+.3f%%（期待 %+.3f%%）→ %s\n", kind,
                c.name, got.ok ? "合格" : "不合格", c.want_ok ? "合格" : "不合格", pct,
                c.want_pct, (ok_val && ok_ver) ? "一致" : "★ 不一致");
  };

  // --- 再現性 ---
  {
    const JudgeCase c{"幅 0.995%（合格側）", true, 0.995};
    chk("再現性", c, judge_reproducibility({100.0, 100.5, 101.0}));
  }
  {
    const JudgeCase c{"幅 46.154%（不合格側）", false, 46.154};
    chk("再現性", c, judge_reproducibility({100.0, 130.0, 160.0}));
  }
  {  // 境界のすぐ内側: (110-100)/100.5 = 9.950%
    const JudgeCase c{"境界の内側 9.950%", true, 9.950};
    chk("再現性", c, judge_reproducibility({100.0, 100.5, 110.0}));
  }
  {  // 境界のすぐ外側: (111-100)/100.5 = 10.945%
    const JudgeCase c{"境界の外側 10.945%", false, 10.945};
    chk("再現性", c, judge_reproducibility({100.0, 100.5, 111.0}));
  }
  {  // 3 値未満は判定不能 → 不合格
    const JudgeCase c{"2 値しかない（判定不能）", false, 100.000};
    chk("再現性", c, judge_reproducibility({100.0, 101.0}));
  }
  {  // 中央値 0 → 判定不能
    const JudgeCase c{"中央値 0（判定不能）", false, 100.000};
    chk("再現性", c, judge_reproducibility({0.0, 0.0, 0.0}));
  }

  // --- 反復数感度 ---
  {
    const JudgeCase c{"+1%（合格側）", true, 1.000};
    chk("反復数", c, judge_iteration_sensitivity(100.0, 101.0));
  }
  {
    const JudgeCase c{"+100%（不合格側）", false, 100.000};
    chk("反復数", c, judge_iteration_sensitivity(100.0, 200.0));
  }
  {
    const JudgeCase c{"-1%（負側も合格）", true, -1.000};
    chk("反復数", c, judge_iteration_sensitivity(100.0, 99.0));
  }
  {  // 負側の外側: (89-100)/100 = -11%
    const JudgeCase c{"-11%（負側の外側）", false, -11.000};
    chk("反復数", c, judge_iteration_sensitivity(100.0, 89.0));
  }
  {
    const JudgeCase c{"x1 が 0（判定不能）", false, 100.000};
    chk("反復数", c, judge_iteration_sensitivity(0.0, 100.0));
  }
  {
    const JudgeCase c{"x10 が 0（判定不能）", false, -100.000};
    chk("反復数", c, judge_iteration_sensitivity(100.0, 0.0));
  }

  std::printf("\n   %d 件中 %d 件が不一致\n", n, ng);
  if (ng != 0) {
    std::printf("   ★ 判定器が期待どおりに動いていません。変異検査へ進まないでください。\n");
    return 3;
  }
  std::printf("   判定器は固定入力に対して期待どおり（★ これは判定器の検査であり、\n");
  std::printf("     測定値が正しいことも、閾値が適切であることも示しません）。\n");
  return 0;
}

}  // namespace

// ---- 主処理 -----------------------------------------------------------------
int main(int argc, char** argv) {
  Config cfg;
  bool count_calls = false;
  bool self_check_judges = false;
  auto need = [&](int& i) -> const char* {
    if (i + 1 >= argc) {
      std::printf("引数 %s に値がありません\n", argv[i]);
      std::exit(90);
    }
    return argv[++i];
  };
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--cpu")) {
      if (!parse_int(need(i), &cfg.cpu)) { std::printf("--cpu の値が不正です\n"); return 90; }
    } else if (!std::strcmp(argv[i], "--iters")) {
      if (!parse_u64(need(i), &cfg.iters)) { std::printf("--iters の値が不正です\n"); return 90; }
    } else if (!std::strcmp(argv[i], "--inputs")) {
      if (!parse_int(need(i), &cfg.inputs)) { std::printf("--inputs の値が不正です\n"); return 90; }
    } else if (!std::strcmp(argv[i], "--verify-only")) {
      cfg.verify_only = true;
    } else if (!std::strcmp(argv[i], "--count-calls")) {
      count_calls = true;
    } else if (!std::strcmp(argv[i], "--self-check-judges")) {
      self_check_judges = true;
    } else if (!std::strcmp(argv[i], "--report-performance")) {
      cfg.verify_only = false;
    } else if (!std::strcmp(argv[i], "--codegen-note")) {
      cfg.codegen_note = need(i);
    } else if (!std::strcmp(argv[i], "--repeat") || !std::strcmp(argv[i], "--warmup")) {
      std::printf("%s は未実装です（BENCH_SPEC §7 の既知の欠落）。指定できません。\n", argv[i]);
      return 90;
    } else {
      std::printf("不明な引数: %s\n", argv[i]);
      return 90;
    }
  }

  // ★ 判定器の自己診断は【計測も PMU も使わない】ので、環境検査より前に終える。
  if (self_check_judges) return run_self_check_judges();

  const long ncpu = ::sysconf(_SC_NPROCESSORS_ONLN);
  if (cfg.cpu < 0 || (ncpu > 0 && cfg.cpu >= ncpu)) {
    std::printf("--cpu が範囲外です（0..%ld）\n", ncpu - 1);
    return 90;
  }
  if (cfg.inputs < kMinInputs || cfg.inputs > kMaxInputs || (cfg.inputs & (cfg.inputs - 1)) != 0) {
    std::printf("--inputs は %d 以上 %d 以下の 2 の冪にしてください（現在 %d）\n", kMinInputs,
                kMaxInputs, cfg.inputs);
    return 90;
  }
  if (cfg.iters < 1 || cfg.iters > kMaxIters) {
    std::printf("--iters は 1 以上 %llu 以下にしてください\n",
                static_cast<unsigned long long>(kMaxIters));
    return 90;
  }

  std::printf("== A0 ベンチ骨格 版3\n");
  std::printf("   指紋（補助識別子）: %s\n", EMBER_BENCH_FINGERPRINT);
  std::printf("   ※ 指紋はソース・コンパイラ・構成・フラグから【構成時に】作った補助識別子。\n");
  std::printf("      バイナリのハッシュではなく、構成後にソースを変えれば陳腐化し得る。\n");
  std::printf("      **主たる識別情報は実バイナリの SHA-256** とし、記録には\n");
  std::printf("      バイナリのハッシュ・ビルド条件・構成の実行時刻を併記すること（§5.5）。\n");
  std::printf("   cpu=%d iters=%llu inputs=%d mode=%s\n", cfg.cpu,
              static_cast<unsigned long long>(cfg.iters), cfg.inputs,
              count_calls ? "count-calls" : (cfg.verify_only ? "verify-only" : "report-performance"));
#ifdef NDEBUG
  std::printf("   NDEBUG: 有効\n");
#else
  std::printf("   NDEBUG: 無効（assert が残っている。時間の測定には使わないこと）\n");
#endif

  // --- 性能出力のゲート（BENCH_SPEC §5.5・§5.6） ---
  // 骨格では性能モードを開かないため、通過時の変数は持たない（常に拒否で終わる）。
  if (!cfg.verify_only && !count_calls) {
    if (std::strcmp(EMBER_BENCH_FINGERPRINT, "unknown") == 0) {
      std::printf("\n[拒否] 指紋が埋め込まれていません（CMake の設定を確認）。\n");
      return 90;
    }
    if (!cfg.codegen_note) {
      std::printf("\n[拒否] 性能値には --codegen-note <生成コード確認の記録> が要ります。\n");
      return 90;
    }
    std::FILE* f = std::fopen(cfg.codegen_note, "r");
    if (!f) {
      std::printf("\n[拒否] 記録を開けません: %s\n", cfg.codegen_note);
      return 90;
    }
    // 記録に【この構成の指紋】が含まれているかを検査する（空の記録・別ビルドの記録を弾く）
    bool found = false;
    char line[1024];
    while (std::fgets(line, sizeof line, f))
      if (std::strstr(line, EMBER_BENCH_FINGERPRINT)) { found = true; break; }
    std::fclose(f);
    if (!found) {
      std::printf("\n[拒否] 記録に指紋 %s が含まれていません（別ビルドの記録の可能性）。\n",
                  EMBER_BENCH_FINGERPRINT);
      return 90;
    }
    // ★ レイテンシ経路の確認（BENCH_SPEC §4.2）が未了のため、骨格では性能モードを開かない
    std::printf("\n[拒否] 骨格では性能モードを開きません。\n");
    std::printf("       BENCH_SPEC §4.2（依存経路の確認）と §5.2 の主検査が未了です。\n");
    return 90;
  }

  Inputs in;
  std::string perr;
  if (!prepare(cfg, &in, &perr)) {
    std::printf("[基盤失敗] %s\n", perr.c_str());
    return 2;
  }
  const size_t bytes = in.r1.size() * sizeof(Rec1) + in.r2.size() * sizeof(Rec2) +
                       in.r3.size() * sizeof(Rec3) + in.r4.size() * sizeof(Rec4) +
                       in.r5.size() * sizeof(Rec5);
  std::printf("\n-- 入力（測定区間の外で用意）\n");
  std::printf("   レコード数: 各 %zu、作業集合 約 %zu KiB（Rec4=%zu B/件）\n", in.r1.size(),
              bytes / 1024, sizeof(Rec4));
  std::printf("   退化の混入率: 平面 %ld/%ld 棄却、交点 %ld/%ld 棄却\n", in.rejected_planes,
              in.tried_planes, in.rejected_inter, in.tried_inter);

  // --- C1: 全レコードが成功する組か（計測不要） ---
  {
    long fails = 0;
    for (int i = 0; i < cfg.inputs; ++i) {
      const Rec1& a = in.r1[static_cast<size_t>(i)];
      const Rec4& b = in.r4[static_cast<size_t>(i)];
      if (!plane_from_points(a.p, a.q, a.r).ok()) ++fails;
      if (!intersect_3_planes(b.a, b.b, b.c).ok()) ++fails;
    }
    std::printf("   [C1] 全レコードの成功確認 → 失敗 %ld 件%s\n", fails,
                fails == 0 ? "（合格）" : "（★ 基盤失敗）");
    if (fails != 0) return 2;
  }

  // --- C2: 実 API 呼出し回数（★ 計測しない。PMU も時計も開かない） ---
  if (count_calls) {
    std::printf("\n-- [C2] 呼出し回数の確認（★ 計測しない。PMU・時計を通さない）\n");
    int bad = 0;
    for (const auto& t : kTargets) {
      for (int u = 1; u <= 3; ++u) {
        g_calls = 0;
        run_loop(cfg, in, u, t.target_c);  // 計測なしでループ本体だけを回す
        const std::uint64_t want = cfg.iters * static_cast<std::uint64_t>(u);
        const bool ok = (g_calls == want);
        if (!ok) ++bad;
        std::printf("   %-32s U=%d: %llu / 期待 %llu → %s\n", t.name, u,
                    static_cast<unsigned long long>(g_calls),
                    static_cast<unsigned long long>(want), ok ? "一致" : "★ 不一致");
      }
    }
    std::printf("\n== C2 の不一致: %d 件\n", bad);
    std::printf("== ★ この検査が数えているのは【計数版ラッパーへの進入回数】である。\n");
    std::printf("   API 本体を削除しても入口の計数は増えるため、これだけでは\n");
    std::printf("   計時版で実際に API が評価されたことを保証しない。\n");
    std::printf("   保証には §5.5 の生成コード確認と、機構を壊した負の対照（C5）が要る。\n");
    std::printf("== ★ 計数版（Count=true）と計時版（Count=false）は同じソースの別実体である。\n");
    return bad == 0 ? 0 : 3;
  }

  bench::Counters counters;
  if (!counters.open(cfg.cpu)) {
    std::printf("[基盤失敗] %s\n", counters.error().c_str());
    return 2;
  }
  std::printf("   msr PMU type=%u、CPU 固定と task_clock: OK\n", counters.msr_type());

  // --- 区間の固定費（BENCH_SPEC §3.2。生値を主に、一律差引きはしない） ---
  std::printf("\n-- 区間の固定費（§3.2）。生値を主に保存し、一律差引きはしない\n");
  std::printf("   区間: task_clock ⊃ 壁時計 ⊃ MSR（MSR が最も内側）\n");
  std::vector<double> empty_before, empty_after;
  auto measure_empty = [&](std::vector<double>* out, int times) -> bool {
    for (int k = 0; k < times; ++k) {
      bench::Region r{};
      auto nothing = []() -> bool { return true; };
      if (!counters.measure("空区間", nothing, &r)) return false;
      out->push_back(static_cast<double>(r.d_aperf));
    }
    return true;
  };
  if (!measure_empty(&empty_before, 7)) {
    std::printf("[基盤失敗] %s\n", counters.error().c_str());
    return 2;
  }
  {
    std::vector<double> v = empty_before;
    std::sort(v.begin(), v.end());
    std::printf("   空区間 APERF（測定前, 7 回）: 最小 %.0f / 中央 %.0f / 最大 %.0f\n", v.front(),
                median(v), v.back());
  }
  // 反復数依存（傾きと切片）: 最小対照を iters と 10×iters で測る
  {
    Config big = cfg;
    big.iters = cfg.iters * 10;
    LoopResult a{}, b{};
    if (!run_throughput(counters, cfg, in, 1, kTargets[0].min_control, "最小対照 x1", &a) ||
        !run_throughput(counters, big, in, 1, kTargets[0].min_control, "最小対照 x10", &b)) {
      std::printf("[基盤失敗] %s\n", counters.error().c_str());
      return 2;
    }
    const double ya = static_cast<double>(a.region.d_aperf), yb = static_cast<double>(b.region.d_aperf);
    const double slope = (yb - ya) / static_cast<double>(big.iters - cfg.iters);
    const double intercept = ya - slope * static_cast<double>(cfg.iters);
    std::printf("   最小対照の合計 APERF: x1=%.0f x10=%.0f → 傾き %.3f /回、切片 %.0f\n", ya, yb,
                slope, intercept);
    std::printf("   ※ 切片が区間の固定費の目安。負や不安定なら補正しない（§3.2）。\n");
  }

  std::printf("\n-- 自動検査（BENCH_SPEC §5.2）\n");
  std::printf("   主: 反復数感度・再現性 ／ 補助: 対照との差 ／ 診断のみ: U の線形性\n");

  int undetermined = 0, infra = 0;
  for (const auto& t : kTargets) {
    std::printf("\n--- %s\n", t.name);

    // 再現性（同条件を 3 回）
    std::vector<double> reps;
    for (int k = 0; k < 3; ++k) {
      LoopResult lr{};
      if (!run_throughput(counters, cfg, in, 1, t.target, t.name, &lr)) {
        std::printf("    [基盤失敗] %s\n", counters.error().c_str());
        ++infra;
        break;
      }
      reps.push_back(per_op_aperf(lr));
    }
    if (reps.size() < 3) continue;
    std::sort(reps.begin(), reps.end());
    const double med = median(reps);
    const Verdict v_rep = judge_reproducibility(reps);  // ★ 自己診断と同じ関数
    const bool ok_rep = v_rep.ok;
    std::printf("    [主] 再現性 3 回: %.3f / %.3f / %.3f APERF/回（幅 %.2f%%）→ %s\n", reps[0],
                reps[1], reps[2], v_rep.metric * 100.0, ok_rep ? "合格" : "診断不一致（未確定）");

    // 反復数感度
    Config big = cfg;
    big.iters = cfg.iters * 10;
    LoopResult a{}, b{};
    if (!run_throughput(counters, cfg, in, 1, t.target, t.name, &a) ||
        !run_throughput(counters, big, in, 1, t.target, t.name, &b)) {
      std::printf("    [基盤失敗] %s\n", counters.error().c_str());
      ++infra;
      continue;
    }
    const double pa = per_op_aperf(a), pb = per_op_aperf(b);
    const Verdict v_it = judge_iteration_sensitivity(pa, pb);  // ★ 自己診断と同じ関数
    const bool ok_it = v_it.ok;
    std::printf("    [主] 反復数 x1 %.3f / x10 %.3f（相対差 %+.2f%%）→ %s\n", pa, pb,
                v_it.metric * 100.0, ok_it ? "合格" : "診断不一致（未確定）");

    // 補助: 対照 2 種
    LoopResult cin_{}, cmin{};
    if (!run_throughput(counters, cfg, in, 1, t.control, t.name, &cin_) ||
        !run_throughput(counters, cfg, in, 1, t.min_control, t.name, &cmin)) {
      std::printf("    [基盤失敗] %s\n", counters.error().c_str());
      ++infra;
      continue;
    }
    std::printf("    [補助] 対象 %.3f / 入力畳込み対照 %.3f / 最小対照 %.3f APERF/回\n", med,
                per_op_aperf(cin_), per_op_aperf(cmin));
    std::printf("           ※ 対照は API を抜いた同一処理ではない（§4.4）。差を API 費用としない。\n");
    std::printf("           ※ 3 値は【比較値】であって付随処理費用の上下界ではない。\n");
    std::printf("             最小対照はレコードを読まない（読出し費用を含まない）。\n");

    // 診断のみ: U の線形性
    double cyc[4] = {0, 0, 0, 0};
    bool lin_ok = true;
    for (int u = 1; u <= 3; ++u) {
      LoopResult lr{};
      if (!run_throughput(counters, cfg, in, u, t.target, t.name, &lr)) {
        std::printf("    [基盤失敗] %s\n", counters.error().c_str());
        ++infra;
        lin_ok = false;
        break;
      }
      cyc[u] = static_cast<double>(lr.region.d_aperf) / static_cast<double>(cfg.iters);
    }
    if (lin_ok) {
      const double d21 = cyc[2] - cyc[1], d32 = cyc[3] - cyc[2];
      const double r2 = (d21 != 0) ? (d32 - d21) / d21 : 0;
      std::printf("    [診断] U 線形性: %.3f / %.3f / %.3f、増分 %.3f と %.3f（相対差 %+.2f%%）\n",
                  cyc[1], cyc[2], cyc[3], d21, d32, r2 * 100.0);
      std::printf("           ※ 合否に使わない（独立入力では一定増分を期待できない。§5.2）。\n");
    }

    if (!ok_rep || !ok_it) ++undetermined;
  }

  // 空区間（測定後）。前後を比べる（§3.2）
  if (!measure_empty(&empty_after, 7)) {
    std::printf("[基盤失敗] %s\n", counters.error().c_str());
    return 2;
  }
  {
    std::vector<double> b = empty_before, a = empty_after;
    std::sort(b.begin(), b.end());
    std::sort(a.begin(), a.end());
    std::printf("\n-- 空区間 APERF の前後比較（§3.2。補正はしない）\n");
    std::printf("   測定前 7 回: 最小 %.0f / 中央 %.0f / 最大 %.0f\n", b.front(), median(b), b.back());
    std::printf("   測定後 7 回: 最小 %.0f / 中央 %.0f / 最大 %.0f\n", a.front(), median(a), a.back());
    const double mb = median(b), ma = median(a);
    std::printf("   前後の中央値の差: %+.0f（%+.1f%%）\n", ma - mb,
                (mb > 0) ? (ma - mb) / mb * 100.0 : 0.0);
    std::printf("   ※ 2 点から求めた切片は【探索用の推定値】であり、固定費が一定であることの\n");
    std::printf("      検証ではない。補正値は出さない。\n");
  }

  std::printf("\n== 判定（§5.6 の区分）\n");
  std::printf("   基盤失敗: %d 件 ／ 診断不一致（未確定）: %d 件\n", infra, undetermined);
  std::printf("   除去確認済みの失敗: 0 件（生成コードの確認が未実施のため判定できない）\n");
  std::printf("   手動未実施: §5.5 生成コードの確認\n");
  std::printf("== この実行で確認した範囲: C1・C3 と、スループット経路の主検査 2 種のみ\n");
  std::printf("== 未確認:\n");
  std::printf("   - C2 実 API 呼出し回数（--count-calls で別に確認する）\n");
  std::printf("   - C4 生成コードの確認（手動。未実施）\n");
  std::printf("   - C5 機構を壊した負の対照（未実装）\n");
  std::printf("   - レイテンシ経路（§4.2 の確認が未了のため測っていない）\n");
  std::printf("   - 繰り返しの中央値・四分位、ウォームアップ、作業集合の感度（未実装）\n");
  std::printf("   - 閾値（再現性 10%%・反復数 10%%）の妥当性そのもの\n");
  std::printf("   sink=%llu\n", static_cast<unsigned long long>(g_sink));
  if (infra > 0) return 2;
  return undetermined == 0 ? 0 : 3;
}
