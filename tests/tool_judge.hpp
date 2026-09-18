#ifndef EMBER_TOOL_TEST_JUDGE_HPP
#define EMBER_TOOL_TEST_JUDGE_HPP

// ---- 独立判定器（TOOL_DESIGN_PLAN 版8 §8.1・§9.1 の TP1 / TP3）-----------------
//
// ★ 製品の出力を写すのではなく、【保存されたファイル】を読み直して GMP で解き直す。
//   - 読み手はこのファイルが持つ（soup_io.hpp の書き手とは別実装）。
//   - 頂点は「支持平面 ＋ 隣り合う境界 2 枚」の交点として GMP で解く。
//   - 残差 0・全境界の半空間が非正・巡回順の符号・共平面対の交差面積 0・境界索引の範囲を見る。
//   - 体積は発散定理で厳密に出し、【入力から独立に求めた期待体積】と照合する。
//
// ★ この判定器は【粗い側】である。体積と閉じ方で被覆を縛るだけで、面の位置は見ない。
//   ★ **面の位置・向き・重なりは tests/tool_regions.hpp（期待有理面領域との比較）が見る。**
//   そちらが C1 包含・C2 総量・C3【部分重複を含む】重なり・C4 向き・C5 巡回順を持つ。
//   ここの「完全重複しか見ない」という限界は、tool_regions の C3 が補っている。
//
// ★★ 辺の対合検査（require_edge_pairing）の限定:
//   **いまの実装は「端点が完全に一致する有向辺」どうしを突き合わせる方式で、T 頂点に未対応**である。
//   A4 の add は「到達した葉だけを s で切る」（bsp.hpp:361）、しかも線分は相手の多角形へ
//   切り詰められる（bsp.hpp:537）ので、切断は面の途中で終わり得て T 頂点ができる。
//   そこでは長い辺 1 本に短い辺 2 本が向かい合うので、端点一致では対応が取れない。
//   ★ これは【この方式の限定】であって、EMBER の出力と原理的に両立しないという意味ではない。
//     T 頂点に対応する位相検査器を書けば扱えるが、第 1 段では作らない。
//   呼出側が「この配置では切断が起きない」と分かっているときだけ真にすること。
// ★ GMP はこの試験側だけに置く（製品には入れない）。

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ember/boolean.hpp"
#include "gmp_oracle.hpp"

namespace tool_judge {

struct PlaneCoef {
  oracle::Z a, b, c, d;
  int axis;  // edge のときだけ意味を持つ
};

struct Poly {
  int support_index;
  std::vector<char> kind;   // 's' / 'e'
  std::vector<int> index;
};

struct Soup {
  bool ok = false;          // ★ 既定で false（未初期化を読ませない）
  std::string err;
  std::int64_t scale = 0;
  double origin[3] = {0.0, 0.0, 0.0};
  int faces_a = 0, faces_b = 0;
  std::vector<PlaneCoef> supports, edges;
  std::vector<Poly> polys;
};

namespace detail {

// 16 進肢（下位から ':' 区切り）を 2 の補数つきの整数へ戻す。
inline bool parse_limbs(const std::string& tok, oracle::Z* out) {
  std::vector<unsigned long long> limbs;
  std::size_t b = 0;
  while (b <= tok.size()) {
    const std::size_t e = tok.find(':', b);
    const std::string piece = (e == std::string::npos) ? tok.substr(b) : tok.substr(b, e - b);
    if (piece.size() != 16) return false;
    unsigned long long v = 0;
    for (std::size_t i = 0; i < 16; ++i) {
      const char ch = piece[i];
      int d;
      if (ch >= '0' && ch <= '9') d = ch - '0';
      else if (ch >= 'a' && ch <= 'f') d = 10 + (ch - 'a');
      else return false;
      v = (v << 4) | static_cast<unsigned long long>(d);
    }
    limbs.push_back(v);
    if (e == std::string::npos) break;
    b = e + 1;
  }
  if (limbs.empty()) return false;
  // 上位肢から合成（無符号）→ 最上位ビットが立っていれば 2^(64n) を引く
  oracle::Z acc;
  mpz_set_ui(acc.v, 0);
  for (std::size_t i = limbs.size(); i-- > 0;) {
    mpz_mul_2exp(acc.v, acc.v, 64);
    oracle::Z part = oracle::z_from_u64(limbs[i]);
    mpz_add(acc.v, acc.v, part.v);
  }
  if ((limbs.back() >> 63) != 0) {
    oracle::Z two;
    mpz_set_ui(two.v, 1);
    mpz_mul_2exp(two.v, two.v, static_cast<unsigned long>(64 * limbs.size()));
    mpz_sub(acc.v, acc.v, two.v);
  }
  mpz_set(out->v, acc.v);
  return true;
}

inline std::vector<std::string> split_ws(const std::string& s) {
  std::vector<std::string> out;
  std::size_t i = 0;
  while (i < s.size()) {
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) ++i;
    const std::size_t b = i;
    while (i < s.size() && s[i] != ' ' && s[i] != '\t') ++i;
    if (i > b) out.push_back(s.substr(b, i - b));
  }
  return out;
}

}  // namespace detail

// ★ 書き手とは別実装の読み手。形式が壊れていれば ok = false。
inline Soup read_soup(const std::string& text) {
  Soup s;
  s.ok = false;
  s.scale = 0;
  for (int c = 0; c < 3; ++c) s.origin[c] = 0.0;
  s.faces_a = 0;
  s.faces_b = 0;
  std::vector<std::string> lines;
  std::size_t b = 0;
  while (b <= text.size()) {
    const std::size_t e = text.find('\n', b);
    if (e == std::string::npos) { if (b < text.size()) lines.push_back(text.substr(b)); break; }
    lines.push_back(text.substr(b, e - b));
    b = e + 1;
  }
  std::size_t li = 0;
  const auto next = [&](std::vector<std::string>* t) {
    if (li >= lines.size()) return false;
    *t = detail::split_ws(lines[li++]);
    return true;
  };
  std::vector<std::string> t;
  if (!next(&t) || t.size() != 2 || t[0] != "ember-soup" || t[1] != "3") { s.err = "magic"; return s; }
  if (!next(&t) || t.size() != 9 || t[0] != "transform" || t[1] != "scale" || t[3] != "origin" ||
      t[7] != "rounding" || t[8] != "half_even") { s.err = "transform"; return s; }
  {
    char* end = nullptr;
    s.scale = std::strtoll(t[2].c_str(), &end, 10);
    if (end == nullptr || *end != '\0' || s.scale < 1) { s.err = "scale"; return s; }
    // ★ origin の 3 値も読んで、有限であることを確かめる（%a の往復）
    for (int c = 0; c < 3; ++c) {
      char* e2 = nullptr;
      const double o = std::strtod(t[static_cast<std::size_t>(4 + c)].c_str(), &e2);
      if (e2 == nullptr || *e2 != '\0' || !(o == o) || o > 1e308 || o < -1e308) {
        s.err = "origin"; return s;
      }
      s.origin[c] = o;
    }
  }
  if (!next(&t) || t.size() != 3 || t[0] != "meshes") { s.err = "meshes"; return s; }
  s.faces_a = std::atoi(t[1].c_str());
  s.faces_b = std::atoi(t[2].c_str());

  if (!next(&t) || t.size() != 2 || t[0] != "supports") { s.err = "supports"; return s; }
  const int ns = std::atoi(t[1].c_str());
  if (ns < 0) { s.err = "supports count"; return s; }
  for (int i = 0; i < ns; ++i) {
    if (!next(&t) || t.size() != 4) { s.err = "support row"; return s; }
    PlaneCoef p;
    p.axis = -1;
    if (!detail::parse_limbs(t[0], &p.a) || !detail::parse_limbs(t[1], &p.b) ||
        !detail::parse_limbs(t[2], &p.c) || !detail::parse_limbs(t[3], &p.d)) {
      s.err = "support limbs"; return s;
    }
    s.supports.push_back(p);
  }
  if (!next(&t) || t.size() != 2 || t[0] != "edges") { s.err = "edges"; return s; }
  const int ne = std::atoi(t[1].c_str());
  if (ne < 0) { s.err = "edges count"; return s; }
  for (int i = 0; i < ne; ++i) {
    if (!next(&t) || t.size() != 5) { s.err = "edge row"; return s; }
    PlaneCoef p;
    p.axis = std::atoi(t[0].c_str());
    if (p.axis < 0 || p.axis > 2) { s.err = "edge axis"; return s; }
    if (!detail::parse_limbs(t[1], &p.a) || !detail::parse_limbs(t[2], &p.b) ||
        !detail::parse_limbs(t[3], &p.c) || !detail::parse_limbs(t[4], &p.d)) {
      s.err = "edge limbs"; return s;
    }
    s.edges.push_back(p);
  }
  if (!next(&t) || t.size() != 2 || t[0] != "polygons") { s.err = "polygons"; return s; }
  const int np = std::atoi(t[1].c_str());
  if (np < 0) { s.err = "polygons count"; return s; }
  for (int i = 0; i < np; ++i) {
    if (!next(&t) || t.size() < 2) { s.err = "polygon row"; return s; }
    Poly p;
    p.support_index = std::atoi(t[0].c_str());
    const int n = std::atoi(t[1].c_str());
    if (n < 3 || t.size() != static_cast<std::size_t>(2 + 2 * n)) { s.err = "polygon arity"; return s; }
    for (int k = 0; k < n; ++k) {
      const std::string& kd = t[static_cast<std::size_t>(2 + 2 * k)];
      if (kd != "s" && kd != "e") { s.err = "bound kind"; return s; }
      p.kind.push_back(kd[0]);
      p.index.push_back(std::atoi(t[static_cast<std::size_t>(3 + 2 * k)].c_str()));
    }
    s.polys.push_back(p);
  }
  // ★ 宣言した件数の先に余分な行が無いこと（末尾のゴミを見逃さない）
  while (li < lines.size()) {
    if (!detail::split_ws(lines[li++]).empty()) { s.err = "trailing garbage"; return s; }
  }
  s.ok = true;
  return s;
}

namespace detail {

inline oracle::PlaneRef ref_of(const PlaneCoef& p) {
  oracle::PlaneRef r;
  mpz_set(r.a.v, p.a.v);
  mpz_set(r.b.v, p.b.v);
  mpz_set(r.c.v, p.c.v);
  mpz_set(r.d.v, p.d.v);
  return r;
}

}  // namespace detail

// ---- 切断の構造回帰検査（★ 索引依存。独立した切断正解器ではない）------------------
//
// ★★ 何を言う検査か（限定を先に書く）:
//   「**成功出力の各葉に foreign 境界がある iff その葉の生成経路に crossing がある**」。
//   これは【いまの索引対応と生成経路】を前提にした導出であって、EMBER 論文一般の保証ではない。
//   根拠（この実装の側）:
//     - boolean.hpp:304/:311 面ごとの支持 2 枚・辺 6 枚の append（重複除去なし）
//     - boolean.hpp:317      根の境界列は自分の面の辺で初期化される
//     - boolean.hpp:445      切断平面の挿入は自己面を除く（o != t）
//     - bsp.hpp:302          crossing でなければ子を 1 つも作らない
//     - split.hpp:112/:125   crossing は厳密な正負が両方。そのとき両側へ切断平面を 1 枚ずつ足す
//     - boolean.hpp:558      出力は葉の境界列の参照を保つ
//   ★ 「新しい平面は split だけが足す」は【根の初期化より後】に限定される（根も境界列を書く）。
// ★★ 検出しないもの:
//   - 選別で【捨てられた】葉の切断。出力に残った葉しか見ない。
//   - 切断イベントの総数。数えるのは【別メッシュ由来の境界を持つ出力片】であって、
//     内部の切断回数ではない。
// ★★ 2F+6 / 6F の照合は【個数の整合】だけで、並びや所有者対応の独立検証ではない。
//   同じ長さの並べ替えや、同一幾何平面への参照の置き換えは見逃し得る。
// ★ したがってこれは「既存の GMP 検査と併用する索引依存の構造回帰検査」である。

struct CutPre {           // 計数の【前】に確かめる前提
  bool ok = false;
  std::string err;
};

// ★ 固定の面数と突き合わせてから初めて面数を足す（検査の前に加算・乗算をしない）。
inline CutPre check_cut_pre(const Soup& s, int expect_a, int expect_b) {
  CutPre r;
  if (!s.ok) { r.err = "read_soup failed: " + s.err; return r; }
  if (expect_a < 0 || expect_b < 0) { r.err = "bad expectation"; return r; }
  if (s.faces_a != expect_a || s.faces_b != expect_b) { r.err = "meshes mismatch"; return r; }
  const long long F = static_cast<long long>(expect_a) + static_cast<long long>(expect_b);
  if (F <= 0 || F > 32) { r.err = "faces out of range"; return r; }   // ★ 第 1 段の上限
  if (static_cast<long long>(s.supports.size()) != 2 * F + 6) { r.err = "supports count"; return r; }
  if (static_cast<long long>(s.edges.size()) != 6 * F) { r.err = "edges count"; return r; }
  for (std::size_t i = 0; i < s.polys.size(); ++i) {
    const Poly& p = s.polys[i];
    if (p.kind.size() != p.index.size() || p.kind.size() < 3) { r.err = "bounds shape"; return r; }
    if (p.support_index < 0 || static_cast<long long>(p.support_index) >= 2 * F) {
      r.err = "support_index range"; return r;
    }
    for (std::size_t k = 0; k < p.kind.size(); ++k) {
      if (p.kind[k] == 's') {
        if (p.index[k] < 0 ||
            static_cast<std::size_t>(p.index[k]) >= s.supports.size()) { r.err = "s index"; return r; }
      } else if (p.kind[k] == 'e') {
        if (p.index[k] < 0 ||
            static_cast<std::size_t>(p.index[k]) >= s.edges.size()) { r.err = "e index"; return r; }
      } else {
        r.err = "bound kind"; return r;
      }
    }
  }
  r.ok = true;
  return r;
}

struct CutEvidence {
  bool counted = false;      // ★ 計数を実施したか（未実施の値を読ませない）
  int polys_with_foreign = 0;
  int foreign_bounds = 0;
  int on_a = 0;              // ★【切られた側】が A。foreign があるだけで増える
  int on_b = 0;              // ★【切られた側】が B
  int cross_on_a = 0;        // ★【別メッシュに】切られた A の片
  int cross_on_b = 0;        // ★【別メッシュに】切られた B の片
  int bad_bound = 0;         // 切断平面として在り得ない境界（箱の面など）
};

// ★ 契約: check_cut_pre が真を返した soup にだけ使う。正常に読み戻せた soup 専用。
inline CutEvidence count_cuts(const Soup& s) {
  CutEvidence e;
  e.counted = true;
  const int faces = s.faces_a + s.faces_b;   // ★ 前提が通ってからの加算
  for (std::size_t i = 0; i < s.polys.size(); ++i) {
    const Poly& p = s.polys[i];
    const int t = p.support_index / 2;       // ★ support_index = flip ? 2t+1 : 2t
    int foreign = 0;
    bool cross = false;
    bool bad = false;
    for (std::size_t k = 0; k < p.kind.size(); ++k) {
      int owner;
      if (p.kind[k] == 's') {
        // ★ 切断平面として挿入される支持は必ず 2o / 2o+1（o < faces）。
        //   箱の 6 面（2F..2F+5）は挿入対象ではないので、境界に出たら異常。
        if (p.index[k] >= 2 * faces) { bad = true; break; }
        owner = p.index[k] / 2;
      } else {
        owner = p.index[k] / 6;
      }
      // ★ 自己面の支持が境界に載る経路は無い（boolean.hpp:445 が o != t で除く）。
      //   ★ 載っていたら【異常】であって「切断あり」ではない。foreign へ数えない。
      if (p.kind[k] == 's' && owner == t) { bad = true; break; }
      if (p.kind[k] == 'e' && owner == t) continue;   // ★ 自分の辺だけが「自分の境界」
      ++foreign;
      if ((t < s.faces_a) != (owner < s.faces_a)) cross = true;
    }
    if (bad) { ++e.bad_bound; continue; }
    if (foreign > 0) {
      ++e.polys_with_foreign;
      e.foreign_bounds += foreign;
      if (t < s.faces_a) ++e.on_a; else ++e.on_b;
      // ★★ 方向別に数える。cross_on_a / cross_on_b の【両方】が正でなければ
      //   「A と B が互いを切った」とは言えない（片方向だけでも cross は真になる）。
      if (cross) { if (t < s.faces_a) ++e.cross_on_a; else ++e.cross_on_b; }
    }
  }
  return e;
}

inline void dump_cuts(const CutPre& pre, const CutEvidence& e, const char* tag) {
  std::printf("  cut[%s]: pre.ok=%d pre.err=%s\n", tag, pre.ok ? 1 : 0, pre.err.c_str());
  if (!e.counted) {
    std::printf("  cut[%s]: ★ 計数は【未実施】（前提が崩れたので数えていない）\n", tag);
    return;
  }
  std::printf("  cut[%s]: foreign_polys=%d foreign_bounds=%d on_a=%d on_b=%d"
              " cross_on_a=%d cross_on_b=%d bad_bound=%d\n",
              tag, e.polys_with_foreign, e.foreign_bounds, e.on_a, e.on_b,
              e.cross_on_a, e.cross_on_b, e.bad_bound);
}

// ---- 診断の印字（★ 落ちたときに【数と中身】が残るようにする）--------------------
//
// ★ 初回実行で「rep.checked_polys > 24 が偽」とだけ出て、【実際の値が証跡に残らなかった】。
//   落ちたときに数が分からない検査は、原因の切り分けができない。
inline void dump_soup(const Soup& s, const char* tag) {
  std::printf("---- soup dump [%s] ----\n", tag);
  std::printf("  ok=%d err=%s\n", s.ok ? 1 : 0, s.err.c_str());
  std::printf("  scale=%lld origin=%a %a %a\n", static_cast<long long>(s.scale),
              s.origin[0], s.origin[1], s.origin[2]);
  std::printf("  meshes=%d %d supports=%zu edges=%zu polygons=%zu\n", s.faces_a, s.faces_b,
              s.supports.size(), s.edges.size(), s.polys.size());
  for (std::size_t i = 0; i < s.polys.size(); ++i) {
    const Poly& p = s.polys[i];
    // ★ 支持索引から出自の面を出す（support_index = flip ? 2t+1 : 2t）
    const int t = p.support_index / 2;
    const int flip = p.support_index % 2;
    std::printf("  poly[%3zu] support=%d face=%d flip=%d bounds=%zu :", i, p.support_index, t,
                flip, p.kind.size());
    for (std::size_t k = 0; k < p.kind.size(); ++k)
      std::printf(" %c%d", p.kind[k], p.index[k]);
    std::printf("\n");
  }
  std::printf("---- end dump [%s] ----\n", tag);
}

struct JudgeReport {
  bool ok;
  std::string err;
  oracle::Q volume6;   // 6 × 符号つき体積（発散定理）
  int checked_polys;
  int checked_vertices;
};

// 判定の本体。★ 期待体積（6 倍値）を与えて照合する。
inline JudgeReport judge(const Soup& s, const oracle::Q& expect_volume6,
                         bool require_edge_pairing) {
  JudgeReport r;
  r.ok = false;
  r.checked_polys = 0;
  r.checked_vertices = 0;
  mpq_set_ui(r.volume6.v, 0, 1);
  if (!s.ok) { r.err = "soup not parsed"; return r; }

  std::vector<std::vector<std::array<oracle::Q, 3>>> pts_all;
  std::vector<oracle::PlaneRef> sref_all;

  for (std::size_t i = 0; i < s.polys.size(); ++i) {
    const Poly& p = s.polys[i];
    // ★ 境界索引の範囲（版8 §4.1 の前提。これが破れていれば保存形式の契約違反）
    if (p.support_index < 0 || p.support_index >= static_cast<int>(s.supports.size())) {
      r.err = "support index out of range"; return r;
    }
    for (std::size_t k = 0; k < p.index.size(); ++k) {
      const int lim = (p.kind[k] == 's') ? static_cast<int>(s.supports.size())
                                         : static_cast<int>(s.edges.size());
      if (p.index[k] < 0 || p.index[k] >= lim) { r.err = "bound index out of range"; return r; }
    }
    const oracle::PlaneRef sref = detail::ref_of(s.supports[static_cast<std::size_t>(p.support_index)]);
    const int n = static_cast<int>(p.kind.size());
    std::vector<std::array<oracle::Q, 3>> pts;
    for (int k = 0; k < n; ++k) {
      const int j = (k + 1 == n) ? 0 : k + 1;
      const PlaneCoef& b1 = (p.kind[k] == 's') ? s.supports[static_cast<std::size_t>(p.index[k])]
                                               : s.edges[static_cast<std::size_t>(p.index[k])];
      const PlaneCoef& b2 = (p.kind[j] == 's') ? s.supports[static_cast<std::size_t>(p.index[j])]
                                               : s.edges[static_cast<std::size_t>(p.index[j])];
      // ★ 隣り合う境界 2 枚と支持平面の交点を GMP で解く
      std::optional<std::array<oracle::Q, 3>> v =
          oracle::solve_intersection(sref, detail::ref_of(b1), detail::ref_of(b2));
      if (!v.has_value()) { r.err = "no unique intersection"; return r; }
      // ★ 支持平面に乗っていること
      if (oracle::classify_ref(*v, sref) != 0) { r.err = "vertex off support plane"; return r; }
      pts.push_back(*v);
      ++r.checked_vertices;
    }
    // ★ 全境界の半空間が非正（符号だけを反転した欠陥はこれでなければ捕まらない）
    for (int k = 0; k < n; ++k)
      for (int q = 0; q < n; ++q) {
        const PlaneCoef& bb = (p.kind[q] == 's') ? s.supports[static_cast<std::size_t>(p.index[q])]
                                                 : s.edges[static_cast<std::size_t>(p.index[q])];
        if (oracle::classify_ref(pts[static_cast<std::size_t>(k)], detail::ref_of(bb)) > 0) {
          r.err = "vertex outside a bound"; return r;
        }
      }
    // ★ 巡回順が支持法線に対して正（2 倍面積ベクトル · n > 0）
    oracle::Q acc;
    mpq_set_ui(acc.v, 0, 1);
    for (int k = 0; k < n; ++k) {
      const std::array<oracle::Q, 3>& u = pts[static_cast<std::size_t>(k)];
      const std::array<oracle::Q, 3>& w = pts[static_cast<std::size_t>((k + 1) % n)];
      for (int c = 0; c < 3; ++c) {
        const int c1 = (c + 1) % 3, c2 = (c + 2) % 3;
        oracle::Q t1, t2, dd, nc;
        mpq_mul(t1.v, u[static_cast<std::size_t>(c1)].v, w[static_cast<std::size_t>(c2)].v);
        mpq_mul(t2.v, u[static_cast<std::size_t>(c2)].v, w[static_cast<std::size_t>(c1)].v);
        mpq_sub(dd.v, t1.v, t2.v);
        const oracle::Z* nn[3] = {&s.supports[static_cast<std::size_t>(p.support_index)].a,
                                  &s.supports[static_cast<std::size_t>(p.support_index)].b,
                                  &s.supports[static_cast<std::size_t>(p.support_index)].c};
        mpq_set_z(nc.v, nn[c]->v);
        mpq_mul(dd.v, dd.v, nc.v);
        mpq_add(acc.v, acc.v, dd.v);
      }
    }
    if (mpq_sgn(acc.v) <= 0) { r.err = "orientation not positive"; return r; }

    // ★ 発散定理: 6V = Σ_faces Σ_{三角形分割} (v0 · (v1 × v2))
    for (int k = 1; k + 1 < n; ++k) {
      const std::array<oracle::Q, 3>& v0 = pts[0];
      const std::array<oracle::Q, 3>& v1 = pts[static_cast<std::size_t>(k)];
      const std::array<oracle::Q, 3>& v2 = pts[static_cast<std::size_t>(k + 1)];
      oracle::Q det;
      mpq_set_ui(det.v, 0, 1);
      for (int c = 0; c < 3; ++c) {
        const int c1 = (c + 1) % 3, c2 = (c + 2) % 3;
        oracle::Q t1, t2, dd;
        mpq_mul(t1.v, v1[static_cast<std::size_t>(c1)].v, v2[static_cast<std::size_t>(c2)].v);
        mpq_mul(t2.v, v1[static_cast<std::size_t>(c2)].v, v2[static_cast<std::size_t>(c1)].v);
        mpq_sub(dd.v, t1.v, t2.v);
        mpq_mul(dd.v, dd.v, v0[static_cast<std::size_t>(c)].v);
        mpq_add(det.v, det.v, dd.v);
      }
      mpq_add(r.volume6.v, r.volume6.v, det.v);
    }
    pts_all.push_back(pts);
    sref_all.push_back(sref);
    ++r.checked_polys;
  }

  // ★ 共平面の対が重なっていないこと（面積が正の重なりを許さない）
  for (std::size_t i = 0; i < pts_all.size(); ++i)
    for (std::size_t j = i + 1; j < pts_all.size(); ++j) {
      // 同じ幾何平面か（係数の比例。符号は無視する）
      const oracle::PlaneRef& p1 = sref_all[i];
      const oracle::PlaneRef& p2 = sref_all[j];
      const oracle::Z* c1[4] = {&p1.a, &p1.b, &p1.c, &p1.d};
      const oracle::Z* c2[4] = {&p2.a, &p2.b, &p2.c, &p2.d};
      int base = -1;
      for (int k = 0; k < 4 && base < 0; ++k)
        if (mpz_sgn(c1[k]->v) != 0 && mpz_sgn(c2[k]->v) != 0) base = k;
      if (base < 0) continue;
      bool same = true;
      for (int k = 0; k < 4 && same; ++k) {
        oracle::Z l, rr;
        mpz_mul(l.v, c1[k]->v, c2[base]->v);
        mpz_mul(rr.v, c2[k]->v, c1[base]->v);
        if (mpz_cmp(l.v, rr.v) != 0) same = false;
      }
      if (!same) continue;
      // ★ 同一平面の 2 枚が【同じ頂点集合】なら、それは重複である
      if (pts_all[i].size() == pts_all[j].size()) {
        // ★ ここで検出できるのは【同一頂点集合の完全重複】だけである。
        //   部分的な重なりは tool_regions.hpp の C3 が見る。
        bool identical = true;
        for (std::size_t k = 0; k < pts_all[i].size() && identical; ++k) {
          bool found = false;
          for (std::size_t q = 0; q < pts_all[j].size() && !found; ++q) {
            bool eq = true;
            for (int c = 0; c < 3 && eq; ++c)
              if (mpq_cmp(pts_all[i][k][static_cast<std::size_t>(c)].v,
                          pts_all[j][q][static_cast<std::size_t>(c)].v) != 0)
                eq = false;
            if (eq) found = true;
          }
          if (!found) identical = false;
        }
        if (identical) { r.err = "duplicate polygon on the same plane"; return r; }
      }
    }

  // ★ 閉じ方: 各有向辺がちょうど 1 回、逆向きの相手がちょうど 1 回あること。
  //   ★ 体積（スカラー 1 個）の一致は必要条件にすぎない。面が欠けた配置を直に捕まえる。
  //   ★★ T 頂点があると成り立たないので、呼出側が明示で有効にしたときだけ掛ける（上の注記）。
  if (require_edge_pairing) {
    std::map<std::string, int> dir_count;
    // ★ GMP が確保した文字列は、GMP の解放関数で返す（malloc/free と決め打たない）。
    void (*gmp_free)(void*, std::size_t) = nullptr;
    mp_get_memory_functions(nullptr, nullptr, &gmp_free);
    const auto put = [&](const oracle::Q& q, std::string* k) {
      char* t = mpq_get_str(nullptr, 16, q.v);
      *k += t;
      *k += ',';
      if (gmp_free != nullptr) gmp_free(t, std::strlen(t) + 1);
    };
    const auto key_of = [&](const std::array<oracle::Q, 3>& u,
                            const std::array<oracle::Q, 3>& w) {
      std::string k;
      for (int c = 0; c < 3; ++c) put(u[static_cast<std::size_t>(c)], &k);
      k += '|';
      for (int c = 0; c < 3; ++c) put(w[static_cast<std::size_t>(c)], &k);
      return k;
    };
    for (std::size_t i = 0; i < pts_all.size(); ++i) {
      const std::size_t n = pts_all[i].size();
      for (std::size_t k = 0; k < n; ++k) {
        // ★ 長さ 0 の辺は fwd == rev になり、両方の検査を素通りしてしまう。先に弾く。
        bool same = true;
        for (int c = 0; c < 3 && same; ++c)
          if (mpq_cmp(pts_all[i][k][static_cast<std::size_t>(c)].v,
                      pts_all[i][(k + 1) % n][static_cast<std::size_t>(c)].v) != 0)
            same = false;
        if (same) { r.err = "zero-length edge"; return r; }
        dir_count[key_of(pts_all[i][k], pts_all[i][(k + 1) % n])] += 1;
      }
    }
    for (std::size_t i = 0; i < pts_all.size(); ++i) {
      const std::size_t n = pts_all[i].size();
      for (std::size_t k = 0; k < n; ++k) {
        const std::string fwd = key_of(pts_all[i][k], pts_all[i][(k + 1) % n]);
        const std::string rev = key_of(pts_all[i][(k + 1) % n], pts_all[i][k]);
        if (dir_count[fwd] != 1) { r.err = "directed edge not unique"; return r; }
        if (dir_count[rev] != 1) { r.err = "surface not closed (no opposite edge)"; return r; }
      }
    }
  }

  // ★ 体積の照合（発散定理。入力から独立に決まる期待値と比べる）
  if (mpq_cmp(r.volume6.v, expect_volume6.v) != 0) { r.err = "volume mismatch"; return r; }
  r.ok = true;
  return r;
}

// 整数三角形スープの 6 倍体積（★ 入力から独立に求める。GMP で厳密）
inline oracle::Q soup_volume6(const std::vector<ember::TriangleInput>& tris) {
  oracle::Q acc;
  mpq_set_ui(acc.v, 0, 1);
  for (std::size_t i = 0; i < tris.size(); ++i) {
    oracle::Z x[3][3];
    for (int k = 0; k < 3; ++k)
      // ★ long 幅に依存させない（gmp_oracle.hpp の規約）。LLP64 では long が 32 ビットになる。
    for (int c = 0; c < 3; ++c) x[k][c] = oracle::z_from_i64(tris[i].v[k][c]);
    oracle::Z det;
    mpz_set_ui(det.v, 0);
    for (int c = 0; c < 3; ++c) {
      const int c1 = (c + 1) % 3, c2 = (c + 2) % 3;
      oracle::Z t1, t2, dd;
      mpz_mul(t1.v, x[1][c1].v, x[2][c2].v);
      mpz_mul(t2.v, x[1][c2].v, x[2][c1].v);
      mpz_sub(dd.v, t1.v, t2.v);
      mpz_mul(dd.v, dd.v, x[0][c].v);
      mpz_add(det.v, det.v, dd.v);
    }
    oracle::Q q;
    mpq_set_z(q.v, det.v);
    mpq_add(acc.v, acc.v, q.v);
  }
  return acc;
}

}  // namespace tool_judge

#endif  // EMBER_TOOL_TEST_JUDGE_HPP
