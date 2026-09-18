#ifndef EMBER_TOOL_MESH_IO_HPP
#define EMBER_TOOL_MESH_IO_HPP

// ---- 入力の読み取り（TOOL_DESIGN_PLAN 版8 §1.4・§1.5）-------------------------
//
// ★ 三角形 OBJ の【限定サブセット】である。受理する行と拒否する行を表で固定してある。
// ★ 無視するのはコメントと空行だけ。「読めたから受理」にしない。
// ★ f の属性参照（v/vt/vn・v//vn）は【拒否する】（vt / vn の行を拒否する以上、両立しない）。
// ★ 面数超過は 33 面目で止めて拒否する（総面数は分からないので「33 以上」と表示する）。
// ★ PWN は入力の前提である。構文・数値の検査は PWN の意味検査ではない。検証器は新設しない。

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "ember_tool/core_types.hpp"
#include "ember/boolean.hpp"
#include "ember_tool/quantize.hpp"

namespace ember_tool {

// §1.5 の量的上限（★ 解釈案）
constexpr long long kMaxFileBytes = 16LL * 1024 * 1024;
constexpr long long kMaxLines = 1000000;
constexpr long long kMaxVertices = 100000;
constexpr int kMaxTokenChars = 64;

enum class ParseError : unsigned char {
  ok = 0,
  open_failed,
  too_large,        // ファイル長・行数・頂点数の上限超過
  bad_token,        // 数値の読み取りに失敗（全消費でない・ERANGE・非有限）
  bad_line,         // 受理しない行・未知の先頭語・行継続
  bad_face,         // 三角形でない・属性参照・負の索引・索引が範囲外
  too_many_faces    // ★ 33 面目
};

struct ParseResult {
  ParseError err;
  long long line;   // 1 始まり。err != ok のときの行
  std::string detail;
};

// ★ 数値の読み取り規則（§1.5）。CLI 引数にも同じものを掛ける。
//   全消費・ERANGE（桁あふれとアンダーフローの両方）・有限性・C ロケール固定。
inline bool parse_double_strict(const char* tok, double* out) {
  if (tok == nullptr || out == nullptr) return false;
  const std::size_t n = std::strlen(tok);
  if (n == 0 || n > static_cast<std::size_t>(kMaxTokenChars)) return false;
  errno = 0;
  char* end = nullptr;
  const double v = std::strtod(tok, &end);
  if (end != tok + n) return false;      // ★ 全部を消費していない
  if (errno == ERANGE) return false;     // ★ 桁あふれもアンダーフローも拒否
  if (!std::isfinite(v)) return false;   // ★ inf / nan の綴りも拒否
  *out = v;
  return true;
}

inline bool parse_i64_strict(const char* tok, long long* out) {
  if (tok == nullptr || out == nullptr) return false;
  const std::size_t n = std::strlen(tok);
  if (n == 0 || n > static_cast<std::size_t>(kMaxTokenChars)) return false;
  errno = 0;
  char* end = nullptr;
  const long long v = std::strtoll(tok, &end, 10);
  if (end != tok + n) return false;
  if (errno == ERANGE) return false;
  *out = v;
  return true;
}

namespace detail {

inline std::vector<std::string> split_ws(const std::string& line) {
  std::vector<std::string> out;
  std::size_t i = 0;
  while (i < line.size()) {
    while (i < line.size() && (line[i] == ' ' || line[i] == '\t' || line[i] == '\r')) ++i;
    const std::size_t b = i;
    while (i < line.size() && line[i] != ' ' && line[i] != '\t' && line[i] != '\r') ++i;
    if (i > b) out.push_back(line.substr(b, i - b));
  }
  return out;
}

}  // namespace detail

// OBJ の限定サブセットを読む。★ 面数が上限を超えたらその場で止める。
inline ParseResult read_obj_subset(const char* path, int face_budget, std::vector<RawTri>* out) {
  ParseResult r;
  r.err = ParseError::ok;
  r.line = 0;
  if (out == nullptr) { r.err = ParseError::open_failed; return r; }
  out->clear();

  std::FILE* fp = std::fopen(path, "rb");
  if (fp == nullptr) { r.err = ParseError::open_failed; r.detail = path; return r; }

  std::vector<double> vx, vy, vz;
  std::string line;
  long long nbytes = 0, nlines = 0;
  int ch = 0;
  bool eof = false;
  while (!eof) {
    line.clear();
    for (;;) {
      ch = std::fgetc(fp);
      if (ch == EOF) { eof = true; break; }
      ++nbytes;
      if (nbytes > kMaxFileBytes) {
        std::fclose(fp);
        r.err = ParseError::too_large; r.line = nlines + 1; r.detail = "file bytes"; return r;
      }
      if (ch == '\n') break;
      line.push_back(static_cast<char>(ch));
    }
    if (eof && line.empty()) break;
    ++nlines;
    if (nlines > kMaxLines) {
      std::fclose(fp);
      r.err = ParseError::too_large; r.line = nlines; r.detail = "lines"; return r;
    }
    r.line = nlines;

    while (!line.empty() && line[line.size() - 1] == '\r') line.erase(line.size() - 1);
    if (!line.empty() && line[line.size() - 1] == '\\') {
      std::fclose(fp);
      r.err = ParseError::bad_line; r.detail = "line continuation"; return r;
    }
    const std::vector<std::string> t = detail::split_ws(line);
    if (t.empty()) continue;                 // 空行は無視
    if (t[0].size() > 0 && t[0][0] == '#') continue;  // コメントは無視

    if (t[0] == "v") {
      if (t.size() != 4) { std::fclose(fp); r.err = ParseError::bad_line; r.detail = "v needs 3 numbers"; return r; }
      double xyz[3];
      for (int c = 0; c < 3; ++c)
        if (!parse_double_strict(t[static_cast<std::size_t>(c) + 1].c_str(), &xyz[c])) {
          std::fclose(fp); r.err = ParseError::bad_token; r.detail = t[static_cast<std::size_t>(c) + 1]; return r;
        }
      if (static_cast<long long>(vx.size()) >= kMaxVertices) {
        std::fclose(fp); r.err = ParseError::too_large; r.detail = "vertices"; return r;
      }
      vx.push_back(xyz[0]); vy.push_back(xyz[1]); vz.push_back(xyz[2]);
      continue;
    }
    if (t[0] == "f") {
      if (t.size() != 4) { std::fclose(fp); r.err = ParseError::bad_face; r.detail = "triangles only"; return r; }
      long long idx[3];
      for (int k = 0; k < 3; ++k) {
        const std::string& s = t[static_cast<std::size_t>(k) + 1];
        // ★ 属性参照は拒否する（vt / vn の行を拒否する以上、参照だけ受理はできない）
        if (s.find('/') != std::string::npos) {
          std::fclose(fp); r.err = ParseError::bad_face; r.detail = "attribute reference"; return r;
        }
        if (!parse_i64_strict(s.c_str(), &idx[k])) {
          std::fclose(fp); r.err = ParseError::bad_token; r.detail = s; return r;
        }
        if (idx[k] < 1) {  // ★ 負の索引（相対索引）も 0 も拒否
          std::fclose(fp); r.err = ParseError::bad_face; r.detail = "index must be >= 1"; return r;
        }
        if (idx[k] > static_cast<long long>(vx.size())) {
          std::fclose(fp); r.err = ParseError::bad_face; r.detail = "index out of range"; return r;
        }
      }
      // ★ 33 面目で止める（総面数は分からない。表示は「33 以上」）
      if (static_cast<int>(out->size()) >= face_budget) {
        std::fclose(fp); r.err = ParseError::too_many_faces; return r;
      }
      RawTri tri;
      for (int k = 0; k < 3; ++k) {
        const std::size_t j = static_cast<std::size_t>(idx[k] - 1);
        tri.v[k][0] = vx[j]; tri.v[k][1] = vy[j]; tri.v[k][2] = vz[j];
      }
      out->push_back(tri);
      continue;
    }
    // ★ それ以外は全部拒否する（黙って無視しない）
    std::fclose(fp);
    r.err = ParseError::bad_line;
    r.detail = t[0];
    return r;
  }
  std::fclose(fp);
  return r;
}

inline const char* name_of(ParseError e) {
  switch (e) {
    case ParseError::ok: return "ok";
    case ParseError::open_failed: return "open_failed";
    case ParseError::too_large: return "too_large";
    case ParseError::bad_token: return "bad_token";
    case ParseError::bad_line: return "bad_line";
    case ParseError::bad_face: return "bad_face";
    case ParseError::too_many_faces: return "too_many_faces";
  }
  return "unknown";
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_MESH_IO_HPP
