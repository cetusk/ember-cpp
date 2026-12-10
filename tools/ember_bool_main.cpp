// ---- ember-bool: 2 入力・和/積/A-B の CLI（一般サイズ・セル木対応）------------
//
// ★ total_faces <= leaf_threshold は単一セル、超過時はセル木（whole_execute）を自動選択する。
// ★ FP 実行環境の確認は【最初の strtod より前】に行う（§6.3）。
// ★ 書込みの順序は --out（公開）→ --export-obj → --report（§5.3）。

#include <clocale>
#include <cstdio>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

#include "ember_tool/fp_guard.hpp"
#include "ember_tool/run.hpp"

namespace {

using namespace ember_tool;

void usage() {
  std::fprintf(stderr,
               "ember-bool --op <unite|intersect|subtract> --a <f> --b <f> --out <f>\n"
               "           [--quantize-scale <int> --quantize-origin <x> <y> <z>]\n"
               "           [--max-faces <int>] [--leaf-threshold <int>] [--max-depth <int>]\n"
               "           [--threads <int>] [--gpu] [--budget-preset fixed-v1]\n"
               "           [--assume-nsi] [--assume-nnc]\n"
               "           [--report <f>] [--export-obj <f>] [--dry-run]\n"
               "  defaults: --max-faces %d --leaf-threshold %d --max-depth %d --threads %d\n",
               kDefaultCliMaxFaces, kDefaultCliLeafThreshold, kDefaultCliMaxDepth,
               kDefaultCliThreads);
}

// 同じ引数が 2 度出たら拒否する。★ 空文字列も「与えられた」として数える（値の有無で見ない）。
bool set_once(std::string* slot, bool* seen, const char* v, const char* name) {
  if (*seen) {
    std::fprintf(stderr, "error: %s given twice\n", name);
    return false;
  }
  *seen = true;
  *slot = v;
  return true;
}

// ★ 標準出力への書込みと最終 flush も失敗し得る。成功で終わらせない。
bool write_stdout(const std::string& text) {
  if (std::fputs(text.c_str(), stdout) == EOF) return false;
  return std::fflush(stdout) == 0;
}

int fail(Exit e, Diagnosis d, const char* msg) {
  std::fprintf(stderr, "error: %s (exit=%s", msg, name_of(e));
  if (d != Diagnosis::none) std::fprintf(stderr, ", diag=%s", name_of(d));
  std::fprintf(stderr, ")\n");
  return static_cast<int>(e);
}

// ★ 実体は run_main。main は確保の例外を終了値へ写すだけにする（R3）。
int run_main(int argc, char** argv);

}  // namespace

int main(int argc, char** argv) {
  try {
    return run_main(argc, argv);
  } catch (const std::bad_alloc&) {
    std::fprintf(stderr, "error: out of memory (exit=%s)\n",
                 ember_tool::name_of(ember_tool::Exit::alloc));
    return static_cast<int>(ember_tool::Exit::alloc);
  } catch (const std::length_error&) {
    std::fprintf(stderr, "error: length_error (exit=%s)\n",
                 ember_tool::name_of(ember_tool::Exit::alloc));
    return static_cast<int>(ember_tool::Exit::alloc);
  }
}

namespace {

int run_main(int argc, char** argv) {
  // ★ C ロケールを明示する（%a / %.17g / strtod の小数点を環境に依存させない）。
  //   「呼んでいないから既定の C のまま」に頼らない。
  std::setlocale(LC_ALL, "C");
  // ★ 最初の strtod より前に、FP 実行環境を確かめる（§6.3）
  const FpEnvError fe = check_fp_environment();
  if (fe != FpEnvError::ok) {
    std::fprintf(stderr, "error: fp environment not usable: %s (exit=%s)\n", name_of(fe),
                 name_of(Exit::bad_quantize));
    return static_cast<int>(Exit::bad_quantize);
  }

  Options o;
  std::string op_s, scale_s, max_faces_s, leaf_thresh_s, max_depth_s, threads_s;
  std::string org_s[3];
  bool have_scale = false, have_origin = false, have_preset = false;
  bool have_max_faces = false, have_leaf_thresh = false, have_max_depth = false;
  bool have_threads = false, have_nsi = false, have_nnc = false;
  bool seen_op = false, seen_a = false, seen_b = false, seen_out = false;
  bool seen_report = false, seen_export = false;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    const auto need = [&](int n) { return i + n < argc; };
    if (k == "--op" && need(1)) { if (!set_once(&op_s, &seen_op, argv[++i], "--op")) return 1; }
    else if (k == "--a" && need(1)) { if (!set_once(&o.a, &seen_a, argv[++i], "--a")) return 1; }
    else if (k == "--b" && need(1)) { if (!set_once(&o.b, &seen_b, argv[++i], "--b")) return 1; }
    else if (k == "--out" && need(1)) { if (!set_once(&o.out, &seen_out, argv[++i], "--out")) return 1; }
    else if (k == "--report" && need(1)) { if (!set_once(&o.report, &seen_report, argv[++i], "--report")) return 1; }
    else if (k == "--export-obj" && need(1)) { if (!set_once(&o.export_obj, &seen_export, argv[++i], "--export-obj")) return 1; }
    else if (k == "--max-faces" && need(1)) {
      if (!set_once(&max_faces_s, &have_max_faces, argv[++i], "--max-faces")) return 1;
    } else if (k == "--leaf-threshold" && need(1)) {
      if (!set_once(&leaf_thresh_s, &have_leaf_thresh, argv[++i], "--leaf-threshold")) return 1;
    } else if (k == "--max-depth" && need(1)) {
      if (!set_once(&max_depth_s, &have_max_depth, argv[++i], "--max-depth")) return 1;
    } else if (k == "--threads" && need(1)) {
      if (!set_once(&threads_s, &have_threads, argv[++i], "--threads")) return 1;
    } else if (k == "--budget-preset" && need(1)) {
      if (have_preset) { std::fprintf(stderr, "error: --budget-preset given twice\n"); return 1; }
      have_preset = true;
      const std::string v = argv[++i];
      if (v != "fixed-v1") { std::fprintf(stderr, "error: only fixed-v1 is supported\n"); return 1; }
    } else if (k == "--dry-run") {
      if (o.dry_run) { std::fprintf(stderr, "error: --dry-run given twice\n"); return 1; }
      o.dry_run = true;
    } else if (k == "--gpu") {
      if (o.use_gpu) { std::fprintf(stderr, "error: --gpu given twice\n"); return 1; }
#ifndef EMBER_ENABLE_CUDA
      std::fprintf(stderr, "error: --gpu requires a build configured with -DEMBER_ENABLE_CUDA=ON\n");
      return 1;
#else
      if (!ember_cuda::cuda_is_available()) {
        std::fprintf(stderr, "error: --gpu requested but no CUDA device is available\n");
        return 1;
      }
      o.use_gpu = true;
#endif
    } else if (k == "--assume-nsi") {
      if (have_nsi) { std::fprintf(stderr, "error: --assume-nsi given twice\n"); return 1; }
      have_nsi = true;
      o.assumptions.nsi_a = true;
      o.assumptions.nsi_b = true;
    } else if (k == "--assume-nnc") {
      if (have_nnc) { std::fprintf(stderr, "error: --assume-nnc given twice\n"); return 1; }
      have_nnc = true;
      o.assumptions.nnc_a = true;
      o.assumptions.nnc_b = true;
    } else if (k == "--quantize-scale" && need(1)) {
      if (have_scale) { std::fprintf(stderr, "error: --quantize-scale given twice\n"); return 1; }
      scale_s = argv[++i]; have_scale = true;
    } else if (k == "--quantize-origin" && need(3)) {
      if (have_origin) { std::fprintf(stderr, "error: --quantize-origin given twice\n"); return 1; }
      for (int c = 0; c < 3; ++c) org_s[c] = argv[++i];
      have_origin = true;
    } else {
      std::fprintf(stderr, "error: bad argument: %s\n", k.c_str());
      usage();
      return 1;
    }
  }

  if (op_s == "unite") o.op = ember::BoolOp::unite;
  else if (op_s == "intersect") o.op = ember::BoolOp::intersect;
  else if (op_s == "subtract") o.op = ember::BoolOp::subtract;
  else { std::fprintf(stderr, "error: --op must be unite|intersect|subtract\n"); usage(); return 1; }
  if (o.a.empty() || o.b.empty() || o.out.empty()) {
    std::fprintf(stderr, "error: --a, --b and --out are required\n");
    usage();
    return 1;
  }
  if (have_scale != have_origin) {
    std::fprintf(stderr, "error: --quantize-scale and --quantize-origin must be given together\n");
    return 1;
  }
  // ★ --dry-run と --export-obj の同時指定は拒否する（黙って無視しない）
  if (o.dry_run && !o.export_obj.empty()) {
    std::fprintf(stderr, "error: --dry-run and --export-obj cannot be combined\n");
    return 1;
  }
  // ★ --assume-nnc は自己交差なし（--assume-nsi）を前提とする（暗黙に有効化しない）
  if (have_nnc && !have_nsi) {
    std::fprintf(stderr, "error: --assume-nnc requires --assume-nsi\n");
    return 1;
  }
  if (have_scale) {
    long long sv = 0;
    if (!parse_i64_strict(scale_s.c_str(), &sv)) {
      std::fprintf(stderr, "error: --quantize-scale is not a valid integer\n");
      return 1;
    }
    o.transform.scale = sv;
    for (int c = 0; c < 3; ++c)
      if (!parse_double_strict(org_s[static_cast<std::size_t>(c)].c_str(), &o.transform.origin[c])) {
        std::fprintf(stderr, "error: --quantize-origin is not a valid number\n");
        return 1;
      }
    if (check_explicit(o.transform) != QuantizeError::ok) {
      std::fprintf(stderr, "error: --quantize-scale/--quantize-origin out of range\n");
      return 1;
    }
    o.explicit_transform = true;
  }
  if (have_max_faces) {
    long long v = 0;
    if (!parse_i64_strict(max_faces_s.c_str(), &v) || v < 1 || v > ember::kBoolArithMaxFaces) {
      std::fprintf(stderr, "error: --max-faces must be an integer in 1..%d\n",
                   ember::kBoolArithMaxFaces);
      return 1;
    }
    o.max_faces = static_cast<int>(v);
  }
  if (have_leaf_thresh) {
    long long v = 0;
    if (!parse_i64_strict(leaf_thresh_s.c_str(), &v) || v < 1 || v > ember::kBoolArithMaxFaces) {
      std::fprintf(stderr, "error: --leaf-threshold must be an integer in 1..%d\n",
                   ember::kBoolArithMaxFaces);
      return 1;
    }
    o.leaf_threshold = static_cast<int>(v);
  }
  if (have_max_depth) {
    long long v = 0;
    if (!parse_i64_strict(max_depth_s.c_str(), &v) || v < 1 || v > ember::kCellMaxDepth) {
      std::fprintf(stderr, "error: --max-depth must be an integer in 1..%d\n",
                   ember::kCellMaxDepth);
      return 1;
    }
    o.max_depth = static_cast<int>(v);
  }
  if (have_threads) {
    long long v = 0;
    if (!parse_i64_strict(threads_s.c_str(), &v) || v < 1 || v > kMaxCliThreads) {
      std::fprintf(stderr, "error: --threads must be an integer in 1..%d\n", kMaxCliThreads);
      return 1;
    }
    o.threads = static_cast<int>(v);
  }

  // ---- パスの同一性（★ 書込み先どうしも見る。照会の失敗は「確認不能」として拒否）----
  std::vector<std::string> writes;
  writes.push_back(o.out);
  if (!o.export_obj.empty()) writes.push_back(o.export_obj);
  if (!o.report.empty()) writes.push_back(o.report);
  std::vector<PathId> wid, rid;
  for (std::size_t i = 0; i < writes.size(); ++i) {
    const PathId id = probe_path(writes[i]);
    if (id.probe == PathProbe::probe_failed)
      return fail(Exit::bad_args, Diagnosis::path_probe_failed, writes[i].c_str());
    if (id.probe == PathProbe::parent_missing) {
      // ★ 「親が無い」は照会の失敗とは別。後でディレクトリーを作ったりはしない。
      std::fprintf(stderr, "error: parent directory does not exist: %s\n", writes[i].c_str());
      return static_cast<int>(Exit::bad_args);
    }
    if (id.probe == PathProbe::dangling) {
      std::fprintf(stderr, "error: dangling symlink as write target: %s\n", writes[i].c_str());
      return static_cast<int>(Exit::bad_args);
    }
    wid.push_back(id);
  }
  for (int i = 0; i < 2; ++i) {
    const std::string& p = (i == 0) ? o.a : o.b;
    const PathId id = probe_path(p);
    if (id.probe == PathProbe::probe_failed)
      return fail(Exit::bad_args, Diagnosis::path_probe_failed, p.c_str());
    rid.push_back(id);  // ★ 入力が未存在でも、ここでは拒否しない（読み取りの段で open が失敗する）
  }
  for (std::size_t i = 0; i < wid.size(); ++i) {
    for (std::size_t j = i + 1; j < wid.size(); ++j)
      if (same_entity(wid[i], wid[j])) {
        std::fprintf(stderr, "error: write targets collide: %s and %s\n", writes[i].c_str(),
                     writes[j].c_str());
        return static_cast<int>(Exit::bad_args);
      }
    for (std::size_t j = 0; j < rid.size(); ++j)
      if (same_entity(wid[i], rid[j])) {
        std::fprintf(stderr, "error: write target is also an input: %s\n", writes[i].c_str());
        return static_cast<int>(Exit::bad_args);
      }
  }

  // ---- 入力を読む（★ 総面数上限 o.max_faces + 1 面目で止める）----
  std::vector<RawTri> ra, rb;
  ParseResult pa = read_obj_subset(o.a.c_str(), o.max_faces, &ra);
  if (pa.err != ParseError::ok) {
    const Exit e = (pa.err == ParseError::too_many_faces) ? Exit::too_many_faces : Exit::bad_input;
    // ★ read_failed も bad_input（入力を読めない）へ写す。未公開のまま終わる。
    std::fprintf(stderr, "error: %s:%lld: %s %s\n", o.a.c_str(), pa.line, name_of(pa.err),
                 pa.detail.c_str());
    if (e == Exit::too_many_faces)
      std::fprintf(stderr, "  faces: %lld or more (limit %d)\n",
                   static_cast<long long>(o.max_faces) + 1, o.max_faces);
    return static_cast<int>(e);
  }
  const int budget_b = o.max_faces - static_cast<int>(ra.size());
  ParseResult pb = read_obj_subset(o.b.c_str(), budget_b < 0 ? 0 : budget_b, &rb);
  if (pb.err != ParseError::ok) {
    const Exit e = (pb.err == ParseError::too_many_faces) ? Exit::too_many_faces : Exit::bad_input;
    std::fprintf(stderr, "error: %s:%lld: %s %s\n", o.b.c_str(), pb.line, name_of(pb.err),
                 pb.detail.c_str());
    if (e == Exit::too_many_faces)
      std::fprintf(stderr, "  faces: %lld or more (limit %d)\n",
                   static_cast<long long>(o.max_faces) + 1, o.max_faces);
    return static_cast<int>(e);
  }

  // ---- 量子化 ----
  Transform tr = o.transform;
  if (!o.explicit_transform) {
    const QuantizeError qe = derive_transform(ra, rb, &tr);
    if (qe != QuantizeError::ok) {
      std::fprintf(stderr, "error: quantize: code %d\n", static_cast<int>(qe));
      return static_cast<int>(Exit::bad_quantize);
    }
  }
  std::vector<ember::TriangleInput> qa, qb;
  int bad = -1;
  QuantizeError qe = quantize_mesh(tr, ra, &qa, &bad);
  if (qe != QuantizeError::ok) {
    std::fprintf(stderr, "error: quantize %s: triangle %d: code %d\n", o.a.c_str(), bad,
                 static_cast<int>(qe));
    return static_cast<int>(Exit::bad_quantize);
  }
  qe = quantize_mesh(tr, rb, &qb, &bad);
  if (qe != QuantizeError::ok) {
    std::fprintf(stderr, "error: quantize %s: triangle %d: code %d\n", o.b.c_str(), bad,
                 static_cast<int>(qe));
    return static_cast<int>(Exit::bad_quantize);
  }

  // ---- 演算 ----
  if (qa.size() > static_cast<std::size_t>(ember::kBoolArithMaxFaces) ||
      qb.size() > static_cast<std::size_t>(ember::kBoolArithMaxFaces) - qa.size()) {
    std::fprintf(stderr, "error: face count exceeds arithmetic limit\n");
    return static_cast<int>(Exit::too_many_faces);
  }
  const int total_faces = static_cast<int>(qa.size() + qb.size());
  ArenaLimits lim;
  if (!make_cli_arena_limits(total_faces, o, &lim)) {
    std::fprintf(stderr, "error: arena limits out of range (faces=%d, L=%d, D=%d)\n",
                 total_faces, o.leaf_threshold, o.max_depth);
    return static_cast<int>(Exit::alloc);
  }
  BooleanArena arena;
  ArenaError ae = ArenaError::bad_limits;
  if (!BooleanArena::create(lim, &arena, &ae)) {
    std::fprintf(stderr, "error: arena: code %d\n", static_cast<int>(ae));
    return static_cast<int>(Exit::alloc);
  }
  Failure f;
  RunOutput ro;
  const Exit e = compute(qa, qb, o.op, o.dry_run, tr, budget_fixed_v1(), o.threads, &arena, &f, &ro,
                         /*want_obj=*/!o.export_obj.empty(), o.assumptions, o.use_gpu);
  if (e != Exit::ok) {
    std::fprintf(stderr, "error: boolean failed (exit=%s", name_of(e));
    if (f.has_stage) std::fprintf(stderr, ", stage=%d", static_cast<int>(f.stage));
    if (f.has_bsp) std::fprintf(stderr, ", bsp=%d", static_cast<int>(f.bsp));
    if (f.has_gen) std::fprintf(stderr, ", gen=%d", static_cast<int>(f.gen));
    if (f.has_cell) {
      std::fprintf(stderr, ", cell=%d", static_cast<int>(f.cell));
      if (f.cell_depth >= 0) std::fprintf(stderr, ", depth=%d, frags=%d", f.cell_depth, f.cell_fragments);
    }
    std::fprintf(stderr, ")\n");
    // ★ Failure::code は compute が設定した値。ここの e と食い違えば実装の不整合である。
    if (f.code != e) std::fprintf(stderr, "warning: Failure::code mismatch (%s)\n", name_of(f.code));
    return static_cast<int>(e);
  }

  // ---- 報告の本文 ----
  {
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "polygons %d\nbounds %d\nscale %lld\norigin %a %a %a\nfaces_a %d\nfaces_b %d\n"
                  "note approximate-export=staged-rounding (no error bound)\n",
                  ro.counts.poly_count, ro.counts.bound_count,
                  static_cast<long long>(tr.scale), tr.origin[0], tr.origin[1], tr.origin[2],
                  static_cast<int>(qa.size()), static_cast<int>(qb.size()));
    ro.report_text = buf;
    if (ro.used_cells) {
      char cbuf[256];
      std::snprintf(cbuf, sizeof(cbuf),
                    "cells %lld\nsplits %lld\nleaves %lld\nearly_discarded %lld\ndepth_seen %lld\n",
                    ro.cells.cells, ro.cells.splits, ro.cells.leaves, ro.cells.early_discarded,
                    ro.cells.depth_seen);
      ro.report_text += cbuf;
    }
    if (ro.used_gpu) {
      char gbuf[1024];
      const double hit = (ro.gpu.total_leaves > 0)
                             ? (100.0 * static_cast<double>(ro.gpu.gpu_leaves) /
                                static_cast<double>(ro.gpu.total_leaves))
                             : 100.0;
      std::snprintf(
          gbuf, sizeof(gbuf),
          "gpu_device %s\ngpu_leaves %d\ngpu_fallback_leaves %d\ngpu_hit_pct %.2f\n"
          "gpu_pack_ms %.3f\ngpu_h2d_ms %.3f\ngpu_kernel_ms %.3f\ngpu_d2h_ms %.3f\n"
          "gpu_unpack_ms %.3f\ngpu_fallback_ms %.3f\n",
          ro.gpu.device_name.c_str(), ro.gpu.gpu_leaves, ro.gpu.fallback_leaves, hit,
          ro.gpu.pack_ms, ro.gpu.h2d_ms, ro.gpu.kernel_ms, ro.gpu.d2h_ms, ro.gpu.unpack_ms,
          ro.gpu.fallback_ms);
      ro.report_text += gbuf;
    }
  }

  if (o.dry_run) {
    // ★ 何も公開しない。報告の失敗は「主出力未公開」である。
    if (!o.report.empty()) {
      int err = 0;
      if (!write_plain(o.report, ro.report_text, &err))
        return fail(Exit::save, Diagnosis::dry_run_report_failed, o.report.c_str());
    } else if (!write_stdout(ro.report_text)) {
      // ★ --dry-run なので主出力は【未公開】である
      return fail(Exit::save, Diagnosis::dry_run_report_failed, "stdout");
    }
    return static_cast<int>(Exit::ok);
  }

  // ---- 保存（★ 順序: --out の公開 → --export-obj → --report）----
  const SaveOutcome so = publish_atomically(o.out, ro.exact_text);
  if (!so.ok) {
    const Diagnosis d = diagnose_save(so.ok, so.published);   // ★ 試験と同じ写像を使う
    std::fprintf(stderr, "error: save %s: stage=%d errno=%d (exit=%s, diag=%s)\n", o.out.c_str(),
                 static_cast<int>(so.stage), so.err, name_of(Exit::save), name_of(d));
    return static_cast<int>(Exit::save);
  }
  if (!o.export_obj.empty()) {
    int err = 0;
    if (ro.obj_text.empty() || !write_plain(o.export_obj, ro.obj_text, &err))
      return fail(Exit::save, Diagnosis::published_but_side_output_failed, o.export_obj.c_str());
  }
  if (!o.report.empty()) {
    int err = 0;
    if (!write_plain(o.report, ro.report_text, &err))
      return fail(Exit::save, Diagnosis::published_but_side_output_failed, o.report.c_str());
  } else if (!write_stdout(ro.report_text)) {
    // ★ 主出力は公開・同期済みである
    return fail(Exit::save, Diagnosis::published_but_side_output_failed, "stdout");
  }
  return static_cast<int>(Exit::ok);
}

}  // namespace
