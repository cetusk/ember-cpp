#ifndef EMBER_TOOL_SAVE_HPP
#define EMBER_TOOL_SAVE_HPP

// ---- 保存とパスの同一性（TOOL_DESIGN_PLAN 版8 §1.6-2・§5.3）-------------------
//
// ★ 「どこで失敗しても旧出力を保持する」は成立しない。rename が成功した時点で公開済みである。
//   公開前の失敗 / 公開後の永続化未確認 / 副次出力の失敗 / --dry-run の報告失敗 を分ける。
// ★ 書込みの順序を固定する: --out の 1〜4 → --export-obj → --report。
// ★ 照会そのものの失敗（EACCES / ELOOP など）は ENOENT と分け、「確認不能」として拒否する。
// ★ POSIX 前提である。Windows を初版の対象に選ぶなら rename の置換が別に要る（§5.3）。

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "ember_tool/core_types.hpp"
#include "ember_tool/soup_io.hpp"

namespace ember_tool {

enum class PathProbe : unsigned char {
  exists,        // 実体がある（st_dev / st_ino が取れた）
  missing,       // ENOENT。親ディレクトリーは存在する
  dangling,      // ★ リンクはあるが解決できない
  parent_missing,  // ★ 親ディレクトリーが無い（「確認不能」とは別）
  probe_failed   // ★ 照会そのものが失敗（ENOENT 以外）。同一性を否定できない
};

struct PathId {
  PathProbe probe;
  dev_t dev;
  ino_t ino;
  std::string base;  // missing のときに使う（親の dev/ino ＋ ベース名で比べる）
};

namespace detail {

inline std::string dir_of(const std::string& p) {
  const std::size_t s = p.find_last_of('/');
  if (s == std::string::npos) return std::string(".");
  if (s == 0) return std::string("/");
  return p.substr(0, s);
}

inline std::string base_of(const std::string& p) {
  const std::size_t s = p.find_last_of('/');
  return (s == std::string::npos) ? p : p.substr(s + 1);
}

}  // namespace detail

// パスを同一性の比較に使える形へ解く。
inline PathId probe_path(const std::string& path) {
  PathId id;
  id.probe = PathProbe::probe_failed;
  id.dev = 0;
  id.ino = 0;
  id.base = detail::base_of(path);

  struct stat lst;
  if (::lstat(path.c_str(), &lst) == 0) {
    if (S_ISLNK(lst.st_mode)) {
      struct stat st;
      if (::stat(path.c_str(), &st) == 0) {
        id.probe = PathProbe::exists;
        id.dev = st.st_dev;
        id.ino = st.st_ino;  // ★ 解決先の inode で比べる（リンク自身ではない）
        return id;
      }
      // ★ dangling（ENOENT）と、照会そのものの失敗を分ける
      id.probe = (errno == ENOENT) ? PathProbe::dangling : PathProbe::probe_failed;
      return id;
    }
    id.probe = PathProbe::exists;
    id.dev = lst.st_dev;
    id.ino = lst.st_ino;
    return id;
  }
  if (errno != ENOENT) return id;  // ★ EACCES / ELOOP / ENAMETOOLONG など → probe_failed

  // 未存在。親ディレクトリーの (dev, ino) ＋ ベース名で比べる。
  struct stat ds;
  const std::string d = detail::dir_of(path);
  if (::stat(d.c_str(), &ds) != 0) {
    // ★ 「親が無い」と「照会そのものの失敗」を分ける（逆向きの取り違えもしない）
    id.probe = (errno == ENOENT) ? PathProbe::parent_missing : PathProbe::probe_failed;
    return id;
  }
  id.probe = PathProbe::missing;
  id.dev = ds.st_dev;
  id.ino = ds.st_ino;
  return id;
}

// 2 つのパスが同じ実体を指すか。★ 判定は完全ではない（TOCTOU・別名マウント）。
inline bool same_entity(const PathId& a, const PathId& b) {
  if (a.probe == PathProbe::exists && b.probe == PathProbe::exists)
    return a.dev == b.dev && a.ino == b.ino;
  if (a.probe == PathProbe::missing && b.probe == PathProbe::missing)
    return a.dev == b.dev && a.ino == b.ino && a.base == b.base;
  return false;
}

// ---- 試験用の故障注入 ----------------------------------------------------------
//
// ★ EMBER_TOOL_TEST_FAULTS を定義したビルドにだけ入る（ember_tool_tests だけが定義する）。
//   製品の CLI には可変グローバルも分岐も入らない。
// ★ (1) 途中書込みの限定的な差替えと (3) 公開後の同期の失敗は、いずれも既存承認の範囲内である
//   （仕様担当の裁定。2026-09-18）。製品の CLI には可変グローバルも分岐も入らない。
#ifdef EMBER_TOOL_TEST_FAULTS
struct FaultHooks {
  std::int64_t fail_write_after;  // >= 0 なら、その byte 数まで書いてから write を失敗させる
  bool fail_fsync_dir;    // 真なら rename の後のディレクトリー同期を失敗させる
};

inline FaultHooks& fault_hooks() {
  static FaultHooks h = {-1, false};
  return h;
}
#endif

// ★ 一時ファイル → fsync → rename → ディレクトリー fsync（§5.3 の手順）
inline SaveOutcome publish_atomically(const std::string& path, const std::string& text) {
  SaveOutcome r;
  r.ok = false;
  r.published = false;
  r.stage = SaveStage::create_temp;
  r.err = 0;
  r.written = 0;

  const std::string dir = detail::dir_of(path);
  // ★ 一意な名前 ＋ O_EXCL（名前の衝突・前回の残骸・並行実行のいずれでも既存を壊さない）
  std::string tmp = dir + "/.ember-bool.tmp." ;
  {
    char suffix[64];
    std::snprintf(suffix, sizeof(suffix), "%ld.%ld",
                  static_cast<long>(::getpid()), static_cast<long>(::time(nullptr)));
    tmp += suffix;
  }
  int fd = -1;
  for (int attempt = 0; attempt < 64; ++attempt) {
    std::string cand = tmp;
    if (attempt > 0) {
      char s2[16];
      std::snprintf(s2, sizeof(s2), ".%d", attempt);
      cand += s2;
    }
    fd = ::open(cand.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
    if (fd >= 0) { tmp = cand; break; }
    if (errno != EEXIST) { r.err = errno; return r; }
  }
  if (fd < 0) { r.err = EEXIST; return r; }

  const auto cleanup = [&](SaveStage st) {
    r.stage = st;
    r.err = errno;
    ::close(fd);
    ::unlink(tmp.c_str());  // ★ 努力目標。unlink も失敗し得る（旧出力が無傷なことだけが保証）
    return r;
  };

  std::size_t off = 0;
  while (off < text.size()) {
    std::size_t chunk = text.size() - off;
    bool inject = false;  // ★ 注入も【実呼出しの失敗と同じ分岐】を通す
#ifdef EMBER_TOOL_TEST_FAULTS
    // ★ 試験用の継ぎ目。指定の byte 数まで【実際に書いてから】失敗させる。
    //   通常ファイルの write は分割返却しないので、書込み長を切り詰めないと発火しない。
    const FaultHooks& hooks = fault_hooks();
    if (hooks.fail_write_after >= 0) {
      const std::size_t cap = static_cast<std::size_t>(hooks.fail_write_after);
      if (off >= cap) inject = true;
      else if (chunk > cap - off) chunk = cap - off;
    }
#endif
    errno = 0;  // ★ 古い EINTR を引きずらない
    ssize_t w;
    if (inject) {
      w = -1;
      errno = EIO;     // ★ 実呼出しが失敗したときと同じ形にしてから、下の共通分岐へ落とす
    } else {
      w = ::write(fd, text.data() + off, chunk);
    }
    if (w < 0) {
      if (errno == EINTR) continue;
      return cleanup(SaveStage::write);   // ★ 実呼出しの失敗と共通
    }
    if (w == 0) {
      // ★ 直前に errno = 0 を置いているので、このままだと errno 0 が診断に残る。
      //   原因を潰さないよう EIO を立てる（「進まなかった」という人工の理由であることを明示）。
      errno = EIO;
      return cleanup(SaveStage::write);
    }
    off += static_cast<std::size_t>(w);
    r.written = off;   // ★ 実際に書けた量を残す
  }
  if (::fsync(fd) != 0) return cleanup(SaveStage::fsync_file);
  if (::close(fd) != 0) { r.stage = SaveStage::close_file; r.err = errno; ::unlink(tmp.c_str()); return r; }

  if (::rename(tmp.c_str(), path.c_str()) != 0) {
    r.stage = SaveStage::rename;
    r.err = errno;
    ::unlink(tmp.c_str());
    return r;  // ★ 旧出力は無傷
  }
  r.published = true;  // ★ ここから先の失敗では旧出力を戻せない

  // ★ ここから先の失敗は【公開後】である（旧出力は戻せない）。
  bool sync_failed = false;
  int sync_errno = 0;
#ifdef EMBER_TOOL_TEST_FAULTS
  if (fault_hooks().fail_fsync_dir) { sync_failed = true; sync_errno = EIO; }
#endif
  if (!sync_failed) {
    const int dfd = ::open(dir.c_str(), O_RDONLY);
    if (dfd < 0) { sync_failed = true; sync_errno = errno; }
    else {
      if (::fsync(dfd) != 0) { sync_failed = true; sync_errno = errno; }
      ::close(dfd);
    }
  }
  if (sync_failed) {   // ★ 注入も実失敗も共通の分岐
    r.stage = SaveStage::fsync_dir;
    r.err = sync_errno;
    return r;
  }
  r.ok = true;
  return r;
}

// 副次出力（--report / --export-obj）。★ 一時ファイル＋rename は使わない（成果物の正ではない）。
inline bool write_plain(const std::string& path, const std::string& text, int* err) {
  std::FILE* fp = std::fopen(path.c_str(), "wb");
  if (fp == nullptr) { if (err != nullptr) *err = errno; return false; }
  errno = 0;
  const std::size_t n = std::fwrite(text.data(), 1, text.size(), fp);
  const bool wrote = (n == text.size());
  const int werr = errno;  // ★ fclose に踏まれる前に取る
  errno = 0;
  const bool closed = (std::fclose(fp) == 0);
  if (!wrote || !closed) {
    if (err != nullptr) *err = wrote ? errno : werr;
    return false;
  }
  return true;
}

}  // namespace ember_tool

#endif  // EMBER_TOOL_SAVE_HPP
