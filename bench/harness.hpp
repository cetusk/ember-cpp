// A0 ベンチの計測ハーネス（docs/BENCH_SPEC.md §3・§6・§7）。
//
// プローブ（tools/msr_freq_probe.c 版5）で検証済みの手順をそのまま使う:
//   - msr PMU（tsc/aperf/mperf）を 1 グループで開き、区間の【差分】を一度の read で取る
//   - 版2: MSR 区間を最も内側にする（BENCH_SPEC §3.1）。区間は系統ごとに異なる。
//   - read 長・nr・Δrunning>0・Δenabled==Δrunning・Δtsc>0 を毎区間で検査する
//   - task_clock も区間の Δenabled/Δrunning を検査する
//   - どれかが失敗したら【測定値を出さずに】失敗を返す
//
// ★ これは計測専用であり、算術コア（src/ember）には一切含めない。
// ★ Linux 専用（perf_event_open）。CAP_PERFMON が要る。
#ifndef EMBER_BENCH_HARNESS_HPP
#define EMBER_BENCH_HARNESS_HPP

#include <linux/perf_event.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

namespace bench {

// 区間の実測値。すべて「この区間の差分」。
struct Region {
  std::uint64_t d_tsc = 0, d_aperf = 0, d_mperf = 0;
  std::uint64_t d_enabled = 0, d_running = 0;
  std::uint64_t task_ns = 0, d_tc_enabled = 0, d_tc_running = 0;
  double wall_ns = 0.0;
};

class Counters {
 public:
  // 失敗したら false を返し、理由を error() に入れる（測定値は出さない）
  bool open(int cpu) {
    cpu_ = cpu;
    if (!pin_cpu(cpu)) return false;
    if (!read_msr_type()) return false;
    if (!open_group()) return false;
    if (!open_task_clock()) return false;
    return true;
  }
  ~Counters() {
    for (int i = 0; i < 3; ++i)
      if (fds_[i] >= 0) ::close(fds_[i]);
    if (tc_fd_ >= 0) ::close(tc_fd_);
  }

  const std::string& error() const { return error_; }
  unsigned msr_type() const { return msr_type_; }

  // work() を挟んで区間を測る。work は成功で true。
  template <class Work>
  bool measure(const char* where, Work&& work, Region* out) {
    GroupRead g0{}, g1{};
    std::uint64_t t0v[3] = {0, 0, 0}, t1v[3] = {0, 0, 0};
    timespec w0{}, w1{};

    if (::ioctl(fds_[0], PERF_EVENT_IOC_ENABLE, PERF_IOC_FLAG_GROUP) != 0)
      return fail(where, "msr ENABLE", std::strerror(errno));
    if (::ioctl(tc_fd_, PERF_EVENT_IOC_ENABLE, 0) != 0)
      return fail(where, "task_clock ENABLE", std::strerror(errno));
    // BENCH_SPEC §3.1（版2）: MSR を最も内側にする。
    //   開始: task_clock → 壁時計 → MSR   /   終了: MSR → 壁時計 → task_clock
    // ★ 順序を変えても MSR 読取り自身の費用は区間に残る（固定費は 0 にならない）。
    if (!read_tc(t0v, where)) return false;
    if (::clock_gettime(CLOCK_MONOTONIC, &w0) != 0)
      return fail(where, "clock_gettime(開始)", std::strerror(errno));
    if (!read_group(&g0, where)) return false;

    if (!work()) return fail(where, "作業関数が失敗", "この区間の測定値は使わない");

    if (!read_group(&g1, where)) return false;
    if (::clock_gettime(CLOCK_MONOTONIC, &w1) != 0)
      return fail(where, "clock_gettime(終了)", std::strerror(errno));
    if (!read_tc(t1v, where)) return false;
    if (::ioctl(fds_[0], PERF_EVENT_IOC_DISABLE, PERF_IOC_FLAG_GROUP) != 0)
      return fail(where, "msr DISABLE", std::strerror(errno));
    if (::ioctl(tc_fd_, PERF_EVENT_IOC_DISABLE, 0) != 0)
      return fail(where, "task_clock DISABLE", std::strerror(errno));

    out->d_tsc = g1.values[0] - g0.values[0];
    out->d_aperf = g1.values[1] - g0.values[1];
    out->d_mperf = g1.values[2] - g0.values[2];
    out->d_enabled = g1.time_enabled - g0.time_enabled;
    out->d_running = g1.time_running - g0.time_running;
    out->task_ns = t1v[0] - t0v[0];
    out->d_tc_enabled = t1v[1] - t0v[1];
    out->d_tc_running = t1v[2] - t0v[2];
    out->wall_ns = static_cast<double>(w1.tv_sec - w0.tv_sec) * 1e9 +
                   static_cast<double>(w1.tv_nsec - w0.tv_nsec);

    // 毎区間の検査（プローブと同じ。一つでも欠ければ測定値を出さない）
    if (out->d_running == 0) return fail(where, "msr 区間の Δrunning が 0", "計数していない");
    if (out->d_enabled != out->d_running) return fail(where, "msr 区間が多重化", "");
    if (out->d_tsc == 0) return fail(where, "区間の Δtsc が 0", "");
    if (out->d_tc_running == 0) return fail(where, "task_clock 区間の Δrunning が 0", "");
    if (out->d_tc_enabled != out->d_tc_running)
      return fail(where, "task_clock 区間が多重化", "");
    return true;
  }

 private:
  struct GroupRead {
    std::uint64_t nr, time_enabled, time_running, values[3];
  };

  bool fail(const char* where, const char* what, const char* why) {
    error_ = std::string(where) + ": " + what;
    if (why && *why) error_ += std::string("（") + why + "）";
    return false;
  }

  bool pin_cpu(int cpu) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    if (::sched_setaffinity(0, sizeof set, &set) != 0)
      return fail("CPU 固定", "sched_setaffinity", std::strerror(errno));
    cpu_set_t chk;
    CPU_ZERO(&chk);
    if (::sched_getaffinity(0, sizeof chk, &chk) != 0)
      return fail("CPU 固定", "sched_getaffinity", std::strerror(errno));
    if (!CPU_ISSET(cpu, &chk) || CPU_COUNT(&chk) != 1)
      return fail("CPU 固定", "反映されていない", "");
    return true;
  }

  bool read_msr_type() {
    std::FILE* f = std::fopen("/sys/bus/event_source/devices/msr/type", "r");
    if (!f) return fail("環境", "msr PMU が無い", "/sys/bus/event_source/devices/msr");
    unsigned t = 0;
    bool ok = (std::fscanf(f, "%u", &t) == 1);
    std::fclose(f);
    if (!ok) return fail("環境", "msr type を読めない", "");
    msr_type_ = t;
    return true;
  }

  static int perf_open(perf_event_attr* a, pid_t pid, int cpu, int group_fd) {
    return static_cast<int>(::syscall(__NR_perf_event_open, a, pid, cpu, group_fd, 0));
  }

  bool open_group() {
    static const std::uint64_t cfg[3] = {0x00, 0x01, 0x02};  // tsc, aperf, mperf
    for (int i = 0; i < 3; ++i) {
      perf_event_attr a{};
      a.type = msr_type_;
      a.size = sizeof a;
      a.config = cfg[i];
      a.disabled = (i == 0) ? 1 : 0;
      // msr PMU は exclude 系を受け付けない（EINVAL になる）
      a.read_format =
          PERF_FORMAT_GROUP | PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING;
      errno = 0;
      fds_[i] = perf_open(&a, -1, cpu_, (i == 0) ? -1 : fds_[0]);
      if (fds_[i] < 0)
        return fail("msr", "開けない（CAP_PERFMON と実 Linux fs 配置を確認）",
                    std::strerror(errno));
    }
    return true;
  }

  bool open_task_clock() {
    perf_event_attr a{};
    a.type = PERF_TYPE_SOFTWARE;
    a.size = sizeof a;
    a.config = PERF_COUNT_SW_TASK_CLOCK;
    a.disabled = 1;
    a.exclude_kernel = 1;
    a.exclude_hv = 1;
    a.read_format = PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING;
    errno = 0;
    tc_fd_ = perf_open(&a, 0, -1, -1);
    if (tc_fd_ < 0) return fail("task_clock", "開けない", std::strerror(errno));
    return true;
  }

  bool read_group(GroupRead* gr, const char* where) {
    std::memset(gr, 0, sizeof *gr);
    ssize_t n = ::read(fds_[0], gr, sizeof *gr);
    if (n < 0) return fail(where, "msr read", std::strerror(errno));
    if (static_cast<size_t>(n) != sizeof *gr) return fail(where, "msr read の長さ不足", "");
    if (gr->nr != 3) return fail(where, "msr グループの件数が 3 でない", "");
    return true;
  }

  bool read_tc(std::uint64_t v[3], const char* where) {
    std::memset(v, 0, sizeof(std::uint64_t) * 3);
    ssize_t n = ::read(tc_fd_, v, sizeof(std::uint64_t) * 3);
    if (n < 0) return fail(where, "task_clock read", std::strerror(errno));
    if (static_cast<size_t>(n) != sizeof(std::uint64_t) * 3)
      return fail(where, "task_clock read の長さ不足", "");
    return true;
  }

  int cpu_ = 0;
  unsigned msr_type_ = 0;
  int fds_[3] = {-1, -1, -1};
  int tc_fd_ = -1;
  std::string error_;
};

}  // namespace bench

#endif  // EMBER_BENCH_HARNESS_HPP
