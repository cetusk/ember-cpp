/* PMU プローブ その 2（NEXT_PLANS_REVIEW §6.2 手順 1・3、P-4）。
 * 目的:
 *  (1) ソフトウェアイベントを exclude_kernel=1 で開き、syscall と権限の基準線を確認する
 *      （その 1 の EACCES が paranoid=2 下での exclude_kernel=0 指定によるものかを切り分ける）
 *  (2) msr PMU（aperf / mperf / tsc）を開けるか確認する。開ければ、
 *      実効周波数 = TSC周波数 × ΔAPERF/ΔMPERF を【実測】でき、公称周波数の仮定を避けられる。
 * コンパイル: cc -O0 -o pmu_probe2 tools/pmu_probe2.c
 */
#define _GNU_SOURCE
#include <errno.h>
#include <linux/perf_event.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <unistd.h>

static int perf_open(struct perf_event_attr *a, pid_t pid, int cpu) {
  return (int)syscall(__NR_perf_event_open, a, pid, cpu, -1, 0);
}

/* 戻り値: 成功なら fd（呼び出し側が閉じる）、失敗なら -1 */
static int try_open(const char *label, uint32_t type, uint64_t config, int exclude_kernel,
                    pid_t pid, int cpu, int quiet) {
  struct perf_event_attr a;
  memset(&a, 0, sizeof a);
  a.type = type;
  a.size = sizeof a;
  a.config = config;
  a.disabled = 1;
  a.exclude_kernel = exclude_kernel ? 1 : 0;
  a.exclude_hv = 1;
  a.read_format = PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING;
  errno = 0;
  int fd = perf_open(&a, pid, cpu);
  if (!quiet) {
    printf("--- %s\n", label);
    printf("    attr: type=%u config=0x%llx exclude_kernel=%u exclude_hv=1 pid=%d cpu=%d\n", a.type,
           (unsigned long long)a.config, a.exclude_kernel, (int)pid, cpu);
    if (fd < 0)
      printf("    結果: fd=-1 errno=%d (%s)\n", errno, strerror(errno));
    else
      printf("    結果: fd=%d (成功)\n", fd);
  }
  return fd;
}

static uint64_t read_count(int fd, uint64_t *enabled, uint64_t *running) {
  uint64_t v[3] = {0, 0, 0};
  if (read(fd, v, sizeof v) < 0) return 0;
  if (enabled) *enabled = v[1];
  if (running) *running = v[2];
  return v[0];
}

int main(void) {
  printf("== プローブ 2: 権限の基準線と msr PMU（pid=%d）\n\n", (int)getpid());

  /* (1) 基準線: SW イベントを exclude_kernel=1 で開く */
  int fd = try_open("SW: TASK_CLOCK（exclude_kernel=1。権限の基準線）", PERF_TYPE_SOFTWARE,
                    PERF_COUNT_SW_TASK_CLOCK, 1, 0, -1, 0);
  if (fd >= 0) {
    ioctl(fd, PERF_EVENT_IOC_RESET, 0);
    ioctl(fd, PERF_EVENT_IOC_ENABLE, 0);
    volatile uint64_t sink = 0;
    uint64_t x = 1;
    for (int i = 0; i < 3000000; ++i) x = x * 6364136223846793005ULL + 1442695040888963407ULL;
    sink = x;
    (void)sink;
    ioctl(fd, PERF_EVENT_IOC_DISABLE, 0);
    uint64_t en = 0, run = 0, c = read_count(fd, &en, &run);
    printf("    計数=%llu enabled=%lluns running=%lluns\n", (unsigned long long)c,
           (unsigned long long)en, (unsigned long long)run);
    printf("    判定: %s\n", (c > 0 && run > 0) ? "syscall と権限は生きている（PMU 不要の経路）"
                                                : "開けたが計数できない");
    close(fd);
  } else {
    printf("    判定: SW でも開けない（syscall か権限の問題）\n");
  }

  /* (2) msr PMU（type=8）。event: tsc=0x00, aperf=0x01, mperf=0x02 */
  printf("\n");
  const uint32_t MSR_TYPE = 8;
  struct {
    const char *name;
    uint64_t cfg;
  } ev[3] = {{"msr/tsc", 0x00}, {"msr/aperf", 0x01}, {"msr/mperf", 0x02}};

  /* 2a. 自プロセス・全 CPU（pid=0, cpu=-1） */
  for (int i = 0; i < 3; ++i) {
    char lbl[128];
    snprintf(lbl, sizeof lbl, "MSR: %s（pid=0, cpu=-1）", ev[i].name);
    int f = try_open(lbl, MSR_TYPE, ev[i].cfg, 0, 0, -1, 0);
    if (f >= 0) close(f);
  }

  /* 2b. システム全体・CPU 0（pid=-1, cpu=0）。paranoid<=0 が要る構成 */
  printf("\n");
  int fds[3] = {-1, -1, -1};
  int all_ok = 1;
  for (int i = 0; i < 3; ++i) {
    char lbl[128];
    snprintf(lbl, sizeof lbl, "MSR: %s（pid=-1, cpu=0 = システム全体）", ev[i].name);
    fds[i] = try_open(lbl, MSR_TYPE, ev[i].cfg, 0, -1, 0, 0);
    if (fds[i] < 0) all_ok = 0;
  }

  if (all_ok) {
    printf("\n    開始・負荷・停止・読取りまで確認する:\n");
    for (int i = 0; i < 3; ++i) {
      ioctl(fds[i], PERF_EVENT_IOC_RESET, 0);
      ioctl(fds[i], PERF_EVENT_IOC_ENABLE, 0);
    }
    volatile uint64_t sink = 0;
    uint64_t x = 1;
    for (int i = 0; i < 30000000; ++i) x = x * 6364136223846793005ULL + 1442695040888963407ULL;
    sink = x;
    (void)sink;
    for (int i = 0; i < 3; ++i) ioctl(fds[i], PERF_EVENT_IOC_DISABLE, 0);
    uint64_t c[3], en[3], run[3];
    for (int i = 0; i < 3; ++i) c[i] = read_count(fds[i], &en[i], &run[i]);
    for (int i = 0; i < 3; ++i)
      printf("    %s: 計数=%llu enabled=%lluns running=%lluns\n", ev[i].name,
             (unsigned long long)c[i], (unsigned long long)en[i], (unsigned long long)run[i]);
    if (c[2] > 0) {
      double ratio = (double)c[1] / (double)c[2];
      printf("    APERF/MPERF = %.4f （実効周波数 / 公称周波数の比）\n", ratio);
      if (en[0] > 0) {
        double tsc_hz = (double)c[0] / ((double)en[0] * 1e-9);
        printf("    TSC 周波数（実測）= %.3f GHz\n", tsc_hz / 1e9);
        printf("    実効コア周波数（実測）= %.3f GHz\n", tsc_hz * ratio / 1e9);
      }
    }
    for (int i = 0; i < 3; ++i) close(fds[i]);
  } else {
    for (int i = 0; i < 3; ++i)
      if (fds[i] >= 0) close(fds[i]);
    printf("\n    判定: msr PMU をシステム全体で開けない（paranoid か権限）。\n");
  }
  return 0;
}
