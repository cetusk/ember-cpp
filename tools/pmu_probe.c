/* PMU 可用性のプローブ（NEXT_PLANS_REVIEW §6.2 手順 1・3、P-4 に対応）。
 *
 * 目的: 「ツールが無い」「イベントが未対応」「権限が足りない」「PMU 自体が公開されていない」
 *       を切り分けて記録する。attr の全設定・対象 PID/CPU・除外フラグ・終了コード・errno を出す。
 * これは測定器ではなく可用性の診断。コンパイル: cc -O0 -o pmu_probe tools/pmu_probe.c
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

static void describe(const char *label, uint32_t type, uint64_t config, int exclude_kernel,
                     pid_t pid, int cpu) {
  struct perf_event_attr a;
  memset(&a, 0, sizeof a);
  a.type = type;
  a.size = sizeof a;
  a.config = config;
  a.disabled = 1;
  a.exclude_kernel = exclude_kernel ? 1 : 0;
  a.exclude_hv = 1;
  a.read_format = PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING;

  printf("--- %s\n", label);
  printf("    attr: type=%u config=0x%llx size=%u disabled=%u exclude_kernel=%u exclude_hv=%u\n",
         a.type, (unsigned long long)a.config, a.size, a.disabled, a.exclude_kernel, a.exclude_hv);
  printf("    read_format=TOTAL_TIME_ENABLED|TOTAL_TIME_RUNNING  pid=%d cpu=%d group_fd=-1 flags=0\n",
         (int)pid, cpu);

  errno = 0;
  int fd = perf_open(&a, pid, cpu);
  if (fd < 0) {
    printf("    結果: perf_event_open = %d, errno = %d (%s)\n", fd, errno, strerror(errno));
    printf("    判定: 開けない\n");
    return;
  }
  printf("    結果: perf_event_open = %d (成功)\n", fd);

  /* 開始・停止・読取りまで確認する（インストール確認だけで完了としない。§6.2 手順 3） */
  if (ioctl(fd, PERF_EVENT_IOC_RESET, 0) != 0)
    printf("    RESET 失敗: errno=%d (%s)\n", errno, strerror(errno));
  if (ioctl(fd, PERF_EVENT_IOC_ENABLE, 0) != 0)
    printf("    ENABLE 失敗: errno=%d (%s)\n", errno, strerror(errno));

  /* 既知の短い負荷（正の対照）: 依存チェーンのある整数演算 */
  volatile uint64_t sink = 0;
  uint64_t x = 1;
  for (int i = 0; i < 3000000; ++i) x = x * 6364136223846793005ULL + 1442695040888963407ULL;
  sink = x;
  (void)sink;

  if (ioctl(fd, PERF_EVENT_IOC_DISABLE, 0) != 0)
    printf("    DISABLE 失敗: errno=%d (%s)\n", errno, strerror(errno));

  uint64_t vals[3] = {0, 0, 0};
  ssize_t n = read(fd, vals, sizeof vals);
  if (n < 0) {
    printf("    read 失敗: errno=%d (%s)\n", errno, strerror(errno));
  } else {
    printf("    読取り: %zd バイト, 計数=%llu, enabled=%lluns, running=%lluns\n", n,
           (unsigned long long)vals[0], (unsigned long long)vals[1], (unsigned long long)vals[2]);
    if (vals[0] == 0)
      printf("    判定: 開けたが計数が 0（イベントが実際に動いていない）\n");
    else if (vals[2] == 0)
      printf("    判定: 開けたが running=0（カウンターが稼働していない）\n");
    else
      printf("    判定: 計数できた\n");
  }
  close(fd);
}

int main(void) {
  printf("== PMU プローブ（対象: 自プロセス pid=0 / 全 CPU cpu=-1） pid=%d\n", (int)getpid());

  /* 1. ソフトウェアイベント: syscall とアクセス権が生きているかの対照 */
  describe("SW: TASK_CLOCK（対照。PMU 不要）", PERF_TYPE_SOFTWARE, PERF_COUNT_SW_TASK_CLOCK, 0, 0,
           -1);
  describe("SW: CPU_CLOCK（対照。PMU 不要）", PERF_TYPE_SOFTWARE, PERF_COUNT_SW_CPU_CLOCK, 0, 0, -1);

  /* 2. ハードウェアイベント: 本命 */
  describe("HW: CPU_CYCLES（本命。exclude_kernel=1）", PERF_TYPE_HARDWARE,
           PERF_COUNT_HW_CPU_CYCLES, 1, 0, -1);
  describe("HW: CPU_CYCLES（exclude_kernel=0）", PERF_TYPE_HARDWARE, PERF_COUNT_HW_CPU_CYCLES, 0, 0,
           -1);
  describe("HW: REF_CPU_CYCLES", PERF_TYPE_HARDWARE, PERF_COUNT_HW_REF_CPU_CYCLES, 1, 0, -1);
  describe("HW: INSTRUCTIONS", PERF_TYPE_HARDWARE, PERF_COUNT_HW_INSTRUCTIONS, 1, 0, -1);

  /* 3. RAW イベント（AMD Zen: PMCx076 = CPU clocks not halted） */
  describe("RAW: 0x76（AMD CPU clocks not halted）", PERF_TYPE_RAW, 0x76, 1, 0, -1);

  printf("\n== 注記: SW が成功し HW が ENOENT なら、syscall と権限は生きていて\n");
  printf("   ハードウェア PMU が公開されていない（仮想化等）ことを示す。\n");
  return 0;
}
