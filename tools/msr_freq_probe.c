/* msr PMU による周波数・サイクル計測のプローブ 版5
 * （版4 の検証で負の対照が見つけた F-1・F-2 を修正）
 *   F-1: short_read 注入が read の失敗経路（ENOSPC）を通り、長さ検査を検証できていなかった
 *        → 読取り成功後に長さを短くする注入に変更し、失敗経路は --inject=read_err に分離
 *   F-2: 短い無負荷区間（1.5ms）が「無負荷 200ms」として通っていた
 *        → 達成された区間長を検査し、目標の 95%% 未満なら区間を捨てる
 *
 * 以下は版4 の説明:
 * （PMU_MSVC_REVIEW §8.4 の残件 C に対応。§7 の V2-1〜V2-3 対応は版3 から継承）。
 *
 * 版4 での追加:
 *   - work_sleep() の nanosleep の戻り値を検査し、中断されたら残り時間を眠り直す。
 *     それでも所定の長さに満たなければ【失敗】として扱う（短い睡眠を無負荷区間にしない）。
 *   - TASK_CLOCK も区間の Δenabled / Δrunning を検査し、参考値の計数可否を表示する。
 *   - msr PMU の type を /sys から読む（8 を決め打ちにしない）。環境照合を記録する。
 *   - [3]×[2] の意味づけを【前提つきの参考値】として表示する
 *     （MPERF と TSC の基準関係はこの仮想化環境で未確認）。
 *   - 異常系の注入（--inject=...）で、検査そのものの負の対照を回せるようにした。
 *
 * 実行には CAP_PERFMON が要る（実行ファイルは実 Linux fs に置くこと）。
 * 終了コード: 0=すべて成功 / 2=計測や操作の失敗 / 3=尺度検査の不合格
 */
#define _GNU_SOURCE
#include <errno.h>
#include <linux/perf_event.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

/* ---- 異常系の注入（検査そのものの負の対照） -------------------------------- */
enum inject_kind {
  INJECT_NONE = 0,
  INJECT_SHORT_READ, /* read の【長さ検査】を発火させる（読取り成功後に長さを短くする） */
  INJECT_READ_ERR,   /* read 自体の失敗経路を発火させる（小さすぎるバッファ → ENOSPC） */
  INJECT_NR,         /* nr 不一致を発火させる */
  INJECT_RUNNING0,   /* 区間 Δrunning=0 を発火させる */
  INJECT_CLOCK,      /* clock_gettime 失敗を発火させる */
  INJECT_SLEEP,      /* 睡眠の中断（短い区間）を発火させる */
  INJECT_TCRUN0      /* task_clock の区間 Δrunning=0 を発火させる */
};
static enum inject_kind g_inject = INJECT_NONE;
static int g_fail = 0;

#define ERRLOG(...)                               \
  do {                                            \
    fprintf(stderr, "PROBE ERROR: " __VA_ARGS__); \
    fprintf(stderr, "\n");                        \
    printf("PROBE ERROR: " __VA_ARGS__);          \
    printf("\n");                                 \
  } while (0)

static int probe_clock_gettime(struct timespec *ts) {
  if (g_inject == INJECT_CLOCK) {
    errno = EINVAL;
    return -1;
  }
  return clock_gettime(CLOCK_MONOTONIC, ts);
}

static int perf_open(struct perf_event_attr *a, pid_t pid, int cpu, int group_fd) {
  return (int)syscall(__NR_perf_event_open, a, pid, cpu, group_fd, 0);
}

struct group_read {
  uint64_t nr;
  uint64_t time_enabled;
  uint64_t time_running;
  uint64_t values[3]; /* tsc, aperf, mperf */
};

static int read_group_checked(int fd, struct group_read *gr, const char *where) {
  memset(gr, 0, sizeof *gr);
  size_t want = sizeof *gr;
  /* perf の fd は小さすぎるバッファだと「短い読取り」ではなく ENOSPC で失敗する。
     そのため read の失敗経路と長さ検査は別々に注入する（F-1）。 */
  if (g_inject == INJECT_READ_ERR) want = sizeof(uint64_t) * 2;
  ssize_t n = read(fd, gr, want);
  if (n < 0) {
    ERRLOG("%s: msr read: %s", where, strerror(errno));
    return -1;
  }
  if (g_inject == INJECT_SHORT_READ && n >= 8) n -= 8; /* 長さ検査を発火させる */
  if ((size_t)n != sizeof *gr) {
    ERRLOG("%s: msr read の長さが %zd（期待 %zu）", where, n, sizeof *gr);
    return -1;
  }
  if (g_inject == INJECT_NR) gr->nr = 99;
  if (gr->nr != 3) {
    ERRLOG("%s: msr グループの件数が %llu（期待 3）", where, (unsigned long long)gr->nr);
    return -1;
  }
  return 0;
}

/* task_clock も同じ様式で読み、値 / enabled / running を返す */
static int read_task_clock_checked(int fd, uint64_t v[3], const char *where) {
  memset(v, 0, sizeof(uint64_t) * 3);
  ssize_t n = read(fd, v, sizeof(uint64_t) * 3);
  if (n < 0) {
    ERRLOG("%s: task_clock read: %s", where, strerror(errno));
    return -1;
  }
  if ((size_t)n != sizeof(uint64_t) * 3) {
    ERRLOG("%s: task_clock read の長さが %zd（期待 %zu）", where, n, sizeof(uint64_t) * 3);
    return -1;
  }
  return 0;
}

/* msr PMU の type を /sys から読む（8 を決め打ちにしない。§8.4） */
static int read_msr_pmu_type(unsigned *type_out) {
  FILE *f = fopen("/sys/bus/event_source/devices/msr/type", "r");
  if (!f) return -1;
  unsigned t = 0;
  int ok = (fscanf(f, "%u", &t) == 1);
  fclose(f);
  if (!ok) return -1;
  *type_out = t;
  return 0;
}

static int open_msr_group(unsigned msr_type, int cpu, int fds[3]) {
  static const uint64_t cfg[3] = {0x00, 0x01, 0x02}; /* tsc, aperf, mperf */
  for (int i = 0; i < 3; ++i) fds[i] = -1;
  for (int i = 0; i < 3; ++i) {
    struct perf_event_attr a;
    memset(&a, 0, sizeof a);
    a.type = msr_type;
    a.size = sizeof a;
    a.config = cfg[i];
    a.disabled = (i == 0) ? 1 : 0;
    /* msr PMU は exclude 系を受け付けない（EINVAL になる） */
    a.read_format =
        PERF_FORMAT_GROUP | PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING;
    errno = 0;
    fds[i] = perf_open(&a, -1, cpu, (i == 0) ? -1 : fds[0]);
    if (fds[i] < 0) {
      ERRLOG("msr event %d (type=%u config=0x%llx): errno=%d (%s)", i, msr_type,
             (unsigned long long)cfg[i], errno, strerror(errno));
      for (int j = 0; j < i; ++j) close(fds[j]);
      return -1;
    }
  }
  return 0;
}

static int open_task_clock(void) {
  struct perf_event_attr a;
  memset(&a, 0, sizeof a);
  a.type = PERF_TYPE_SOFTWARE;
  a.size = sizeof a;
  a.config = PERF_COUNT_SW_TASK_CLOCK;
  a.disabled = 1;
  a.exclude_kernel = 1;
  a.exclude_hv = 1;
  a.read_format = PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING;
  errno = 0;
  return perf_open(&a, 0, -1, -1);
}

/* ---- 作業関数 ---------------------------------------------------------------
 * 定数は volatile から毎反復読む。代数的簡約と閉形式化を防ぐ（版2 で実際に起きた）。
 * 作業関数は失敗を返せる（§8.4: 睡眠の中断を無負荷区間として通さない）。 */
static volatile uint64_t v_a = 6364136223846793005ULL;
static volatile uint64_t v_b = 1442695040888963407ULL;
static volatile uint64_t g_sink = 0;

struct work_arg {
  int stages;
  uint64_t iters;
  int broken; /* 1 なら段数を無視して常に 1 段（尺度検査の負の対照） */
};

static int work_chain(void *argp) {
  const struct work_arg *w = (const struct work_arg *)argp;
  const int stages = w->broken ? 1 : w->stages;
  uint64_t x = 1;
  for (uint64_t i = 0; i < w->iters; ++i) {
    if (stages >= 1) x = x * v_a + v_b;
    if (stages >= 2) x = x * v_a + v_b;
    if (stages >= 3) x = x * v_a + v_b;
  }
  g_sink = x;
  return 0;
}

/* 所定の長さだけ眠る。中断されたら残りを眠り直す。
 * 達成できなければ失敗を返す（短い睡眠を「無負荷 200ms」と呼ばない）。 */
#define IDLE_TARGET_NS 200000000L /* 無負荷区間の目標長 */
#define IDLE_MIN_RATIO 0.95        /* これを下回る区間は「無負荷 200ms」と呼ばない */

static int work_sleep(void *argp) {
  (void)argp;
  const long target_ns = IDLE_TARGET_NS;
  struct timespec req = {0, target_ns}, rem;
  int guard = 0;
  if (g_inject == INJECT_SLEEP) req.tv_nsec = 1L * 1000L * 1000L; /* わざと短くする */
  for (;;) {
    if (nanosleep(&req, &rem) == 0) break;
    if (errno != EINTR) {
      ERRLOG("無負荷: nanosleep: %s", strerror(errno));
      return -1;
    }
    if (++guard > 100) {
      ERRLOG("無負荷: nanosleep の中断が続き、所定の長さを確保できない");
      return -1;
    }
    req = rem; /* 残り時間を眠り直す */
  }
  return 0;
}

/* ---- 共通の計測（区間の差分で判定する） ------------------------------------ */
struct region {
  uint64_t d_tsc, d_aperf, d_mperf;
  uint64_t d_enabled, d_running;
  uint64_t task_ns, d_tc_enabled, d_tc_running;
  double wall_ns;
};

static int measure_region(int msr_fds[3], int tc_fd, int (*work)(void *), void *arg,
                          const char *where, struct region *out) {
  struct group_read g0, g1;
  uint64_t t0v[3], t1v[3];
  struct timespec w0, w1;

  if (ioctl(msr_fds[0], PERF_EVENT_IOC_ENABLE, PERF_IOC_FLAG_GROUP) != 0) {
    ERRLOG("%s: msr ENABLE: %s", where, strerror(errno));
    return -1;
  }
  if (ioctl(tc_fd, PERF_EVENT_IOC_ENABLE, 0) != 0) {
    ERRLOG("%s: task_clock ENABLE: %s", where, strerror(errno));
    return -1;
  }
  if (read_group_checked(msr_fds[0], &g0, where) != 0) return -1;
  if (read_task_clock_checked(tc_fd, t0v, where) != 0) return -1;
  if (probe_clock_gettime(&w0) != 0) {
    ERRLOG("%s: clock_gettime(開始): %s", where, strerror(errno));
    return -1;
  }

  if (work(arg) != 0) {
    ERRLOG("%s: 作業関数が失敗した（この区間の測定値は使わない）", where);
    return -1;
  }

  if (probe_clock_gettime(&w1) != 0) {
    ERRLOG("%s: clock_gettime(終了): %s", where, strerror(errno));
    return -1;
  }
  if (read_group_checked(msr_fds[0], &g1, where) != 0) return -1;
  if (read_task_clock_checked(tc_fd, t1v, where) != 0) return -1;
  if (ioctl(msr_fds[0], PERF_EVENT_IOC_DISABLE, PERF_IOC_FLAG_GROUP) != 0) {
    ERRLOG("%s: msr DISABLE: %s", where, strerror(errno));
    return -1;
  }
  if (ioctl(tc_fd, PERF_EVENT_IOC_DISABLE, 0) != 0) {
    ERRLOG("%s: task_clock DISABLE: %s", where, strerror(errno));
    return -1;
  }

  out->d_tsc = g1.values[0] - g0.values[0];
  out->d_aperf = g1.values[1] - g0.values[1];
  out->d_mperf = g1.values[2] - g0.values[2];
  out->d_enabled = g1.time_enabled - g0.time_enabled;
  out->d_running = g1.time_running - g0.time_running;
  out->task_ns = t1v[0] - t0v[0];
  out->d_tc_enabled = t1v[1] - t0v[1];
  out->d_tc_running = t1v[2] - t0v[2];
  out->wall_ns = (double)(w1.tv_sec - w0.tv_sec) * 1e9 + (double)(w1.tv_nsec - w0.tv_nsec);

  if (g_inject == INJECT_RUNNING0) out->d_running = 0;
  if (g_inject == INJECT_TCRUN0) out->d_tc_running = 0;

  /* すべての区間に同じ検査を適用する（区間の差分で判定） */
  if (out->d_running == 0) {
    ERRLOG("%s: msr 区間の Δrunning が 0（この区間でカウンターが動いていない）", where);
    return -1;
  }
  if (out->d_enabled != out->d_running) {
    ERRLOG("%s: msr 区間が多重化された（Δenabled=%llu Δrunning=%llu）", where,
           (unsigned long long)out->d_enabled, (unsigned long long)out->d_running);
    return -1;
  }
  if (out->d_tsc == 0) {
    ERRLOG("%s: 区間の tsc 差分が 0", where);
    return -1;
  }
  /* task_clock も区間の稼働を検査する（§8.4。参考値でも計数可否を確かめる） */
  if (out->d_tc_running == 0) {
    ERRLOG("%s: task_clock 区間の Δrunning が 0（参考値を計数できていない）", where);
    return -1;
  }
  if (out->d_tc_enabled != out->d_tc_running) {
    ERRLOG("%s: task_clock 区間が多重化された（Δenabled=%llu Δrunning=%llu）", where,
           (unsigned long long)out->d_tc_enabled, (unsigned long long)out->d_tc_running);
    return -1;
  }
  return 0;
}

static void usage(const char *argv0) {
  printf("使い方: %s [cpu] [反復数] [--selftest-fail] [--inject=<kind>]\n", argv0);
  printf("  --inject=short_read|read_err|nr|running0|clock|sleep|tc_running0\n");
  printf("      検査そのものの負の対照。いずれも終了コード 2 になるのが期待値。\n");
}

int main(int argc, char **argv) {
  int cpu = 0, selftest_fail = 0, pos = 0;
  uint64_t iters = 300000000ULL;
  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "--selftest-fail") == 0) {
      selftest_fail = 1;
    } else if (strncmp(argv[i], "--inject=", 9) == 0) {
      const char *k = argv[i] + 9;
      if (strcmp(k, "short_read") == 0) g_inject = INJECT_SHORT_READ;
      else if (strcmp(k, "read_err") == 0) g_inject = INJECT_READ_ERR;
      else if (strcmp(k, "nr") == 0) g_inject = INJECT_NR;
      else if (strcmp(k, "running0") == 0) g_inject = INJECT_RUNNING0;
      else if (strcmp(k, "clock") == 0) g_inject = INJECT_CLOCK;
      else if (strcmp(k, "sleep") == 0) g_inject = INJECT_SLEEP;
      else if (strcmp(k, "tc_running0") == 0) g_inject = INJECT_TCRUN0;
      else { usage(argv[0]); return 2; }
    } else if (strcmp(argv[i], "--help") == 0) {
      usage(argv[0]);
      return 0;
    } else if (pos == 0) {
      cpu = atoi(argv[i]);
      pos = 1;
    } else if (pos == 1) {
      iters = strtoull(argv[i], NULL, 10);
      pos = 2;
    }
  }

  printf("== msr 周波数プローブ 版4  cpu=%d 反復=%llu%s%s\n", cpu, (unsigned long long)iters,
         selftest_fail ? "  [負の対照: 尺度検査をわざと壊す]" : "",
         g_inject != INJECT_NONE ? "  [負の対照: 異常系を注入]" : "");
  {
    time_t t = time(NULL);
    struct tm tmv;
    char buf[64];
    gmtime_r(&t, &tmv);
    strftime(buf, sizeof buf, "%Y-%m-%dT%H:%M:%SZ", &tmv);
    printf("   日時(UTC): %s\n", buf);
  }

  /* 環境照合: msr PMU の type を /sys から読む */
  unsigned msr_type = 0;
  if (read_msr_pmu_type(&msr_type) != 0) {
    ERRLOG("/sys/bus/event_source/devices/msr/type を読めない（msr PMU が無い可能性）");
    return 2;
  }
  printf("   msr PMU の type = %u（/sys から取得。決め打ちしない）\n", msr_type);

  cpu_set_t set, check;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  if (sched_setaffinity(0, sizeof set, &set) != 0) {
    ERRLOG("sched_setaffinity(cpu=%d): %s", cpu, strerror(errno));
    return 2;
  }
  CPU_ZERO(&check);
  if (sched_getaffinity(0, sizeof check, &check) != 0) {
    ERRLOG("sched_getaffinity: %s", strerror(errno));
    return 2;
  }
  if (!CPU_ISSET(cpu, &check) || CPU_COUNT(&check) != 1) {
    ERRLOG("CPU 固定が反映されていない（CPU_COUNT=%d）", CPU_COUNT(&check));
    return 2;
  }
  printf("   CPU 固定: OK（現在の CPU=%d）\n", sched_getcpu());

  int msr_fds[3], tc_fd;
  if (open_msr_group(msr_type, cpu, msr_fds) != 0) {
    ERRLOG("msr グループを開けない（CAP_PERFMON と実 Linux fs 配置を確認）");
    return 2;
  }
  if ((tc_fd = open_task_clock()) < 0) {
    ERRLOG("task_clock を開けない: errno=%d (%s)", errno, strerror(errno));
    return 2;
  }
  printf("   msr グループ（tsc/aperf/mperf）と task_clock: 開けた\n\n");

  /* (1) 負の対照: 無負荷 */
  struct region idle;
  if (measure_region(msr_fds, tc_fd, work_sleep, NULL, "無負荷", &idle) != 0) return 2;
  /* F-2: 達成された区間長を検査する。短い区間を「無負荷 200ms」として通さない。
     （EINTR の再開だけでは、区間が目標に達したことを保証できない） */
  if (idle.wall_ns < (double)IDLE_TARGET_NS * IDLE_MIN_RATIO) {
    ERRLOG("無負荷: 区間が所定の長さに達していない（壁時計=%.3f ms、目標 %.0f ms の %.0f%% 未満）",
           idle.wall_ns / 1e6, (double)IDLE_TARGET_NS / 1e6, IDLE_MIN_RATIO * 100.0);
    return 2;
  }
  printf("--- 負の対照: 無負荷 200ms（このコアの他の活動 = ノイズ床）\n");
  printf("    壁時計=%.1f ms  Δtsc=%llu Δaperf=%llu Δmperf=%llu\n", idle.wall_ns / 1e6,
         (unsigned long long)idle.d_tsc, (unsigned long long)idle.d_aperf,
         (unsigned long long)idle.d_mperf);
  printf("    自スレッド CPU 時間=%.3f ms（task_clock Δrunning=%llu。計数できている）\n",
         (double)idle.task_ns / 1e6, (unsigned long long)idle.d_tc_running);
  printf("    Δmperf/Δtsc = %.4f （比。意味づけは未確定）\n",
         (double)idle.d_mperf / (double)idle.d_tsc);
  printf("    ★ この Δaperf が、負荷時の計数に混ざるノイズの目安\n\n");

  /* (2) 本計測 */
  struct work_arg wa = {1, iters, 0};
  struct region s;
  if (measure_region(msr_fds, tc_fd, work_chain, &wa, "本計測", &s) != 0) return 2;

  const double mperf_over_tsc = (double)s.d_mperf / (double)s.d_tsc;
  const double tsc_hz = (double)s.d_tsc / (s.wall_ns * 1e-9);
  const double ratio = (double)s.d_aperf / (double)s.d_mperf;
  const double derived_hz = tsc_hz * ratio;
  const double avg_hz = (double)s.d_aperf / (s.wall_ns * 1e-9);

  printf("--- 本計測（依存チェーン 1 段 × %llu 反復）\n", (unsigned long long)iters);
  printf("    壁時計 = %.3f ms   自スレッド CPU 時間 = %.3f ms（%.2f%%）\n", s.wall_ns / 1e6,
         (double)s.task_ns / 1e6, (double)s.task_ns / s.wall_ns * 100.0);
  printf("    Δtsc=%llu Δaperf=%llu Δmperf=%llu（同一グループの差分）\n",
         (unsigned long long)s.d_tsc, (unsigned long long)s.d_aperf,
         (unsigned long long)s.d_mperf);
  printf("    msr Δenabled=%llu Δrunning=%llu ／ task_clock Δenabled=%llu Δrunning=%llu"
         "（いずれも一致を検査済み）\n",
         (unsigned long long)s.d_enabled, (unsigned long long)s.d_running,
         (unsigned long long)s.d_tc_enabled, (unsigned long long)s.d_tc_running);
  printf("\n");
  printf("  【実測の比】\n");
  printf("    [1] Δmperf/Δtsc    = %.4f\n", mperf_over_tsc);
  printf("    [2] Δaperf/Δmperf  = %.4f\n", ratio);
  printf("    [3] Δtsc ÷ 壁時計   = %.4f GHz\n", tsc_hz / 1e9);
  printf("    APERF/反復 = %.4f      壁時計/反復 = %.4f ns\n", (double)s.d_aperf / (double)iters,
         s.wall_ns / (double)iters);
  printf("\n");
  printf("  【前提つきの参考値】※ 下の前提が未確認のため、実測値として扱わない\n");
  printf("    [4] [3]×[2] = %.4f GHz\n", derived_hz / 1e9);
  printf("        前提: MPERF が TSC と同じ基準速度で進むこと。この仮想化環境では【未確認】。\n");
  printf("    [5] Δaperf ÷ 壁時計 = %.4f GHz（区間全体で均した値。[4] とは別の量）\n",
         avg_hz / 1e9);
  printf("\n");
  printf("    ※ Δmperf/Δtsc を「CPU が停止していなかった割合」と断定しない。\n");
  printf("       task_clock が壁時計の %.2f%% を示す一方で本比が %.4f であることの説明は\n",
         (double)s.task_ns / s.wall_ns * 100.0, mperf_over_tsc);
  printf("       候補（ハイパーバイザーによる横取り等）に留め、実測値としては扱わない。\n");
  printf("    ※ 壁時計由来の換算値と APERF/反復 の食い違いを「どちらかが正解」として\n");
  printf("       一致させることを測定目標にしない（未確認の前提を挟む別の量である）。\n");

  /* (3) 尺度の検査（線形性。絶対較正ではない） */
  printf("\n--- 尺度の検査: 鎖の段数 N と APERF/反復\n");
  double cyc[4] = {0, 0, 0, 0};
  const uint64_t li = 100000000ULL;
  for (int stages = 1; stages <= 3; ++stages) {
    struct work_arg w = {stages, li, selftest_fail};
    struct region r;
    char where[32];
    snprintf(where, sizeof where, "尺度N=%d", stages);
    if (measure_region(msr_fds, tc_fd, work_chain, &w, where, &r) != 0) return 2;
    cyc[stages] = (double)r.d_aperf / (double)li;
    printf("    N=%d: APERF/反復 = %.4f\n", stages, cyc[stages]);
  }
  {
    const double d21 = cyc[2] - cyc[1], d32 = cyc[3] - cyc[2];
    printf("    増分 N2-N1 = %.4f   N3-N2 = %.4f\n", d21, d32);
    if (d21 <= 0 || d32 <= 0) {
      printf("    ★ 不合格: 増分が非正。段が消えている（最適化で簡約された可能性）\n");
      g_fail = 1;
    } else {
      const double rel = (d32 - d21) / d21;
      printf("    増分の相対差 = %+.2f%%\n", rel * 100.0);
      if (rel > 0.05 || rel < -0.05) {
        printf("    ★ 不合格: 増分が一致しない（5%%超）。尺度の線形性を確認できない\n");
        g_fail = 1;
      } else {
        printf("    合格: 増分が一致（5%%以内）。尺度が【線形】であることの実測的な根拠\n");
      }
    }
    printf("    ※ これは線形性の検査であって【絶対較正ではない】。\n");
    printf("       一定倍率の誤計数は、この検査では検出できない。\n");
  }

  for (int i = 0; i < 3; ++i) close(msr_fds[i]);
  close(tc_fd);
  if (g_fail) {
    printf("\n== 検証不合格（終了コード 3）\n");
    return 3;
  }
  printf("\n== すべての検査に合格（終了コード 0）\n");
  return 0;
}
