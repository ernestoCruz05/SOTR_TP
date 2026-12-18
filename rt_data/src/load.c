#include "app.h"
#include "zephyr/kernel.h"
#include "zephyr/sys/atomic.h"
#include <stdatomic.h>

#define LOAD_STACK_SIZE 1024

atomic_t LOAD_LEVEL = ATOMIC_INIT(0);

int read_load_level(void) { return atomic_get(&LOAD_LEVEL); }
void set_load_level(long val) { atomic_set(&LOAD_LEVEL, val); }

static void load_thread(void *p1, void *p2, void *p3);

K_THREAD_DEFINE(load_tid, LOAD_STACK_SIZE, load_thread, NULL, NULL, NULL, 14, 0,
                SYS_FOREVER_MS);

// busy for c_us every t_us at prio. T is slightly off 100/50/25 ms so the
// load does not always hit samples at the same point
static const struct {
  int prio;
  uint32_t c_us;
  uint32_t t_us;
} levels[] = {
    [1] = {LOW_PRIO, 2000, 100100},
    [2] = {MID_PRIO, 2000, 50100},
    [3] = {MID_PRIO, 20000, 25050},
    [4] = {HIGH_PRIO, 20000, 25050},
};

static void load_thread(void *p1, void *p2, void *p3) {
  int level = 0;
  uint64_t release_us = 0;
  while (true) {
    const int new_level = read_load_level();
    if (new_level < 1 || new_level >= (int)ARRAY_SIZE(levels)) {
      level = 0;
      k_msleep(100);
      continue;
    }
    const uint64_t now_us = k_ticks_to_us_floor64(k_uptime_ticks());
    if (new_level != level || now_us >= release_us + levels[new_level].t_us) {
      // new level or a whole period late: restart releases from now
      level = new_level;
      release_us = now_us;
      k_thread_priority_set(load_tid, levels[level].prio);
    }
    k_busy_wait(levels[level].c_us);
    release_us += levels[level].t_us;
    k_sleep(K_TIMEOUT_ABS_US(release_us));
  }
}

int load_start() {
  k_thread_start(load_tid);
  return 0;
}