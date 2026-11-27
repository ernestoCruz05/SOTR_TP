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

static void load_thread(void *p1, void *p2, void *p3) {
  while (true) {
    switch (read_load_level()) {
    case 0:
      k_msleep(100);
      break;
    case 1:
      k_thread_priority_set(load_tid, LOW_PRIO);
      k_busy_wait(2 * 1000);
      k_msleep(100);
      break;
    case 2:
      k_thread_priority_set(load_tid, MID_PRIO);
      k_busy_wait(2 * 1000);
      k_msleep(50);
      break;
    case 3:
      k_thread_priority_set(load_tid, MID_PRIO);
      k_busy_wait(20 * 1000);
      k_msleep(5);
      break;
    case 4:
      k_thread_priority_set(load_tid, HIGH_PRIO);
      k_busy_wait(20 * 1000);
      k_msleep(5);
      break;
    default:
      return;
    }
  }
}

int load_start() {
  k_thread_start(load_tid);
  return 0;
}