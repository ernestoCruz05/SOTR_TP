#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include <inttypes.h>

#include "app.h"

#define EVENT_STACK_SIZE 1024
#define EVENT_MIN_GAP_MS 500

// binary: repeated gives merge
K_SEM_DEFINE(evt_sem, 0, 1);

static atomic_t pending = ATOMIC_INIT(0);

void post_overflow_event(atomic_val_t evt) {
  atomic_or(&pending, evt);
  k_sem_give(&evt_sem);
}

static void print_event(const char *name, uint32_t total) {
  // 0: RESET_STATS cleared the counter after the overflow was posted
  if (total == 0) {
    return;
  }
  k_mutex_lock(&comMU, K_FOREVER);
  printk("E,%s,%" PRIu32 "\n", name, total);
  k_mutex_unlock(&comMU);
}

static void event_thread(void *p1, void *p2, void *p3) {
  while (true) {
    k_sem_take(&evt_sem, K_FOREVER);
    // clear first: an overflow in between is printed twice, never lost
    const atomic_val_t evt = atomic_clear(&pending);
    if (evt & EVT_RAW_OVERFLOW) {
      print_event("RAW_OVERFLOW", read_overflow_raw());
    }
    if (evt & EVT_FILTERED_OVERFLOW) {
      print_event("FILTERED_OVERFLOW", read_overflow_filtered());
    }
    k_msleep(EVENT_MIN_GAP_MS);
  }
}

K_THREAD_DEFINE(event_tid, EVENT_STACK_SIZE, event_thread, NULL, NULL, NULL,
                EVENT_PRIORITY, 0, 0);
