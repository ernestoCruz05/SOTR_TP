#include "app.h"
#include "zephyr/kernel.h"
#include "zephyr/sys/atomic.h"
#include <stdint.h>
#include <string.h>

#define FILTER_WINDOW 8
#define FILTER_STACK_SIZE 1024

K_MSGQ_DEFINE(fil_q, sizeof(filtered_sample), FILTERED_QUEUE_SIZE, 4);

static atomic_t filtered_overflow_count = ATOMIC_INIT(0);
static atomic_t filter_window = ATOMIC_INIT(FILTER_WINDOW);

static void filtering_thread(void *p1, void *p2, void *p3) {
  int16_t hist[FILTER_WINDOW_MAX] = {0};
  unsigned idx = 0, count = 0, window = FILTER_WINDOW;
  int32_t sum = 0;
  raw_sample raw = {0};
  while (true) {
    // dont think i should need to peek first right?
    k_msgq_get(&raw_q, &raw, K_FOREVER);
    const unsigned new = atomic_get(&filter_window);
    if (new != window) {
      memset(hist, 0, sizeof(hist));
      idx = 0;
      count = 0;
      sum = 0;
      window = new;
    }
    filtered_sample sample = {.seq = raw.seq,
                              .t_sample_us = raw.t_sample_us,
                              .adc_raw = raw.adc_raw,
                              .filtered = 0,
                              .raw_q_used = k_msgq_num_used_get(&raw_q)};
    int16_t x = raw.adc_raw;
    sum -= hist[idx];
    hist[idx] = x;
    sum += x;
    idx = (idx + 1) % window;
    if (count < window)
      count++;
    if (count == window) {
      int16_t avg = sum / (int32_t)window;
      sample.filtered = avg;
      if (k_msgq_put(&fil_q, &sample, K_NO_WAIT) != 0) {
        turn_overflow();
        atomic_inc(&filtered_overflow_count);
      }
    }
  }
}

K_THREAD_DEFINE(filtering_tid, FILTER_STACK_SIZE, filtering_thread, NULL, NULL,
                NULL, FILTERING_PRIORITY, 0, 0);

uint32_t read_overflow_filtered(void) {
  return (uint32_t)atomic_get(&filtered_overflow_count);
}

void reset_filter_stats(void) { atomic_set(&filtered_overflow_count, 0); }

void set_filter_window(long val) { atomic_set(&filter_window, val); }

int filtering_start(void) {
  k_thread_start(filtering_tid);
  return 0;
}