#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include <inttypes.h>

#include "app.h"

#define TX_STACK_SIZE 1024

static atomic_t samples_sent = ATOMIC_INIT(0);

static void tx_thread(void *p1, void *p2, void *p3) {
  filtered_sample filtered_sample = {0};
  uint32_t filt_q_used = 0;
  while (true) {
    (void)k_msgq_get(&fil_q, &filtered_sample, K_FOREVER);
    filt_q_used = k_msgq_num_used_get(&fil_q);
    if (atomic_get(&TRANSMISSION_FLAG) == 1) {
      toggle_transmission();
      k_mutex_lock(&comMU, K_FOREVER);
      const uint32_t t_tx_start = k_cycle_get_32();
      printk("D,%" PRIu32 ",%" PRIu32 ",%d,%d,%" PRIu32 ",%" PRIu32 "\n",
             filtered_sample.seq, filtered_sample.t_sample_us,
             filtered_sample.adc_raw, filtered_sample.filtered,
             filtered_sample.raw_q_used, filt_q_used);
      const uint32_t t_tx_done = k_cycle_get_32();
      k_mutex_unlock(&comMU);
      atomic_inc(&samples_sent);
      // deadline: Ts after the sample was filtered
      const uint32_t ts_cyc = k_ms_to_cyc_ceil32(read_period_ms());
      stat_add(STAT_TX, (int32_t)(t_tx_done - t_tx_start),
               t_tx_done - filtered_sample.t_filter_done_cyc > ts_cyc);
      stat_add(STAT_LATENCY, (int32_t)(t_tx_done - filtered_sample.t_start_cyc),
               false);
    }
  }
}

uint32_t read_samples_sent(void) { return (uint32_t)atomic_get(&samples_sent); }

void reset_tx_stats(void) { atomic_set(&samples_sent, 0); }

K_THREAD_DEFINE(tx_tid, TX_STACK_SIZE, tx_thread, NULL, NULL, NULL, TX_PRIORITY,
                0, 0);
