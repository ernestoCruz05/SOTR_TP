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
      printk("D,%" PRIu32 ",%" PRIu32 ",%d,%d,%" PRIu32 ",%" PRIu32 "\n",
             filtered_sample.seq, filtered_sample.t_sample_us,
             filtered_sample.adc_raw, filtered_sample.filtered,
             filtered_sample.raw_q_used, filt_q_used);
      k_mutex_unlock(&comMU);
      atomic_inc(&samples_sent);
    }
  }
}

uint32_t read_samples_sent(void) { return (uint32_t)atomic_get(&samples_sent); }

void reset_tx_stats(void) { atomic_set(&samples_sent, 0); }

K_THREAD_DEFINE(tx_tid, TX_STACK_SIZE, tx_thread, NULL, NULL, NULL, TX_PRIORITY,
                0, 0);
