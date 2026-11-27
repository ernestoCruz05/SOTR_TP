#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/sys/util.h>

#include <stdint.h>

#include "app.h"
#include "zephyr/sys/atomic_types.h"

#define SAMPLING_STACK_SIZE 1024

// cenas do samples/drivers/adc/adc_dt/

// verificar se o overlay existe
// honestamente nao imagino que seja preciso mas meh
#if !DT_NODE_EXISTS(DT_PATH(zephyr_user)) ||                                   \
    !DT_NODE_HAS_PROP(DT_PATH(zephyr_user), io_channels)
#error "No suitable devicetree overlay specified"
#endif

#define DT_SPEC_AND_COMMA_FOR_INPUTS(node_id, prop, idx)                       \
  COND_CODE_1(DT_PHA_HAS_CELL_AT_IDX(node_id, prop, idx, input),               \
              (ADC_DT_SPEC_GET_BY_IDX(node_id, idx), ), ())

// ir buscar o adc0 ao overlay
static const struct adc_dt_spec adc_channels[] = {DT_FOREACH_PROP_ELEM(
    DT_PATH(zephyr_user), io_channels, DT_SPEC_AND_COMMA_FOR_INPUTS)};

K_MSGQ_DEFINE(raw_q, sizeof(raw_sample), RAW_QUEUE_SIZE, 4);

static atomic_t raw_overflows = ATOMIC_INIT(0);
static atomic_t samples_taken = ATOMIC_INIT(0);
static atomic_t SAMPLING_PERIOD_MS = ATOMIC_INIT(100);

static void sampling_thread(void *p1, void *p2, void *p3) {
  const struct adc_dt_spec *adc = &adc_channels[0];
  raw_sample sample = {0};
  struct adc_sequence sequence = {
      .buffer = &sample.adc_raw,
      .buffer_size = sizeof(sample.adc_raw),
  };
  (void)adc_sequence_init_dt(adc, &sequence);

  int64_t release_ms = k_uptime_get();
  while (true) {
    const int64_t period_ms = atomic_get(&SAMPLING_PERIOD_MS);
    release_ms += period_ms;
    k_sleep(K_TIMEOUT_ABS_MS(release_ms));

    const int64_t late_ms = k_uptime_get() - release_ms;
    if (late_ms >= period_ms) {
      const int64_t skipped = late_ms / period_ms;
      release_ms += skipped * period_ms;
      sample.seq += (uint32_t)skipped;
    }
    sample.t_sample_us = (uint32_t)k_ticks_to_us_floor64(k_uptime_ticks());
    if (adc_read_dt(adc, &sequence) == 0) {
      if (k_msgq_put(&raw_q, &sample, K_NO_WAIT) != 0) {
        turn_overflow();
        atomic_inc(&raw_overflows);
      }
      atomic_inc(&samples_taken);
    }
    sample.seq++;
  }
}

K_THREAD_DEFINE(sampling_tid, SAMPLING_STACK_SIZE, sampling_thread, NULL, NULL,
                NULL, SAMPLING_PRIORITY, 0, SYS_FOREVER_MS);

uint32_t read_overflow_raw(void) {
  return (uint32_t)atomic_get(&raw_overflows);
}

uint32_t read_samples_taken(void) {
  return (uint32_t)atomic_get(&samples_taken);
}

void reset_sampling_stats(void) {
  atomic_set(&raw_overflows, 0);
  atomic_set(&samples_taken, 0);
}

void set_period_ms(long val) { atomic_set(&SAMPLING_PERIOD_MS, val); }
int read_period_ms(void) { return atomic_get(&SAMPLING_PERIOD_MS); }

int sampling_start(void) {
  const struct adc_dt_spec *adc = &adc_channels[0];
  if (!adc_is_ready_dt(adc)) {
    return -ENODEV;
  }
  const int err = adc_channel_setup_dt(adc);
  if (err < 0) {
    return err;
  }
  k_thread_start(sampling_tid);
  return 0;
}
