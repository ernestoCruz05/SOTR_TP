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
  int64_t prev_period_ms = 0;
  bool have_prev = false;
  uint32_t prev_start_cyc = 0, prev_release_cyc = 0;
  while (true) {
    const int64_t period_ms = atomic_get(&SAMPLING_PERIOD_MS);
    if (period_ms != prev_period_ms) {
      have_prev = false;
      prev_period_ms = period_ms;
    }
    release_ms += period_ms;
    // ticks and k_cycle_get_32 are one counter: t_release = wake-up tick
    int64_t release_ticks = k_ms_to_ticks_ceil64(release_ms);
    k_sleep(K_TIMEOUT_ABS_TICKS(release_ticks));

    const int64_t late_ms = k_uptime_get() - release_ms;
    uint32_t skipped = 0;
    if (late_ms >= period_ms) {
      skipped = (uint32_t)(late_ms / period_ms);
      release_ms += (int64_t)skipped * period_ms;
      sample.seq += skipped;
      release_ticks = k_ms_to_ticks_ceil64(release_ms);
    }
    const uint32_t t_release_cyc = k_ticks_to_cyc_floor32(release_ticks);
    // deadline: the next release
    const uint32_t t_deadline_cyc =
        k_ticks_to_cyc_floor32(k_ms_to_ticks_ceil64(release_ms + period_ms));

    sample.t_sample_us = (uint32_t)k_ticks_to_us_floor64(k_uptime_ticks());
    sample.t_start_cyc = k_cycle_get_32(); // t_sample_start
    const bool read_ok = adc_read_dt(adc, &sequence) == 0;
    uint32_t raw_used = 0;
    if (read_ok) {
      sample.t_done_cyc = k_cycle_get_32(); // t_sample_done
      if (k_msgq_put(&raw_q, &sample, K_NO_WAIT) != 0) {
        turn_overflow();
        atomic_inc(&raw_overflows);
        post_overflow_event(EVT_RAW_OVERFLOW);
      }
      raw_used = k_msgq_num_used_get(&raw_q);
      atomic_inc(&samples_taken);
    }

    // stats before t_finish, so C includes them
    if (skipped > 0) {
      stat_add_skipped(skipped);
    }
    stat_add(STAT_RELEASE, (int32_t)(sample.t_start_cyc - t_release_cyc),
             false);
    if (have_prev) {
      stat_add(STAT_JITTER,
               (int32_t)(sample.t_start_cyc - prev_start_cyc) -
                   (int32_t)(t_release_cyc - prev_release_cyc),
               false);
    }
    prev_start_cyc = sample.t_start_cyc;
    prev_release_cyc = t_release_cyc;
    have_prev = true;
    if (read_ok) {
      stat_raw_queue(raw_used);
      const uint32_t t_finish_cyc = k_cycle_get_32();
      stat_add(STAT_SAMPLE, (int32_t)(t_finish_cyc - sample.t_start_cyc),
               (int32_t)(t_finish_cyc - t_deadline_cyc) > 0);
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
