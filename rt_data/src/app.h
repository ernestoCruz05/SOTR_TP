#ifndef APP_H
#define APP_H

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>

#include <stdint.h>

// #define SAMPLING_PERIOD_MS 100
#define RAW_QUEUE_SIZE 16
#define FILTERED_QUEUE_SIZE 32
#define COMMAND_QUEUE_SIZE 8
#define FILTER_WINDOW_MAX 16

#define HIGH_PRIO 1
#define SAMPLING_PRIORITY 2
#define COMMAND_PRIORITY 3
#define EVENT_PRIORITY 3
#define MID_PRIO 4
#define FILTERING_PRIORITY 5
#define TX_PRIORITY 6
#define LOW_PRIO 7

typedef struct {
  uint32_t seq;
  uint32_t t_sample_us;
  int16_t adc_raw;
  uint32_t t_start_cyc;
  uint32_t t_done_cyc;
} raw_sample;

typedef struct {
  uint32_t seq;
  uint32_t t_sample_us;
  int16_t adc_raw;
  int16_t filtered;
  uint32_t raw_q_used;
  uint32_t t_start_cyc;
  uint32_t t_filter_done_cyc;
} filtered_sample;

// timing statistics, in k_cycle_get_32 cycles
enum stat_id {
  STAT_SAMPLE,  // t_finish - t_sample_start (whole sampling job)
  STAT_FILTER,  // t_filter_done - t_filter_start
  STAT_TX,      // t_tx_done - t_tx_start
  STAT_JITTER,  // (t_start,k - t_start,k-1) - (t_release,k - t_release,k-1)
  STAT_RELEASE, // t_sample_start - t_release
  STAT_LATENCY, // t_tx_done - t_sample_start
  STAT_CMD,     // reply start - command line received
  STAT_COUNT
};

struct stat {
  uint32_t n;
  int32_t min;
  int32_t max;
  int64_t sum;
  uint32_t missed;
};

struct stats_snapshot {
  struct stat stat[STAT_COUNT];
  uint32_t skipped;
  uint32_t filter_fill;
  uint32_t raw_q_max;
  uint32_t filt_q_max;
  uint32_t raw_overflows;
  uint32_t filtered_overflows;
};

extern struct k_msgq raw_q;
extern struct k_msgq fil_q;
extern struct k_msgq com_q;
extern atomic_t TRANSMISSION_FLAG;
extern atomic_t LOAD_LEVEL;
extern struct k_mutex comMU;

int sampling_start(void);
int filtering_start(void);
int uart_start(void);
int command_start(void);
int load_start(void);
int read_period_ms(void);
int read_load_level();

uint32_t read_samples_taken(void);
uint32_t read_samples_sent(void);
uint32_t read_overflow_raw(void);
uint32_t read_overflow_filtered(void);

void reset_sampling_stats(void);
void reset_filter_stats(void);
void reset_tx_stats(void);
void set_load_level(long val);
void set_filter_window(long val);
void set_period_ms(long val);
void toggle_transmission(void);
void turn_overflow(void);
void turn_transmission_off(void);
void turn_transmission_on(void);

#define EVT_RAW_OVERFLOW BIT(0)
#define EVT_FILTERED_OVERFLOW BIT(1)
void post_overflow_event(atomic_val_t evt);

void stat_add(enum stat_id id, int32_t cyc, bool missed);
void stat_add_skipped(uint32_t n);
void stat_add_filter_fill(void);
void stat_raw_queue(uint32_t used);
void stat_filt_queue(uint32_t used);
void stats_reset(void);
void stats_get(struct stats_snapshot *out);
void stats_print(const struct stats_snapshot *s);
#endif
