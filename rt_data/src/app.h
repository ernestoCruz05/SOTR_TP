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
#define MID_PRIO 4
#define FILTERING_PRIORITY 5
#define TX_PRIORITY 6
#define LOW_PRIO 7

typedef struct {
  uint32_t seq;
  uint32_t t_sample_us;
  int16_t adc_raw;
} raw_sample;

typedef struct {
  uint32_t seq;
  uint32_t t_sample_us;
  int16_t adc_raw;
  int16_t filtered;
  uint32_t raw_q_used;
} filtered_sample;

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
#endif
