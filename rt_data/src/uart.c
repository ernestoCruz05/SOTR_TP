#include "zephyr/drivers/uart.h"
#include "app.h"
#include "syscalls/device.h"
#include "zephyr/kernel.h"
#include <stdlib.h>
#include <string.h>

#define COMMAND_STACK_SIZE 1024
#define N 32

struct command {
  char line[N];
  uint32_t t_rx_cyc;
};

K_MSGQ_DEFINE(com_q, sizeof(struct command), COMMAND_QUEUE_SIZE, 4);
K_MUTEX_DEFINE(comMU);

static const struct device *const uart =
    DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

static struct command rx;
static unsigned idx = 0;

static void on_uart(const struct device *dev, void *user_data) {
  uint8_t c;
  if (!uart_irq_update(dev) || !uart_irq_rx_ready(dev)) {
    return;
  }
  while (uart_fifo_read(dev, &c, 1) == 1) {
    if (c == '\n') {
      rx.line[idx] = '\0';
      rx.t_rx_cyc = k_cycle_get_32();
      if (k_msgq_put(&com_q, &rx, K_NO_WAIT) != 0) {
        // some error ig?
      }
      idx = 0;
    } else if (c == '\r') {
      // just skip ig?
    } else {
      if (idx < N - 1) {
        rx.line[idx] = c;
        idx++;
      } else {
        // panic
      }
    }
  }
}

static bool parse_arg(const char *s, long min, long max, long *out) {
  if (s == NULL) {
    return false;
  }
  char *end;
  long v = strtol(s, &end, 10);
  if (end == s || *end != '\0' || v < min || v > max)
    return false;
  *out = v;
  return true;
}

static bool takes_no_arg(const char *cmd) {
  static const char *const names[] = {"START", "STOP",        "STATUS",
                                      "HELP",  "RESET_STATS", "TIMING"};
  for (size_t i = 0; i < ARRAY_SIZE(names); i++) {
    if (strcmp(cmd, names[i]) == 0) {
      return true;
    }
  }
  return false;
}

// command response time: line received -> reply starts. The stat is added
// after comMU is released, so the two mutexes never nest.
static uint32_t t_rx_cyc, t_reply_cyc;

static void reply_lock(void) {
  k_mutex_lock(&comMU, K_FOREVER);
  t_reply_cyc = k_cycle_get_32();
}

static void reply_unlock(void) {
  k_mutex_unlock(&comMU);
  stat_add(STAT_CMD, (int32_t)(t_reply_cyc - t_rx_cyc), false);
}

static void command_thread(void *p1, void *p2, void *p3) {
  static struct command cmd;
  char *const lline = cmd.line;
  k_mutex_lock(&comMU, K_FOREVER);
  printk("\nREADY,RT-DATALOGGER,V1\n");
  k_mutex_unlock(&comMU);
  while (true) {
    k_msgq_get(&com_q, &cmd, K_FOREVER);
    t_rx_cyc = cmd.t_rx_cyc;
    char *val = strchr(lline, ',');
    if (val != NULL) {
      *val = '\0';
      val++;
    }
    if (val != NULL && takes_no_arg(lline)) {
      reply_lock();
      printk("ERR,BAD_ARGUMENT\n");
      reply_unlock();
    } else if (strcmp(lline, "START") == 0) {
      reply_lock();
      printk("ACK,START\n");
      reply_unlock();
      turn_transmission_on();
    } else if (strcmp(lline, "STOP") == 0) {
      reply_lock();
      printk("ACK,STOP\n");
      reply_unlock();
      turn_transmission_off();
    } else if (strcmp(lline, "STATUS") == 0) {
      reply_lock();
      printk("STATUS,%d,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
             ",%d\n",
             read_period_ms(), (int)atomic_get(&TRANSMISSION_FLAG),
             read_overflow_raw(), read_overflow_filtered(),
             read_samples_taken(), read_samples_sent(), read_load_level());
      reply_unlock();
    } else if (strcmp(lline, "HELP") == 0) {
      reply_lock();
      printk("HELP,AVAILABLE "
             "COMMANDS:\nSTART,STOP,STATUS,HELP\nRATE,<ms>\nLOAD,<level>"
             "\nRESET_STATS\nFILTER,<n>\nTIMING\n");
      reply_unlock();
    } else if (strcmp(lline, "RATE") == 0) {
      long ms;
      if (!parse_arg(val, 1, 5000, &ms)) {
        reply_lock();
        printk("ERR,BAD_ARGUMENT\n");
        reply_unlock();
      } else {
        set_period_ms(ms);
        reply_lock();
        printk("ACK,RATE,%ld\n", ms);
        reply_unlock();
      }
    } else if (strcmp(lline, "LOAD") == 0) {
      long load;
      if (!parse_arg(val, 0, 4, &load)) {
        reply_lock();
        printk("ERR,BAD_ARGUMENT\n");
        reply_unlock();
      } else {
        set_load_level(load);
        reply_lock();
        printk("ACK,LOAD,%ld\n", load);
        reply_unlock();
      }
    } else if (strcmp(lline, "RESET_STATS") == 0) {
      // blah blah
      reset_sampling_stats();
      reset_filter_stats();
      reset_tx_stats();
      stats_reset();
      reply_lock();
      printk("ACK,RESET_STATS\n");
      reply_unlock();
    } else if (strcmp(lline, "FILTER") == 0) {
      long window;
      if (!parse_arg(val, 1, FILTER_WINDOW_MAX, &window)) {
        reply_lock();
        printk("ERR,BAD_ARGUMENT\n");
        reply_unlock();
      } else {
        set_filter_window(window);
        reply_lock();
        printk("ACK,FILTER,%ld\n", window);
        reply_unlock();
      }
    } else if (strcmp(lline, "TIMING") == 0) {
      // snapshot first: never print while holding the stats lock
      static struct stats_snapshot snap;
      stats_get(&snap);
      reply_lock();
      stats_print(&snap);
      reply_unlock();
    } else {
      reply_lock();
      printk("ERR,UNKNOWN_COMMAND\n");
      reply_unlock();
    }
  }
}

K_THREAD_DEFINE(command_tid, COMMAND_STACK_SIZE, command_thread, NULL, NULL,
                NULL, COMMAND_PRIORITY, 0, 0);

int command_start(void) {
  if (!device_is_ready(uart)) {
    return -1;
  }
  uart_irq_callback_user_data_set(uart, on_uart, NULL);
  uart_irq_rx_enable(uart);

  k_thread_start(command_tid);
  return 0;
}