#include "zephyr/drivers/uart.h"
#include "app.h"
#include "syscalls/device.h"
#include "zephyr/kernel.h"
#include <stdlib.h>
#include <string.h>

#define COMMAND_STACK_SIZE 1024
#define N 32

K_MSGQ_DEFINE(com_q, sizeof(char) * N, COMMAND_QUEUE_SIZE, 4);
K_MUTEX_DEFINE(comMU);

static const struct device *const uart =
    DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

static char line[N];
static unsigned idx = 0;

static void on_uart(const struct device *dev, void *user_data) {
  uint8_t c;
  if (!uart_irq_update(dev) || !uart_irq_rx_ready(dev)) {
    return;
  }
  while (uart_fifo_read(dev, &c, 1) == 1) {
    if (c == '\n') {
      line[idx] = '\0';
      if (k_msgq_put(&com_q, &line, K_NO_WAIT) != 0) {
        // some error ig?
      }
      idx = 0;
    } else if (c == '\r') {
      // just skip ig?
    } else {
      if (idx < N - 1) {
        line[idx] = c;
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

static void command_thread(void *p1, void *p2, void *p3) {
  static char lline[N];
  k_mutex_lock(&comMU, K_FOREVER);
  printk("\nREADY,RT-DATALOGGER,V1\n");
  k_mutex_unlock(&comMU);
  while (true) {
    k_msgq_get(&com_q, &lline, K_FOREVER);
    char *val = strchr(lline, ',');
    if (val != NULL) {
      *val = '\0';
      val++;
    }
    if (strcmp(lline, "START") == 0) {
      k_mutex_lock(&comMU, K_FOREVER);
      printk("ACK,START\n");
      k_mutex_unlock(&comMU);
      turn_transmission_on();
    } else if (strcmp(lline, "STOP") == 0) {
      k_mutex_lock(&comMU, K_FOREVER);
      printk("ACK,STOP\n");
      k_mutex_unlock(&comMU);
      turn_transmission_off();
    } else if (strcmp(lline, "STATUS") == 0) {
      k_mutex_lock(&comMU, K_FOREVER);
      printk("STATUS,%d,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
             ",%d\n",
             read_period_ms(), (int)atomic_get(&TRANSMISSION_FLAG),
             read_overflow_raw(), read_overflow_filtered(),
             read_samples_taken(), read_samples_sent(), read_load_level());
      k_mutex_unlock(&comMU);
    } else if (strcmp(lline, "HELP") == 0) {
      k_mutex_lock(&comMU, K_FOREVER);
      printk("HELP,AVAILABLE "
             "COMMANDS:\nSTART,STOP,STATUS,HELP\nRATE,<ms>\nLOAD,<level>"
             "\nRESET_STATS\nFILTER,<n>\n");
      k_mutex_unlock(&comMU);
    } else if (strcmp(lline, "RATE") == 0) {
      long ms;
      if (!parse_arg(val, 1, 5000, &ms)) {
        k_mutex_lock(&comMU, K_FOREVER);
        printk("ERR,BAD_ARGUMENT\n");
        k_mutex_unlock(&comMU);
      } else {
        set_period_ms(ms);
        k_mutex_lock(&comMU, K_FOREVER);
        printk("ACK,RATE,%ld\n", ms);
        k_mutex_unlock(&comMU);
      }
    } else if (strcmp(lline, "LOAD") == 0) {
      long load;
      if (!parse_arg(val, 0, 4, &load)) {
        k_mutex_lock(&comMU, K_FOREVER);
        printk("ERR,BAD_ARGUMENT\n");
        k_mutex_unlock(&comMU);
      } else {
        set_load_level(load);
        k_mutex_lock(&comMU, K_FOREVER);
        printk("ACK,LOAD,%ld\n", load);
        k_mutex_unlock(&comMU);
      }
    } else if (strcmp(lline, "RESET_STATS") == 0) {
      // blah blah
      reset_sampling_stats();
      reset_filter_stats();
      reset_tx_stats();
      k_mutex_lock(&comMU, K_FOREVER);
      printk("ACK,RESET_STATS\n");
      k_mutex_unlock(&comMU);
    } else if (strcmp(lline, "FILTER") == 0) {
      long window;
      if (!parse_arg(val, 1, FILTER_WINDOW_MAX, &window)) {
        k_mutex_lock(&comMU, K_FOREVER);
        printk("ERR,BAD_ARGUMENT\n");
        k_mutex_unlock(&comMU);
      } else {
        set_filter_window(window);
        k_mutex_lock(&comMU, K_FOREVER);
        printk("ACK,FILTER,%ld\n", window);
        k_mutex_unlock(&comMU);
      }
    } else {
      k_mutex_lock(&comMU, K_FOREVER);
      printk("ERR,UNKNOWN_COMMAND\n");
      k_mutex_unlock(&comMU);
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