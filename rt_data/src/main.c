#include <zephyr/sys/printk.h>

#include "app.h"

int main(void) {
  uart_start();
  command_start();
  const int err = sampling_start();
  if (err < 0) {
    printk("ADC setup failed (%d)\n", err);
  }
  filtering_start();
  load_start();
  return 0;
}
