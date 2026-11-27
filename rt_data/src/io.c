#include "app.h"
#include "zephyr/drivers/gpio.h"
#include "zephyr/sys/atomic.h"

static const struct gpio_dt_spec transmission_status =
    GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static const struct gpio_dt_spec transmission_toggle =
    GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);

static const struct gpio_dt_spec overflow_status =
    GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);

static const struct gpio_dt_spec toggle_button =
    GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);

static struct gpio_callback btn_action;

atomic_t TRANSMISSION_FLAG = ATOMIC_INIT(0);

static void on_btn_action(const struct device *port, struct gpio_callback *cb,
                          uint32_t pins) {
  atomic_xor(&TRANSMISSION_FLAG, 1);
  gpio_pin_set_dt(&transmission_status, atomic_get(&TRANSMISSION_FLAG));
}

void toggle_transmission(void) { gpio_pin_toggle_dt(&transmission_toggle); }
void turn_transmission_on(void) {
  atomic_set(&TRANSMISSION_FLAG, 1);
  gpio_pin_set_dt(&transmission_status, atomic_get(&TRANSMISSION_FLAG));
}
void turn_transmission_off(void) {
  atomic_set(&TRANSMISSION_FLAG, 0);
  gpio_pin_set_dt(&transmission_status, atomic_get(&TRANSMISSION_FLAG));
}
void turn_overflow(void) { gpio_pin_set_dt(&overflow_status, 1); }

int uart_start(void) {
  gpio_pin_configure_dt(&toggle_button, GPIO_INPUT);
  gpio_pin_interrupt_configure_dt(&toggle_button, GPIO_INT_EDGE_TO_ACTIVE);
  gpio_init_callback(&btn_action, on_btn_action, BIT(toggle_button.pin));
  gpio_add_callback(toggle_button.port, &btn_action);

  if (!gpio_is_ready_dt(&transmission_status) ||
      !gpio_is_ready_dt(&transmission_toggle) ||
      !gpio_is_ready_dt(&overflow_status)) {
    return 1;
  }

  int ret0, ret1, ret2;
  ret0 = gpio_pin_configure_dt(&transmission_status, GPIO_OUTPUT_INACTIVE);
  ret1 = gpio_pin_configure_dt(&transmission_toggle, GPIO_OUTPUT_INACTIVE);
  ret2 = gpio_pin_configure_dt(&overflow_status, GPIO_OUTPUT_INACTIVE);
  if (ret0 < 0 || ret1 < 0 || ret2 < 0)
    return 1;

  return 0;
}