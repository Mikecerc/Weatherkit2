#pragma once
#include "driver/gpio.h"
namespace wk {
inline bool attachEdge(gpio_num_t pin, bool pulldown, gpio_isr_t handler,
                       void *arg) {
  gpio_config_t cfg{};
  cfg.pin_bit_mask = 1ull << pin;
  cfg.mode = GPIO_MODE_INPUT;
  cfg.intr_type = GPIO_INTR_DISABLE;
  cfg.pull_down_en = pulldown ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE;
  if (gpio_config(&cfg) != ESP_OK)
    return false;
  auto err = gpio_install_isr_service(0);
  if ((err != ESP_OK && err != ESP_ERR_INVALID_STATE) ||
      gpio_isr_handler_add(pin, handler, arg) != ESP_OK)
    return false;
  if (gpio_set_intr_type(pin, GPIO_INTR_POSEDGE) == ESP_OK)
    return true;
  gpio_isr_handler_remove(pin);
  return false;
}
} // namespace wk
