#include "MaxM10sGps.hpp"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "irq.hpp"
#include <algorithm>
namespace wk {
using namespace pins;
void IRAM_ATTR MaxM10sGps::edge(void *self) {
  auto timestamp = esp_timer_get_time();
  auto cb =
      static_cast<MaxM10sGps *>(self)->callback.load(std::memory_order_relaxed);
  if (cb)
    cb(timestamp);
}
MaxM10sGps::~MaxM10sGps() {
  if (attached)
    gpio_isr_handler_remove(GPS_PIN_1PPS);
  if (device)
    i2c_master_bus_rm_device(device);
  if (bus)
    i2c_del_master_bus(bus);
}
bool MaxM10sGps::init() {
  i2c_master_bus_config_t cfg{};
  cfg.i2c_port = GPS_I2C_PORT;
  cfg.sda_io_num = GPS_PIN_SDA;
  cfg.scl_io_num = GPS_PIN_SCL;
  cfg.clk_source = I2C_CLK_SRC_DEFAULT;
  cfg.glitch_ignore_cnt = 7;
  if (bus || i2c_new_master_bus(&cfg, &bus) != ESP_OK)
    return false;
  i2c_device_config_t dev{};
  dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dev.device_address = GPS_I2C_ADDR;
  dev.scl_speed_hz = GPS_I2C_FREQ_HZ;
  if (i2c_master_bus_add_device(bus, &dev, &device) != ESP_OK)
    return false;
  uint8_t frame[112]{0xb5, 0x62, 6, 0x8a, 0, 0, 0, 1, 0, 0};
  size_t i = 10;
  auto item = [&](uint32_t key, uint32_t value, int width) {
    for (int k = 0; k < 4; k++)
      frame[i++] = key >> (8 * k);
    for (int k = 0; k < width; k++)
      frame[i++] = value >> (8 * k);
  };
  item(0x10710001, 1, 1);
  item(0x10720001, 1, 1);
  item(0x10720002, 0, 1);
  item(0x30210001, 1000, 2);
  item(0x30210002, 1, 2);
  item(0x20910006, 1, 1);
  item(0x20050023, 0, 1);       // CFG-TP-PULSE_DEF: period
  item(0x20050030, 1, 1);       // CFG-TP-PULSE_LENGTH_DEF: microseconds
  item(0x40050002, 1000000, 4); // CFG-TP-PERIOD_TP1
  item(0x40050003, 1000000, 4); // CFG-TP-PERIOD_LOCK_TP1
  item(0x40050004, 0, 4);       // CFG-TP-LEN_TP1: no pulse before time lock
  item(0x40050005, 100000, 4);  // CFG-TP-LEN_LOCK_TP1
  item(0x10050007, 1, 1);       // CFG-TP-TP1_ENA
  item(0x10050008, 1, 1);       // CFG-TP-SYNC_GNSS_TP1
  item(0x10050009, 1, 1);       // CFG-TP-USE_LOCKED_TP1
  item(0x1005000a, 1, 1);       // CFG-TP-ALIGN_TO_TOW_TP1
  item(0x1005000b, 1, 1);       // CFG-TP-POL_TP1
  frame[4] = i - 6;
  Fletcher8 sum;
  for (size_t j = 2; j < i; j++)
    sum.add(frame[j]);
  frame[i++] = sum.a;
  frame[i++] = sum.b;
  if (i2c_master_transmit(device, frame, i, 30) != ESP_OK)
    return false;
  const auto deadline = esp_timer_get_time() + 500000;
  while (!parser.valsetAck() && esp_timer_get_time() < deadline) {
    (void)poll();
    vTaskDelay(1);
  }
  if (parser.valsetAck() != 1)
    return false;
  attached = attachEdge(GPS_PIN_1PPS, true, edge, this);
  return attached;
}
bool MaxM10sGps::poll() {
  if (!device)
    return false;
  uint8_t reg = 0xfd, len[2];
  if (i2c_master_transmit_receive(device, &reg, 1, len, 2, 30) != ESP_OK)
    return false;
  size_t remaining = std::min<unsigned>(256, (len[0] << 8) | len[1]);
  reg = 0xff;
  if (!remaining)
    return false;
  uint8_t bytes[256];
  if (i2c_master_transmit_receive(device, &reg, 1, bytes, remaining, 30) !=
      ESP_OK)
    return false;
  bool updated = false;
  for (size_t i = 0; i < remaining; i++)
    updated = parser.feed(bytes[i]) || updated;
  return updated;
}
} // namespace wk
