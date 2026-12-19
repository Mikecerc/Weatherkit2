#include "MaxM10nGps.hpp"
#include "board_pins.hpp"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "irq.hpp"
#include <array>

namespace wk {
namespace {
constexpr char tag[] = "max_m10n";
constexpr auto port = UART_NUM_1;
constexpr int factoryBaud = 9600;
constexpr int runningBaud = 115200;

struct Setting {
  uint32_t key;
  uint32_t value;
};

constexpr std::array receiverSettings{
    Setting{0x20d00001, 0},       // CFG-PM-OPERATEMODE: full power
    Setting{0x10740001, 1},       // CFG-UART1OUTPROT-UBX
    Setting{0x10740002, 0},       // CFG-UART1OUTPROT-NMEA
    Setting{0x30210001, 100},     // CFG-RATE-MEAS: 100 ms
    Setting{0x30210002, 1},       // CFG-RATE-NAV: every measurement
    Setting{0x20910007, 1},       // CFG-MSGOUT-UBX_NAV_PVT_UART1
    Setting{0x20050023, 0},       // CFG-TP-PULSE_DEF: period
    Setting{0x20050030, 1},       // CFG-TP-PULSE_LENGTH_DEF: microseconds
    Setting{0x40050002, 1000000}, // CFG-TP-PERIOD_TP1
    Setting{0x40050003, 1000000}, // CFG-TP-PERIOD_LOCK_TP1
    Setting{0x40050004, 0},       // CFG-TP-LEN_TP1: no pulse before time lock
    Setting{0x40050005, 100000},  // CFG-TP-LEN_LOCK_TP1: 100 ms high
    Setting{0x10050007, 1},       // CFG-TP-TP1_ENA
    Setting{0x10050008, 1},       // CFG-TP-SYNC_GNSS_TP1
    Setting{0x10050009, 1},       // CFG-TP-USE_LOCKED_TP1
    Setting{0x1005000a, 1},       // CFG-TP-ALIGN_TO_TOW_TP1
    Setting{0x1005000b, 1},       // CFG-TP-POL_TP1: rising edge
};

template <size_t N> bool writeSettings(const std::array<Setting, N> &settings) {
  std::array<uint8_t, 12 + 8 * N> frame{0xb5, 0x62, 0x06, 0x8a, 0, 0,
                                        0, 1, 0, 0}; // VALSET, RAM only
  size_t used = 10;
  for (const auto &[key, value] : settings) {
    for (unsigned i = 0; i < 4; ++i)
      frame[used++] = key >> (8 * i);
    // The high nibble of the key encodes the width of its value.
    const unsigned type = key >> 28;
    const unsigned width = type <= 2 ? 1 : 1u << (type - 2);
    for (unsigned i = 0; i < width; ++i)
      frame[used++] = value >> (8 * i);
  }
  frame[4] = used - 6;
  frame[5] = (used - 6) >> 8;
  Fletcher8 checksum;
  for (size_t i = 2; i < used; ++i)
    checksum.add(frame[i]);
  frame[used++] = checksum.a;
  frame[used++] = checksum.b;
  return uart_write_bytes(port, frame.data(), used) == static_cast<int>(used);
}

bool readUbx(UbxParser &parser, TickType_t wait) {
  uint8_t bytes[256];
  const auto count = uart_read_bytes(port, bytes, sizeof(bytes), wait);
  bool updated = false;
  for (int i = 0; i < count; ++i)
    updated = parser.feed(bytes[i]) || updated;
  return updated;
}

void pollMessage(uint8_t cls, uint8_t id) {
  Fletcher8 checksum;
  checksum.add(cls);
  checksum.add(id);
  checksum.add(0);
  checksum.add(0);
  const uint8_t frame[]{0xb5, 0x62, cls, id, 0, 0, checksum.a, checksum.b};
  uart_write_bytes(port, frame, sizeof(frame));
}
} // namespace

void IRAM_ATTR MaxM10nGps::edge(void *arg) {
  const auto timestamp = esp_timer_get_time();
  auto &gps = *static_cast<MaxM10nGps *>(arg);
  gps.pulseCount.fetch_add(1, std::memory_order_relaxed);
  if (auto cb = gps.callback.load(std::memory_order_relaxed))
    cb(timestamp);
}

MaxM10nGps::~MaxM10nGps() { close(); }

void MaxM10nGps::close() {
  if (ppsAttached)
    gpio_isr_handler_remove(pins::M10N_PIN_1PPS);
  if (uartInstalled)
    uart_driver_delete(port);
  ppsAttached = false;
  uartInstalled = false;
}

bool MaxM10nGps::configure() {
  parser = {};
  if (uart_flush_input(port) != ESP_OK || !writeSettings(receiverSettings))
    return false;
  const auto deadline = esp_timer_get_time() + 450000;
  while (parser.valsetAck() == 0 && esp_timer_get_time() < deadline)
    (void)readUbx(parser, pdMS_TO_TICKS(20));
  return parser.valsetAck() == 1;
}

bool MaxM10nGps::init() {
  if (uartInstalled)
    return false;
  status = {};
  status.available = true;
  const uart_config_t config{
      .baud_rate = runningBaud,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .rx_flow_ctrl_thresh = 0,
      .source_clk = UART_SCLK_DEFAULT,
      .flags = {},
  };
  if (uart_param_config(port, &config) != ESP_OK ||
      uart_set_pin(port, pins::M10N_PIN_TX, pins::M10N_PIN_RX,
                   UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK ||
      uart_driver_install(port, 2048, 0, 0, nullptr, 0) != ESP_OK) {
    ESP_LOGE(tag, "UART1 setup failed");
    return false;
  }
  uartInstalled = true;

  // A receiver that stayed powered through an ESP32 reset may still be fast.
  bool ready = configure();
  if (!ready && uart_set_baudrate(port, factoryBaud) == ESP_OK &&
      writeSettings(std::array{Setting{0x40520001, runningBaud}}) &&
      uart_wait_tx_done(port, pdMS_TO_TICKS(100)) == ESP_OK) {
    // The baud-rate change can move the ACK to the new rate. Confirm at the
    // new rate with a separate VALSET after allowing the receiver to switch.
    vTaskDelay(pdMS_TO_TICKS(120));
    ready = uart_set_baudrate(port, runningBaud) == ESP_OK && configure();
  }
  if (!ready) {
    ESP_LOGE(tag, "No configuration ACK at %d baud after UART setup", runningBaud);
    close();
    return false;
  }

  pulseCount.store(0, std::memory_order_relaxed);
  ppsReported = false;
  hadFix = false;
  nextPoll = 0;
  ppsAttached = attachEdge(pins::M10N_PIN_1PPS, true, edge, this);
  status.configured = true;
  status.pps_input = ppsAttached;
  if (!ppsAttached)
    ESP_LOGW(tag, "1PPS interrupt setup failed on GPIO%d", pins::M10N_PIN_1PPS);
  ESP_LOGI(tag, "UART1 RX GPIO%d, TX GPIO%d at %d baud, NAV-PVT 10 Hz, 1PPS GPIO%d",
           pins::M10N_PIN_RX, pins::M10N_PIN_TX, runningBaud, pins::M10N_PIN_1PPS);
  return true;
}

bool MaxM10nGps::poll() {
  if (!uartInstalled)
    return false;
  const Time now = esp_timer_get_time() / 1000;
  if (now >= nextPoll) {
    pollMessage(0x01, 0x35); // NAV-SAT
    pollMessage(0x0a, 0x38); // MON-RF
    nextPoll = now + 1000;
  }
  const auto pulses = pulseCount.load(std::memory_order_relaxed);
  if (pulses != status.pulses) {
    status.pulses = pulses;
    status.pulse_at = now;
  }
  if (!ppsReported && pulses) {
    ppsReported = true;
    ESP_LOGI(tag, "First 1PPS edge received on GPIO%d", pins::M10N_PIN_1PPS);
  }
  const bool updated = readUbx(parser, 0);
  if (status.sat_frames != parser.signal_frames) {
    status.sat_frames = parser.signal_frames;
    status.sat_at = now;
    status.reported = parser.signals.reported;
    status.tracked = parser.signals.tracked;
    status.strongest_cno = parser.signals.strongest_cno;
  }
  if (status.rf_frames != parser.rf_frames) {
    status.rf_frames = parser.rf_frames;
    status.rf_at = now;
    status.noise = parser.rf.noise;
    status.agc = parser.rf.agc;
    status.antenna = parser.rf.antenna;
    status.antenna_power = parser.rf.antenna_power;
    status.interference = parser.rf.interference;
  }
  GpsFix fix;
  if (updated && parser.fix(fix)) {
    status.nav_frames = parser.nav_frames;
    status.nav_at = now;
    status.fix_type = fix.fix_type;
    status.horizontal_accuracy_mm = fix.horizontal_accuracy_mm;
    if (fix.valid && !hadFix)
      ESP_LOGI(tag, "Position fix: %.7f, %.7f (%u satellites)", fix.lat,
               fix.lon, static_cast<unsigned>(fix.num_sv));
    hadFix = fix.valid;
  }
  return updated;
}
} // namespace wk
