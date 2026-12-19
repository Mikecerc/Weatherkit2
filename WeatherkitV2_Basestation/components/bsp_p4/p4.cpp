#include "p4.hpp"
#include "bsp/display.h"
#include "bsp/esp32_p4_platform.h"
#include "bsp/touch.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ldo_regulator.h"
#include "esp_lcd_panel_ops.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#if defined(WK_PI_DSI_LCD) && CONFIG_WK_ENABLE_DISPLAY
#include "clk_ctrl_os.h"
#include "esp_rom_sys.h"
#include "hal/mipi_dsi_host_ll.h"
#endif
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
namespace wk {
static std::atomic_bool calibration_pending{false};
static constexpr int display_core = CONFIG_FREERTOS_NUMBER_OF_CORES > 1 ? 1 : 0;

bool touch_calibration_pending() { return calibration_pending.load(); }

HardwareDecoder::HardwareDecoder() {
  jpeg_decode_engine_cfg_t cfg{};
  cfg.timeout_ms = 200;
  ESP_ERROR_CHECK(jpeg_new_decoder_engine(&cfg, &engine));
  jpeg_decode_memory_alloc_cfg_t mem{};
  mem.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER;
  gray =
      static_cast<uint8_t *>(jpeg_alloc_decoder_mem(65536, &mem, &gray_bytes));
}
HardwareDecoder::~HardwareDecoder() {
  free(input);
  free(gray);
  jpeg_del_decoder_engine(engine);
}
bool HardwareDecoder::decode(const std::vector<uint8_t> &bytes, Pixels &out) {
  if (!gray || bytes.empty())
    return false;
  if (input_bytes < bytes.size()) {
    free(input);
    input_bytes = 0;
    jpeg_decode_memory_alloc_cfg_t cfg{};
    cfg.buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER;
    input = static_cast<uint8_t *>(
        jpeg_alloc_decoder_mem(bytes.size(), &cfg, &input_bytes));
  }
  if (!input)
    return false;
  std::memcpy(input, bytes.data(), bytes.size());
  jpeg_decode_picture_info_t info{};
  if (jpeg_decoder_get_info(input, bytes.size(), &info) != ESP_OK ||
      info.width != 256 || info.height != 256)
    return false;
  jpeg_decode_cfg_t cfg{};
  cfg.output_format = JPEG_DECODE_OUT_FORMAT_GRAY;
  uint32_t len = 0;
  if (jpeg_decoder_process(engine, &cfg, input, bytes.size(), gray, gray_bytes,
                           &len) != ESP_OK ||
      len != 65536)
    return false;
  out.resize(65536);
  for (size_t i = 0; i < out.size(); ++i) {
    auto g = gray[i];
    out[i] = ((g >> 3) << 11) | ((g >> 2) << 5) | (g >> 3);
  }
  return true;
}
HardwareScaler::HardwareScaler() {
#if CONFIG_LV_USE_PPA
  ppa_client_config_t cfg{};
  cfg.oper_type = PPA_OPERATION_SRM;
  if (ppa_register_client(&cfg, &client) == ESP_OK)
    input = static_cast<uint16_t *>(heap_caps_aligned_alloc(
        128, 65536 * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA));
#endif
}
HardwareScaler::~HardwareScaler() {
  free(input);
  free(output);
  if (client)
    ppa_unregister_client(client);
}
bool HardwareScaler::scale(const Pixels &src, int side, Pixels &out) {
  if (!input || src.size() != 65536 || side <= 0 || side > 1600)
    return software.scale(src, side, out);
  // PPA scale fractions have four bits. Round up to the next representable
  // extent then sample the resulting raster to place the exact requested tile
  // boundary.
  int extent = (side + 15) & ~15;
  size_t bytes = size_t(extent) * extent * 2;
  if (capacity < bytes) {
    free(output);
    output = static_cast<uint16_t *>(heap_caps_aligned_alloc(
        128, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA));
    capacity = output ? bytes : 0;
  }
  if (!output)
    return software.scale(src, side, out);
  std::memcpy(input, src.data(), 65536 * 2);
  ppa_srm_oper_config_t cfg{};
  cfg.in.buffer = input;
  cfg.in.pic_w = cfg.in.pic_h = cfg.in.block_w = cfg.in.block_h = 256;
  cfg.in.srm_cm = cfg.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
  cfg.out.buffer = output;
  cfg.out.buffer_size = capacity;
  cfg.out.pic_w = cfg.out.pic_h = extent;
  cfg.scale_x = cfg.scale_y = extent / 256.f;
  cfg.mode = PPA_TRANS_MODE_BLOCKING;
  if (ppa_do_scale_rotate_mirror(client, &cfg) != ESP_OK)
    return software.scale(src, side, out);
  out.resize(size_t(side) * side);
  if (extent == side)
    std::memcpy(out.data(), output, bytes);
  else
    for (int y = 0; y < side; ++y)
      for (int x = 0; x < side; ++x)
        out[y * side + x] =
            output[(y * extent / side) * extent + x * extent / side];
  return true;
}
bool HardwareScaler::viewport(const uint16_t *src, int width, int height,
                              double left, double top, double step,
                              uint16_t *dst, int out_w, int out_h) {
  if (!client)
    return false;
  // This IDF driver exposes four fractional bits for RGB565 SRM.
  constexpr int fractions = 16;
  const auto factor = std::lround(fractions / step);
  if (factor <= 0 || factor >= fractions * 256)
    return false;
  const double scale = double(factor) / fractions;
  const auto block = [scale, step, factor](double origin, int extent, int limit,
                                         int &offset, int &length) {
    offset = int(std::lround(origin));
    length = (extent * fractions + int(factor) - 1) / int(factor);
    const auto far_edge = offset + extent / scale;
    return offset >= 0 && offset + length <= limit &&
           length * factor / fractions == extent &&
           std::abs(offset - origin) / step <= 1. &&
           std::abs(far_edge - (origin + extent * step)) / step <= 1.;
  };
  int x, y, w, h;
  if (!block(left, out_w, width, x, w) || !block(top, out_h, height, y, h))
    return false;
  ppa_srm_oper_config_t cfg{};
  cfg.in.buffer = src;
  cfg.in.pic_w = width;
  cfg.in.pic_h = height;
  cfg.in.block_offset_x = x;
  cfg.in.block_offset_y = y;
  cfg.in.block_w = w;
  cfg.in.block_h = h;
  cfg.out.buffer = dst;
  cfg.out.buffer_size = size_t(out_w) * out_h * sizeof(*dst);
  cfg.out.pic_w = out_w;
  cfg.out.pic_h = out_h;
  cfg.in.srm_cm = cfg.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
  cfg.scale_x = cfg.scale_y = float(scale);
  cfg.mode = PPA_TRANS_MODE_BLOCKING;
  return ppa_do_scale_rotate_mirror(client, &cfg) == ESP_OK;
}

bool NvsStore::load(AppSettings &out) {
  nvs_handle_t h;
  if (nvs_open("weatherkit", NVS_READONLY, &h) != ESP_OK)
    return false;
  AppSettings temp;
  size_t bytes = sizeof(temp);
  auto err = nvs_get_blob(h, "settings_v3", &temp, &bytes);
  if (err == ESP_ERR_NVS_NOT_FOUND) {
    struct LegacyAppSettingsV2 : NetworkSettings {
      int imperial = 0, brightness = 85, alert_km = 15, retention_min = 30,
          labels = 1, uncertainty = 1, grid = 0;
      std::array<uint32_t, StateLineColor> colors{};
      int roads = 0, places = 1, contours = 1, legacy_terrain = 1;
      int osm_roads = 0, minor_contours = 0;
    } v2{};
    bytes = sizeof(v2);
    err = nvs_get_blob(h, "settings_v2", &v2, &bytes);
    if (err == ESP_OK && bytes == sizeof(v2)) {
      static_cast<NetworkSettings &>(temp) = static_cast<const NetworkSettings &>(v2);
      temp.imperial = v2.imperial;
      temp.brightness = v2.brightness;
      temp.alert_km = v2.alert_km;
      temp.retention_min = v2.retention_min;
      temp.labels = v2.labels;
      temp.uncertainty = v2.uncertainty;
      temp.grid = v2.grid;
      std::copy(v2.colors.begin(), v2.colors.end(), temp.colors.begin());
      temp.roads = v2.roads;
      temp.places = v2.places;
      temp.contours = v2.contours;
      temp.legacy_terrain = v2.legacy_terrain;
      temp.osm_roads = v2.osm_roads;
      temp.minor_contours = v2.minor_contours;
      bytes = sizeof(temp);
    }
  }
  if (err == ESP_ERR_NVS_NOT_FOUND) {
    // Legacy blobs store 7 general settings, then 13/16/19 colors
    // and the layer toggles available at the time.
    std::array<uint32_t, 32> legacy{};
    bytes = sizeof(legacy);
    err = nvs_get_blob(h, "settings_v1", legacy.data(), &bytes);
    if (err == ESP_OK) {
      const size_t colors = bytes == 80 ? 13 : bytes == 100 ? 16 : size_t(NodeGateway);
      const size_t words = bytes / sizeof(uint32_t);
      if (bytes == 80 || bytes == 100 || bytes == 116 || bytes == 120 ||
          bytes == 124 || bytes == 128) {
        int *general[] = {&temp.imperial, &temp.brightness, &temp.alert_km,
                          &temp.retention_min, &temp.labels, &temp.uncertainty, &temp.grid};
        int *layers[] = {&temp.roads, &temp.places, &temp.contours, &temp.legacy_terrain,
                         &temp.osm_roads, &temp.minor_contours};
        for (size_t i = 0; i < std::size(general); ++i)
          *general[i] = static_cast<int>(legacy[i]);
        std::copy_n(legacy.begin() + 7, colors, temp.colors.begin());
        for (size_t i = 7 + colors; i < words; ++i)
          *layers[i - 7 - colors] = static_cast<int>(legacy[i]);
        bytes = sizeof(temp);
      }
    }
  }
  nvs_close(h);
  if (err != ESP_OK || bytes != sizeof(temp) || !valid(temp))
    return false;
  out = temp;
  return true;
}
bool NvsStore::save(const AppSettings &s) {
  nvs_handle_t h;
  if (nvs_open("weatherkit", NVS_READWRITE, &h) != ESP_OK)
    return false;
  auto err = nvs_set_blob(h, "settings_v3", &s, sizeof(s));
  if (err == ESP_OK)
    err = nvs_commit(h);
  nvs_close(h);
  return err == ESP_OK;
}
#if defined(WK_PI_DSI_LCD)
static i2c_master_dev_handle_t panel_controller;
static constexpr uint8_t panel_pwm_register = 0x86;

static esp_err_t panel_register(uint8_t reg, uint8_t value) {
  if (!panel_controller)
    return ESP_ERR_INVALID_STATE;
  const uint8_t data[] = {reg, value};
  return i2c_master_transmit(panel_controller, data, sizeof(data), 50);
}

#if CONFIG_WK_ENABLE_DISPLAY
static constexpr char panel_tag[] = "weatherkit_pi_panel";

static void scan_pi_panel_bus(i2c_master_bus_handle_t bus, const char *phase) {
  ESP_LOGI(panel_tag, "I2C scan %s: SDA GPIO%d=%d, SCL GPIO%d=%d", phase,
           BSP_I2C_SDA, gpio_get_level(BSP_I2C_SDA), BSP_I2C_SCL,
           gpio_get_level(BSP_I2C_SCL));
  unsigned found = 0;
  unsigned timed_out = 0;
  for (uint16_t address = 0x08; address <= 0x77; ++address) {
    auto error = i2c_master_probe(bus, address, 25);
    if (error == ESP_ERR_TIMEOUT) {
      ++timed_out;
      ESP_LOGW(panel_tag, "I2C timeout at 0x%02x, retrying", address);
      vTaskDelay(pdMS_TO_TICKS(20) + 1);
      error = i2c_master_probe(bus, address, 50);
    }
    if (error == ESP_OK) {
      ++found;
      ESP_LOGI(panel_tag, "I2C ACK at 0x%02x", address);
    } else if (error == ESP_ERR_TIMEOUT) {
      ESP_LOGW(panel_tag, "I2C address 0x%02x still timed out", address);
    } else if (error != ESP_ERR_NOT_FOUND) {
      ESP_LOGW(panel_tag, "I2C scan stopped at 0x%02x: %s", address,
               esp_err_to_name(error));
      return;
    }
  }
  ESP_LOGI(panel_tag, "I2C scan %s: %u responding, %u needed a retry", phase, found,
           timed_out);
}

static void log_panel_register(uint8_t reg) {
  uint8_t value = 0;
  const auto error = i2c_master_transmit_receive(panel_controller, &reg, 1,
                                                &value, 1, 50);
  if (error == ESP_OK)
    ESP_LOGI(panel_tag, "Panel controller 0x45 register 0x%02x = 0x%02x", reg,
             value);
  else
    ESP_LOGW(panel_tag, "Panel controller 0x45 register 0x%02x read: %s", reg,
             esp_err_to_name(error));
}

static esp_err_t probe_pi_panel() {
  constexpr char tag[] = "weatherkit_pi_panel";
  ESP_RETURN_ON_ERROR(bsp_i2c_init(), tag, "Panel I2C bus initialization failed");
  auto bus = bsp_i2c_get_handle();
  // The Pico has board pull-ups. Add the GPIO pull-ups as a fallback and
  // allow the panel controller to settle after power is applied.
  gpio_pullup_en(BSP_I2C_SDA);
  gpio_pullup_en(BSP_I2C_SCL);
  vTaskDelay(pdMS_TO_TICKS(150));
  scan_pi_panel_bus(bus, "before panel initialization");
  esp_err_t error = ESP_ERR_NOT_FOUND;
  for (int attempt = 0; attempt < 3; ++attempt) {
    error = i2c_master_probe(bus, 0x45, 100);
    if (error == ESP_OK)
      return ESP_OK;
    if (error == ESP_ERR_TIMEOUT)
      i2c_master_bus_reset(bus);
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  ESP_LOGW(tag, "Panel probe %s; SDA GPIO%d=%d, SCL GPIO%d=%d",
           esp_err_to_name(error), BSP_I2C_SDA, gpio_get_level(BSP_I2C_SDA),
           BSP_I2C_SCL, gpio_get_level(BSP_I2C_SCL));
  return error;
}

static esp_err_t power_pi_panel() {
  // The 800x480 Raspberry Pi overlay uses the rpi-panel-attiny regulator.
  constexpr uint8_t port_a = 0x81;
  constexpr uint8_t port_b = 0x82;
  constexpr uint8_t port_c = 0x83;
  constexpr uint8_t led_enable = 1 << 0;
  constexpr uint8_t touch_reset_n = 1 << 1;
  constexpr uint8_t lcd_reset_n = 1 << 2;
  constexpr uint8_t bridge_reset_n = 1 << 3;
  constexpr TickType_t port_delay = pdMS_TO_TICKS(10) + 1;

  ESP_RETURN_ON_ERROR(panel_register(0x85, 0), panel_tag, "Panel power off failed");
  vTaskDelay(pdMS_TO_TICKS(40));
  ESP_RETURN_ON_ERROR(panel_register(panel_pwm_register, 0), panel_tag, "Backlight off failed");
  ESP_RETURN_ON_ERROR(panel_register(port_c, 0), panel_tag, "Panel reset failed");
  vTaskDelay(port_delay);
  ESP_RETURN_ON_ERROR(panel_register(port_a, 1 << 2), panel_tag, "Panel orientation failed");
  vTaskDelay(port_delay);
  ESP_RETURN_ON_ERROR(panel_register(port_b, 1 << 7), panel_tag, "Panel regulator enable failed");
  vTaskDelay(port_delay);
  ESP_RETURN_ON_ERROR(panel_register(port_c, led_enable), panel_tag, "LED driver enable failed");
  vTaskDelay(pdMS_TO_TICKS(90));
  ESP_RETURN_ON_ERROR(panel_register(port_c, led_enable | lcd_reset_n | bridge_reset_n),
                      panel_tag, "LCD and bridge reset release failed");

  // Mirror the regulator driver's bridge power-management write after reset.
  constexpr uint8_t bridge_write[][2] = {{0x8d, 0x04}, {0x8c, 0x7c},
                                         {0x90, 0x00}, {0x91, 0x00}};
  for (const auto &item : bridge_write) {
    vTaskDelay(port_delay);
    ESP_RETURN_ON_ERROR(panel_register(item[0], item[1]), panel_tag, "Bridge setup failed");
  }
  vTaskDelay(pdMS_TO_TICKS(110));
  ESP_RETURN_ON_ERROR(panel_register(port_c, led_enable | lcd_reset_n | bridge_reset_n | touch_reset_n),
                      panel_tag, "Touch reset release failed");
  vTaskDelay(pdMS_TO_TICKS(150));
  log_panel_register(port_b);
  log_panel_register(port_c);
  return ESP_OK;
}

static bool read_pi_dsi_bridge_register(dsi_host_dev_t *host, uint8_t reg,
                                        uint8_t &value) {
  constexpr uint8_t channel = 0;
  constexpr uint8_t response_size = 1;
  constexpr int64_t response_timeout_us = 50000;
  mipi_dsi_host_ll_gen_set_packet_header(host, channel, MIPI_DSI_DT_SET_MAXIMUM_RETURN_PKT,
                                         0, response_size);
  mipi_dsi_host_ll_gen_set_packet_header(host, channel, MIPI_DSI_DT_GENERIC_READ_REQUEST_2,
                                         response_size, reg);
  const int64_t deadline = esp_timer_get_time() + response_timeout_us;
  while (mipi_dsi_host_ll_gen_is_read_fifo_empty(host) && esp_timer_get_time() < deadline)
    vTaskDelay(1);
  if (mipi_dsi_host_ll_gen_is_read_fifo_empty(host))
    return false;
  value = static_cast<uint8_t>(mipi_dsi_host_ll_gen_read_payload_fifo(host));
  return true;
}

static void probe_pi_dsi_bridge(dsi_host_dev_t *host) {
  // ICN6211 generic reads take a register address and a byte count. Run them
  // before video starts. ESP-IDF's DBI RX waits forever on an empty RX FIFO.
  constexpr uint32_t hw_timeout = 20000;
  const auto command_mode = host->cmd_mode_cfg.val;
  const auto packet_config = host->pckhdl_cfg.val;
  mipi_dsi_host_ll_set_timeout_count(host, 0, hw_timeout, 0, hw_timeout,
                                     0, 0, hw_timeout);
  mipi_dsi_host_ll_gen_set_rx_vcid(host, 0);
  mipi_dsi_host_ll_set_mrps_speed_mode(host, MIPI_DSI_LL_TRANS_SPEED_LP);
  mipi_dsi_host_ll_set_gen_short_rd_speed_mode(host, 2, MIPI_DSI_LL_TRANS_SPEED_LP);
  mipi_dsi_host_ll_enable_bta(host, true);

  // The bridge replied after a first request with the clock in automatic mode
  // followed by switching the running PHY to a continuous clock.
  uint8_t initial_vendor = 0;
  if (read_pi_dsi_bridge_register(host, 0x00, initial_vendor))
    ESP_LOGI(panel_tag, "DSI bridge vendor with automatic clock = 0x%02x", initial_vendor);
  mipi_dsi_host_ll_set_clock_lane_state(host, MIPI_DSI_LL_CLOCK_LANE_STATE_HS);
  vTaskDelay(1);

  // Identification, firmware, active pixel dimensions, and lane configuration.
  constexpr uint8_t registers[] = {0x00, 0x01, 0x02, 0x03, 0x08, 0x20, 0x21, 0x22, 0x86};
  uint8_t values[sizeof(registers)]{};
  size_t count = 0;
  for (const auto reg : registers) {
    if (!read_pi_dsi_bridge_register(host, reg, values[count])) {
      ESP_LOGW(panel_tag, "DSI bridge register 0x%02x did not reply (packet status 0x%08lx)",
               reg, static_cast<unsigned long>(host->cmd_pkt_status.val));
      break;
    }
    ESP_LOGI(panel_tag, "DSI bridge register 0x%02x = 0x%02x", reg, values[count]);
    ++count;
  }
  host->pckhdl_cfg.val = packet_config;
  host->cmd_mode_cfg.val = command_mode;
  mipi_dsi_host_ll_set_timeout_count(host, 0, 0, 0, 0, 0, 0, 0);
  if (count >= 3 && values[0] == 0xc1 && values[1] == 0x62 && values[2] == 0x11)
    ESP_LOGI(panel_tag, "DSI bridge identified as Chipone ICN6211");
}

static esp_err_t init_pi_panel(esp_lcd_panel_handle_t *panel) {
  constexpr char tag[] = "weatherkit_pi_panel";
  i2c_device_config_t controller{};
  controller.device_address = 0x45;
  controller.scl_speed_hz = 100000;
  ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bsp_i2c_get_handle(), &controller,
                                                &panel_controller),
                      tag, "Panel controller setup failed");

  log_panel_register(0x80);
  log_panel_register(0x83);
  const auto power_error = power_pi_panel();
  scan_pi_panel_bus(bsp_i2c_get_handle(), "after panel power sequence");
  ESP_RETURN_ON_ERROR(power_error, tag, "Panel power sequence failed");

  esp_ldo_channel_handle_t phy_power = nullptr;
  esp_ldo_channel_config_t phy{};
  phy.chan_id = BSP_MIPI_DSI_PHY_PWR_LDO_CHAN;
  phy.voltage_mv = BSP_MIPI_DSI_PHY_PWR_LDO_VOLTAGE_MV;
  ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&phy, &phy_power), tag,
                      "DSI PHY power failed");

  esp_lcd_dsi_bus_handle_t bus = nullptr;
  esp_lcd_dsi_bus_config_t dsi{};
  dsi.num_data_lanes = 1;
  // The Pi host derives the lane rate from pixel clock × bits per pixel.
  dsi.lane_bit_rate_mbps = 667;
  auto error = esp_lcd_new_dsi_bus(&dsi, &bus);
  if (error == ESP_OK) {
    auto *host = MIPI_DSI_LL_GET_HOST(dsi.bus_id);
    vTaskDelay(1);
    probe_pi_dsi_bridge(host);
    esp_lcd_dpi_panel_config_t dpi{};
    dpi.dpi_clock_freq_mhz = 27.777f;
    // A 240 MHz source divided by nine yields 26.667 MHz. Use APLL / 4
    // so the pixel clock and the one-lane RGB888 byte clock stay in step.
    constexpr uint32_t apll_target_hz = 111108000;
    uint32_t apll_actual_hz = 0;
    periph_rtc_apll_acquire();
    const auto apll_error = periph_rtc_apll_freq_set(apll_target_hz, &apll_actual_hz);
    const bool using_apll = apll_error == ESP_OK;
    if (using_apll) {
      dpi.dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_APLL;
      ESP_LOGI(tag, "DPI pixel clock %lu Hz from APLL / 4",
               static_cast<unsigned long>(apll_actual_hz / 4));
    } else {
      periph_rtc_apll_release();
      ESP_LOGW(tag, "DPI APLL unavailable: %s", esp_err_to_name(apll_error));
    }
    dpi.pixel_format = LCD_COLOR_PIXEL_FORMAT_RGB565;
    dpi.out_color_format = LCD_COLOR_FMT_RGB888;
    dpi.num_fbs = 3;
    dpi.video_timing.h_size = 800;
    dpi.video_timing.v_size = 480;
    dpi.video_timing.hsync_pulse_width = 2;
    dpi.video_timing.hsync_back_porch = 45;
    dpi.video_timing.hsync_front_porch = 59;
    dpi.video_timing.vsync_pulse_width = 2;
    dpi.video_timing.vsync_back_porch = 22;
    dpi.video_timing.vsync_front_porch = 7;
    error = esp_lcd_new_panel_dpi(bus, &dpi, panel);
    if (error == ESP_OK) {
      // The Pi 5 driver uses non-burst sync events for plain MODE_VIDEO.
      // ESP-IDF 5.5's DPI API unconditionally configures burst and frame ACK.
      mipi_dsi_host_ll_dpi_set_video_burst_type(host, MIPI_DSI_LL_VIDEO_NON_BURST_WITH_SYNC_EVENTS);
      mipi_dsi_host_ll_dpi_enable_frame_ack(host, false);
      error = esp_lcd_panel_init(*panel);
      if (error == ESP_OK)
        error = panel_register(panel_pwm_register, 255);
      if (error == ESP_OK) {
        ESP_LOGI(tag, "Panel controller acknowledged full backlight command");
        log_panel_register(panel_pwm_register);
        if (esp_lcd_dpi_panel_set_pattern(*panel, MIPI_DSI_PATTERN_BAR_VERTICAL) == ESP_OK) {
          ESP_LOGI(tag, "Showing DSI hardware color bars for eight seconds");
          vTaskDelay(pdMS_TO_TICKS(8000));
          esp_lcd_dpi_panel_set_pattern(*panel, MIPI_DSI_PATTERN_NONE);
        }
        return ESP_OK;
      }
      esp_lcd_panel_del(*panel);
      *panel = nullptr;
    }
    if (using_apll)
      periph_rtc_apll_release();
    esp_lcd_del_dsi_bus(bus);
  }
  esp_ldo_release_channel(phy_power);
  return error;
}

// Target positions are inset so all three are reachable on the glass.
static constexpr lv_point_t touch_targets[] = {{48, 48}, {751, 48}, {48, 431}};
static constexpr char touch_nvs_namespace[] = "wk_touch";
static constexpr char touch_nvs_key[] = "pi_cal_v2";
// FT5406 reports start at the gesture byte and include five contact records.
static constexpr uint8_t pi_touch_report_register = 0x01;

struct PiTouchReport {
  int64_t sample_us;
  esp_err_t error;
  uint8_t bytes[32];
};

struct PiTouchCalibration {
  bool swap_axes;
  int x_left, x_right, y_top, y_bottom;

  bool valid() const {
    return std::abs(x_right - x_left) >= 128 &&
           std::abs(y_bottom - y_top) >= 128;
  }

  lv_point_t map(lv_point_t raw) const {
    const int x = swap_axes ? raw.y : raw.x;
    const int y = swap_axes ? raw.x : raw.y;
    return {
        std::clamp(48 + (x - x_left) * 703 / (x_right - x_left), 0, 799),
        std::clamp(48 + (y - y_top) * 383 / (y_bottom - y_top), 0, 479)};
  }
};

struct PiTouch {
  i2c_master_dev_handle_t handle = nullptr;
  QueueHandle_t reports = nullptr;
  PiTouchCalibration calibration{};
  bool split_read = true;
  bool touching = false;
  bool have_point = false;
  lv_point_t last_raw{};
  lv_point_t active_raw{};
  uint8_t last_event = 3;
  uint8_t last_count = 0;
  int64_t release_after_us = 0;
  int64_t report_changed_us = 0;
  int64_t last_error_log_us = -1000000;
  int64_t last_delivery_log_us = 0;
  bool stale_contact = false;
  lv_point_t pair[2]{};
  bool pair_present = false;
  lv_obj_t *overlay = nullptr;
  lv_obj_t *target = nullptr;
  lv_obj_t *message = nullptr;
  lv_point_t samples[3]{};
  unsigned sample_count = 0;

  esp_err_t read(uint8_t reg, uint8_t *bytes, size_t size) const {
    if (!split_read)
      return i2c_master_transmit_receive(handle, &reg, 1, bytes, size, 20);
    const auto error = i2c_master_transmit(handle, &reg, 1, 20);
    if (error != ESP_OK)
      return error;
    esp_rom_delay_us(1000);
    return i2c_master_receive(handle, bytes, size, 20);
  }

  static void sample_task(void *context) {
    auto &state = *static_cast<PiTouch *>(context);
    for (;;) {
      PiTouchReport sample{};
      sample.error = state.read(pi_touch_report_register, sample.bytes, sizeof(sample.bytes));
      sample.sample_us = esp_timer_get_time();
      if (xQueueSend(state.reports, &sample, 0) != pdPASS) {
        PiTouchReport discarded;
        xQueueReceive(state.reports, &discarded, 0);
        xQueueSend(state.reports, &sample, 0);
      }
      vTaskDelay(pdMS_TO_TICKS(20));
    }
  }

  void close_calibration() {
    overlay = nullptr;
    calibration_pending.store(false);
  }

  void start_calibration() {
    overlay = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(overlay, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(overlay, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(overlay, 0, 0);
    lv_obj_set_style_border_width(overlay, 0, 0);
    lv_obj_set_style_radius(overlay, 0, 0);
    lv_obj_remove_flag(overlay, LV_OBJ_FLAG_SCROLLABLE);
    message = lv_label_create(overlay);
    lv_label_set_text(message, "Touch calibration\nTouch each +, then lift to advance");
    lv_obj_set_style_text_color(message, lv_color_white(), 0);
    lv_obj_set_style_text_align(message, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(message);
    target = lv_label_create(overlay);
    lv_label_set_text(target, "+");
    lv_obj_set_style_text_color(target, lv_color_white(), 0);
    move_target();
    lv_obj_add_event_cb(overlay, [](lv_event_t *event) {
      lv_obj_delete_async(lv_event_get_target_obj(event));
    }, LV_EVENT_SCREEN_UNLOADED, nullptr);
    lv_screen_load(overlay);
    calibration_pending.store(true);
    ESP_LOGI(panel_tag, "Touch calibration started; waiting for three targets");
  }

  void move_target() {
    const auto point = touch_targets[sample_count];
    lv_obj_update_layout(target);
    lv_obj_set_pos(target, point.x - lv_obj_get_width(target) / 2,
                   point.y - lv_obj_get_height(target) / 2);
  }

  void accept_sample() {
    ESP_LOGI(panel_tag, "Calibration target %u: raw %d,%d", sample_count + 1,
             samples[sample_count].x, samples[sample_count].y);
    if (++sample_count < 3) {
      move_target();
      return;
    }

    const auto [origin, right, bottom] = samples;
    const bool swap = std::abs(right.y - origin.y) > std::abs(right.x - origin.x);
    const auto x = [swap](lv_point_t p) { return swap ? p.y : p.x; };
    const auto y = [swap](lv_point_t p) { return swap ? p.x : p.y; };
    const PiTouchCalibration measured{swap, x(origin), x(right), y(origin), y(bottom)};
    if (!measured.valid() ||
        std::abs(x(bottom) - x(origin)) > std::abs(x(right) - x(origin)) / 5 ||
        std::abs(y(right) - y(origin)) > std::abs(y(bottom) - y(origin)) / 5) {
      ESP_LOGW(panel_tag, "Calibration taps were inconsistent; restarting");
      sample_count = 0;
      lv_label_set_text(message, "Touch calibration\nTry again. Touch the center of each +");
      move_target();
      return;
    }
    calibration = measured;
    nvs_handle_t storage;
    auto error = nvs_open(touch_nvs_namespace, NVS_READWRITE, &storage);
    if (error == ESP_OK) {
      error = nvs_set_blob(storage, touch_nvs_key, &calibration, sizeof(calibration));
      if (error == ESP_OK)
        error = nvs_commit(storage);
      nvs_close(storage);
    }
    ESP_LOGI(panel_tag, "Touch calibrated: swap %d, X %d to %d, Y %d to %d",
             swap, measured.x_left, measured.x_right, measured.y_top, measured.y_bottom);
    if (error != ESP_OK)
      ESP_LOGW(panel_tag, "Touch calibration save failed: %s", esp_err_to_name(error));
    close_calibration();
  }
};

static PiTouch pi_touch;

static bool pi_touch_pair(lv_point_t &first, lv_point_t &second) {
  if (!pi_touch.pair_present)
    return false;
  first = pi_touch.pair[0];
  second = pi_touch.pair[1];
  return true;
}

static esp_err_t register_pi_touch(lv_display_t *screen) {
  auto &touch = pi_touch;
  auto bus = bsp_i2c_get_handle();
  i2c_device_config_t config{};
  config.device_address = 0x38;
  config.scl_speed_hz = 100000;
  auto error = i2c_master_probe(bus, config.device_address, 50);
  if (error != ESP_OK)
    return error;

  error = i2c_master_bus_add_device(bus, &config, &touch.handle);
  if (error != ESP_OK)
    return error;
  constexpr uint8_t working_mode[] = {0x00, 0x00};
  error = i2c_master_transmit(touch.handle, working_mode, sizeof(working_mode), 20);
  vTaskDelay(1);
  PiTouchReport startup_report{};
  if (error == ESP_OK)
    error = touch.read(pi_touch_report_register, startup_report.bytes, sizeof(startup_report.bytes));
  if (error != ESP_OK) {
    touch.split_read = false;
    error = touch.read(pi_touch_report_register, startup_report.bytes, sizeof(startup_report.bytes));
  }
  if (error != ESP_OK) {
    i2c_master_bus_rm_device(touch.handle);
    touch.handle = nullptr;
    return error;
  }
  ESP_LOGI(panel_tag, "Touch controller 0x38 reporting via %s I2C reads",
           touch.split_read ? "split" : "combined");

  uint8_t model = 0;
  vTaskDelay(1);
  touch.read(0xa8, &model, 1);
  // Preserve the panel profile's orientation until the user calibrates.
  touch.calibration = {model == 0x59, 751, 48, 431, 48};
  nvs_handle_t storage;
  bool calibrated = false;
  if (nvs_open(touch_nvs_namespace, NVS_READONLY, &storage) == ESP_OK) {
    PiTouchCalibration saved{};
    size_t size = sizeof(saved);
    calibrated = nvs_get_blob(storage, touch_nvs_key, &saved, &size) == ESP_OK &&
                 size == sizeof(saved) && saved.valid();
    if (calibrated)
      touch.calibration = saved;
    nvs_close(storage);
  }
  auto *input = lv_indev_create();
  if (!input) {
    i2c_master_bus_rm_device(touch.handle);
    touch.handle = nullptr;
    return ESP_ERR_NO_MEM;
  }
  // Keep a few seconds of input while the display task completes a redraw.
  touch.reports = xQueueCreate(192, sizeof(PiTouchReport));
  if (!touch.reports || xTaskCreatePinnedToCore(PiTouch::sample_task, "pi_touch", 3072,
                                                &touch, ESP_LV_ADAPTER_DEFAULT_TASK_PRIORITY + 1,
                                                nullptr, display_core) != pdPASS) {
    if (touch.reports)
      vQueueDelete(touch.reports);
    lv_indev_delete(input);
    i2c_master_bus_rm_device(touch.handle);
    touch.handle = nullptr;
    return ESP_ERR_NO_MEM;
  }
  lv_indev_set_type(input, LV_INDEV_TYPE_POINTER);
  lv_indev_set_display(input, screen);
  lv_indev_set_user_data(input, &touch);
  lv_timer_set_period(lv_indev_get_read_timer(input), 20);
  if (!calibrated)
    touch.start_calibration();
  else
    ESP_LOGI(panel_tag, "Loaded touchscreen calibration from NVS");
  lv_indev_set_read_cb(input, [](lv_indev_t *device, lv_indev_data_t *data) {
    auto &state = *static_cast<PiTouch *>(lv_indev_get_user_data(device));
    data->state = LV_INDEV_STATE_RELEASED;
    if (state.touching && !state.overlay) {
      data->point = state.calibration.map(state.active_raw);
      data->state = LV_INDEV_STATE_PRESSED;
    }
    PiTouchReport report;
    if (xQueueReceive(state.reports, &report, 0) != pdPASS)
      return;

    const auto delivery_us = esp_timer_get_time();
    const auto age_ms = (delivery_us - report.sample_us) / 1000;
    if (age_ms > 200 && delivery_us - state.last_delivery_log_us > 5000000) {
      ESP_LOGW(panel_tag, "Queued touch report delayed %lld ms by the UI", age_ms);
      state.last_delivery_log_us = delivery_us;
    }
    data->timestamp = lv_tick_get() - static_cast<uint32_t>(age_ms);
    data->continue_reading = uxQueueMessagesWaiting(state.reports) != 0;
    const auto error = report.error;
    const auto status = report.bytes[1];
    const auto count = status & 0x0f;
    const auto *point = report.bytes + 2;
    data->state = LV_INDEV_STATE_RELEASED;
    const auto now = report.sample_us;
    if (error != ESP_OK && now - state.last_error_log_us >= 1000000) {
      ESP_LOGW(panel_tag, "Touch report read failed: %s", esp_err_to_name(error));
      state.last_error_log_us = now;
    }
    const char *release_reason = error == ESP_OK ? "no active contact" : "read interruption";
    if (error == ESP_OK) {
      const bool counted = count > 0 && count <= 5;
      const bool had_pair = state.pair_present;
      state.pair_present = false;
      if (counted) {
        unsigned active = 0;
        uint16_t ids = 0;
        for (int index = 0; index < count; ++index) {
          const auto *contact = report.bytes + 2 + 6 * index;
          const unsigned id = contact[2] >> 4;
          const auto event = contact[0] >> 6;
          if (id >= 10 || (ids & (1u << id)) || (event != 0 && event != 2))
            continue;
          ids |= 1u << id;
          if (!active)
            point = contact;
          if (active < 2)
            state.pair[active] = state.calibration.map({((contact[0] & 0x0f) << 8) | contact[1],
                                                         ((contact[2] & 0x0f) << 8) | contact[3]});
          ++active;
        }
        state.pair_present = active == 2 && !state.overlay;
      }
      if (state.pair_present && !had_pair)
        ESP_LOGI(panel_tag, "Two touch contacts detected, queue delay %lld ms", age_ms);
      const auto event = point[0] >> 6;
      const lv_point_t raw{((point[0] & 0x0f) << 8) | point[1],
                           ((point[2] & 0x0f) << 8) | point[3]};
      if (!state.have_point)
        ESP_LOGI(panel_tag, "Touch idle report: %02x / %02x %02x %02x %02x %02x %02x",
                 status, point[0], point[1], point[2], point[3], point[4], point[5]);
      const bool changed = state.have_point &&
                           (raw.x != state.last_raw.x || raw.y != state.last_raw.y);
      const bool new_report = !state.have_point || changed ||
                              event != state.last_event || count != state.last_count;
      if (new_report) {
        state.report_changed_us = now;
        state.stale_contact = false;
      }
      const bool valid_id = (point[2] >> 4) < 10;
      const bool contact = (event == 0 || event == 2) && valid_id;
      const bool fresh_release = event == 1 && valid_id && state.have_point &&
                                 (changed || state.last_event != 1);
      // The controller can keep returning its last nonempty report. Bound
      // a stationary contact and wait for new data before rearming it.
      if (contact && !state.pair_present && now - state.report_changed_us >= 650000 &&
          (state.overlay || event == 0)) {
        state.stale_contact = true;
        state.release_after_us = now;
        release_reason = "unchanged report";
      }
      if (contact && (counted || changed) && !state.stale_contact) {
        if (!state.touching) {
          ESP_LOGI(panel_tag, "Touch contact raw %d,%d, status 0x%02x, queue delay %lld ms",
                   raw.x, raw.y, status, age_ms);
          if (state.overlay) {
            state.samples[state.sample_count] = raw;
            lv_label_set_text(state.message, "Touch calibration\nLift to advance");
          }
        }
        state.touching = true;
        state.active_raw = raw;
        state.release_after_us = now + (counted ? 45000 : 160000);
      } else if (fresh_release) {
        release_reason = "controller release";
        if (state.touching) {
          state.release_after_us = now;
        } else if (state.overlay) {
          state.samples[state.sample_count] = raw;
          state.accept_sample();
        } else {
          // A short tap can begin and end between two report reads.
          state.active_raw = raw;
          state.touching = true;
          state.release_after_us = now + 1;
        }
      } else if (count == 0 && state.last_count > 0 && state.touching) {
        state.release_after_us = now;
      }
      state.last_raw = raw;
      state.last_event = event;
      state.last_count = count;
      state.have_point = true;
    }
    if (state.touching && now >= state.release_after_us) {
      state.touching = false;
      state.pair_present = false;
      ESP_LOGI(panel_tag, "Touch released (%s)", release_reason);
      if (state.overlay) {
        lv_label_set_text(state.message, "Touch calibration\nTouch each +, then lift to advance");
        state.accept_sample();
      }
    }
    if (state.touching && !state.overlay) {
      data->point = state.calibration.map(state.active_raw);
      data->state = LV_INDEV_STATE_PRESSED;
    }
  });
  return ESP_OK;
}
#endif
#endif

#if CONFIG_WK_ENABLE_DISPLAY
namespace {
struct RefreshTiming {
  int64_t refresh_start = 0, map_start = 0, flush_start = 0, wait_start = 0;
  int64_t map_us = 0, flush_us = 0, wait_us = 0, last_log = 0;
  unsigned map_draws = 0, flushes = 0;
};
RefreshTiming timing;

void time_map_draw(bool starting) {
  const auto now = esp_timer_get_time();
  if (starting) {
    timing.map_start = now;
  } else {
    timing.map_us += now - timing.map_start;
    ++timing.map_draws;
  }
}

void time_refresh(lv_event_t *event) {
  const auto now = esp_timer_get_time();
  switch (lv_event_get_code(event)) {
  case LV_EVENT_REFR_START:
    timing.refresh_start = now;
    timing.map_us = timing.flush_us = timing.wait_us = 0;
    timing.map_draws = timing.flushes = 0;
    break;
  case LV_EVENT_FLUSH_START:
    timing.flush_start = now;
    break;
  case LV_EVENT_FLUSH_FINISH:
    timing.flush_us += now - timing.flush_start;
    ++timing.flushes;
    break;
  case LV_EVENT_FLUSH_WAIT_START:
    timing.wait_start = now;
    break;
  case LV_EVENT_FLUSH_WAIT_FINISH:
    timing.wait_us += now - timing.wait_start;
    break;
  case LV_EVENT_REFR_READY: {
    const auto total = now - timing.refresh_start;
    if (timing.flushes && (total >= 100000 || now - timing.last_log >= 2000000)) {
      ESP_LOGI("weatherkit_ui", "core %d refresh %.1f ms, map draw callback %.1f ms (%u), flush callback %.1f ms (%u), flush wait %.1f ms",
               xPortGetCoreID(), total / 1000.0, timing.map_us / 1000.0, timing.map_draws,
               timing.flush_us / 1000.0, timing.flushes, timing.wait_us / 1000.0);
      timing.last_log = now;
    }
    break;
  }
  default:
    break;
  }
}
} // namespace

static esp_err_t init_display() {
  constexpr char tag[] = "weatherkit_display";
#if defined(WK_PI_DSI_LCD)
  ESP_RETURN_ON_ERROR(probe_pi_panel(), tag, "Pi panel controller did not respond");
#elif CONFIG_BSP_LCD_TYPE_480_800_4_INCH_A || CONFIG_BSP_LCD_TYPE_480_800_4_3_INCH_A
  // Check the panel's backlight controller before the BSP attempts a DSI
  // read. ESP-IDF 5.5.5 can wait indefinitely for a missing DSI reply.
  ESP_RETURN_ON_ERROR(bsp_i2c_init(), tag, "Display I2C init failed");
  ESP_RETURN_ON_ERROR(i2c_master_probe(bsp_i2c_get_handle(), 0x45, 50), tag,
                      "Display backlight controller did not respond");
#endif
  // The BSP convenience profile hardcodes enable_ppa_accel=false. Register
  // its panel and touch handles using the adapter's public profile instead.
  esp_lv_adapter_config_t adapter = ESP_LV_ADAPTER_DEFAULT_CONFIG();
  adapter.task_core_id = display_core;
  ESP_RETURN_ON_ERROR(esp_lv_adapter_init(&adapter), tag, "LVGL init failed");
  esp_lv_adapter_display_config_t display{};
  display.profile.interface = ESP_LV_ADAPTER_PANEL_IF_MIPI_DSI;
#if defined(WK_PI_DSI_LCD)
  ESP_RETURN_ON_ERROR(init_pi_panel(&display.panel), tag, "Pi DSI display initialization failed");
  display.profile.hor_res = 800;
  display.profile.ver_res = 480;
#else
  ESP_RETURN_ON_ERROR(bsp_display_new(nullptr, &display.panel, &display.panel_io),
                      tag, "Display initialization failed");
  display.profile.rotation = ESP_LV_ADAPTER_ROTATE_90;
  display.profile.hor_res = BSP_LCD_H_RES;
  display.profile.ver_res = BSP_LCD_V_RES;
#endif
  display.profile.buffer_height = 50;
  display.profile.use_psram = true;
#if CONFIG_LV_USE_PPA
  display.profile.enable_ppa_accel = true;
#endif
#if defined(WK_PI_DSI_LCD)
  // A map invalidation redraws the entire viewport. Rendering in 50-line
  // strips repeatedly walks all visible features before LVGL can read touch.
  display.tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_FULL;
#else
  display.tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL;
#endif
  auto *screen = esp_lv_adapter_register_display(&display);
  ESP_RETURN_ON_FALSE(screen, ESP_FAIL, tag, "LVGL display registration failed");
#if defined(WK_PI_DSI_LCD)
  lv_timer_set_period(lv_display_get_refr_timer(screen), 16);
#endif
  for (auto event : {LV_EVENT_REFR_START, LV_EVENT_REFR_READY, LV_EVENT_FLUSH_START,
                     LV_EVENT_FLUSH_FINISH, LV_EVENT_FLUSH_WAIT_START,
                     LV_EVENT_FLUSH_WAIT_FINISH})
    lv_display_add_event_cb(screen, time_refresh, event, nullptr);
#if defined(WK_PI_DSI_LCD)
  ESP_LOGI(tag, "Waveshare Pi DSI LCD: 800x480, single DSI lane");
  const auto touch_error = register_pi_touch(screen);
  if (touch_error != ESP_OK)
    ESP_LOGW(tag, "Pi panel touch unavailable: %s", esp_err_to_name(touch_error));
#else
  bsp_display_cfg_t board{};
  esp_lcd_touch_handle_t handle = nullptr;
  board.touch_flags.mirror_x = 1;
  board.touch_flags.swap_xy = 1;
  const auto touch_error = bsp_touch_new(&board, &handle);
  if (touch_error == ESP_OK) {
    esp_lv_adapter_touch_config_t touch =
        ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(screen, handle);
    if (!esp_lv_adapter_register_touch(&touch)) {
      ESP_LOGW(tag, "Touch registration failed; continuing without touch");
      esp_lcd_touch_del(handle);
    }
  } else {
    ESP_LOGW(tag, "Touch initialization failed: %s; continuing without touch",
             esp_err_to_name(touch_error));
  }
#endif
  return esp_lv_adapter_start();
}
#endif
bool start_display() {
#if CONFIG_WK_ENABLE_DISPLAY
  const auto error = init_display();
  if (error == ESP_OK)
    return true;
  ESP_LOGE("weatherkit_display", "Display unavailable: %s; running headless",
           esp_err_to_name(error));
#else
  ESP_LOGI("weatherkit_display", "Display disabled; running headless");
#endif
  return false;
}
PlatformUi platform_ui() {
  return {[](int b) {
#if defined(WK_PI_DSI_LCD)
            ESP_ERROR_CHECK_WITHOUT_ABORT(panel_register(panel_pwm_register, b * 255 / 100));
#else
            ESP_ERROR_CHECK_WITHOUT_ABORT(bsp_display_brightness_set(b));
#endif
          },
          [] {
            return std::string("Free internal heap  ") +
                   std::to_string(heap_caps_get_free_size(MALLOC_CAP_INTERNAL |
                                                          MALLOC_CAP_8BIT) /
                                  1024) +
                   " KiB     Free PSRAM  " +
                   std::to_string(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) /
                                  1024) +
                   " KiB";
          },
#if CONFIG_WK_ENABLE_DISPLAY
          time_map_draw,
#if defined(WK_PI_DSI_LCD)
          pi_touch_pair,
#endif
#endif
#if !CONFIG_WK_ENABLE_DISPLAY
          nullptr, nullptr,
#elif !defined(WK_PI_DSI_LCD)
          nullptr,
#endif
          {[](size_t alignment, size_t bytes) {
             return heap_caps_aligned_alloc(alignment, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
           },
           [](void (*run)(void *), void *context) {
             struct Worker { void (*run)(void *); void *context; };
             auto *worker = new (std::nothrow) Worker{run, context};
             if (!worker) return false;
             if (xTaskCreatePinnedToCore([](void *arg) {
                   std::unique_ptr<Worker> worker(static_cast<Worker *>(arg));
                   const auto fn = worker->run;
                   void *context = worker->context;
                   worker.reset();
                   fn(context);
                   vTaskDelete(nullptr);
                 }, "map_cache", 12288, worker, 4, nullptr, 1) == pdPASS)
               return true;
             delete worker;
             return false;
           },
           esp_timer_get_time,
           [](unsigned count, double ms) { ESP_LOGI("weatherkit_map", "cache %u vectors %.1f ms", count, ms); }}
  };
}
bool lock_display() { return bsp_display_lock(40) == ESP_OK; }
void unlock_display() { bsp_display_unlock(); }
} // namespace wk
