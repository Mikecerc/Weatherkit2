#include "drivers/GatewayFeed.hpp"
#include "drivers/LoRaMeshGateway.hpp"
#include "drivers/MaxM10nGps.hpp"
#include "drivers/MaxM10sGps.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mock.hpp"
#include "nvs_flash.h"
#include "p4.hpp"

#if CONFIG_WK_USE_M10N_UART
namespace {
void run_uart_gps(void *context) {
  auto &backend = *static_cast<wk::GatewayFeed *>(context);
  static wk::MaxM10nGps gps;
  gps.setPpsCallback(wk::LoRaMeshGateway::ppsFromIsr);
  const wk::GpsDebug starting{};
  backend.publish(esp_timer_get_time() / 1000, nullptr, &starting);
  while (!gps.init()) {
    backend.publish(esp_timer_get_time() / 1000, nullptr, &gps.debug());
    vTaskDelay(pdMS_TO_TICKS(5000));
  }
  wk::Time next_log = 0;
  for (;;) {
    wk::GpsFix fix;
    const bool updated = gps.poll() && gps.getLatestFix(fix);
    const wk::Time now = esp_timer_get_time() / 1000;
    const auto &d = gps.debug();
    backend.publish(now, updated ? &fix : nullptr, &d);
    if (d.rf_frames && d.sat_frames && now >= next_log) {
      ESP_LOGI("gps_debug",
               "NAV %u (age %llu ms), type %u, used %u, tracked %u/%u, "
               "best C/N0 %u dB-Hz, RF noise %u, AGC %u, antenna %u power %u, "
               "CW %u, PPS %u",
               d.nav_frames, static_cast<unsigned long long>(now - d.nav_at),
               d.fix_type, gps.getLatestFix(fix) ? unsigned(fix.num_sv) : 0,
               d.tracked, d.reported, d.strongest_cno, d.noise, d.agc,
               d.antenna, d.antenna_power, d.interference, d.pulses);
      next_log = now + 5000;
    }
    vTaskDelay(1);
  }
}
} // namespace
#endif

extern "C" void app_main() {
  const auto settings_error = nvs_flash_init();
  if (settings_error != ESP_OK)
    ESP_LOGW("weatherkit", "Settings storage unavailable: %s",
             esp_err_to_name(settings_error));
  static wk::MockBackend mock;
  static wk::NvsStore settings;
  wk::INetworkControlProvider *mesh_control = nullptr;
#if !CONFIG_WK_USE_MOCK_HARDWARE || CONFIG_WK_USE_M10N_UART
  static wk::GatewayFeed backend{30000, 60000};
#else
  auto &backend = mock;
#endif
#if !CONFIG_WK_USE_MOCK_HARDWARE
  static wk::LoRaMeshGateway mesh;
  wk::AppSettings persisted;
  settings.load(persisted);
  mesh_control = &mesh;
  if (!mesh.start(backend, persisted))
    ESP_LOGE("weatherkit", "Unable to start LoRa mesh gateway task");
#endif
#if CONFIG_WK_USE_M10N_UART
  // Start receiving fixes and PPS while the panel is still initializing.
  if (xTaskCreatePinnedToCore(run_uart_gps, "uart_gps", 8192, &backend, 1, nullptr,
                             CONFIG_ESP_MAIN_TASK_AFFINITY) != pdPASS) {
    ESP_LOGE("weatherkit", "Unable to start UART GPS task");
    wk::GpsDebug offline;
    offline.available = true;
    backend.publish(esp_timer_get_time() / 1000, nullptr, &offline);
  }
#endif
  const bool display_ready = wk::start_display();
  static wk::Partition vector_store("map_vectors");
  static wk::VectorMap vectors;
  if (!vectors.open(vector_store))
    ESP_LOGW("weatherkit", "Missing or invalid vectors.pak");
  else
    ESP_LOGI("weatherkit", "Vector archive loaded in %u reads. Bulk records in PSRAM: %s",
             vector_store.read_count(), vectors.storage_in_psram() ? "yes" : "no");
#if !CONFIG_WK_USE_MOCK_HARDWARE && !CONFIG_WK_USE_M10N_UART
  static wk::MaxM10sGps gps;
  gps.setPpsCallback(wk::LoRaMeshGateway::ppsFromIsr);
  const bool gps_ready = gps.init();
  if (!gps_ready)
    ESP_LOGW("weatherkit", "GPS initialization failed");
#endif
  bool ui_started = false;
  const auto start_ui = [&] {
    if (!display_ready || ui_started || wk::touch_calibration_pending())
      return;
    static wk::HardwareScaler scaler;
    if (!wk::lock_display())
      return;
    static wk::App ui(backend, backend, &mock, settings, wk::platform_ui(),
                      scaler, vectors, mesh_control);
    wk::unlock_display();
    ui_started = true;
  };
  start_ui();
  ESP_LOGI("weatherkit", "Base station started (%s)",
           display_ready ? "local display" : "headless");
  auto previous = esp_timer_get_time() / 1000;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(40));
    start_ui();
    auto now = esp_timer_get_time() / 1000;
    mock.advance(now - previous);
    previous = now;
#if !CONFIG_WK_USE_MOCK_HARDWARE || CONFIG_WK_USE_M10N_UART
    backend.refreshOnlineStates(now);
#endif
#if !CONFIG_WK_USE_MOCK_HARDWARE
    mesh.publishDebug(backend);
#endif
#if !CONFIG_WK_USE_MOCK_HARDWARE && !CONFIG_WK_USE_M10N_UART
    wk::GpsFix fix;
    const bool updated = gps_ready && gps.poll() && gps.getLatestFix(fix);
    backend.publish(now, updated ? &fix : nullptr);
#endif
  }
}
