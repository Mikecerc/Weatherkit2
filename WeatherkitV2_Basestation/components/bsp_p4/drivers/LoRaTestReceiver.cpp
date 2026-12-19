#include "LoRaTestReceiver.hpp"

#include "esp_log.h"
#include "esp_timer.h"
#include "hal/LoRaTestPacket.hpp"

#include <array>
#include <atomic>

namespace wk {
namespace {

constexpr char kTag[] = "lora_rx";
constexpr uint16_t kIrqRxDone = 0x0002u;
constexpr uint16_t kIrqHeaderErr = 0x0020u;
constexpr uint16_t kIrqCrcErr = 0x0040u;
constexpr uint16_t kIrqTimeout = 0x0200u;

std::atomic<TaskHandle_t> gRxTask{nullptr};

} // namespace

void IRAM_ATTR LoRaTestReceiver::onDio1Isr() {
  TaskHandle_t task = gRxTask.load(std::memory_order_relaxed);
  if (task != nullptr) {
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(task, &wake);
    portYIELD_FROM_ISR(wake);
  }
}

bool LoRaTestReceiver::start(IRadioPhy &radio, GatewayFeed &feed) {
  if (task_ != nullptr) {
    return false;
  }
  radio_ = &radio;
  feed_ = &feed;
  const BaseType_t created = xTaskCreatePinnedToCore(
      taskEntry, "lora_rx", 4096, this, 2, &task_, 0);
  if (created != pdPASS) {
    task_ = nullptr;
    return false;
  }
  return true;
}

void LoRaTestReceiver::taskEntry(void *context) {
  static_cast<LoRaTestReceiver *>(context)->run();
  vTaskDelete(nullptr);
}

void LoRaTestReceiver::run() {
  const LoRaConfig config{};
  for (auto status = radio_->configureLoRa(config); status != PhyStatus::Ok;
       status = radio_->configureLoRa(config)) {
    ESP_LOGW(kTag, "Failed to configure LoRa test RX parameters (%d)",
             static_cast<int>(status));
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  gRxTask.store(xTaskGetCurrentTaskHandle(), std::memory_order_relaxed);
  radio_->setIrqCallback(onDio1Isr);

  auto armRx = [this]() {
    const auto st = radio_->startReceiveAsync(0);
    if (st != PhyStatus::Ok) {
      ESP_LOGW(kTag, "startReceiveAsync failed (%d)", static_cast<int>(st));
      return false;
    }
    return true;
  };

  bool listening = false;
  uint32_t rxCount = 0;
  uint32_t errCount = 0;
  std::array<uint8_t, 255> buffer{};

  for (;;) {
    if (!listening) {
      listening = armRx();
      if (!listening) {
        feed_->refreshOnlineStates(static_cast<Time>(esp_timer_get_time() / 1000));
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }
      ESP_LOGI(kTag, "LoRa test receiver listening at %lu Hz (SF%u, BW %lu Hz)",
               static_cast<unsigned long>(config.frequency_hz),
               static_cast<unsigned>(config.sf),
               static_cast<unsigned long>(config.bandwidth_hz));
    }
    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
    const Time now = static_cast<Time>(esp_timer_get_time() / 1000);

    uint16_t flags = 0;
    const auto evStatus = radio_->readEvent(flags);
    if (evStatus != PhyStatus::Ok) {
      ESP_LOGW(kTag, "readEvent failed (%d); re-arming RX", static_cast<int>(evStatus));
      listening = false;
      feed_->refreshOnlineStates(now);
      continue;
    }

    if (flags != 0) {
      if ((flags & (kIrqCrcErr | kIrqHeaderErr)) != 0u) {
        ++errCount;
        ESP_LOGW(kTag, "LoRa RX packet error flags=0x%04x (errors=%lu)",
                 flags, static_cast<unsigned long>(errCount));
      } else if ((flags & kIrqRxDone) != 0u) {
        RadioPacket meta{};
        const auto pktStatus = radio_->readPacket(buffer.data(), buffer.size(), meta);
        if (pktStatus == PhyStatus::Ok) {
          LoRaTestPacket decoded{};
          if (decodeLoRaTestPacket(buffer.data(), meta.size, decoded)) {
            ++rxCount;
            feed_->publishRemotePacket(now, decoded, meta.rssi_dbm, meta.snr_db);
            if (rxCount == 1u || (rxCount % 10u) == 0u) {
              ESP_LOGI(kTag,
                       "RX #%lu from STN-%03u seq=%lu RSSI=%.1f dBm SNR=%.1f dB "
                       "T=%.2fC RH=%.2f%% GPS=%s fix=%u sats=%u/%u/%u",
                       static_cast<unsigned long>(rxCount),
                       static_cast<unsigned>(decoded.stationId),
                       static_cast<unsigned long>(decoded.sequence),
                       meta.rssi_dbm, meta.snr_db,
                       decoded.tempCentiC / 100.0,
                       decoded.humidityCentiPct / 100.0,
                       decoded.gpsOnline() ? "on" : "off",
                       static_cast<unsigned>(decoded.gpsFixType),
                       static_cast<unsigned>(decoded.gpsSatsUsed),
                       static_cast<unsigned>(decoded.gpsSatsTracked),
                       static_cast<unsigned>(decoded.gpsSatsVisible));
            }
          } else {
            ESP_LOGW(kTag, "Ignored non-test LoRa frame (%u bytes)",
                     static_cast<unsigned>(meta.size));
          }
        } else {
          ESP_LOGW(kTag, "readPacket failed (%d); re-arming RX",
                   static_cast<int>(pktStatus));
          listening = false;
        }
      }

      if ((flags & kIrqTimeout) != 0u) {
        listening = false;
      }
    }

    feed_->refreshOnlineStates(now);
  }
}

} // namespace wk
