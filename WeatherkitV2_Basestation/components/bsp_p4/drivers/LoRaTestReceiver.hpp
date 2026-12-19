#pragma once

#include "GatewayFeed.hpp"
#include "hal/IRadioPhy.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace wk {

// Standalone LoRa continuous-RX test driver operating directly on IRadioPhy
// without the LoRa-ULP mesh stack.
class LoRaTestReceiver {
public:
  bool start(IRadioPhy &radio, GatewayFeed &feed);

private:
  static void IRAM_ATTR onDio1Isr();
  static void taskEntry(void *context);
  void run();

  IRadioPhy *radio_{nullptr};
  GatewayFeed *feed_{nullptr};
  TaskHandle_t task_{nullptr};
};

} // namespace wk
