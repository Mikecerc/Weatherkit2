#pragma once
#include "esp_attr.h"
#include "hal/Ubx.hpp"
#include "weather.hpp"
#include <atomic>

namespace wk {
class MaxM10nGps final : public IGpsDriver {
  UbxParser parser;
  std::atomic<PpsCallback> callback{nullptr};
  std::atomic<unsigned> pulseCount{0};
  GpsDebug status{};
  Time nextPoll = 0;
  bool uartInstalled = false;
  bool ppsAttached = false;
  bool ppsReported = false;
  bool hadFix = false;

  static void IRAM_ATTR edge(void *);
  bool configure();
  void close();

public:
  ~MaxM10nGps() override;
  bool init() override;
  bool poll() override;
  const GpsDebug &debug() const { return status; }
  bool getLatestFix(GpsFix &out) const override { return parser.fix(out); }
  void setPpsCallback(PpsCallback cb) override { callback.store(cb); }
};
} // namespace wk
