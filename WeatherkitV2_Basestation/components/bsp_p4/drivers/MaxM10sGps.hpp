#pragma once
#include "board_pins.hpp"
#include "hal/Ubx.hpp"
#include <atomic>
namespace wk {
class MaxM10sGps final : public IGpsDriver {
  i2c_master_bus_handle_t bus = nullptr;
  i2c_master_dev_handle_t device = nullptr;
  std::atomic<PpsCallback> callback{nullptr};
  UbxParser parser;
  bool attached = false;
  static void IRAM_ATTR edge(void *);

public:
  ~MaxM10sGps() override;
  bool init() override;
  bool poll() override;
  bool getLatestFix(GpsFix &out) const override { return parser.fix(out); }
  void setPpsCallback(PpsCallback cb) override { callback.store(cb); }
};
} // namespace wk
