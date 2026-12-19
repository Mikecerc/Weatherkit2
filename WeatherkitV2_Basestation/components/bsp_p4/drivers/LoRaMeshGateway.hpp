#pragma once
#include "weather.hpp"

namespace wk {
class GatewayFeed;

class LoRaMeshGateway final : public INetworkControlProvider {
public:
  bool start(GatewayFeed &feed, const NetworkSettings &settings);
  bool setDiscoveryIntervalSeconds(uint16_t) override;
  bool setEmptyMeshDiscoveryIntervalSeconds(uint16_t) override;
  bool setEmptyMeshDoublePulse(bool) override;
  bool setPeer1PpsHoldoverSeconds(uint16_t) override;
  bool triggerNetworkDiscoveryPulse() override;
  NetworkControlSnapshot getNetworkControlSnapshot() const override;
  void publishDebug(GatewayFeed &feed) const;
  static void ppsFromIsr(uint64_t timestamp_us);

private:
  GatewayFeed *feed_ = nullptr;
  NetworkSettings boot_settings_;
  static void run(void *context);
};
} // namespace wk
