#pragma once
#include "IGpsDriver.hpp"
#include <array>
#include <cstddef>
namespace wk {
struct Fletcher8 {
  uint8_t a{}, b{};
  void add(uint8_t v) {
    a += v;
    b += a;
  }
};
struct GpsSignals {
  uint8_t reported{}, tracked{}, strongest_cno{};
};
struct GpsRf {
  uint16_t noise{}, agc{};
  uint8_t antenna{}, antenna_power{}, interference{};
};
class UbxParser {
  // NAV-SAT has an 8-byte header and up to 255 twelve-byte records.
  std::array<uint8_t, 8 + 255 * 12> payload{};
  unsigned state = 0, used = 0, length = 0;
  uint8_t cls = 0, id = 0;
  Fletcher8 sum{};
  GpsFix latest{};
  int configAck = 0;
  bool received = false;
  void publish();
  void publishSignals();
  void publishRf();

public:
  // Accept arbitrarily fragmented or concatenated UBX frames.
  bool feed(uint8_t byte);
  int valsetAck() const { return configAck; }
  uint32_t nav_frames{}, signal_frames{}, rf_frames{};
  GpsSignals signals{};
  GpsRf rf{};
  bool fix(GpsFix &out) const {
    if (!received)
      return false;
    out = latest;
    return true;
  }
};
} // namespace wk
