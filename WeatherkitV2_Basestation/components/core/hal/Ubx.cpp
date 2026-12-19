#include "Ubx.hpp"
#include <algorithm>
namespace wk {
bool UbxParser::feed(uint8_t b) {
  switch (state) {
  case 0:
    if (b == 0xb5)
      state = 1;
    break;
  case 1:
    state = b == 0x62 ? 2 : b == 0xb5 ? 1 : 0;
    sum = {};
    used = 0;
    break;
  case 2:
    cls = b;
    sum.add(b);
    ++state;
    break;
  case 3:
    id = b;
    sum.add(b);
    ++state;
    break;
  case 4:
    length = b;
    sum.add(b);
    ++state;
    break;
  case 5:
    length |= unsigned(b) << 8;
    sum.add(b);
    state = length > 4096 ? 0 : length ? 6 : 7;
    break;
  case 6:
    if (used < payload.size())
      payload[used] = b;
    sum.add(b);
    if (++used == length)
      ++state;
    break;
  case 7:
    state = b == sum.a ? 8 : b == 0xb5 ? 1 : 0;
    break;
  case 8:
    state = 0;
    if (b != sum.b) {
      if (b == 0xb5)
        state = 1;
      break;
    }
    if (cls == 5 && id <= 1 && length == 2 && payload[0] == 6 &&
        payload[1] == 0x8a)
      configAck = id ? 1 : -1;
    if (cls == 1 && id == 7 && length == 92) {
      publish();
      received = true;
      ++nav_frames;
      return true;
    }
    if (cls == 1 && id == 0x35 && length >= 8)
      publishSignals();
    if (cls == 0x0a && id == 0x38 && length >= 28)
      publishRf();
    break;
  }
  return false;
}
void UbxParser::publish() {
  auto u32 = [&](unsigned i) {
    return uint32_t(payload[i]) | (uint32_t(payload[i + 1]) << 8) |
           (uint32_t(payload[i + 2]) << 16) | (uint32_t(payload[i + 3]) << 24);
  };
  auto signed32 = [&](unsigned i) -> int64_t {
    auto n = u32(i);
    return n >= 0x80000000u ? int64_t(n) - 0x100000000ll : n;
  };
  latest = {};
  latest.fix_type = payload[20];
  latest.num_sv = payload[23];
  latest.time_acc_ns = u32(12);
  latest.lon = signed32(24) * 1e-7;
  latest.lat = signed32(28) * 1e-7;
  latest.altitude_m = signed32(36) * .001;
  latest.horizontal_accuracy_mm = u32(40);
  latest.valid =
      (payload[21] & 1) && !(payload[78] & 1) && latest.fix_type >= 2 &&
      latest.fix_type <= 4 && latest.lat >= -90 && latest.lat <= 90 &&
      latest.lon >= -180 && latest.lon <= 180;
  int year = payload[4] + 256 * payload[5], month = payload[6],
      day = payload[7];
  if ((payload[11] & 3) == 3 && year >= 1970 && month >= 1 && month <= 12 &&
      day >= 1 && day <= 31 && payload[8] < 24 && payload[9] < 60 &&
      payload[10] <= 60) {
    // Gregorian civil date to Unix epoch days (March-based years).
    year -= month <= 2;
    int era = year / 400, y = year % 400;
    int days = era * 146097 + y * 365 + y / 4 - y / 100 +
               (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1 -
               719468;
    latest.utc_timestamp_s = int64_t(days) * 86400 + payload[8] * 3600 +
                             payload[9] * 60 + payload[10];
  }
}

void UbxParser::publishSignals() {
  const auto count = payload[5];
  if (payload[4] != 1 || length != 8u + count * 12u)
    return;
  signals = {};
  signals.reported = count;
  for (size_t i = 8; i < length; i += 12) {
    if ((payload[i + 8] & 7) >= 4)
      ++signals.tracked;
    signals.strongest_cno = std::max(signals.strongest_cno, payload[i + 2]);
  }
  ++signal_frames;
}

void UbxParser::publishRf() {
  if (payload[0] != 0 || length != 4u + payload[1] * 24u)
    return;
  // MAX-M10N uses L1. The first block also covers older firmware without band IDs.
  auto u16 = [&](size_t i) {
    return uint16_t(payload[i] | (unsigned(payload[i + 1]) << 8));
  };
  rf = {u16(16), u16(18), payload[6], payload[7], payload[20]};
  ++rf_frames;
}
} // namespace wk
