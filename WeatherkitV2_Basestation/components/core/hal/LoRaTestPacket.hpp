#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace wk {

struct LoRaTestPacket {
  static constexpr uint8_t kMagic0 = 'W';
  static constexpr uint8_t kMagic1 = 'T';
  static constexpr uint8_t kVersion = 2;
  static constexpr size_t kLegacyEncodedSize = 44;
  static constexpr size_t kEncodedSize = 44;

  static constexpr uint8_t kFlagTempValid = 1u << 0u;
  static constexpr uint8_t kFlagHumidityValid = 1u << 1u;
  static constexpr uint8_t kFlagGpsOnline = 1u << 2u;
  static constexpr uint8_t kFlagGpsPosValid = 1u << 3u;
  static constexpr uint8_t kFlagGpsNavFresh = 1u << 4u;
  static constexpr uint8_t kFlagGpsPpsActive = 1u << 5u;
  static constexpr uint8_t kFlagGpsSatValid = 1u << 6u;
  static constexpr uint8_t kFlagPressureValid = 1u << 7u;

  uint8_t flags{};
  uint16_t stationId{};
  uint32_t sequence{};
  int8_t txPowerDbm{};
  int16_t tempCentiC{};
  uint16_t humidityCentiPct{};
  uint32_t pressurePa{};
  uint8_t gpsFixType{};
  uint8_t gpsSatsUsed{};
  uint8_t gpsSatsTracked{};
  uint8_t gpsSatsVisible{};
  uint8_t gpsStrongestCno{};
  int32_t gpsLatE7{};
  int32_t gpsLonE7{};
  int32_t gpsAltMslMm{};
  uint32_t gpsHAccMm{};
  uint16_t gpsNavFrames{};
  uint16_t gpsPpsCount{};
  uint32_t gpsVAccMm{};
  uint16_t gpsPDopCenti{};
  uint8_t gpsValidityFlags{};
  bool gpsDiagnosticsAvailable{};

  bool tempValid() const { return (flags & kFlagTempValid) != 0; }
  bool humidityValid() const { return (flags & kFlagHumidityValid) != 0; }
  bool gpsOnline() const { return (flags & kFlagGpsOnline) != 0; }
  bool gpsPosValid() const { return (flags & kFlagGpsPosValid) != 0; }
  bool gpsNavFresh() const { return (flags & kFlagGpsNavFresh) != 0; }
  bool gpsPpsActive() const { return (flags & kFlagGpsPpsActive) != 0; }
  bool gpsSatValid() const { return (flags & kFlagGpsSatValid) != 0; }
  bool pressureValid() const { return (flags & kFlagPressureValid) != 0; }
};

inline void encodeLoRaTestPacket(const LoRaTestPacket &pkt,
                                 std::array<uint8_t, LoRaTestPacket::kEncodedSize> &out) {
  auto putU16 = [&](size_t offset, uint16_t v) {
    out[offset] = static_cast<uint8_t>(v & 0xffu);
    out[offset + 1] = static_cast<uint8_t>((v >> 8u) & 0xffu);
  };
  auto putU32 = [&](size_t offset, uint32_t v) {
    out[offset] = static_cast<uint8_t>(v & 0xffu);
    out[offset + 1] = static_cast<uint8_t>((v >> 8u) & 0xffu);
    out[offset + 2] = static_cast<uint8_t>((v >> 16u) & 0xffu);
    out[offset + 3] = static_cast<uint8_t>((v >> 24u) & 0xffu);
  };
  auto putU24 = [&](size_t offset, uint32_t v) {
    putU16(offset, static_cast<uint16_t>(v));
    out[offset + 2] = static_cast<uint8_t>(v >> 16u);
  };
  auto accuracyDm = [](uint32_t mm) {
    return static_cast<uint16_t>(mm >= 6553500u ? 65535u : (mm + 50u) / 100u);
  };

  out[0] = LoRaTestPacket::kMagic0;
  out[1] = LoRaTestPacket::kMagic1;
  out[2] = LoRaTestPacket::kVersion;
  out[3] = pkt.flags;
  putU16(4, pkt.stationId);
  putU32(6, pkt.sequence);
  out[10] = static_cast<uint8_t>(pkt.txPowerDbm);
  putU16(11, static_cast<uint16_t>(pkt.tempCentiC));
  putU16(13, pkt.humidityCentiPct);
  // Version 2 preserves the previous 44-byte packet length and mesh timing.
  putU24(15, pkt.pressurePa > 0xffffffu ? 0xffffffu : pkt.pressurePa);
  out[18] = (pkt.gpsFixType & 7u) | ((pkt.gpsValidityFlags & 3u) << 3u);
  out[19] = pkt.gpsSatsUsed;
  out[20] = pkt.gpsSatsTracked;
  out[21] = pkt.gpsSatsVisible;
  out[22] = pkt.gpsStrongestCno;
  putU32(23, static_cast<uint32_t>(pkt.gpsLatE7));
  putU32(27, static_cast<uint32_t>(pkt.gpsLonE7));
  const auto altitudeCm = pkt.gpsAltMslMm / 10;
  putU24(31, static_cast<uint32_t>(altitudeCm < -8388608 ? -8388608 : altitudeCm > 8388607 ? 8388607 : altitudeCm));
  putU16(34, accuracyDm(pkt.gpsHAccMm));
  putU16(36, accuracyDm(pkt.gpsVAccMm));
  putU16(38, pkt.gpsPDopCenti);
  putU16(40, pkt.gpsNavFrames);
  putU16(42, pkt.gpsPpsCount);
}

inline bool decodeLoRaTestPacket(const uint8_t *data, size_t len, LoRaTestPacket &out) {
  if (!data || len != LoRaTestPacket::kEncodedSize ||
      data[0] != LoRaTestPacket::kMagic0 || data[1] != LoRaTestPacket::kMagic1 ||
      (data[2] != 1 && data[2] != LoRaTestPacket::kVersion)) {
    return false;
  }

  auto getU16 = [&](size_t offset) -> uint16_t {
    return static_cast<uint16_t>(data[offset]) |
           (static_cast<uint16_t>(data[offset + 1]) << 8u);
  };
  auto getU32 = [&](size_t offset) -> uint32_t {
    return static_cast<uint32_t>(data[offset]) |
           (static_cast<uint32_t>(data[offset + 1]) << 8u) |
           (static_cast<uint32_t>(data[offset + 2]) << 16u) |
           (static_cast<uint32_t>(data[offset + 3]) << 24u);
  };
  auto getU24 = [&](size_t offset) -> uint32_t {
    return getU16(offset) | (static_cast<uint32_t>(data[offset + 2]) << 16u);
  };
  auto getI16 = [&](size_t offset) -> int16_t {
    const uint16_t v = getU16(offset);
    return (v & 0x8000u) == 0u ? static_cast<int16_t>(v)
                               : static_cast<int16_t>(-1 - static_cast<int16_t>(~v));
  };
  auto getI32 = [&](size_t offset) -> int32_t {
    const uint32_t v = getU32(offset);
    return (v & 0x80000000u) == 0u ? static_cast<int32_t>(v)
                                   : static_cast<int32_t>(-1 - static_cast<int32_t>(~v));
  };

  out = {};
  out.flags = data[3];
  out.stationId = getU16(4);
  out.sequence = getU32(6);
  out.txPowerDbm = data[10] < 128u ? static_cast<int8_t>(data[10])
                                   : static_cast<int8_t>(static_cast<int>(data[10]) - 256);
  out.tempCentiC = getI16(11);
  out.humidityCentiPct = getU16(13);
  out.gpsNavFrames = getU16(40);
  out.gpsPpsCount = getU16(42);
  if (data[2] == LoRaTestPacket::kVersion) {
    out.pressurePa = getU24(15);
    out.gpsFixType = data[18] & 7u;
    out.gpsValidityFlags = (data[18] >> 3u) & 3u;
    out.gpsSatsUsed = data[19];
    out.gpsSatsTracked = data[20];
    out.gpsSatsVisible = data[21];
    out.gpsStrongestCno = data[22];
    out.gpsLatE7 = getI32(23);
    out.gpsLonE7 = getI32(27);
    const auto altitude = getU24(31);
    const auto altitudeCm = altitude & 0x800000u ? static_cast<int32_t>(altitude) - 0x1000000 : static_cast<int32_t>(altitude);
    out.gpsAltMslMm = altitudeCm * 10;
    out.gpsHAccMm = getU16(34) * 100u;
    out.gpsVAccMm = getU16(36) * 100u;
    out.gpsPDopCenti = getU16(38);
    out.gpsDiagnosticsAvailable = out.gpsNavFresh();
  } else {
    out.pressurePa = getU32(15);
    out.gpsFixType = data[19];
    out.gpsSatsUsed = data[20];
    out.gpsSatsTracked = data[21];
    out.gpsSatsVisible = data[22];
    out.gpsStrongestCno = data[23];
    out.gpsLatE7 = getI32(24);
    out.gpsLonE7 = getI32(28);
    out.gpsAltMslMm = getI32(32);
    out.gpsHAccMm = getU32(36);
  }
  return true;
}

} // namespace wk
