#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace wk {

struct LoRaTestPacket {
    static constexpr std::uint8_t kMagic0 = 'W';
    static constexpr std::uint8_t kMagic1 = 'T';
    static constexpr std::uint8_t kVersion = 2;
    static constexpr std::size_t kEncodedSize = 44;

    static constexpr std::uint8_t kFlagTempValid = 1U << 0U;
    static constexpr std::uint8_t kFlagHumidityValid = 1U << 1U;
    static constexpr std::uint8_t kFlagGpsOnline = 1U << 2U;
    static constexpr std::uint8_t kFlagGpsPosValid = 1U << 3U;
    static constexpr std::uint8_t kFlagGpsNavFresh = 1U << 4U;
    static constexpr std::uint8_t kFlagGpsPpsActive = 1U << 5U;
    static constexpr std::uint8_t kFlagGpsSatValid = 1U << 6U;
    static constexpr std::uint8_t kFlagPressureValid = 1U << 7U;

    std::uint8_t flags{};
    std::uint16_t stationId{};
    std::uint32_t sequence{};
    std::int8_t txPowerDbm{};
    std::int16_t tempCentiC{};
    std::uint16_t humidityCentiPct{};
    std::uint32_t pressurePa{};
    std::uint8_t gpsFixType{};
    std::uint8_t gpsSatsUsed{};
    std::uint8_t gpsSatsTracked{};
    std::uint8_t gpsSatsVisible{};
    std::uint8_t gpsStrongestCno{};
    std::int32_t gpsLatE7{};
    std::int32_t gpsLonE7{};
    std::int32_t gpsAltMslMm{};
    std::uint32_t gpsHAccMm{};
    std::uint16_t gpsNavFrames{};
    std::uint16_t gpsPpsCount{};
    std::uint32_t gpsVAccMm{};
    std::uint16_t gpsPDopCenti{};
    std::uint8_t gpsValidityFlags{};
};

template <std::size_t N>
inline void encodeLoRaTestPacket(const LoRaTestPacket& pkt,
                                 std::array<std::uint8_t, N>& out) noexcept {
    static_assert(N >= LoRaTestPacket::kEncodedSize);
    auto putU16 = [&](std::size_t offset, std::uint16_t v) {
        out[offset] = static_cast<std::uint8_t>(v & 0xFFU);
        out[offset + 1] = static_cast<std::uint8_t>((v >> 8U) & 0xFFU);
    };
    auto putU32 = [&](std::size_t offset, std::uint32_t v) {
        out[offset] = static_cast<std::uint8_t>(v & 0xFFU);
        out[offset + 1] = static_cast<std::uint8_t>((v >> 8U) & 0xFFU);
        out[offset + 2] = static_cast<std::uint8_t>((v >> 16U) & 0xFFU);
        out[offset + 3] = static_cast<std::uint8_t>((v >> 24U) & 0xFFU);
    };
    auto putU24 = [&](std::size_t offset, std::uint32_t v) {
        putU16(offset, static_cast<std::uint16_t>(v));
        out[offset + 2] = static_cast<std::uint8_t>(v >> 16U);
    };
    auto accuracyDm = [](std::uint32_t mm) {
        return static_cast<std::uint16_t>(mm >= 6553500U ? 65535U : (mm + 50U) / 100U);
    };

    out[0] = LoRaTestPacket::kMagic0;
    out[1] = LoRaTestPacket::kMagic1;
    out[2] = LoRaTestPacket::kVersion;
    out[3] = pkt.flags;
    putU16(4, pkt.stationId);
    putU32(6, pkt.sequence);
    out[10] = static_cast<std::uint8_t>(pkt.txPowerDbm);
    putU16(11, static_cast<std::uint16_t>(pkt.tempCentiC));
    putU16(13, pkt.humidityCentiPct);
    // Version 2 keeps the original mesh airtime: pressure in Pa (24 bits),
    // altitude in cm (signed 24 bits), accuracy in dm (saturating), and raw PDOP.
    putU24(15, pkt.pressurePa > 0xffffffU ? 0xffffffU : pkt.pressurePa);
    out[18] = (pkt.gpsFixType & 7U) | ((pkt.gpsValidityFlags & 3U) << 3U);
    out[19] = pkt.gpsSatsUsed;
    out[20] = pkt.gpsSatsTracked;
    out[21] = pkt.gpsSatsVisible;
    out[22] = pkt.gpsStrongestCno;
    putU32(23, static_cast<std::uint32_t>(pkt.gpsLatE7));
    putU32(27, static_cast<std::uint32_t>(pkt.gpsLonE7));
    const auto altitudeCm = pkt.gpsAltMslMm / 10;
    putU24(31, static_cast<std::uint32_t>(altitudeCm < -8388608 ? -8388608 : altitudeCm > 8388607 ? 8388607 : altitudeCm));
    putU16(34, accuracyDm(pkt.gpsHAccMm));
    putU16(36, accuracyDm(pkt.gpsVAccMm));
    putU16(38, pkt.gpsPDopCenti);
    putU16(40, pkt.gpsNavFrames);
    putU16(42, pkt.gpsPpsCount);
}

} // namespace wk
