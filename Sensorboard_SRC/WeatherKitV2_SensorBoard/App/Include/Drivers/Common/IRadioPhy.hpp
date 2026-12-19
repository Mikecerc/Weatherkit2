#pragma once

#include "Status.hpp"

#include <cstddef>
#include <cstdint>

namespace wk {

enum class LoRaBandwidth : std::uint8_t {
    Bw7_81 = 0x00, Bw10_42 = 0x08, Bw15_63 = 0x01, Bw20_83 = 0x09,
    Bw31_25 = 0x02, Bw41_67 = 0x0A, Bw62_5 = 0x03, Bw125 = 0x04,
    Bw250 = 0x05, Bw500 = 0x06
};

enum class LoRaCodingRate : std::uint8_t { Cr4_5 = 1, Cr4_6, Cr4_7, Cr4_8 };

struct LoRaConfig {
    std::uint32_t frequencyHz;
    std::uint16_t preambleSymbols{8};
    std::uint16_t syncWord{0x1424};
    std::uint8_t spreadingFactor{7};
    LoRaBandwidth bandwidth{LoRaBandwidth::Bw125};
    LoRaCodingRate codingRate{LoRaCodingRate::Cr4_5};
    bool crc{true};
    bool invertIq{false};
};

struct RadioPacket {
    std::size_t size;
    std::int16_t rssiHalfDbm;
    std::int16_t snrQuarterDb;
};

enum class RadioEvent : std::uint8_t { None, TxDone, RxDone, CadClear, CadDetected, Timeout, CrcError, HeaderError };

// Task methods are serialized by the caller. TX, RX and CAD start an operation.
// After an ISR notification the owning task calls readEvent() to acknowledge IRQs.
// The caller owns TX/RX storage. The ISR performs no bus transactions.
class IRadioPhy {
public:
    virtual ~IRadioPhy() = default;
    [[nodiscard]] virtual Status init() noexcept = 0;
    [[nodiscard]] virtual Status configureLoRa(const LoRaConfig& config) noexcept = 0;
    [[nodiscard]] virtual Status setTxPower(std::int8_t dbm) noexcept = 0;
    [[nodiscard]] virtual Status transmit(const std::uint8_t* data, std::size_t size,
                                         std::uint32_t timeoutMs) noexcept = 0;
    // Zero timeout selects continuous receive.
    [[nodiscard]] virtual Status startReceive(std::uint32_t timeoutMs) noexcept = 0;
    [[nodiscard]] virtual Result<RadioEvent> readEvent() noexcept = 0;
    [[nodiscard]] virtual Result<RadioPacket> readPacket(std::uint8_t* data,
                                                         std::size_t capacity) noexcept = 0;
    [[nodiscard]] virtual Status startCad() noexcept = 0;
    [[nodiscard]] virtual Status sleep() noexcept = 0;
    virtual void onDio1Isr() noexcept = 0;
};

} // namespace wk
