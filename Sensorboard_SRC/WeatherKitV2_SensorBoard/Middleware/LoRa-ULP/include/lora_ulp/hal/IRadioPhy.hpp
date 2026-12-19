#pragma once
#include "lora_ulp/Types.hpp"
namespace lora_ulp {
// Task-context operations only. Route the hardware DIO edge to
// NetworkManager::onRadioIrqFromIsr(); readEvent() clears the latched IRQ.
// Report CRC and header failures as Error even when RxDone is also set.
// TX storage remains valid until completion or cancellation. Start methods
// return immediately after issuing commands. Bound each SPI/BUSY transaction
// to at most 2 ms; sleep() cancels a stalled operation.
class IRadioPhy {
  public:
    virtual ~IRadioPhy() = default;
    [[nodiscard]] virtual Status init() noexcept = 0;
    [[nodiscard]] virtual Status configureLoRa(const LoRaConfig &) noexcept = 0;
    [[nodiscard]] virtual Status setTxPower(std::int8_t) noexcept = 0;
    [[nodiscard]] virtual RadioTimingProfile getTimingProfile() const noexcept = 0;
    [[nodiscard]] virtual Status standby() noexcept = 0;
    [[nodiscard]] virtual Status startTransmitAsync(const std::uint8_t *, std::size_t,
                                                    std::uint32_t timeout_us) noexcept = 0;
    [[nodiscard]] virtual Status prepareTransmit(const std::uint8_t *, std::size_t) noexcept = 0;
    [[nodiscard]] virtual Status launchTransmit(std::uint32_t timeout_us) noexcept = 0;
    [[nodiscard]] virtual Status startReceiveAsync(std::uint32_t timeout_us) noexcept = 0;
    [[nodiscard]] virtual Result<RadioPacket> readPacket(std::uint8_t *, std::size_t) noexcept = 0;
    [[nodiscard]] virtual Result<RadioEvent> readEvent() noexcept = 0;
    [[nodiscard]] virtual Status startCad() noexcept = 0;
    [[nodiscard]] virtual Status startCadRx(std::uint32_t timeout_us) noexcept = 0;
    [[nodiscard]] virtual Status setPreambleSymbols(std::uint16_t symbols) noexcept = 0;
    [[nodiscard]] virtual Status sleep() noexcept = 0;
};
} // namespace lora_ulp
