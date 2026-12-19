#pragma once

#include "Drivers/Common/IRadioPhy.hpp"
#include "Drivers/Common/Status.hpp"
#include "Drivers/LoRa/LoRaTestPacket.hpp"
#include "Drivers/LoRa/WioSx1262.hpp"

#include <cstdint>
#include <memory>

namespace wk {

// Standalone 1 Hz LoRa transmission test driver operating directly on WioSx1262
// without the LoRa-ULP mesh library.
class LoRaTestDriver {
public:
    struct Stats {
        bool ready{false};
        std::uint32_t txAttempts{0};
        std::uint32_t txOk{0};
        std::uint32_t txErrors{0};
        std::uint32_t lastSequence{0};
        Status lastStatus{Status::NotReady};
    };

    explicit LoRaTestDriver(std::unique_ptr<WioSx1262> radio) noexcept;

    [[nodiscard]] Status init(const LoRaConfig& config, std::int8_t txPowerDbm) noexcept;
    [[nodiscard]] Status transmitPacket(const LoRaTestPacket& packet,
                                        std::uint32_t timeoutMs = 500U) noexcept;
    void onRadioIrqFromIsr() noexcept;
    [[nodiscard]] Stats stats() const noexcept;

private:
    void recordResult(Status status, std::uint32_t sequence) noexcept;

    std::unique_ptr<WioSx1262> radio_;
    Stats stats_{};
};

} // namespace wk
