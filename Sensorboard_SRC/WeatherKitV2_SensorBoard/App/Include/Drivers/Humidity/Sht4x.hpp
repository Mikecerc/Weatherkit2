#pragma once

#include "Drivers/Common/BusInterfaces.hpp"

namespace wk {

// Use from one task per device so another command cannot interrupt a conversion.
class Sht4x {
public:
    struct Sample {
        std::int32_t temperatureCentiC;
        std::uint32_t humidityCentiPercent;
    };

    explicit Sht4x(I2cBus& bus, std::uint8_t address = 0x44) noexcept :
        bus_{bus}, address_{address} {}

    [[nodiscard]] Result<std::uint32_t> readSerialNumber() noexcept;
    [[nodiscard]] Result<Sample> read() noexcept;

private:
    struct Words {
        std::uint16_t first;
        std::uint16_t second;
    };

    [[nodiscard]] Result<Words> readCommand(std::uint8_t command) noexcept;

    I2cBus& bus_;
    const std::uint8_t address_; // Unshifted 7-bit address.
};

} // namespace wk
