#pragma once

#include "../Common/BusInterfaces.hpp"

namespace wk {

// Call from a single task. The shared I2C bus is released between transfers.
class Lps22hh {
public:
    struct Sample {
        std::int32_t pressurePa;
        std::int32_t temperatureCentiC;
    };

    explicit Lps22hh(I2cBus& bus) noexcept : bus_{bus} {}

    [[nodiscard]] Status init() noexcept;
    [[nodiscard]] Result<Sample> read() noexcept;

private:
    [[nodiscard]] Result<std::uint8_t> findAddress(std::uint8_t preferred) noexcept;
    [[nodiscard]] Status waitForConversion(bool requireDataReady) noexcept;
    [[nodiscard]] Result<Sample> readOutputs() noexcept;

    I2cBus& bus_;
    std::uint8_t address_{0};
};

} // namespace wk
