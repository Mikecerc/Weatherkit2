#pragma once

#include "RtosWrappers.hpp"
#include "stm32u0xx_hal.h"

#include <cstddef>
#include <cstdint>

namespace wk {

class GpioPin {
public:
    constexpr GpioPin(GPIO_TypeDef* port, std::uint16_t pin) noexcept : port_{port}, pin_{pin} {}
    void write(bool high) const noexcept {
        HAL_GPIO_WritePin(port_, pin_, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    [[nodiscard]] bool read() const noexcept {
        return HAL_GPIO_ReadPin(port_, pin_) == GPIO_PIN_SET;
    }
private:
    GPIO_TypeDef* port_;
    std::uint16_t pin_;
};

// All addresses are unshifted 7-bit values. Each operation takes and releases
// the shared mutex. timeoutMs bounds mutex acquisition and transfer together.
class I2cBus {
public:
    explicit I2cBus(I2C_HandleTypeDef& handle) noexcept : handle_{handle} {}
    [[nodiscard]] bool valid() const noexcept { return mutex_.valid(); }

    [[nodiscard]] Status probe(std::uint8_t address, std::uint32_t timeoutMs = 20) noexcept;
    [[nodiscard]] Status write(std::uint8_t address, const std::uint8_t* data, std::size_t size,
                               std::uint32_t timeoutMs = 20) noexcept;
    [[nodiscard]] Status read(std::uint8_t address, std::uint8_t* data, std::size_t size,
                              std::uint32_t timeoutMs = 20) noexcept;
    [[nodiscard]] Status readRegister(std::uint8_t address, std::uint8_t reg, std::uint8_t* data,
                                      std::size_t size, std::uint32_t timeoutMs = 20) noexcept;
    [[nodiscard]] Status writeRegister(std::uint8_t address, std::uint8_t reg,
                                       const std::uint8_t* data, std::size_t size,
                                       std::uint32_t timeoutMs = 20) noexcept;
private:
    I2C_HandleTypeDef& handle_;
    Mutex mutex_;
};

struct SpiSegment {
    const std::uint8_t* tx; // nullptr with rx set clocks out dummy bytes (0x00)
    std::uint8_t* rx;       // nullptr discards received bytes
    std::size_t size;
};

class SpiBus {
public:
    [[nodiscard]] bool valid() const noexcept { return mutex_.valid(); }

    // Holds the mutex and one active-low CS across all segments. If beforeClock
    // is set, call it after CS assertion and abort on error. Useful for waking a
    // device that drives BUSY after seeing CS fall.
    using BeforeClock = Status (*)(void*) noexcept;
    // Slot mode: immediate bus acquisition and a single 2 ms TIM2 deadline.
    [[nodiscard]] Status transferTimed(GpioPin cs, const SpiSegment* segments, std::size_t count,
                                       BeforeClock beforeClock, void* context) noexcept;
    [[nodiscard]] Status transfer(GpioPin cs, const SpiSegment* segments, std::size_t count,
                                  std::uint32_t timeoutMs = 20, BeforeClock beforeClock = nullptr,
                                  void* context = nullptr) noexcept;
private:
    Mutex mutex_;
};

} // namespace wk
