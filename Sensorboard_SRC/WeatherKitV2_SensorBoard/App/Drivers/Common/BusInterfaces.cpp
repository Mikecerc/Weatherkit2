#include "Drivers/Common/BusInterfaces.hpp"
#include "main.h"

#include <array>

namespace wk {
namespace {

class Deadline {
public:
    explicit Deadline(std::uint32_t timeout) noexcept : start_{HAL_GetTick()}, timeout_{timeout} {}
    [[nodiscard]] std::uint32_t remaining() const noexcept {
        const auto elapsed = HAL_GetTick() - start_;
        return elapsed < timeout_ ? timeout_ - elapsed : 0U;
    }
private:
    std::uint32_t start_;
    std::uint32_t timeout_;
};

[[nodiscard]] Status fromHal(HAL_StatusTypeDef status) noexcept {
    switch (status) {
    case HAL_OK: return Status::Ok;
    case HAL_BUSY: return Status::Busy;
    case HAL_TIMEOUT: return Status::Timeout;
    default: return Status::IoError;
    }
}

[[nodiscard]] bool validTimeout(std::uint32_t timeout) noexcept {
    return timeout != 0U && timeout < HAL_MAX_DELAY;
}

template<class Operation>
[[nodiscard]] Status i2cTransfer(I2C_HandleTypeDef& handle, Mutex& mutex, std::uint8_t address,
                                 std::uint32_t timeout, Operation operation) noexcept {
    if (address == 0U || address > 0x7FU || !validTimeout(timeout)) {
        return Status::InvalidArgument;
    }
    if (!mutex.valid()) { return Status::NoMemory; }
    const Deadline deadline{timeout};
    const Mutex::Lock lock{mutex, ticksForMs(timeout)};
    const auto remaining = deadline.remaining();
    if (!lock || remaining == 0U) { return Status::Timeout; }
    // Avoid the HAL's separate fixed wait for a stuck BUSY flag.
    if (__HAL_I2C_GET_FLAG(&handle, I2C_FLAG_BUSY) == SET) { return Status::Busy; }
    const auto shifted = static_cast<std::uint16_t>(static_cast<std::uint16_t>(address) << 1U);
    const auto status = operation(shifted, remaining);
    if (status == HAL_ERROR && (HAL_I2C_GetError(&handle) & HAL_I2C_ERROR_TIMEOUT) != 0U) {
        return deadline.remaining() == 0U ? Status::Timeout : Status::IoError;
    }
    return fromHal(status);
}

[[nodiscard]] bool validBuffer(const void* data, std::size_t size) noexcept {
    return data != nullptr && size != 0U && size <= UINT16_MAX;
}

class ChipSelect {
public:
    explicit ChipSelect(GpioPin pin) noexcept : pin_{pin} { pin_.write(false); }
    ~ChipSelect() { pin_.write(true); }
    ChipSelect(const ChipSelect&) = delete;
    ChipSelect& operator=(const ChipSelect&) = delete;
private:
    GpioPin pin_;
};

} // namespace

Status I2cBus::probe(std::uint8_t address, std::uint32_t timeoutMs) noexcept {
    const auto status = i2cTransfer(handle_, mutex_, address, timeoutMs,
        [this](std::uint16_t addr, std::uint32_t time) {
            return HAL_I2C_IsDeviceReady(&handle_, addr, 1U, time);
        });
    // This HAL reports a completed address NACK as HAL_ERROR with TIMEOUT set.
    return status == Status::IoError ? Status::NotFound : status;
}

Status I2cBus::write(std::uint8_t address, const std::uint8_t* data, std::size_t size,
                     std::uint32_t timeoutMs) noexcept {
    if (!validBuffer(data, size)) { return Status::InvalidArgument; }
    return i2cTransfer(handle_, mutex_, address, timeoutMs,
        [this, data, size](std::uint16_t addr, std::uint32_t time) {
            // STM32's transmit APIs have a mutable pointer signature but only read the buffer.
            return HAL_I2C_Master_Transmit(&handle_, addr, const_cast<std::uint8_t*>(data),
                                           static_cast<std::uint16_t>(size), time);
        });
}

Status I2cBus::read(std::uint8_t address, std::uint8_t* data, std::size_t size,
                    std::uint32_t timeoutMs) noexcept {
    if (!validBuffer(data, size)) { return Status::InvalidArgument; }
    return i2cTransfer(handle_, mutex_, address, timeoutMs,
        [this, data, size](std::uint16_t addr, std::uint32_t time) {
            return HAL_I2C_Master_Receive(&handle_, addr, data, static_cast<std::uint16_t>(size), time);
        });
}

Status I2cBus::readRegister(std::uint8_t address, std::uint8_t reg, std::uint8_t* data,
                            std::size_t size, std::uint32_t timeoutMs) noexcept {
    if (!validBuffer(data, size)) { return Status::InvalidArgument; }
    return i2cTransfer(handle_, mutex_, address, timeoutMs,
        [this, reg, data, size](std::uint16_t addr, std::uint32_t time) {
            return HAL_I2C_Mem_Read(&handle_, addr, reg, I2C_MEMADD_SIZE_8BIT, data,
                                   static_cast<std::uint16_t>(size), time);
        });
}

Status I2cBus::writeRegister(std::uint8_t address, std::uint8_t reg, const std::uint8_t* data,
                             std::size_t size, std::uint32_t timeoutMs) noexcept {
    if (!validBuffer(data, size)) { return Status::InvalidArgument; }
    return i2cTransfer(handle_, mutex_, address, timeoutMs,
        [this, reg, data, size](std::uint16_t addr, std::uint32_t time) {
            return HAL_I2C_Mem_Write(&handle_, addr, reg, I2C_MEMADD_SIZE_8BIT,
                                    const_cast<std::uint8_t*>(data),
                                    static_cast<std::uint16_t>(size), time);
        });
}

namespace {

constexpr std::uint32_t clockLow = std::uint32_t{LORA_SCK_Pin} << 16U;
constexpr std::uint32_t mosiLow = std::uint32_t{LORA_MOSI_Pin} << 16U;

// Precompute the four GPIO writes for each nibble to keep FIFO writes within
// the slot deadline on the 16 MHz MCU.
constexpr auto mosiPatterns = [] {
    std::array<std::array<std::uint32_t, 4>, 16> patterns{};
    for (unsigned value = 0; value < patterns.size(); ++value) {
        for (unsigned i = 0; i < 4; ++i) {
            const auto level = value & (8U >> i) ? LORA_MOSI_Pin : mosiLow;
            patterns[value][i] = clockLow | level;
        }
    }
    return patterns;
}();

// Mode 0, MSB first. Set data on the falling edge and sample after the rising edge.
template<bool Write, bool Read>
std::uint8_t spiByte(std::uint8_t byte) noexcept {
    std::uint8_t response = 0;
    if constexpr (Write) {
        const auto* high = mosiPatterns[byte >> 4U].data();
        const auto* low = mosiPatterns[byte & 0x0FU].data();
#pragma GCC unroll 8
        for (unsigned i = 0; i < 8; ++i) {
            GPIOA->BSRR = i < 4 ? high[i] : low[i - 4];
            GPIOA->BSRR = LORA_SCK_Pin;
            if constexpr (Read) {
                response |= ((GPIOA->IDR & LORA_MISO_Pin) != 0) << (7U - i);
            }
        }
    } else {
        // Shift PA7 into carry, then append it to the byte. This keeps a
        // full 255-byte FIFO read within the 2 ms bus deadline at 16 MHz.
        static_assert(LORA_MISO_Pin == GPIO_PIN_7);
        std::uint32_t sample;
        std::uint32_t bits = 0;
        asm volatile(
            ".syntax unified\n\t"
            ".rept 8\n\t"
            "str %[low], [%[port], #%c[bsrr]]\n\t"
            "str %[high], [%[port], #%c[bsrr]]\n\t"
            "ldr %[sample], [%[port], #%c[idr]]\n\t"
            "lsrs %[sample], %[sample], #8\n\t"
            "adcs %[bits], %[bits], %[bits]\n\t"
            ".endr"
            : [bits] "+&l"(bits), [sample] "=&l"(sample)
            : [port] "l"(GPIOA), [low] "l"(clockLow | mosiLow), [high] "l"(LORA_SCK_Pin),
              [bsrr] "i"(offsetof(GPIO_TypeDef, BSRR)), [idr] "i"(offsetof(GPIO_TypeDef, IDR))
            : "cc", "memory");
        response = static_cast<std::uint8_t>(bits);
    }
    GPIOA->BSRR = clockLow;
    return response;
}

template<bool Write, bool Read, class Expired>
Status clockSegment(const SpiSegment& part, Expired expired) noexcept {
    for (std::size_t i = 0; i < part.size; ++i) {
        if (expired()) { return Status::Timeout; }
        const auto byte = spiByte<Write, Read>(Write ? part.tx[i] : 0);
        if constexpr (Read) { part.rx[i] = byte; }
    }
    return Status::Ok;
}

template<class Expired>
Status clockSegments(const SpiSegment* segments, std::size_t count, Expired expired) noexcept {
    for (std::size_t i = 0; i < count; ++i) {
        const auto& part = segments[i];
        const auto status = part.tx && part.rx ? clockSegment<true, true>(part, expired)
                          : part.rx ? clockSegment<false, true>(part, expired)
                                    : clockSegment<true, false>(part, expired);
        if (status != Status::Ok) { return status; }
    }
    return expired() ? Status::Timeout : Status::Ok;
}

bool validSegments(const SpiSegment* segments, std::size_t count) noexcept {
    if (!segments || !count) { return false; }
    for (std::size_t i = 0; i < count; ++i) {
        const auto& part = segments[i];
        if (part.size == 0U || part.size > UINT16_MAX || (!part.tx && !part.rx)) { return false; }
    }
    return true;
}

} // namespace

Status SpiBus::transferTimed(GpioPin cs, const SpiSegment* segments, std::size_t count,
                             BeforeClock beforeClock, void* context) noexcept {
    if (!validSegments(segments, count)) { return Status::InvalidArgument; }
    if (!mutex_.valid() || !(TIM2->CR1 & TIM_CR1_CEN)) { return Status::NotReady; }
    const auto start = TIM2->CNT;
    const Mutex::Lock lock{mutex_, 0};
    if (!lock) { return Status::Busy; }
    const ChipSelect selected{cs};
    if (beforeClock) {
        const auto status = beforeClock(context);
        if (status != Status::Ok) { return status; }
    }
    return clockSegments(segments, count, [start] { return TIM2->CNT - start >= 2000U; });
}

Status SpiBus::transfer(GpioPin cs, const SpiSegment* segments, std::size_t count,
                        std::uint32_t timeoutMs, BeforeClock beforeClock, void* context) noexcept {
    if (!validSegments(segments, count) || !validTimeout(timeoutMs)) {
        return Status::InvalidArgument;
    }
    if (!mutex_.valid()) { return Status::NoMemory; }
    const Deadline deadline{timeoutMs};
    const Mutex::Lock lock{mutex_, ticksForMs(timeoutMs)};
    if (!lock || deadline.remaining() == 0U) { return Status::Timeout; }
    const ChipSelect selected{cs};
    if (beforeClock) {
        const auto status = beforeClock(context);
        if (status != Status::Ok) { return status; }
    }
    return clockSegments(segments, count, [&deadline] { return deadline.remaining() == 0U; });
}

} // namespace wk
