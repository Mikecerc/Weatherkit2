#include "Drivers/Humidity/Sht4x.hpp"

#include <algorithm>

namespace wk {
namespace {

constexpr std::uint8_t ReadSerialNumber = 0x89;
constexpr std::uint8_t MeasureHighRepeatability = 0xFD;

std::uint8_t wordCrc(const std::uint8_t* bytes) noexcept {
    std::uint8_t crc = 0xFF;
    for (unsigned i = 0; i < 2; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            const auto polynomial = crc & 0x80U ? 0x31U : 0U;
            crc = static_cast<std::uint8_t>((crc << 1U) ^ polynomial);
        }
    }
    return crc;
}

std::uint16_t readWord(const std::uint8_t* bytes) noexcept {
    return static_cast<std::uint16_t>((std::uint16_t{bytes[0]} << 8U) | bytes[1]);
}

} // namespace

Result<Sht4x::Words> Sht4x::readCommand(std::uint8_t command) noexcept {
    auto status = bus_.write(address_, &command, sizeof(command));
    if (status != Status::Ok) {
        return {status};
    }

    // The longest command used here takes at most 8.3 ms. The shared I2C
    // mutex is released during the wait so other devices can use the bus.
    vTaskDelay(ticksForMs(10) + 1U);
    std::uint8_t response[6]{};
    status = bus_.read(address_, response, sizeof(response));
    if (status != Status::Ok) {
        return {status};
    }
    if (wordCrc(response) != response[2] || wordCrc(response + 3) != response[5]) {
        return {Status::CrcError};
    }
    return {Status::Ok, {readWord(response), readWord(response + 3)}};
}

Result<std::uint32_t> Sht4x::readSerialNumber() noexcept {
    const auto words = readCommand(ReadSerialNumber);
    if (!words) {
        return {words.status};
    }
    return {Status::Ok, (std::uint32_t{words.value.first} << 16U) | words.value.second};
}

Result<Sht4x::Sample> Sht4x::read() noexcept {
    const auto words = readCommand(MeasureHighRepeatability);
    if (!words) {
        return {words.status};
    }

    constexpr std::int32_t FullScale = 65535;
    constexpr std::int32_t Round = FullScale / 2;
    const auto temperature = -4500 + (17500 * std::int32_t{words.value.first} + Round) / FullScale;
    const auto humidity = -600 + (12500 * std::int32_t{words.value.second} + Round) / FullScale;
    return {Status::Ok, {temperature, static_cast<std::uint32_t>(
                                         std::clamp<std::int32_t>(humidity, 0, 10000))}};
}

} // namespace wk
