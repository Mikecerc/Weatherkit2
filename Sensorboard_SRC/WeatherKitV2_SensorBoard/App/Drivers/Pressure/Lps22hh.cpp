#include "Drivers/Pressure/Lps22hh.hpp"

namespace wk {
namespace {

constexpr std::uint8_t AddressLow = 0x5C;
constexpr std::uint8_t AddressHigh = 0x5D;
constexpr std::uint8_t IfCtrl = 0x0E;
constexpr std::uint8_t WhoAmI = 0x0F;
constexpr std::uint8_t DeviceId = 0xB3;
constexpr std::uint8_t CtrlReg1 = 0x10;
constexpr std::uint8_t CtrlReg2 = 0x11;
constexpr std::uint8_t StatusReg = 0x27;
constexpr std::uint8_t PressOutXl = 0x28;
constexpr std::uint8_t TempOutL = 0x2B;

constexpr std::uint8_t SdoPullUp = 1U << 3;
constexpr std::uint8_t BlockDataUpdate = 1U << 1;
constexpr std::uint8_t AutoIncrement = 1U << 4;
constexpr std::uint8_t LowNoise = 1U << 1;
constexpr std::uint8_t OneShot = 1U;
constexpr std::uint8_t BothDataReady = 0x03;
constexpr auto ConversionTimeout = ticksForMs(50);
constexpr auto PollInterval = ticksForMs(2);

} // namespace

Result<std::uint8_t> Lps22hh::findAddress(std::uint8_t preferred) noexcept {
    const std::uint8_t candidates[] = {
        preferred, preferred == AddressLow ? AddressHigh : AddressLow
    };
    Status failure = Status::NotFound;
    for (const auto address : candidates) {
        std::uint8_t id = 0;
        const auto status = bus_.readRegister(address, WhoAmI, &id, 1);
        if (status == Status::Ok && id == DeviceId) {
            return {Status::Ok, address};
        }
        if (status != Status::Ok && status != Status::NotFound) {
            failure = status;
        }
    }
    return {failure};
}

Status Lps22hh::init() noexcept {
    address_ = 0;
    const auto initial = findAddress(AddressLow);
    if (!initial) {
        return initial.status;
    }

    std::uint8_t interface = 0;
    auto status = bus_.readRegister(initial.value, IfCtrl, &interface, 1);
    if (status != Status::Ok) {
        return status;
    }
    interface |= SdoPullUp;
    const auto pullUpStatus = bus_.writeRegister(initial.value, IfCtrl, &interface, 1);

    // SDO is also SA0. Verify the device and pull-up at its post-write address.
    const auto active = findAddress(initial.value);
    if (!active) {
        return pullUpStatus == Status::Ok ? active.status : pullUpStatus;
    }
    status = bus_.readRegister(active.value, IfCtrl, &interface, 1);
    if (status != Status::Ok) {
        return status;
    }
    if ((interface & SdoPullUp) == 0U) {
        return pullUpStatus == Status::Ok ? Status::ProtocolError : pullUpStatus;
    }

    // ODR=0 puts the device in power-down before changing LOW_NOISE_EN.
    constexpr std::uint8_t ctrl1 = BlockDataUpdate;
    status = bus_.writeRegister(active.value, CtrlReg1, &ctrl1, 1);
    if (status != Status::Ok) {
        return status;
    }
    constexpr std::uint8_t ctrl2 = AutoIncrement | LowNoise;
    status = bus_.writeRegister(active.value, CtrlReg2, &ctrl2, 1);
    if (status == Status::Ok) {
        address_ = active.value;
    }
    return status;
}

Status Lps22hh::waitForConversion(bool requireDataReady) noexcept {
    const auto start = xTaskGetTickCount();
    for (;;) {
        std::uint8_t ctrl2 = 0;
        const auto status = bus_.readRegister(address_, CtrlReg2, &ctrl2, 1);
        if (status != Status::Ok) {
            return status;
        }
        if ((ctrl2 & OneShot) == 0U) {
            if (!requireDataReady) {
                return Status::Ok;
            }
            std::uint8_t ready = 0;
            const auto readyStatus = bus_.readRegister(address_, StatusReg, &ready, 1);
            if (readyStatus != Status::Ok || (ready & BothDataReady) == BothDataReady) {
                return readyStatus;
            }
        }
        if (static_cast<TickType_t>(xTaskGetTickCount() - start) >= ConversionTimeout) {
            return Status::Timeout;
        }
        vTaskDelay(PollInterval);
    }
}

Result<Lps22hh::Sample> Lps22hh::read() noexcept {
    if (address_ == 0U) {
        return {Status::NotReady};
    }

    // Finish any shot that survived an earlier transfer failure, then release
    // both BDU latches before starting a new measurement.
    auto status = waitForConversion(false);
    if (status != Status::Ok) {
        return {status};
    }
    const auto previous = readOutputs();
    if (!previous) {
        return {previous.status};
    }

    constexpr std::uint8_t trigger = AutoIncrement | LowNoise | OneShot;
    status = bus_.writeRegister(address_, CtrlReg2, &trigger, 1);
    if (status != Status::Ok) {
        return {status};
    }
    status = waitForConversion(true);
    if (status != Status::Ok) {
        return {status};
    }
    return readOutputs();
}

Result<Lps22hh::Sample> Lps22hh::readOutputs() noexcept {
    // Each transfer terminates at the channel's MSB for BDU. With one-shot
    // complete, neither channel can update between the two reads.
    std::uint8_t temperature[2]{};
    auto status = bus_.readRegister(address_, TempOutL, temperature, sizeof(temperature));
    if (status != Status::Ok) {
        return {status};
    }
    std::uint8_t pressure[3]{};
    status = bus_.readRegister(address_, PressOutXl, pressure, sizeof(pressure));
    if (status != Status::Ok) {
        return {status};
    }

    auto rawTemperature = std::int32_t{temperature[0]} | (std::int32_t{temperature[1]} << 8);
    if ((rawTemperature & 0x8000) != 0) {
        rawTemperature -= 0x10000;
    }
    auto rawPressure = std::int32_t{pressure[0]} | (std::int32_t{pressure[1]} << 8) |
                       (std::int32_t{pressure[2]} << 16);
    if ((rawPressure & 0x800000) != 0) {
        rawPressure -= 0x1000000;
    }

    // Pressure is 4096 LSB/hPa, temperature is 100 LSB/°C.
    const auto pressurePa = (rawPressure * 100 + (rawPressure < 0 ? -2048 : 2048)) / 4096;
    return {Status::Ok, {pressurePa, rawTemperature}};
}

} // namespace wk
