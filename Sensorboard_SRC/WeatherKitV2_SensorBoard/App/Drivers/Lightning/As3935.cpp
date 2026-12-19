#include "Drivers/Lightning/As3935.hpp"
#include "main.h"

namespace wk {
namespace {
constexpr std::uint8_t kAddresses[] = {0x03, 0x02, 0x01};
constexpr std::uint8_t kAfe = 0x00;
constexpr std::uint8_t kNoiseAndWatchdog = 0x01;
constexpr std::uint8_t kSpikeRejection = 0x02;
constexpr std::uint8_t kInterrupt = 0x03;
constexpr std::uint8_t kOscillatorDisplayAndTune = 0x08;
constexpr std::uint8_t kTrcoCalibrationStatus = 0x3A;
constexpr std::uint8_t kReset = 0x3C;
constexpr std::uint8_t kCalibrate = 0x3D;
constexpr std::uint8_t kDirectCommand = 0x96;
constexpr std::uint8_t kDisplayTrco = 0x20;
constexpr std::uint8_t kCalibrationFlags = 0xC0;
constexpr std::uint8_t kCalibrationDone = 0x80;

// An IRQ may arrive just before the next tick. Allow one additional tick to
// guarantee two full milliseconds between the rising edge and the register read.
constexpr TickType_t kIrqSettleTicks = ticksForMs(2U) + 1U;
} // namespace

Status As3935::writeRegister(std::uint8_t reg, std::uint8_t value) noexcept {
    return bus_.writeRegister(address_, reg, &value, 1U);
}

Status As3935::calibrate(std::uint8_t tuningCapCode) noexcept {
    auto status = writeRegister(kOscillatorDisplayAndTune, tuningCapCode);
    if (status != Status::Ok) {
        return status;
    }
    status = writeRegister(kCalibrate, kDirectCommand);
    if (status != Status::Ok) {
        return status;
    }
    status = writeRegister(kOscillatorDisplayAndTune, kDisplayTrco | tuningCapCode);
    if (status != Status::Ok) {
        return status;
    }
    // Allow 2 ms each for LCO settling and for the internal RC calibration.
    vTaskDelay(ticksForMs(4U) + 1U);
    status = writeRegister(kOscillatorDisplayAndTune, tuningCapCode);
    if (status != Status::Ok) {
        return status;
    }

    std::uint8_t calibration[2]{};
    status = bus_.readRegister(address_, kTrcoCalibrationStatus, calibration, sizeof(calibration));
    if (status != Status::Ok) {
        return status;
    }
    for (const auto flags : calibration) {
        if ((flags & kCalibrationFlags) != kCalibrationDone) {
            return Status::ProtocolError;
        }
    }
    return Status::Ok;
}

Status As3935::init(const Config& config) noexcept {
    if (config.noiseFloor > 7U || config.watchdogThreshold > 15U ||
        config.spikeRejection > 15U || config.tuningCapCode > 15U) {
        return Status::InvalidArgument;
    }

    // The calibration oscillator is temporarily routed to the IRQ pin.
    taskENTER_CRITICAL();
    ready_ = false;
    irqPending_ = false;
    taskEXIT_CRITICAL();

    address_ = 0;
    Status probeError = Status::NotFound;
    for (const auto address : kAddresses) {
        const auto status = bus_.probe(address);
        if (status == Status::Ok) {
            address_ = address;
            break;
        }
        if (status != Status::NotFound) {
            probeError = status;
        }
    }
    if (address_ == 0U) {
        return probeError;
    }

    auto status = writeRegister(kReset, kDirectCommand);
    if (status != Status::Ok) {
        return status;
    }
    // Register values include the reset defaults for unrelated writable bits.
    status = writeRegister(kAfe, config.outdoor ? 0x1CU : 0x24U);
    if (status != Status::Ok) {
        return status;
    }
    status = writeRegister(kNoiseAndWatchdog,
                           static_cast<std::uint8_t>((config.noiseFloor << 4U) |
                                                     config.watchdogThreshold));
    if (status != Status::Ok) {
        return status;
    }
    status = writeRegister(kSpikeRejection, 0xC0U | config.spikeRejection);
    if (status != Status::Ok) {
        return status;
    }
    status = writeRegister(kInterrupt, config.maskDisturber ? 0x20U : 0x00U);
    if (status != Status::Ok) {
        return status;
    }
    status = calibrate(config.tuningCapCode);
    if (status != Status::Ok) {
        return status;
    }

    // Pick up any event already asserting IRQ when initialization finishes.
    taskENTER_CRITICAL();
    ready_ = true;
    const GpioPin irq{LightningIRQ_GPIO_Port, LightningIRQ_Pin};
    irqPending_ = irq.read();
    irqTick_ = xTaskGetTickCount();
    if (irqPending_ && notifyTask_ != nullptr) {
        xTaskNotifyGive(notifyTask_);
    }
    taskEXIT_CRITICAL();
    return Status::Ok;
}

void As3935::setNotifyTask(TaskHandle_t task) noexcept {
    taskENTER_CRITICAL();
    notifyTask_ = task;
    if (irqPending_ && task != nullptr) {
        xTaskNotifyGive(task);
    }
    taskEXIT_CRITICAL();
}

void As3935::onIrqIsr() noexcept {
    if (ready_) {
        irqTick_ = xTaskGetTickCountFromISR();
        irqPending_ = true;
        notifyFromIsr(notifyTask_);
    }
}

Result<As3935::Event> As3935::readEvent() noexcept {
    if (!ready_) {
        return {Status::NotReady};
    }

    taskENTER_CRITICAL();
    const bool pending = irqPending_;
    const auto irqTick = irqTick_;
    taskEXIT_CRITICAL();
    if (!pending) {
        return {Status::NoData};
    }

    const auto elapsed = static_cast<TickType_t>(xTaskGetTickCount() - irqTick);
    if (elapsed < kIrqSettleTicks) {
        vTaskDelay(kIrqSettleTicks - elapsed);
    }

    taskENTER_CRITICAL();
    if (static_cast<TickType_t>(xTaskGetTickCount() - irqTick_) < kIrqSettleTicks) {
        taskEXIT_CRITICAL();
        return {Status::Busy};
    }
    const auto servicedTick = irqTick_;
    irqPending_ = false;
    taskEXIT_CRITICAL();

    // Reading the interrupt register clears the IRQ assertion. Fetch the
    // accompanying energy and distance in the same sequential transaction.
    std::uint8_t data[5]{};
    const auto status = bus_.readRegister(address_, kInterrupt, data, sizeof(data));
    if (status != Status::Ok) {
        taskENTER_CRITICAL();
        const GpioPin irq{LightningIRQ_GPIO_Port, LightningIRQ_Pin};
        if (!irqPending_ && irq.read()) {
            irqTick_ = servicedTick;
            irqPending_ = true;
        }
        taskEXIT_CRITICAL();
        return {status};
    }

    Event event{};
    switch (data[0] & 0x0FU) {
    case 0x01:
        event.kind = EventKind::Noise;
        break;
    case 0x04:
        event.kind = EventKind::Disturber;
        break;
    case 0x08:
        event.kind = EventKind::Lightning;
        event.energy = std::uint32_t{data[1]} | (std::uint32_t{data[2]} << 8U) |
                       (static_cast<std::uint32_t>(data[3] & 0x1FU) << 16U);
        event.distanceKm = data[4] & 0x3FU;
        break;
    case 0x00:
        event.kind = EventKind::DistanceChanged;
        event.distanceKm = data[4] & 0x3FU;
        break;
    default:
        return {Status::ProtocolError};
    }
    return {Status::Ok, event};
}

} // namespace wk
