#include "Drivers/LoRa/LoRaTestDriver.hpp"

#include "Drivers/Common/RtosWrappers.hpp"

#include <algorithm>
#include <array>
#include <utility>

namespace wk {

LoRaTestDriver::LoRaTestDriver(std::unique_ptr<WioSx1262> radio) noexcept
    : radio_{std::move(radio)} {}

Status LoRaTestDriver::init(const LoRaConfig& config, std::int8_t txPowerDbm) noexcept {
    if (!radio_) {
        return Status::NoMemory;
    }

    radio_->setNotifyTask(xTaskGetCurrentTaskHandle());
    auto status = radio_->init();
    if (status == Status::Ok) {
        status = radio_->configureLoRa(config);
    }
    if (status == Status::Ok) {
        status = radio_->setTxPower(txPowerDbm);
    }

    taskENTER_CRITICAL();
    stats_.ready = (status == Status::Ok);
    stats_.lastStatus = status;
    taskEXIT_CRITICAL();
    return status;
}

Status LoRaTestDriver::transmitPacket(const LoRaTestPacket& packet,
                                      std::uint32_t timeoutMs) noexcept {
    if (!radio_) {
        return Status::NoMemory;
    }

    std::array<std::uint8_t, LoRaTestPacket::kEncodedSize> frame{};
    encodeLoRaTestPacket(packet, frame);

    // Clear any stale DIO1 notification before arming a new transmission.
    (void)ulTaskNotifyTake(pdTRUE, 0);

    auto status = radio_->transmit(frame.data(), frame.size(), timeoutMs);
    if (status != Status::Ok) {
        (void)radio_->standby();
        recordResult(status, packet.sequence);
        return status;
    }

    const auto start = xTaskGetTickCount();
    const auto waitTicks = ticksForMs(timeoutMs + 50U);
    const auto pollTicks = ticksForMs(20U);
    Status finalStatus = Status::Timeout;

    for (;;) {
        const auto elapsed = static_cast<TickType_t>(xTaskGetTickCount() - start);
        if (elapsed >= waitTicks) {
            break;
        }
        // Check the latched radio IRQ even if the DIO1 edge did not reach the MCU.
        (void)ulTaskNotifyTake(pdTRUE, std::min(pollTicks, waitTicks - elapsed));

        const auto ev = radio_->readEvent();
        if (ev.status != Status::Ok) {
            finalStatus = ev.status;
            break;
        }
        if (ev.value == RadioEvent::TxDone) {
            finalStatus = Status::Ok;
            break;
        }
        if (ev.value == RadioEvent::Timeout) {
            finalStatus = Status::Timeout;
            break;
        }
        if (ev.value != RadioEvent::None) {
            finalStatus = Status::ProtocolError;
            break;
        }
    }

    if (finalStatus != Status::Ok) {
        (void)radio_->standby();
    }
    recordResult(finalStatus, packet.sequence);
    return finalStatus;
}

void LoRaTestDriver::onRadioIrqFromIsr() noexcept {
    if (radio_) {
        radio_->onDio1Isr();
    }
}

LoRaTestDriver::Stats LoRaTestDriver::stats() const noexcept {
    taskENTER_CRITICAL();
    const auto copy = stats_;
    taskEXIT_CRITICAL();
    return copy;
}

void LoRaTestDriver::recordResult(Status status, std::uint32_t sequence) noexcept {
    taskENTER_CRITICAL();
    ++stats_.txAttempts;
    if (status == Status::Ok) {
        ++stats_.txOk;
    } else {
        ++stats_.txErrors;
    }
    stats_.lastSequence = sequence;
    stats_.lastStatus = status;
    taskEXIT_CRITICAL();
}

} // namespace wk
