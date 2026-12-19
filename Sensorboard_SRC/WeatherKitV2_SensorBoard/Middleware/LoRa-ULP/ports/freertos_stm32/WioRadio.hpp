#pragma once
#include "Drivers/LoRa/WioSx1262.hpp"
#include "lora_ulp/hal/IRadioPhy.hpp"
#include <memory>
#include <utility>

namespace lora_ulp::ports {
class WioRadio final : public IRadioPhy {
  public:
    explicit WioRadio(std::unique_ptr<wk::WioSx1262> device) noexcept : device_(std::move(device)) {}
    Status init() noexcept override {
        if (!device_) {
            return Status::NoMemory;
        }
        device_->useTimedBus();
        return convert(device_->init());
    }
    Status configureLoRa(const LoRaConfig &c) noexcept override {
        wk::LoRaConfig cfg{c.frequency_hz};
        switch (c.bandwidth_hz) {
        case 7813:
            cfg.bandwidth = wk::LoRaBandwidth::Bw7_81;
            break;
        case 10417:
            cfg.bandwidth = wk::LoRaBandwidth::Bw10_42;
            break;
        case 15625:
            cfg.bandwidth = wk::LoRaBandwidth::Bw15_63;
            break;
        case 20833:
            cfg.bandwidth = wk::LoRaBandwidth::Bw20_83;
            break;
        case 31250:
            cfg.bandwidth = wk::LoRaBandwidth::Bw31_25;
            break;
        case 41667:
            cfg.bandwidth = wk::LoRaBandwidth::Bw41_67;
            break;
        case 62500:
            cfg.bandwidth = wk::LoRaBandwidth::Bw62_5;
            break;
        case 125000:
            cfg.bandwidth = wk::LoRaBandwidth::Bw125;
            break;
        case 250000:
            cfg.bandwidth = wk::LoRaBandwidth::Bw250;
            break;
        case 500000:
            cfg.bandwidth = wk::LoRaBandwidth::Bw500;
            break;
        default:
            return Status::InvalidConfig;
        }
        cfg.spreadingFactor = c.sf;
        cfg.preambleSymbols = c.preamble_symbols;
        cfg.codingRate = static_cast<wk::LoRaCodingRate>(c.coding_rate);
        auto status = device_->configureLoRa(cfg);
        if (status == wk::Status::Ok) {
            status = device_->enableSlotTiming();
        }
        return convert(status);
    }
    static constexpr RadioTimingProfile timingProfile(std::uint32_t tcxoStartupUs = 5000U) noexcept {
        // Allow time to load the maximum frame over the sensor board's GPIO SPI.
        return {tcxoStartupUs + 1000U, 3000, 2000, 500, 2000};
    }
    RadioTimingProfile getTimingProfile() const noexcept override {
        return device_ ? timingProfile(device_->tcxoStartupUs()) : timingProfile();
    }
    Status standby() noexcept override { return convert(device_->standby()); }
    Status sleep() noexcept override { return convert(device_->sleep()); }
    Status setTxPower(std::int8_t dbm) noexcept override { return convert(device_->setTxPower(dbm)); }
    Status startCad() noexcept override { return convert(device_->startCad()); }
    Status startCadRx(std::uint32_t us) noexcept override { return convert(device_->startCadRx(us)); }
    Status setPreambleSymbols(std::uint16_t symbols) noexcept override {
        return convert(device_->setPreambleSymbols(symbols));
    }
    Status prepareTransmit(const std::uint8_t *p, std::size_t n) noexcept override {
        return convert(device_->prepareTransmit(p, n));
    }
    Status launchTransmit(std::uint32_t us) noexcept override {
        return timeoutMs(us) ? convert(device_->launchTransmit(timeoutMs(us))) : Status::Timeout;
    }
    Status startTransmitAsync(const std::uint8_t *p, std::size_t n, std::uint32_t us) noexcept override {
        return timeoutMs(us) ? convert(device_->transmit(p, n, timeoutMs(us))) : Status::Timeout;
    }
    Status startReceiveAsync(std::uint32_t us) noexcept override {
        if (!us) { return Status::Timeout; }
        if (us == UINT32_MAX) { return convert(device_->startReceive(0)); }
        const auto roundedMs = us / 1000U + (us % 1000U != 0U);
        return convert(device_->startReceive(roundedMs));
    }
    Result<RadioEvent> readEvent() noexcept override {
        const auto r = device_->readEvent();
        switch (r.value) {
        case wk::RadioEvent::None:
            return {convert(r.status), RadioEvent::None};
        case wk::RadioEvent::TxDone:
            return {convert(r.status), RadioEvent::TxDone};
        case wk::RadioEvent::RxDone:
            return {convert(r.status), RadioEvent::RxDone};
        case wk::RadioEvent::CadClear:
            return {convert(r.status), RadioEvent::CadClear};
        case wk::RadioEvent::CadDetected:
            return {convert(r.status), RadioEvent::CadDetected};
        case wk::RadioEvent::Timeout:
            return {convert(r.status), RadioEvent::Timeout};
        default:
            return {convert(r.status), RadioEvent::Error};
        }
    }
    Result<RadioPacket> readPacket(std::uint8_t *p, std::size_t cap) noexcept override {
        const auto r = device_->readPacket(p, cap);
        return {convert(r.status),
                {r.value.size, static_cast<std::int16_t>(r.value.rssiHalfDbm / 2),
                 static_cast<std::int8_t>(r.value.snrQuarterDb / 4)}};
    }

  private:
    static std::uint32_t timeoutMs(std::uint32_t us) noexcept {
        return us >= 3000U ? (us - 2000U) / 1000U : (us != 0);
    }
    static Status convert(wk::Status s) noexcept {
        switch (s) {
        case wk::Status::Ok:
            return Status::Ok;
        case wk::Status::Timeout:
            return Status::Timeout;
        case wk::Status::InvalidArgument:
            return Status::InvalidArgument;
        case wk::Status::NotReady:
            return Status::NotReady;
        case wk::Status::Busy:
            return Status::Busy;
        case wk::Status::NoMemory:
            return Status::NoMemory;
        default:
            return Status::IoError;
        }
    }
    std::unique_ptr<wk::WioSx1262> device_;
};
} // namespace lora_ulp::ports
