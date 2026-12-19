#pragma once
#include "../freertos_common/OsPort.hpp"
#include "lora_ulp/hal/IRadioPhy.hpp"
#include "lora_ulp/hal/IRng.hpp"
#include "lora_ulp/hal/ISystemClock.hpp"
#include "esp_random.h"
#include "esp_timer.h"
#include <utility>
namespace lora_ulp::ports {
class EspClock final : public ISystemClock {
  public:
    explicit EspClock(IOsPort &os) noexcept : os_(os) {}
    [[nodiscard]] Status init() noexcept {
        esp_timer_create_args_t args{};
        args.callback = [](void *p) { static_cast<EspClock *>(p)->os_.notifyEvents(EVT_SLOT_TIMER); };
        args.arg = this;
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "lora-slot";
        return esp_timer_create(&args, &timer_) == ESP_OK ? Status::Ok : Status::IoError;
    }
    ~EspClock() override {
        if (timer_) {
            cancelAlarm();
            (void)esp_timer_delete(timer_);
        }
    }
    std::uint64_t nowUs() const noexcept override { return static_cast<std::uint64_t>(esp_timer_get_time()); }
    Status armAlarmAtUs(std::uint64_t target) noexcept override {
        if (!timer_) {
            return Status::NotReady;
        }
        cancelAlarm();
        const auto now = nowUs();
        if (target <= now) {
            os_.notifyEvents(EVT_SLOT_TIMER);
            return Status::Ok;
        }
        return esp_timer_start_once(timer_, target - now) == ESP_OK ? Status::Ok : Status::IoError;
    }
    void cancelAlarm() noexcept override {
        if (timer_) {
            (void)esp_timer_stop(timer_);
        }
    }

  private:
    IOsPort &os_;
    esp_timer_handle_t timer_ = nullptr;
};
class EspRng final : public IRng {
    std::uint8_t nextByte() noexcept override { return static_cast<std::uint8_t>(esp_random()); }
};
// Driver owns the target-specific SPI device, BUSY and DIO configuration.
template <class Driver> class SemtechRadio final : public IRadioPhy {
  public:
    template <class... Args> explicit SemtechRadio(Args &&...args) : driver_(std::forward<Args>(args)...) {}
    Status init() noexcept override { return driver_.init(); }
    Status configureLoRa(const LoRaConfig &c) noexcept override { return driver_.configureLoRa(c); }
    Status setTxPower(std::int8_t p) noexcept override { return driver_.setTxPower(p); }
    RadioTimingProfile getTimingProfile() const noexcept override { return driver_.getTimingProfile(); }
    Status standby() noexcept override { return driver_.standby(); }
    Status startTransmitAsync(const std::uint8_t *p, std::size_t n, std::uint32_t us) noexcept override {
        return driver_.startTransmitAsync(p, n, us);
    }
    Status prepareTransmit(const std::uint8_t *p, std::size_t n) noexcept override {
        return driver_.prepareTransmit(p, n);
    }
    Status launchTransmit(std::uint32_t us) noexcept override { return driver_.launchTransmit(us); }
    Status startReceiveAsync(std::uint32_t us) noexcept override { return driver_.startReceiveAsync(us); }
    Result<RadioPacket> readPacket(std::uint8_t *p, std::size_t n) noexcept override {
        return driver_.readPacket(p, n);
    }
    Result<RadioEvent> readEvent() noexcept override { return driver_.readEvent(); }
    Status startCad() noexcept override { return driver_.startCad(); }
    Status startCadRx(std::uint32_t us) noexcept override { return driver_.startCadRx(us); }
    Status setPreambleSymbols(std::uint16_t symbols) noexcept override {
        return driver_.setPreambleSymbols(symbols);
    }
    Status sleep() noexcept override { return driver_.sleep(); }

  private:
    Driver driver_;
};
} // namespace lora_ulp::ports
