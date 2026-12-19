#pragma once
#include "driver/gpio.h"
#include "lora_ulp/NetworkManager.hpp"
namespace lora_ulp::ports {
// Call after gpio_install_isr_service(0) and manager.start(). Detach before
// destroying the manager. GPIO numbers are supplied by the gateway board.
class GpioInterrupts final {
  public:
    GpioInterrupts(NetworkManager &manager, ISystemClock &clock) noexcept
        : manager_(manager), clock_(clock) {}
    GpioInterrupts(const GpioInterrupts &) = delete;
    GpioInterrupts &operator=(const GpioInterrupts &) = delete;
    ~GpioInterrupts() { detach(); }
    [[nodiscard]] Status attach(gpio_num_t pps, gpio_num_t dio1) noexcept {
        if (attached_) {
            return Status::Busy;
        }
        if (pps == dio1 || !GPIO_IS_VALID_GPIO(pps) || !GPIO_IS_VALID_GPIO(dio1)) {
            return Status::InvalidArgument;
        }
        gpio_config_t config{};
        config.pin_bit_mask = (std::uint64_t{1} << pps) | (std::uint64_t{1} << dio1);
        config.mode = GPIO_MODE_INPUT;
        config.intr_type = GPIO_INTR_POSEDGE;
        if (gpio_config(&config) != ESP_OK) {
            return Status::IoError;
        }
        if (gpio_isr_handler_add(pps, ppsEdge, this) != ESP_OK) {
            return Status::IoError;
        }
        if (gpio_isr_handler_add(dio1, radioEdge, this) != ESP_OK) {
            (void)gpio_isr_handler_remove(pps);
            return Status::IoError;
        }
        pps_ = pps;
        dio1_ = dio1;
        attached_ = true;
        return Status::Ok;
    }
    void detach() noexcept {
        if (attached_) {
            (void)gpio_isr_handler_remove(dio1_);
            (void)gpio_isr_handler_remove(pps_);
            attached_ = false;
        }
    }

  private:
    static void ppsEdge(void *context) noexcept {
        auto &self = *static_cast<GpioInterrupts *>(context);
        self.manager_.onPpsFromIsr(self.clock_.nowUs());
    }
    static void radioEdge(void *context) noexcept {
        static_cast<GpioInterrupts *>(context)->manager_.onRadioIrqFromIsr();
    }
    NetworkManager &manager_;
    ISystemClock &clock_;
    gpio_num_t pps_{}, dio1_{};
    bool attached_ = false;
};
} // namespace lora_ulp::ports
