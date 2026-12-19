#pragma once
#include "stm32u0xx_hal.h"
#include "lora_ulp/hal/ISystemClock.hpp"
#include "lora_ulp/hal/IOsPort.hpp"

namespace lora_ulp::ports {
// Board supplies free-running TIM2 at 1 MHz. Channel 1 is compare-only.
class Tim2Clock final : public ISystemClock {
  public:
    explicit Tim2Clock(IOsPort &os) noexcept : os_(os) {}
    void enable(std::uint32_t priority) noexcept {
        TIM2->SR = ~(TIM_SR_UIF | TIM_SR_CC1IF);
        TIM2->DIER |= TIM_DIER_UIE;
        HAL_NVIC_SetPriority(TIM2_IRQn, priority, 0);
        HAL_NVIC_EnableIRQ(TIM2_IRQn);
    }
    std::uint64_t nowUs() const noexcept override {
        const auto mask = __get_PRIMASK();
        __disable_irq();
        auto hi = high_;
        auto lo = TIM2->CNT;
        if (TIM2->SR & TIM_SR_UIF) {
            ++hi;
            lo = TIM2->CNT;
        }
        __set_PRIMASK(mask);
        return (std::uint64_t{hi} << 32U) | lo;
    }
    Status armAlarmAtUs(std::uint64_t target) noexcept override {
        const auto mask = __get_PRIMASK();
        __disable_irq();
        cancelAlarm();
        const auto now = nowUs();
        if (target > now && target - now > UINT32_MAX) {
            __set_PRIMASK(mask);
            return Status::InvalidArgument;
        }
        TIM2->CCR1 = static_cast<std::uint32_t>(target);
        TIM2->SR = ~TIM_SR_CC1IF;
        TIM2->DIER |= TIM_DIER_CC1IE;
        const bool due = nowUs() >= target;
        if (due) {
            cancelAlarm();
        }
        __set_PRIMASK(mask);
        if (due) {
            os_.notifyEvents(EVT_SLOT_TIMER);
        }
        return Status::Ok;
    }
    void cancelAlarm() noexcept override { TIM2->DIER &= ~TIM_DIER_CC1IE; }
    void irq() noexcept {
        const auto pending = TIM2->SR & TIM2->DIER;
        if (pending & TIM_SR_UIF) {
            ++high_;
            TIM2->SR = ~TIM_SR_UIF;
        }
        if (pending & TIM_SR_CC1IF) {
            cancelAlarm();
            TIM2->SR = ~TIM_SR_CC1IF;
            os_.notifyEventsFromIsr(EVT_SLOT_TIMER);
        }
    }

  private:
    IOsPort &os_;
    volatile std::uint32_t high_ = 0;
};
} // namespace lora_ulp::ports
