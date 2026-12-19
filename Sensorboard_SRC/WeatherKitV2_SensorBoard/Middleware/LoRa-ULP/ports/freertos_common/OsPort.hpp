#pragma once
#include "lora_ulp/hal/IOsPort.hpp"
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#else
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#endif

namespace lora_ulp::ports {
// Reserve the default task notification word for LoRa-ULP on this task.
class OsPort final : public IOsPort {
  public:
    explicit OsPort(TaskHandle_t owner) noexcept : owner_(owner), mutex_(xSemaphoreCreateMutex()) {}
    ~OsPort() override {
        if (mutex_) {
            vSemaphoreDelete(mutex_);
        }
    }
    bool valid() const noexcept { return owner_ && mutex_; }
    bool lock(std::uint32_t ms) noexcept override {
        return mutex_ && xSemaphoreTake(mutex_, ticks(ms)) == pdTRUE;
    }
    void unlock() noexcept override { xSemaphoreGive(mutex_); }
    std::uint32_t waitEvents(std::uint32_t ms) noexcept override {
        std::uint32_t bits = 0;
        (void)xTaskNotifyWait(0, UINT32_MAX, &bits, ticks(ms));
        return bits;
    }
    void notifyEvents(std::uint32_t mask) noexcept override { (void)xTaskNotify(owner_, mask, eSetBits); }
    void notifyEventsFromIsr(std::uint32_t mask) noexcept override {
        BaseType_t wake = pdFALSE;
        (void)xTaskNotifyFromISR(owner_, mask, eSetBits, &wake);
#if defined(ESP_PLATFORM) && !defined(__riscv)
        if (wake) {
            portYIELD_FROM_ISR();
        }
#else
        portYIELD_FROM_ISR(wake);
#endif
    }
#ifdef ESP_PLATFORM
    std::uint32_t enterCriticalFromIsr() noexcept override {
        portENTER_CRITICAL_ISR(&mux_);
        return 0;
    }
    void exitCriticalFromIsr(std::uint32_t) noexcept override { portEXIT_CRITICAL_ISR(&mux_); }
    void enterCritical() noexcept override { portENTER_CRITICAL(&mux_); }
    void exitCritical() noexcept override { portEXIT_CRITICAL(&mux_); }
#else
    std::uint32_t enterCriticalFromIsr() noexcept override { return portSET_INTERRUPT_MASK_FROM_ISR(); }
    void exitCriticalFromIsr(std::uint32_t mask) noexcept override {
        portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
    }
    void enterCritical() noexcept override { taskENTER_CRITICAL(); }
    void exitCritical() noexcept override { taskEXIT_CRITICAL(); }
#endif
  private:
    static TickType_t ticks(std::uint32_t ms) noexcept {
        const auto n = (std::uint64_t{ms} * configTICK_RATE_HZ + 999U) / 1000U;
        return static_cast<TickType_t>(n < portMAX_DELAY ? n : portMAX_DELAY - 1U);
    }
#ifdef ESP_PLATFORM
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
#endif
    TaskHandle_t owner_;
    SemaphoreHandle_t mutex_;
};
} // namespace lora_ulp::ports
