#pragma once

#include "../Common/BusInterfaces.hpp"

namespace wk {

class As3935 {
public:
    struct Config {
        bool outdoor{true};
        std::uint8_t noiseFloor{2};       // 0–7
        std::uint8_t watchdogThreshold{2}; // 0–15
        std::uint8_t spikeRejection{2};   // 0–15
        bool maskDisturber{false};
        std::uint8_t tuningCapCode{0};    // Board-specific measurement, in 8 pF steps (0–15).
    };

    enum class EventKind : std::uint8_t { Noise, Disturber, Lightning, DistanceChanged };

    struct Event {
        EventKind kind{};
        // Storm front estimate for Lightning and DistanceChanged. 1 means overhead,
        // 0x3F means out of range. Other events leave this field at 0x3F.
        std::uint8_t distanceKm{0x3F};
        std::uint32_t energy{0}; // Unitless 21-bit value, only valid for Lightning.
    };

    explicit As3935(I2cBus& bus) noexcept : bus_{bus} {}
    As3935(const As3935&) = delete;
    As3935& operator=(const As3935&) = delete;

    // Call from task context. Use one task for initialization and event reads.
    [[nodiscard]] Status init() noexcept { return init(Config{}); }
    [[nodiscard]] Status init(const Config& config) noexcept;
    // Uses the task's default notification slot. Clear before deleting the task.
    void setNotifyTask(TaskHandle_t task) noexcept;
    void onIrqIsr() noexcept;
    // Call after consuming a task notification. NoData means no IRQ pending.
    // Busy means an IRQ arrived during the settling delay and is still pending.
    // After a bus error, an asserted IRQ stays pending for a bounded caller retry.
    [[nodiscard]] Result<Event> readEvent() noexcept;

private:
    [[nodiscard]] Status writeRegister(std::uint8_t reg, std::uint8_t value) noexcept;
    [[nodiscard]] Status calibrate(std::uint8_t tuningCapCode) noexcept;

    I2cBus& bus_;
    std::uint8_t address_{0};
    TaskHandle_t notifyTask_{nullptr};
    TickType_t irqTick_{0};
    bool irqPending_{false};
    bool ready_{false};
};

} // namespace wk
