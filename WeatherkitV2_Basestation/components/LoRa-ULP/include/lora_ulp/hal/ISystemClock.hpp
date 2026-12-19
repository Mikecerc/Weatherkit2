#pragma once
#include "lora_ulp/Types.hpp"
namespace lora_ulp {
class ISystemClock {
  public:
    virtual ~ISystemClock() = default;
    [[nodiscard]] virtual std::uint64_t nowUs() const noexcept = 0;
    [[nodiscard]] virtual Status armAlarmAtUs(std::uint64_t) noexcept = 0;
    virtual void cancelAlarm() noexcept = 0;
    [[nodiscard]] std::uint64_t nowMs() const noexcept { return nowUs() / 1000U; }
};
} // namespace lora_ulp
