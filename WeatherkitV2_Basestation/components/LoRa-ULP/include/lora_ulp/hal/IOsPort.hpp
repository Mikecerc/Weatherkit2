#pragma once
#include "lora_ulp/Types.hpp"
#include <array>
namespace lora_ulp {
// Shared producer/consumer queues use one IOsPort mutex. The owning task
// alone accesses the control queue and can select by next hop and priority.
// Queue slots remain occupied during retries; peer selection can bypass an unroutable head.
template <class T, std::size_t N> struct FixedQueue {
    std::array<T, N> items{};
    std::size_t size{};
    bool push(const T &v) noexcept {
        if (size == N) {
            return false;
        }
        items[size++] = v;
        return true;
    }
    void erase(std::size_t i) noexcept {
        for (++i; i < size; ++i) {
            items[i - 1] = items[i];
        }
        --size;
    }
};

class IOsPort {
  public:
    virtual ~IOsPort() = default;
    [[nodiscard]] virtual bool lock(std::uint32_t timeout_ms) noexcept = 0;
    virtual void unlock() noexcept = 0;
    [[nodiscard]] virtual std::uint32_t waitEvents(std::uint32_t timeout_ms) noexcept = 0;
    virtual void notifyEvents(std::uint32_t) noexcept = 0;
    virtual void notifyEventsFromIsr(std::uint32_t) noexcept = 0;
    [[nodiscard]] virtual std::uint32_t enterCriticalFromIsr() noexcept = 0;
    virtual void exitCriticalFromIsr(std::uint32_t) noexcept = 0;
    virtual void enterCritical() noexcept = 0;
    virtual void exitCritical() noexcept = 0;
};
} // namespace lora_ulp
