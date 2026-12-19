#pragma once

#include "lora_ulp/Types.hpp"
#include <array>
#include <limits>

namespace lora_ulp::core {

enum class TxCategory : std::uint8_t { UrgentApp, LocalApp, RelayData, BackgroundControl, RequiredControl };

template <class Work> class TxScheduler {
  public:
    static constexpr std::size_t Capacity = 8;
    static constexpr std::size_t None = Capacity;

    struct Entry {
        Work work{};
        TxCategory category{};
        std::uint32_t epoch{}, order{}, retry_epoch{};
        std::uint8_t failures{}, busy_count{};
        bool occupied{}, deferred{};
    };

    [[nodiscard]] static bool local(TxCategory category) noexcept {
        return category == TxCategory::UrgentApp || category == TxCategory::LocalApp;
    }

    [[nodiscard]] bool push(const Work &work, TxCategory category, std::uint32_t epoch) noexcept {
        std::size_t free = None, shared = 0, nonlocal = 0, regular = 0;
        for (std::size_t i = 0; i < Capacity; ++i) {
            const auto &entry = entries_[i];
            if (!entry.occupied) {
                free = i;
            } else {
                regular += entry.category != TxCategory::RequiredControl;
                if (!local(entry.category)) {
                    ++nonlocal;
                    shared += entry.category != TxCategory::RequiredControl;
                }
            }
        }
        if (free == None || (category != TxCategory::RequiredControl && regular >= Capacity - 1) ||
            (!local(category) && nonlocal >= Capacity - 2) ||
            (!local(category) && category != TxCategory::RequiredControl && shared >= Capacity - 3)) {
            return false;
        }
        entries_[free] = {work, category, epoch, order_++, 0, 0, 0, true, false};
        return true;
    }

    template <class Eligible>
    [[nodiscard]] std::size_t select(std::uint32_t epoch, const NetworkConfig &config, Eligible eligible) noexcept {
        std::size_t best = None;
        std::uint32_t best_score = 0, best_age = 0;
        for (std::size_t i = 0; i < Capacity; ++i) {
            auto &entry = entries_[i];
            if (!entry.occupied ||
                (entry.deferred && static_cast<std::int32_t>(epoch - entry.retry_epoch) < 0) ||
                !eligible(entry.work)) {
                continue;
            }
            entry.deferred = false;
            static constexpr std::size_t Required = static_cast<std::size_t>(TxCategory::RequiredControl);
            const auto category = static_cast<std::size_t>(entry.category);
            const auto base = config.tx_base_priorities[category == Required ? 3U : category];
            const auto age = epoch - entry.epoch;
            const auto limit = std::numeric_limits<std::uint32_t>::max();
            const auto score = config.tx_aging_weight && age > (limit - base) / config.tx_aging_weight
                                   ? limit
                                   : base + age * config.tx_aging_weight;
            if (best == None || score > best_score ||
                (score == best_score && (age > best_age || (age == best_age &&
                 static_cast<std::int32_t>(entry.order - entries_[best].order) < 0)))) {
                best = i;
                best_score = score;
                best_age = age;
            }
        }
        return best;
    }

    Entry &operator[](std::size_t i) noexcept { return entries_[i]; }
    void erase(std::size_t i) noexcept { entries_[i].occupied = false; }

    void resetForNetwork(std::uint32_t epoch) noexcept {
        for (auto &entry : entries_) {
            if (!local(entry.category)) {
                entry.occupied = false;
            }
            entry.epoch = epoch;
            entry.deferred = false;
            entry.failures = entry.busy_count = 0;
        }
    }

  private:
    std::array<Entry, Capacity> entries_{};
    std::uint32_t order_{};
};
} // namespace lora_ulp::core
