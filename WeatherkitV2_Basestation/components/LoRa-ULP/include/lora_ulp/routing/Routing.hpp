#pragma once
#include <algorithm>

#include "lora_ulp/Types.hpp"
#include <array>
#include <limits>

namespace lora_ulp::routing {

enum class LinkState : std::uint8_t { LINK_UP, LINK_DOWN, PROBING };

struct Neighbor {
    std::uint16_t node_id = NO_NODE;
    std::uint16_t advertised_rank = NO_NODE;
    std::uint16_t advertised_parent = NO_NODE;
    std::int16_t rssi = 0;
    std::int8_t snr = 0;
    std::int8_t feedback_snr = 0;
    std::int8_t required_tx_pwr_dbm = 0;
    LinkState state = LinkState::LINK_UP;
    bool has_measurement = false;
    struct {
        bool pending{};
        std::uint8_t msg_id{}, ack_id{};
        std::int8_t power{};
    } app_ack{};
    bool has_feedback = false;
    std::uint8_t probe_exponent = 0;
    std::uint64_t last_seen_ms = 0;
    std::uint64_t next_probe_ms = 0;
};

struct Parent {
    std::uint16_t id = NO_NODE;
    std::uint16_t rank = NO_NODE;
};

// Approximate radiated energy on a linear scale, with one unit of per-hop
// overhead. Three dB doubles the radiated component of a fixed-airtime frame.
inline constexpr std::uint16_t energyCost(std::int8_t dbm) noexcept {
    const int offset = static_cast<int>(dbm) + 9;
    if (offset <= 0) {
        return 2;
    }
    if (offset >= 42) {
        return 16385;
    }
    const unsigned base = 1U << static_cast<unsigned>(offset / 3);
    return static_cast<std::uint16_t>(1U + base + base * static_cast<unsigned>(offset % 3) / 3U);
}

class NeighborTable {
  public:
    explicit NeighborTable(const NetworkConfig &cfg) noexcept
        : local_(cfg.node_id), gateway_(cfg.gateway_id), is_gateway_(cfg.role == NodeRole::Gateway),
          min_(cfg.min_dbm), max_(cfg.max_dbm), target_(cfg.target_rssi), margin_(cfg.fade_margin_db) {}

    [[nodiscard]] const Neighbor *find(std::uint16_t peer) const noexcept {
        if (peer != NO_NODE) {
            for (const auto &n : entries_) {
                if (n.node_id == peer) {
                    return &n;
                }
            }
        }
        return nullptr;
    }

    // Inbound observations are independent of the remote receiver's feedback.
    void observe(std::uint16_t peer, std::int16_t rssi, std::int8_t snr, std::uint64_t now_ms) noexcept {
        if (auto *n = touch(peer, now_ms)) {
            n->rssi = n->has_measurement ? static_cast<std::int16_t>((3 * n->rssi + rssi) / 4) : rssi;
            n->snr = n->has_measurement ? static_cast<std::int8_t>((3 * n->snr + snr) / 4) : snr;
            n->has_measurement = true;
        }
    }

    void onDio(std::uint16_t peer, std::uint16_t rank, std::uint64_t now_ms,
               std::uint16_t advertised_parent = NO_NODE) noexcept {
        if ((peer == gateway_) != (rank == 0U)) {
            return;
        }
        if (auto *n = touch(peer, now_ms)) {
            n->advertised_rank = rank;
            n->advertised_parent = advertised_parent;
            restore(*n);
        }
    }

    void recover(std::uint16_t peer, std::uint64_t now_ms) noexcept {
        if (auto *n = touch(peer, now_ms)) {
            restore(*n);
        }
    }

    // Use the actual power of the acknowledged transmission, including probes.
    void feedback(std::uint16_t peer, std::int8_t sent_dbm, std::int16_t remote_rssi, std::int8_t remote_snr,
                  std::uint64_t now_ms) noexcept {
        if (auto *n = touch(peer, now_ms)) {
            n->required_tx_pwr_dbm = clamp(static_cast<int>(sent_dbm) + target_ + margin_ - remote_rssi);
            n->feedback_snr = remote_snr;
            n->has_feedback = true;
            restore(*n);
        }
    }

    void rememberAppAck(std::uint16_t peer, std::uint8_t msg_id, std::uint8_t ack_id,
                        std::int8_t power, std::uint64_t now_ms) noexcept {
        if (auto *n = touch(peer, now_ms)) { n->app_ack = {true, msg_id, ack_id, power}; }
    }

    void feedbackOnAppAck(std::uint16_t peer, const HbhReport &report, std::uint64_t now_ms) noexcept {
        auto *n = touch(peer, now_ms);
        if (!n || !n->app_ack.pending || n->app_ack.msg_id != report.msg_id ||
            n->app_ack.ack_id != report.ack_id) { return; }
        n->app_ack.pending = false;
        feedback(peer, n->app_ack.power, report.ack_rssi, 0, now_ms);
    }

    [[nodiscard]] std::int8_t txPower(std::uint16_t peer) const noexcept {
        const auto *n = find(peer);
        return n ? n->required_tx_pwr_dbm : max_;
    }

    [[nodiscard]] std::int8_t dioPower() const noexcept {
        int worst = min_;
        for (const auto &n : entries_) {
            if (n.node_id != NO_NODE && n.state == LinkState::LINK_UP && n.required_tx_pwr_dbm > worst) {
                worst = n.required_tx_pwr_dbm;
            }
        }
        return clamp(worst + margin_);
    }

    void setLocalId(std::uint16_t id) noexcept { local_ = id; }
    void forget(std::uint16_t id) noexcept {
        if (auto *entry = lookup(id)) { *entry = {}; }
    }

    [[nodiscard]] Parent selectParent(std::uint16_t avoid = NO_NODE, bool gateway_only = false) const noexcept {
        if (is_gateway_) {
            return {NO_NODE, 0};
        }
        Parent best{};
        for (const auto &n : entries_) {
            if (n.node_id == NO_NODE || n.node_id == avoid || n.advertised_rank == NO_NODE ||
                (gateway_only && n.node_id != gateway_) ||
                n.advertised_parent == local_ ||
                n.state != LinkState::LINK_UP) {
                continue;
            }
            const auto score =
                static_cast<std::uint32_t>(n.advertised_rank) + energyCost(n.required_tx_pwr_dbm);
            if (score < best.rank || (score == best.rank && score < NO_NODE && n.node_id < best.id)) {
                best = {n.node_id, static_cast<std::uint16_t>(score)};
            }
        }
        return best;
    }

    void markDown(std::uint16_t peer, std::uint64_t now_ms) noexcept {
        if (auto *n = lookup(peer)) {
            if (n->state == LinkState::LINK_UP) {
                // Inbound advertisements can restore this link before an uplink probe runs.
                n->required_tx_pwr_dbm = clamp(static_cast<int>(n->required_tx_pwr_dbm) +
                                               std::max<int>(margin_, 3));
                n->probe_exponent = 0;
                n->next_probe_ms = now_ms + 1000U;
            }
            n->state = LinkState::LINK_DOWN;
        }
    }

    [[nodiscard]] std::uint16_t dueProbe(std::uint64_t now_ms) const noexcept {
        for (const auto &n : entries_) {
            if (n.node_id != NO_NODE && n.state != LinkState::LINK_UP && n.next_probe_ms <= now_ms) {
                return n.node_id;
            }
        }
        return NO_NODE;
    }

    void probeSent(std::uint16_t peer, std::uint64_t now_ms) noexcept {
        if (auto *n = lookup(peer)) {
            if (n->state == LinkState::LINK_UP) {
                return;
            }
            n->state = LinkState::PROBING;
            if (n->probe_exponent < 6U) {
                ++n->probe_exponent;
            }
            n->next_probe_ms = now_ms + (1000U << n->probe_exponent);
        }
    }

    [[nodiscard]] std::int8_t probePower(std::uint16_t peer) const noexcept {
        const auto *n = find(peer);
        return n ? clamp(n->required_tx_pwr_dbm + 3 * (1 + n->probe_exponent)) : max_;
    }

  private:
    [[nodiscard]] std::int8_t clamp(int value) const noexcept {
        return static_cast<std::int8_t>(value < min_ ? min_ : (value > max_ ? max_ : value));
    }

    static void restore(Neighbor &n) noexcept {
        n.state = LinkState::LINK_UP;
        n.next_probe_ms = 0;
        n.probe_exponent = 0;
    }

    Neighbor *lookup(std::uint16_t peer) noexcept {
        if (peer != NO_NODE) {
            for (auto &n : entries_) {
                if (n.node_id == peer) {
                    return &n;
                }
            }
        }
        return nullptr;
    }

    Neighbor *touch(std::uint16_t peer, std::uint64_t now_ms) noexcept {
        if (peer == NO_NODE || peer == local_) {
            return nullptr;
        }
        if (auto *n = lookup(peer)) {
            n->last_seen_ms = now_ms;
            return n;
        }
        Neighbor *slot = nullptr;
        for (auto &n : entries_) {
            if (n.node_id == NO_NODE) {
                slot = &n;
                break;
            }
            if (n.state != LinkState::LINK_UP && (!slot || n.last_seen_ms < slot->last_seen_ms)) {
                slot = &n;
            }
        }
        if (slot) {
            *slot = Neighbor{};
            slot->node_id = peer;
            slot->required_tx_pwr_dbm = max_;
            slot->last_seen_ms = now_ms;
        }
        return slot;
    }

    std::array<Neighbor, MAX_NEIGHBORS> entries_{};
    std::uint16_t local_, gateway_;
    bool is_gateway_;
    std::int8_t min_, max_, target_, margin_;
};

class TrickleTimer {
  public:
    void reset(std::uint64_t now_ms) noexcept {
        interval_ms_ = 1000;
        next_ms_ = now_ms;
    }
    void onDis(std::uint64_t now_ms) noexcept { reset(now_ms); }
    [[nodiscard]] bool due(std::uint64_t now_ms) const noexcept { return now_ms >= next_ms_; }
    void sent(std::uint64_t now_ms, std::uint8_t jitter) noexcept {
        const auto half = interval_ms_ / 2U;
        next_ms_ = now_ms + half + half * jitter / 256U;
        if (interval_ms_ < 64000U) {
            interval_ms_ *= 2U;
        }
    }

  private:
    std::uint64_t next_ms_ = 0;
    std::uint32_t interval_ms_ = 1000;
};

class TopologyTable {
  public:
    explicit TopologyTable(std::uint16_t gateway) noexcept : gateway_(gateway) {}

    [[nodiscard]] Status onDao(std::uint16_t node, std::uint16_t parent) noexcept {
        if (node == NO_NODE || parent == NO_NODE || node == gateway_) {
            return Status::InvalidArgument;
        }
        auto cursor = parent;
        for (std::size_t depth = 0; cursor != gateway_; ++depth) {
            if (cursor == node || depth >= MAX_NODES) {
                return Status::NoRoute;
            }
            const auto *entry = lookup(cursor);
            if (!entry) {
                break;
            } // The parent's DAO can arrive later.
            cursor = entry->parent;
        }
        Entry *vacant = nullptr;
        for (auto &e : entries_) {
            if (e.node == node) {
                e.parent = parent;
                return Status::Ok;
            }
            if (!vacant && e.node == NO_NODE) {
                vacant = &e;
            }
        }
        if (!vacant) {
            return Status::Full;
        }
        *vacant = {node, parent};
        return Status::Ok;
    }

    [[nodiscard]] std::uint16_t parentOf(std::uint16_t node) const noexcept {
        const auto *entry = lookup(node);
        return entry ? entry->parent : NO_NODE;
    }

    void remove(std::uint16_t node) noexcept {
        for (auto &e : entries_) {
            if (e.node == node) {
                e = Entry{};
                return;
            }
        }
    }

    [[nodiscard]] Result<std::uint8_t> buildRoute(std::uint16_t dest, std::uint16_t *hops,
                                                  std::size_t capacity) const noexcept {
        if (!hops || dest == NO_NODE || dest == gateway_) {
            return {Status::InvalidArgument};
        }
        std::array<std::uint16_t, MAX_HOPS> reversed{};
        std::size_t count = 0;
        while (dest != gateway_) {
            const auto *e = lookup(dest);
            if (!e || count == reversed.size()) {
                return {Status::NoRoute};
            }
            reversed[count++] = dest;
            dest = e->parent;
        }
        if (count > capacity) {
            return {Status::Full};
        }
        for (std::size_t i = 0; i < count; ++i) {
            hops[i] = reversed[count - 1U - i];
        }
        return {Status::Ok, static_cast<std::uint8_t>(count)};
    }

  private:
    struct Entry {
        std::uint16_t node = NO_NODE, parent = NO_NODE;
    };
    const Entry *lookup(std::uint16_t node) const noexcept {
        for (const auto &e : entries_) {
            if (e.node == node) {
                return &e;
            }
        }
        return nullptr;
    }
    static_assert(MAX_HOPS > 0 && MAX_HOPS <= std::numeric_limits<std::uint8_t>::max());
    std::array<Entry, MAX_NODES> entries_{};
    std::uint16_t gateway_;
};

} // namespace lora_ulp::routing
