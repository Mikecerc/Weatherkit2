#pragma once

#include "lora_ulp/protocol/Frame.hpp"
#include <algorithm>
#include <array>
#include <limits>

namespace lora_ulp::mac {

inline constexpr std::uint32_t SECOND_US = 1'000'000;
inline constexpr std::uint32_t CFP_TX_OFFSET_US = 2'000,
                               CFP_CAD_OFFSET_US = 3'000;
inline constexpr std::uint32_t LEAF_DOWNLINK_TURNAROUND_US = 8'000;
inline constexpr std::uint32_t SLOT_LEASE_EPOCHS = 90, SLOT_REFRESH_EPOCHS = 30;
inline constexpr std::uint32_t INVALID_AIRTIME = std::numeric_limits<std::uint32_t>::max();

[[nodiscard]] constexpr std::uint32_t capCadOffsetUs(const NetworkConfig &c, unsigned index) noexcept {
    return 13'000U + index * c.cap_cad_spacing_us;
}

[[nodiscard]] constexpr std::uint32_t capLatestTxUs(const NetworkConfig &c) noexcept {
    return 2U * c.cap_cad_spacing_us - 3'000U;
}

[[nodiscard]] constexpr unsigned cadSymbols(const LoRaConfig &phy) noexcept {
    return phy.sf == 11 ? 4U : 2U;
}

// Explicit header, payload CRC, normal IQ. SX126x uses the short-SF
// preamble/header adjustments for SF5/6. Enable LDRO at >=16.384 ms/symbol.
[[nodiscard]] constexpr std::uint32_t airtimeUs(const LoRaConfig &phy, std::size_t bytes) noexcept {
    if (phy.sf < 5 || phy.sf > 12 || phy.bandwidth_hz == 0 || phy.bandwidth_hz > 500000 ||
        phy.coding_rate < 1 || phy.coding_rate > 4 || phy.preamble_symbols < 8 || bytes > MTU) {
        return INVALID_AIRTIME;
    }
    const auto sf = static_cast<int>(phy.sf);
    const std::uint64_t symbol_numerator = (std::uint64_t{1} << sf) * 1'000'000;
    const int ldro = symbol_numerator >= 16384ULL * phy.bandwidth_hz ? 2 : 0;
    const int denominator = 4 * (sf - ldro);
    const int numerator = static_cast<int>(bytes) * 8 + 16 + 20 - 4 * sf + (sf > 6 ? 8 : 0);
    const int blocks = numerator > 0 ? (numerator + denominator - 1) / denominator : 0;
    const auto symbols = static_cast<std::uint32_t>(phy.preamble_symbols) + 8U +
                         static_cast<std::uint32_t>(blocks * (phy.coding_rate + 4));
    const auto quarter_symbols = 4ULL * symbols + (sf > 6 ? 17U : 25U);
    const auto duration =
        (quarter_symbols * symbol_numerator + 4ULL * phy.bandwidth_hz - 1U) / (4ULL * phy.bandwidth_hz);
    return duration >= INVALID_AIRTIME ? INVALID_AIRTIME : static_cast<std::uint32_t>(duration);
}

[[nodiscard]] constexpr std::uint64_t prepareUs(const RadioTimingProfile &t) noexcept {
    return static_cast<std::uint64_t>(t.wakeup_from_sleep_us) + std::max(t.tx_prep_us, t.rx_prep_us);
}

inline constexpr std::size_t MAX_CFP_FRAME_BYTES =
    protocol::LINK_HEADER_SIZE + 2U + 2U * MAX_HOPS + MAX_APP_PAYLOAD_LEN;
inline constexpr std::size_t MAX_DIRECT_FRAME_BYTES = protocol::LINK_HEADER_SIZE + MAX_APP_PAYLOAD_LEN;
inline constexpr std::size_t ACK_FRAME_BYTES = protocol::LINK_HEADER_SIZE + protocol::ACK_PAYLOAD_SIZE;

[[nodiscard]] constexpr Status validate(const NetworkConfig &c, const RadioTimingProfile &t,
                                        std::size_t ack_bytes = ACK_FRAME_BYTES) noexcept {
    const auto lead = prepareUs(t);
    const auto total = static_cast<std::uint64_t>(c.cap_us) +
                       static_cast<std::uint64_t>(c.slots) * c.slot_duration_us;
    const auto data_air = airtimeUs(c.lora, MAX_CFP_FRAME_BYTES);
    const auto ack_air = airtimeUs(c.lora, ack_bytes);
    auto long_phy = c.lora;
    long_phy.preamble_symbols = c.cap_preamble_symbols;
    const auto cap_air = airtimeUs(long_phy, MAX_DIRECT_FRAME_BYTES);
    const auto transition = static_cast<std::uint64_t>(t.tx_rx_turnaround_us) +
                            std::max(t.rx_prep_us, t.tx_prep_us) + t.max_spi_op_us;
    const auto cfp_exchange = std::uint64_t{CFP_TX_OFFSET_US} + data_air + ack_air +
                              transition + c.guard_us;
    const auto leaf_exchange = std::uint64_t{capLatestTxUs(c)} + cap_air + data_air +
                               2ULL * ack_air + 2ULL * transition +
                               std::max<std::uint64_t>(transition, LEAF_DOWNLINK_TURNAROUND_US) + c.guard_us;
    // Verify CAD fits inside both preambles across the start window.
    const auto symbol_us = c.lora.sf <= 12 && c.lora.bandwidth_hz != 0
                            ? ((std::uint64_t{1} << c.lora.sf) * 1'000'000) / c.lora.bandwidth_hz
                            : 0;
    if (t.max_spi_op_us > 2000 || c.slots < 2 || c.slots > MAX_SLOTS || c.guard_us == 0 ||
        c.slot_duration_us < cfp_exchange || c.slot_duration_us <= lead ||
        c.frame_seconds == 0 || 30U % c.frame_seconds != 0 ||
        c.cap_us < leaf_exchange || total > std::uint64_t{c.frame_seconds} * SECOND_US || c.min_dbm > c.max_dbm ||
        c.cap_listen_modulo == 0 || 30U % c.cap_listen_modulo != 0 || c.parent_cad_modulo == 0 ||
        capCadOffsetUs(c, 0) < lead || c.cap_cad_spacing_us < 9'000U ||
        c.cap_cad_spacing_us < lead + (cadSymbols(c.lora) + 1U) * symbol_us ||
        c.fade_margin_db < 0 || c.node_id == NO_NODE || c.gateway_id == NO_NODE ||
        (c.role == NodeRole::Gateway) != (c.node_id == c.gateway_id) ||
        data_air == INVALID_AIRTIME || ack_air == INVALID_AIRTIME || cap_air == INVALID_AIRTIME ||
        (c.lora.preamble_symbols - cadSymbols(c.lora)) * symbol_us < CFP_CAD_OFFSET_US - CFP_TX_OFFSET_US ||
        (c.cap_preamble_symbols - 2ULL) * symbol_us < c.cap_cad_spacing_us) {
        return Status::InvalidConfig;
    }
    return Status::Ok;
}

enum class Period : std::uint8_t { Cap, Cfp };

struct Window {
    Period period;
    std::uint8_t slot;
    std::uint64_t wake;
    std::uint64_t start;
    std::uint64_t cutoff;
};

[[nodiscard]] constexpr std::uint32_t slotOffsetUs(const NetworkConfig &c, std::uint8_t slot) noexcept {
    return c.cap_us + static_cast<std::uint32_t>(slot) * c.slot_duration_us;
}

[[nodiscard]] constexpr Window window(const NetworkConfig &c, const RadioTimingProfile &t,
                                      std::uint64_t epoch, Period period, std::uint8_t slot = 0) noexcept {
    const auto lead = prepareUs(t);
    const bool cfp = period == Period::Cfp;
    const auto start = epoch + (cfp ? slotOffsetUs(c, slot) : 0);
    const auto duration = cfp ? c.slot_duration_us : c.cap_us;
    return {period, slot, start > lead ? start - lead : 0, start, start + duration - c.guard_us};
}

[[nodiscard]] inline bool active(const Schedule &s, std::uint8_t slot, std::uint16_t me) noexcept {
    return me != NO_NODE && slot < MAX_SLOTS && (s.owner[slot] == me || s.parent[slot] == me);
}

[[nodiscard]] inline std::uint16_t transmitter(const Schedule &s, std::uint8_t slot) noexcept {
    return slot < MAX_SLOTS ? s.owner[slot] : NO_NODE;
}

class SlotAllocator {
  public:
    [[nodiscard]] Status assignGateway(std::uint16_t node, std::uint8_t slots) noexcept {
        if (node == NO_NODE || slots < 2 || slots > MAX_SLOTS) {
            return Status::InvalidArgument;
        }
        const auto slot = static_cast<std::uint8_t>(slots - 1U);
        if (schedule_.owner[slot] != NO_NODE && schedule_.owner[slot] != node) {
            return Status::Full;
        }
        gateway_slot_ = slot;
        schedule_.owner[slot] = node;
        return Status::Ok;
    }

    [[nodiscard]] std::uint8_t findSlot(std::uint16_t node) const noexcept {
        for (std::uint8_t i = 0; node != NO_NODE && i < MAX_SLOTS; ++i) {
            if (schedule_.owner[i] == node) {
                return i;
            }
        }
        return SLOT_CAP_UNSYNCED;
    }

    [[nodiscard]] Status assign(std::uint16_t node, std::uint16_t parent, std::uint32_t frame,
                                std::uint8_t slots) noexcept {
        if (node == NO_NODE || parent == NO_NODE || node == parent || slots == 0 || slots > MAX_SLOTS) {
            return Status::InvalidArgument;
        }
        const auto previous = findSlot(node);
        const auto parent_slot = findSlot(parent);
        auto slot = previous;
        if (slot == SLOT_CAP_UNSYNCED || slot >= parent_slot) {
            slot = SLOT_CAP_UNSYNCED;
            std::uint8_t fallback = SLOT_CAP_UNSYNCED;
            for (std::uint8_t i = slots; i > 0; --i) {
                const auto candidate = static_cast<std::uint8_t>(i - 1U);
                if (schedule_.owner[candidate] != NO_NODE) {
                    continue;
                }
                if (fallback == SLOT_CAP_UNSYNCED) {
                    fallback = candidate;
                }
                if (candidate < parent_slot) {
                    slot = candidate;
                    break;
                }
            }
            if (slot == SLOT_CAP_UNSYNCED && previous == SLOT_CAP_UNSYNCED) {
                slot = fallback;
            }
        }
        if (slot >= slots) {
            return Status::Full;
        }
        if (previous != SLOT_CAP_UNSYNCED && previous != slot) { release(node); }
        if (slot == gateway_slot_) {
            return Status::InvalidArgument;
        }
        schedule_.owner[slot] = node;
        schedule_.parent[slot] = parent;
        seen_[slot] = frame;
        return Status::Ok;
    }

    void touch(std::uint16_t node, std::uint32_t frame) noexcept {
        const auto slot = findSlot(node);
        if (slot != SLOT_CAP_UNSYNCED) {
            seen_[slot] = frame;
        }
    }

    void release(std::uint16_t node) noexcept { clear(findSlot(node)); }

    void expire(std::uint32_t frame) noexcept {
        for (std::uint8_t slot = 0; slot < MAX_SLOTS; ++slot) {
            if (frame - seen_[slot] >= SLOT_LEASE_EPOCHS) {
                clear(slot);
            }
        }
    }

    [[nodiscard]] const Schedule &schedule() const noexcept { return schedule_; }

  private:
    void clear(std::uint8_t slot) noexcept {
        if (slot < MAX_SLOTS && slot != gateway_slot_) {
            schedule_.owner[slot] = NO_NODE;
            schedule_.parent[slot] = NO_NODE;
        }
    }

    Schedule schedule_{};
    std::array<std::uint32_t, MAX_SLOTS> seen_{};
    std::uint8_t gateway_slot_ = SLOT_CAP_UNSYNCED;
};

// Truncated binary exponential backoff, at least one backoff quantum.
[[nodiscard]] constexpr std::uint32_t backoffUs(std::uint8_t random, std::uint8_t attempt,
                                                std::uint32_t quantum_us) noexcept {
    const auto span = 1U << std::min<unsigned>(8U, static_cast<unsigned>(attempt) + 1U);
    const std::uint64_t delay = static_cast<std::uint64_t>(1U + random % span) * quantum_us;
    return static_cast<std::uint32_t>(std::min<std::uint64_t>(delay, UINT32_MAX));
}

} // namespace lora_ulp::mac
