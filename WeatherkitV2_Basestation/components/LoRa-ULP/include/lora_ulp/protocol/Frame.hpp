#pragma once

#include "lora_ulp/Types.hpp"
#include <array>
#include <cstring>

namespace lora_ulp::protocol {

enum PacketFlags : std::uint8_t {
    FLAG_IS_ACK = 0x01,
    FLAG_REQ_HBH_ACK = 0x02,
    FLAG_REQ_E2E_ACK = 0x04,
    FLAG_PHASE_HANDOFF = 0x04, // DIO advertises support; HBH_ACK announces a phase step.
    FLAG_IS_NACK = 0x08,
    FLAG_SYNCED_1PPS = 0x10, // Previously reserved for the unused probe flag.
    FLAG_MORE_DATA = 0x20,
    FLAG_DISCOVERY_PULSE = 0x40,
    FLAG_PPS_PHASE = 0x40, // Scheduled application frame carries a signed PPS phase trailer.
    FLAG_SOURCE_ROUTED = 0x80
};

enum class PacketType : std::uint8_t {
    HBH_ACK = 1,
    LINK_PROBE,
    JOIN_REQ,
    ROUTE_ERROR,
    DIO,
    DAO,
    DIS,
    JOIN_ACK
};

[[nodiscard]] constexpr bool isApplication(std::uint8_t type) noexcept { return type >= 0x80U; }

#pragma pack(push, 1)
enum class AckStatus : std::uint8_t { STATUS_OK, STATUS_DROPPED, STATUS_BUSY };
inline constexpr std::size_t ACK_PAYLOAD_SIZE = 13;
inline constexpr std::size_t PPS_PHASE_BYTES = 2;
inline constexpr std::int32_t PPS_PHASE_UNIT_US = 16;
inline constexpr std::uint8_t WIRE_REVISION = 0; // Legacy packet type zero was invalid.

struct MeshHeader {
    std::uint16_t source_id, dest_id, next_hop_id;
    std::uint8_t msg_id, flags, pkt_type, payload_len;
    std::uint8_t tx_slot = SLOT_CAP_UNSYNCED;
    std::uint32_t superframe_epoch = 0, generation = 0;
};
struct FrameBuffer {
    std::array<std::uint8_t, MTU> bytes{};
};
#pragma pack(pop)
static_assert(sizeof(MeshHeader) == 19 && sizeof(FrameBuffer) == MTU);
static_assert(MAX_HOPS > 0 && MAX_HOPS <= 255 && MTU <= 255);

struct SourceRoute {
    std::uint8_t hop_count{}, current_hop_index{};
    std::array<std::uint16_t, MAX_HOPS> hops{};
};

// payload points into the caller's input buffer for the lifetime of the view.
struct FrameView {
    MeshHeader header{};
    std::uint16_t previous_hop{};
    SourceRoute route{};
    const std::uint8_t *payload{};
    std::size_t len{};
};

inline constexpr std::size_t WIRE_HEADER_SIZE = sizeof(MeshHeader) + 1U;
inline constexpr std::size_t LINK_HEADER_SIZE = WIRE_HEADER_SIZE + 2U;
inline constexpr std::size_t MAX_DIRECT_PAYLOAD = MTU - LINK_HEADER_SIZE;
static_assert(LINK_HEADER_SIZE + 2U + 2U * MAX_HOPS + MAX_APP_PAYLOAD_LEN <= MTU,
              "a full source-routed application frame must fit in the radio MTU");

[[nodiscard]] constexpr std::uint16_t readLe16(const std::uint8_t *p) noexcept {
    return static_cast<std::uint16_t>(p[0] | (static_cast<std::uint16_t>(p[1]) << 8U));
}

[[nodiscard]] constexpr std::uint32_t readLe32(const std::uint8_t *p) noexcept {
    return std::uint32_t{readLe16(p)} | (std::uint32_t{readLe16(p + 2)} << 16U);
}

inline void writeLe16(std::uint8_t *p, std::uint16_t value) noexcept {
    p[0] = static_cast<std::uint8_t>(value);
    p[1] = static_cast<std::uint8_t>(value >> 8U);
}

inline void writeLe32(std::uint8_t *p, std::uint32_t value) noexcept {
    writeLe16(p, static_cast<std::uint16_t>(value));
    writeLe16(p + 2, static_cast<std::uint16_t>(value >> 16U));
}

namespace detail {
[[nodiscard]] inline bool validHeader(const MeshHeader &h, std::uint16_t previous) noexcept {
    const bool known =
        isApplication(h.pkt_type) || (h.pkt_type >= static_cast<std::uint8_t>(PacketType::HBH_ACK) &&
                                      h.pkt_type <= static_cast<std::uint8_t>(PacketType::JOIN_ACK));
    return known && (h.tx_slot < MAX_SLOTS || h.tx_slot == SLOT_CAP_UNSYNCED) &&
           (!(h.flags & FLAG_MORE_DATA) || h.pkt_type == static_cast<std::uint8_t>(PacketType::HBH_ACK)) &&
           (!(h.flags & FLAG_DISCOVERY_PULSE) || h.pkt_type == static_cast<std::uint8_t>(PacketType::DIO) ||
            (isApplication(h.pkt_type) && h.tx_slot != SLOT_CAP_UNSYNCED)) &&
           previous != BROADCAST && h.source_id != BROADCAST;
}

[[nodiscard]] inline bool validRoute(const MeshHeader &h, std::uint16_t previous,
                                     const SourceRoute &r) noexcept {
    if (r.hop_count == 0 || r.hop_count > MAX_HOPS || r.current_hop_index >= r.hop_count) {
        return false;
    }
    if (r.hops[r.current_hop_index] != h.next_hop_id || r.hops[r.hop_count - 1U] != h.dest_id ||
        previous != (r.current_hop_index == 0 ? h.source_id : r.hops[r.current_hop_index - 1U])) {
        return false;
    }
    for (std::size_t i = 0; i < r.hop_count; ++i) {
        if (r.hops[i] == BROADCAST || r.hops[i] == h.source_id) {
            return false;
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (r.hops[j] == r.hops[i]) {
                return false;
            }
        }
    }
    return true;
}
} // namespace detail

// The u16 after the common header identifies the physical sender for ACK/TPC.
// payload_len counts that field, the optional compact route and the payload.
[[nodiscard]] inline Result<std::size_t> encode(const MeshHeader &h, std::uint16_t previous,
                                                const SourceRoute &route, const std::uint8_t *payload,
                                                std::size_t len, std::uint8_t *output,
                                                std::size_t capacity) noexcept {
    const bool routed = (h.flags & FLAG_SOURCE_ROUTED) != 0;
    if (!output || (!payload && len != 0) || !detail::validHeader(h, previous) ||
        (routed && !detail::validRoute(h, previous, route))) {
        return {Status::InvalidArgument, 0};
    }
    const std::size_t prefix = LINK_HEADER_SIZE + (routed ? 2U + 2U * route.hop_count : 0U);
    if (prefix > MTU || len > MTU - prefix || capacity < prefix + len ||
        (isApplication(h.pkt_type) && len > MAX_APP_PAYLOAD_LEN)) {
        return {Status::Full, 0};
    }
    if (len != 0) {
        std::memmove(output + prefix, payload, len);
    }
    writeLe16(output, h.source_id);
    writeLe16(output + 2, h.dest_id);
    writeLe16(output + 4, h.next_hop_id);
    output[6] = h.msg_id;
    output[7] = h.flags;
    output[8] = WIRE_REVISION;
    output[9] = h.pkt_type;
    output[10] = static_cast<std::uint8_t>(prefix + len - WIRE_HEADER_SIZE);
    output[11] = h.tx_slot;
    writeLe32(output + 12, h.superframe_epoch);
    writeLe32(output + 16, h.generation);
    writeLe16(output + WIRE_HEADER_SIZE, previous);
    if (routed) {
        output[LINK_HEADER_SIZE] = route.hop_count;
        output[LINK_HEADER_SIZE + 1U] = route.current_hop_index;
        for (std::size_t i = 0; i < route.hop_count; ++i) {
            writeLe16(output + LINK_HEADER_SIZE + 2U + 2U * i, route.hops[i]);
        }
    }
    return {Status::Ok, prefix + len};
}

[[nodiscard]] inline Result<FrameView> decode(const std::uint8_t *p, std::size_t size) noexcept {
    if (!p || size < LINK_HEADER_SIZE || size > MTU || p[8] != WIRE_REVISION || p[10] != size - WIRE_HEADER_SIZE) {
        return {Status::Malformed, {}};
    }
    FrameView v{};
    v.header = {readLe16(p), readLe16(p + 2), readLe16(p + 4), p[6], p[7], p[9], p[10],
                p[11], readLe32(p + 12), readLe32(p + 16)};
    v.previous_hop = readLe16(p + WIRE_HEADER_SIZE);
    if (!detail::validHeader(v.header, v.previous_hop)) {
        return {Status::Malformed, {}};
    }
    std::size_t prefix = LINK_HEADER_SIZE;
    if ((v.header.flags & FLAG_SOURCE_ROUTED) != 0) {
        if (size < prefix + 2U) {
            return {Status::Malformed, {}};
        }
        v.route.hop_count = p[LINK_HEADER_SIZE];
        v.route.current_hop_index = p[LINK_HEADER_SIZE + 1U];
        prefix += 2U + 2U * v.route.hop_count;
        if (v.route.hop_count > MAX_HOPS || prefix > size) {
            return {Status::Malformed, {}};
        }
        for (std::size_t i = 0; i < v.route.hop_count; ++i) {
            v.route.hops[i] = readLe16(p + LINK_HEADER_SIZE + 2U + 2U * i);
        }
        if (!detail::validRoute(v.header, v.previous_hop, v.route)) {
            return {Status::Malformed, {}};
        }
    }
    v.payload = p + prefix;
    v.len = size - prefix;
    if (isApplication(v.header.pkt_type) && (v.header.flags & FLAG_PPS_PHASE)) {
        if (v.len < PPS_PHASE_BYTES) { return {Status::Malformed, {}}; }
        v.len -= PPS_PHASE_BYTES;
    }
    if (isApplication(v.header.pkt_type) && v.len > MAX_APP_PAYLOAD_LEN) {
        return {Status::Malformed, {}};
    }
    return {Status::Ok, v};
}

class DedupCache {
    static_assert(DEDUP_SIZE > 0);
    struct Entry {
        std::uint16_t source;
        std::uint8_t id;
    };
    std::array<Entry, DEDUP_SIZE> entries_{};
    std::size_t count_{}, next_{};

  public:
    [[nodiscard]] bool contains(std::uint16_t source, std::uint8_t id) const noexcept {
        for (std::size_t i = 0; i < count_; ++i) {
            if (entries_[i].source == source && entries_[i].id == id) {
                return true;
            }
        }
        return false;
    }
    void remember(std::uint16_t source, std::uint8_t id) noexcept {
        entries_[next_] = {source, id};
        next_ = (next_ + 1U) % DEDUP_SIZE;
        if (count_ < DEDUP_SIZE) {
            ++count_;
        }
    }
    void forget(std::uint16_t source) noexcept {
        for (auto &entry : entries_) {
            if (entry.source == source) { entry.source = NO_NODE; }
        }
    }
    void clear() noexcept {
        count_ = 0;
        next_ = 0;
    }
};
} // namespace lora_ulp::protocol
