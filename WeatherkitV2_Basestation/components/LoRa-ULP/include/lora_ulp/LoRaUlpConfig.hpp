#pragma once
#include <cstddef>
#include <cstdint>

namespace lora_ulp {
// These values form part of the ABI. Rebuild the library and all callers together.
inline constexpr std::uint32_t GUARD_US = 9000;
inline constexpr std::size_t MTU = 255;
inline constexpr std::size_t MAX_APP_PAYLOAD_LEN = 64;
inline constexpr std::uint8_t SLOT_CAP_UNSYNCED = 0xff;
inline constexpr std::size_t MAX_NEIGHBORS = 8;
inline constexpr std::size_t MAX_HOPS = 8;
inline constexpr std::size_t MAX_SLOTS = 8;
inline constexpr std::size_t MAX_NODES = 16;
inline constexpr std::size_t DEDUP_SIZE = 24;
inline constexpr std::size_t DATA_DEPTH = 4;
inline constexpr std::size_t CONTROL_DEPTH = 6;

static_assert(MAX_NEIGHBORS > 0 && MAX_NODES > 0 && MAX_HOPS > 0);
static_assert(MAX_SLOTS > 0 && MAX_SLOTS < SLOT_CAP_UNSYNCED);
static_assert(DEDUP_SIZE > 0 && DATA_DEPTH > 0 && CONTROL_DEPTH > 0);
} // namespace lora_ulp
