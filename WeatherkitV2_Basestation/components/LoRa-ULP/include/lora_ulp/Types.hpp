#pragma once
#include "LoRaUlpConfig.hpp"
#include <array>
#include <cstdint>
namespace lora_ulp {
enum class [[nodiscard]] Status : std::uint8_t {
    Ok,
    InvalidArgument,
    InvalidConfig,
    NotReady,
    Busy,
    Timeout,
    IoError,
    Full,
    NoRoute,
    NoMemory,
    Malformed
};
template <class T> struct [[nodiscard]] Result {
    Status status;
    T value{};
    explicit operator bool() const noexcept { return status == Status::Ok; }
};
enum class NodeRole : std::uint8_t { EdgeNode, Gateway };
enum class ClockSource : std::uint8_t { LSE_CRYSTAL, INTERNAL_LSI, INTERNAL_RC };
enum class SyncState : std::uint8_t {
    UNSYNCED_LISTEN, SYNCED_1PPS, SYNCED_PASSIVE, HOLDOVER, FREE_RUNNING_MASTER, SYNCED_PEER_1PPS
};
enum class NodeRoleMode : std::uint8_t { GATEWAY, RELAY_CFP, LEAF_CAP_ONLY };
enum class TxPriority : std::uint8_t { Normal, Urgent };
inline constexpr std::uint16_t BROADCAST = 0xffff, NO_NODE = 0xffff;
inline constexpr std::uint16_t UNASSIGNED_NODE = 0;
using StationUid = std::array<std::uint8_t, 12>;
struct RadioTimingProfile {
    std::uint32_t wakeup_from_sleep_us, tx_prep_us, rx_prep_us, tx_rx_turnaround_us, max_spi_op_us;
};
struct LoRaConfig {
    std::uint32_t frequency_hz = 915000000, bandwidth_hz = 500000;
    std::uint16_t preamble_symbols = 16;
    std::uint8_t sf = 7, coding_rate = 1;
};
struct NetworkConfig {
    std::uint16_t node_id = 2, gateway_id = 1;
    NodeRole role = NodeRole::EdgeNode;
    LoRaConfig lora{};
    std::uint32_t cap_us = 208000, slot_duration_us = 99000, guard_us = GUARD_US;
    std::uint16_t cap_cad_spacing_us = 14'000;
    std::uint8_t frame_seconds = 1;
    std::uint8_t slots = 8, max_retries = 2;
    std::int8_t min_dbm = -9, max_dbm = 22, target_rssi = -95, fade_margin_db = 6;
    std::uint32_t radio_poll_us = 0; // Optional fallback for missed DIO edges during active windows.
    std::array<std::uint8_t, 4> tx_base_priorities{30, 15, 10, 5};
    std::uint8_t tx_aging_weight = 3;
    std::uint16_t cap_preamble_symbols = 96;
    std::uint8_t cap_listen_modulo = 5, parent_cad_modulo = 5;
    std::uint16_t discovery_dio_interval_s = 180;
    ClockSource clock_source = ClockSource::INTERNAL_RC;
    bool has_gps_1pps = false;
    bool standby_between_adjacent_windows = false;
    bool cap_tx_cad = true;
    std::uint16_t empty_mesh_discovery_interval_s = 30; // Zero uses the normal discovery cadence.
    bool empty_mesh_double_pulse = true;
    std::uint16_t peer_1pps_holdover_s = 90; // Zero disables borrowing.
    StationUid station_uid{}; // Used when node_id is UNASSIGNED_NODE.
};

[[nodiscard]] constexpr NetworkConfig longRangeConfig() noexcept {
    NetworkConfig config;
    config.lora.sf = 11;
    config.lora.preamble_symbols = 8;
    config.cap_preamble_symbols = 28;
    config.cap_cad_spacing_us = 34'000;
    config.cap_us = 1'700'000;
    config.slot_duration_us = 820'000;
    config.slots = 4;
    config.frame_seconds = 5;
    config.cap_tx_cad = false;
    return config;
}
struct RxPacketMeta {
    std::uint16_t source_id, dest_id;
    std::uint8_t msg_id, app_pkt_type, flags;
    std::int16_t rssi;
    std::int8_t snr;
    std::uint64_t rx_timestamp_us;
    std::uint16_t previous_hop = NO_NODE;
};
enum class HbhResult : std::uint8_t { None, Ok, Dropped, Busy, Timeout };
struct HbhReport {
    HbhResult result{};
    std::uint8_t msg_id{};
    std::uint16_t peer_id = NO_NODE;
    std::int16_t peer_rssi{}, ack_rssi{};
    std::uint8_t ack_id{};
    std::int8_t ack_snr{};
};
struct NetworkStats {
    bool synced = false;
    SyncState sync_state = SyncState::UNSYNCED_LISTEN;
    NodeRoleMode role_mode = NodeRoleMode::LEAF_CAP_ONLY;
    std::uint16_t discovery_interval_s = 180;
    std::uint8_t discovery_seq_num = 0;
    std::uint64_t last_discovery_pulse_ms = 0;
    std::uint16_t preferred_parent = NO_NODE, rank = 0xffff;
    std::int8_t tx_power_dbm = 0;
    std::uint32_t queue_drops = 0, reroutes = 0, probes = 0;
    bool joined = false;
    HbhReport last_app_hbh{};
    std::uint16_t empty_mesh_discovery_interval_s = 30;
    bool empty_mesh_discovery_active = false;
    std::uint16_t peer_1pps_source_id = NO_NODE;
    std::uint64_t last_peer_1pps_sync_ms = 0;
    std::uint16_t peer_1pps_holdover_s = 90;
    bool empty_mesh_double_pulse = true;
    std::uint32_t superframe_epoch = 0;
    std::uint8_t assigned_slot = SLOT_CAP_UNSYNCED;
    std::uint8_t tx_queue_depth = 0, tx_queue_capacity = 0, pending_leaf_downlinks = 0;
    std::uint8_t cap_listen_modulo = 0, parent_cad_modulo = 0;
    std::uint16_t status_busy_count = 0;
    std::int32_t clock_offset_ppm = 0;
    std::int16_t last_phase_error_us = 0;
    std::uint32_t last_sync_age_ms = 0;
    bool timing_metrics_available = false;
};
namespace mac {
// Each slot has a fixed transmitter and, for uplinks, an associated parent.
struct Schedule {
    std::array<std::uint16_t, MAX_SLOTS> owner{};
    std::array<std::uint16_t, MAX_SLOTS> parent{};
    Schedule() noexcept {
        owner.fill(NO_NODE);
        parent.fill(NO_NODE);
    }
};

} // namespace mac
struct NodeRoute {
    std::uint16_t node = NO_NODE, parent = NO_NODE;
    std::uint8_t slot = SLOT_CAP_UNSYNCED;
};
struct NetworkDebugStats {
    bool synced{};
    std::uint32_t frame{}, pps_count{};
    std::uint64_t last_pps_us{};
    std::int8_t tx_power_dbm{};
    std::uint32_t guard_us = GUARD_US;
    std::uint8_t slot_count{};
    mac::Schedule schedule{};
    std::array<NodeRoute, MAX_NODES> routes{};
    // Indexed by the control packet's wire type minus one.
    std::array<std::uint32_t, 8> rx_control{}, tx_control{};
    std::uint32_t rx_app{}, tx_app{}, dedup_drops{}, malformed_rx{}, late_tx_drops{},
                  queue_drops{}, tx_failures{}, radio_errors{}, radio_timeouts{};
};
struct PacketTrace {
    std::uint64_t timestamp_us;
    bool is_tx, duplicate, ack_req;
    std::uint8_t pkt_type;
    std::uint16_t source_id, dest_id, previous_hop;
    std::uint8_t msg_id, len;
    std::int16_t rssi;
    std::int8_t snr, tx_power_dbm;
    std::uint16_t next_hop = NO_NODE;
    std::uint8_t flags = 0, slot = SLOT_CAP_UNSYNCED, ack_status = 0;
    bool discovery = false, leaf_downlink = false;
    bool rx_phase_valid = false;
    std::int32_t rx_phase_error_us = 0;
};
enum class RadioEvent : std::uint8_t { None, TxDone, RxDone, CadClear, CadDetected, Timeout, Error };
struct RadioPacket {
    std::size_t len;
    std::int16_t rssi;
    std::int8_t snr;
};
inline constexpr std::uint32_t EVT_RADIO_IRQ = 1, EVT_SLOT_TIMER = 2, EVT_1PPS = 4, EVT_TX_QUEUED = 8,
                               EVT_STOP = 16;
} // namespace lora_ulp
