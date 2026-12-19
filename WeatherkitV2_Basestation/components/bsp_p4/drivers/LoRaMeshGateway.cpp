#include "LoRaMeshGateway.hpp"
#include "EspPort.hpp"
#include "GatewayFeed.hpp"
#include "Sx1262Radio.hpp"
#include "esp_log.h"
#include "lora_ulp/NetworkManager.hpp"
#include <atomic>
#include <algorithm>
#include "esp_timer.h"
#include <cmath>
#include <memory>

namespace wk {
namespace {
namespace mesh = lora_ulp;
constexpr char Tag[] = "lora_mesh";
constexpr uint8_t WeatherPayload = 0x80;
constexpr auto GatewayConfig = [] {
  auto config = mesh::longRangeConfig();
  config.role = mesh::NodeRole::Gateway;
  config.node_id = config.gateway_id;
#ifdef CONFIG_WK_MESH_GNSS_PPS
  config.has_gps_1pps = true;
#endif
  config.standby_between_adjacent_windows = true;
  return config;
}();
constexpr auto Timing = Sx1262Radio::slotTimingProfile();
static_assert(mesh::mac::validate(GatewayConfig,
                                  {Timing.wakeup_from_sleep_us, Timing.tx_prep_us, Timing.rx_prep_us,
                                   Timing.tx_rx_turnaround_us, Timing.max_spi_op_us}) == mesh::Status::Ok);

std::atomic<mesh::NetworkManager *> manager{nullptr};

mesh::Status convert(PhyStatus status) {
  switch (status) {
  case PhyStatus::Ok: return mesh::Status::Ok;
  case PhyStatus::Invalid: return mesh::Status::InvalidArgument;
  case PhyStatus::NotReady: return mesh::Status::NotReady;
  case PhyStatus::Timeout: return mesh::Status::Timeout;
  case PhyStatus::IoError: return mesh::Status::IoError;
  }
  return mesh::Status::IoError;
}

class Sx1262PhyAdapter final : public mesh::IRadioPhy {
  Sx1262Radio radio;

public:
  mesh::Status init() noexcept override {
    radio.setIrqCallback([] {
      if (auto *active = manager.load(std::memory_order_acquire))
        active->onRadioIrqFromIsr();
    });
    return convert(radio.init());
  }
  mesh::Status configureLoRa(const mesh::LoRaConfig &c) noexcept override {
    auto status = radio.configureLoRa(
        {c.frequency_hz, c.bandwidth_hz, c.preamble_symbols, c.sf, c.coding_rate});
    if (status == PhyStatus::Ok)
      status = radio.enableSlotTiming();
    return convert(status);
  }
  mesh::RadioTimingProfile getTimingProfile() const noexcept override {
    return {Timing.wakeup_from_sleep_us, Timing.tx_prep_us, Timing.rx_prep_us,
            Timing.tx_rx_turnaround_us, Timing.max_spi_op_us};
  }
  mesh::Status setTxPower(int8_t dbm) noexcept override { return convert(radio.setTxPower(dbm)); }
  mesh::Status standby() noexcept override { return convert(radio.standby()); }
  mesh::Status prepareTransmit(const uint8_t *data, size_t len) noexcept override {
    return convert(radio.prepareTransmit(data, len));
  }
  mesh::Status launchTransmit(uint32_t us) noexcept override { return convert(radio.launchTransmit(us)); }
  mesh::Status startTransmitAsync(const uint8_t *data, size_t len, uint32_t us) noexcept override {
    return convert(radio.startTransmitAsync(data, len, us));
  }
  mesh::Status startReceiveAsync(uint32_t us) noexcept override {
    if (!us)
      return mesh::Status::Timeout;
    return convert(radio.startReceiveAsync(us == UINT32_MAX ? 0 : us));
  }
  mesh::Result<mesh::RadioPacket> readPacket(uint8_t *data, size_t capacity) noexcept override {
    RadioPacket packet{};
    const auto status = convert(radio.readPacket(data, capacity, packet));
    return {status, {packet.size, static_cast<int16_t>(std::lround(packet.rssi_dbm)),
                     static_cast<int8_t>(std::lround(packet.snr_db))}};
  }
  mesh::Result<mesh::RadioEvent> readEvent() noexcept override {
    using Event = mesh::RadioEvent;
    uint16_t flags = 0;
    const auto status = convert(radio.readEvent(flags));
    if (status != mesh::Status::Ok)
      return {status};
    if (flags & (0x0020 | 0x0040))
      return {status, Event::Error};
    if (flags & 0x0002)
      return {status, Event::RxDone};
    if (flags & 0x0001)
      return {status, Event::TxDone};
    if (flags & 0x0080)
      return {status, flags & 0x0100 ? Event::CadDetected : Event::CadClear};
    if (flags & 0x0200)
      return {status, Event::Timeout};
    return {status, Event::None};
  }
  mesh::Status startCad() noexcept override { return convert(radio.startCad()); }
  mesh::Status startCadRx(uint32_t us) noexcept override { return convert(radio.startCadRx(us)); }
  mesh::Status setPreambleSymbols(uint16_t symbols) noexcept override {
    return convert(radio.setPreambleSymbols(symbols));
  }
  mesh::Status sleep() noexcept override { return convert(radio.sleep()); }
};

int view_id(uint16_t id) {
  return id == mesh::NO_NODE ? -1 : id == GatewayConfig.node_id ? 0 : id;
}
SyncState view_sync(mesh::SyncState state) {
  switch (state) {
  case mesh::SyncState::SYNCED_1PPS: return SyncState::SYNCED_1PPS;
  case mesh::SyncState::SYNCED_PEER_1PPS: return SyncState::SYNCED_PEER_1PPS;
  case mesh::SyncState::SYNCED_PASSIVE: return SyncState::SYNCED_PASSIVE;
  case mesh::SyncState::HOLDOVER: return SyncState::HOLDOVER;
  case mesh::SyncState::FREE_RUNNING_MASTER: return SyncState::FREE_RUNNING_MASTER;
  case mesh::SyncState::UNSYNCED_LISTEN: return SyncState::UNSYNCED_LISTEN;
  }
  return SyncState::UNKNOWN;
}
class GatewayRx final : public mesh::IRxHandler {
  static constexpr auto WeatherBytes = LoRaTestPacket::kEncodedSize;
  static constexpr auto LegacyReportBytes = WeatherBytes + 9;
  static constexpr auto ReportBytes = LegacyReportBytes + 1;
  static constexpr auto TimingReportBytes = ReportBytes + 8;
  GatewayFeed &feed;

public:
  explicit GatewayRx(GatewayFeed &feed) : feed(feed) {}
  mesh::HbhReport reportedAppHbh(uint8_t type, const uint8_t *data, size_t len) noexcept override {
    if (type != WeatherPayload || (len != LegacyReportBytes && len != ReportBytes && len != TimingReportBytes))
      return {};
    LoRaTestPacket packet{};
    if (!decodeLoRaTestPacket(data, WeatherBytes, packet))
      return {};
    const auto *report = data + WeatherBytes;
    using mesh::protocol::readLe16;
    if (report[0] > static_cast<uint8_t>(mesh::HbhResult::Timeout))
      return {};
    return {static_cast<mesh::HbhResult>(report[0]), report[1], readLe16(report + 3),
            static_cast<int16_t>(readLe16(report + 5)), static_cast<int16_t>(readLe16(report + 7)),
            report[2], len >= ReportBytes ? static_cast<int8_t>(report[9]) : int8_t{0}};
  }
  void onStationLeaseExpired(uint16_t id) noexcept override { feed.forgetRemoteStation(id); }
  void onAppPacket(const mesh::RxPacketMeta &meta, const uint8_t *data, size_t len) noexcept override {
    LoRaTestPacket packet{};
    if (meta.app_pkt_type != WeatherPayload || (len != WeatherBytes && len != LegacyReportBytes && len != ReportBytes && len != TimingReportBytes) ||
        !decodeLoRaTestPacket(data, WeatherBytes, packet) || packet.stationId != meta.source_id)
      return;
    const auto report = reportedAppHbh(meta.app_pkt_type, data, len);
    HopAckStatus status = HopAckStatus::Unreported;
    switch (report.result) {
    case mesh::HbhResult::Ok: status = HopAckStatus::Ok; break;
    case mesh::HbhResult::Dropped: status = HopAckStatus::Dropped; break;
    case mesh::HbhResult::Busy: status = HopAckStatus::Busy; break;
    case mesh::HbhResult::Timeout: status = HopAckStatus::Timeout; break;
    case mesh::HbhResult::None: break;
    }
    LastHopAck ack{status, report.msg_id, view_id(report.peer_id), report.peer_rssi, report.ack_rssi};
    if (len >= ReportBytes && status != HopAckStatus::Unreported && status != HopAckStatus::Timeout)
      ack.ack_snr = report.ack_snr;
    Node timing{};
    if (len == TimingReportBytes) {
      const auto *p = data + ReportBytes;
      switch (static_cast<mesh::ClockSource>(p[0] >> 5)) {
      case mesh::ClockSource::INTERNAL_RC: timing.clock_source = ClockSource::INTERNAL_RC; break;
      case mesh::ClockSource::INTERNAL_LSI: timing.clock_source = ClockSource::INTERNAL_LSI; break;
      case mesh::ClockSource::LSE_CRYSTAL: timing.clock_source = ClockSource::LSE_CRYSTAL; break;
      }
      timing.sync_state = view_sync(static_cast<mesh::SyncState>(p[0] & 7));
      timing.time_source = timing.sync_state == SyncState::SYNCED_1PPS ? TimeSourceKind::LOCAL_1PPS :
                           timing.sync_state == SyncState::UNSYNCED_LISTEN ? TimeSourceKind::UNSYNCED :
                           TimeSourceKind::PARENT_CFP_ACK;
      timing.tx_queue_depth = p[1] & 15;
      timing.tx_queue_capacity = p[1] >> 4;
      timing.clock_offset_ppm = static_cast<int32_t>(mesh::protocol::readLe32(p + 2));
      const auto phase = static_cast<int16_t>(mesh::protocol::readLe16(p + 6));
      timing.timing_metrics_available = timing.clock_offset_ppm != INT32_MIN;
      timing.phase_metrics_available = phase != INT16_MIN;
      timing.last_phase_error_us = timing.phase_metrics_available ? phase * 32 : 0;
    }
    feed.publishRemotePacket(static_cast<Time>(esp_timer_get_time() / 1000), packet, meta.rssi, meta.snr,
                             false, ack, meta.previous_hop == meta.source_id,
                             len == TimingReportBytes ? &timing : nullptr);
    if (packet.gpsDiagnosticsAvailable) {
      ESP_LOGI(Tag, "Station %u GNSS: fix=%u position_valid=%u used=%u tracked=%u best_cno=%u "
                   "hacc_mm=%lu vacc_mm=%lu pdop_centi=%u gnssFixOK=%u invalidLlh=%u pps=%u",
               static_cast<unsigned>(packet.stationId), static_cast<unsigned>(packet.gpsFixType),
               static_cast<unsigned>(packet.gpsPosValid()), static_cast<unsigned>(packet.gpsSatsUsed),
               static_cast<unsigned>(packet.gpsSatsTracked), static_cast<unsigned>(packet.gpsStrongestCno),
               static_cast<unsigned long>(packet.gpsHAccMm), static_cast<unsigned long>(packet.gpsVAccMm),
               static_cast<unsigned>(packet.gpsPDopCenti), static_cast<unsigned>((packet.gpsValidityFlags & 1u) != 0),
               static_cast<unsigned>((packet.gpsValidityFlags & 2u) != 0), static_cast<unsigned>(packet.gpsPpsActive()));
    }
  }
  void onPeerTimingSample(uint16_t id, uint64_t timestamp_us) noexcept override {
    feed.publishRfEvent({view_id(id), 0, 0, "Peer 1PPS", 0, true, timestamp_us / 1000,
                         RfEventKind::SYNC_BORROW_1PPS});
  }
  void onPacketTrace(const mesh::PacketTrace &p) noexcept override {
    feed.pushDebugPacket({p.timestamp_us, p.is_tx, p.duplicate, p.ack_req,
                          static_cast<DebugPacketType>(p.pkt_type), p.source_id, p.dest_id, p.previous_hop,
                          p.msg_id, p.len, p.rssi, p.snr, p.tx_power_dbm});
    using namespace mesh::protocol;
    const auto type = static_cast<PacketType>(p.pkt_type);
    const int sender = view_id(p.previous_hop), recipient = view_id(p.next_hop);
    if (!p.is_tx && type != PacketType::HBH_ACK && sender > 0)
      feed.observeRemoteFrame(sender, p.timestamp_us / 1000, p.rssi, p.snr,
                              p.slot < GatewayConfig.slots,
                              (p.flags & FLAG_SYNCED_1PPS) != 0, p.rx_phase_valid, p.rx_phase_error_us);
    const bool busy = type == PacketType::HBH_ACK &&
                      p.ack_status == static_cast<uint8_t>(AckStatus::STATUS_BUSY);
    const bool app = isApplication(p.pkt_type);
    if (p.duplicate || (!app && !busy && !p.discovery && type != PacketType::LINK_PROBE)) return;
    const auto kind = p.discovery ? RfEventKind::DISCOVERY_DIO_PULSE :
                      busy ? RfEventKind::STATUS_BUSY_BACKPRESSURE :
                      type == PacketType::LINK_PROBE ? RfEventKind::LINK_PROBE :
                      p.leaf_downlink ? RfEventKind::DOWNLINK_MORE_DATA :
                      p.slot == mesh::SLOT_CAP_UNSYNCED ? RfEventKind::CAP_LEAF_UPLINK : RfEventKind::CFP_DATA;
    feed.publishRfEvent({sender, view_id(p.dest_id), recipient, "", p.tx_power_dbm,
                         true, p.timestamp_us / 1000, kind});
  }
};
} // namespace

bool LoRaMeshGateway::start(GatewayFeed &feed, const NetworkSettings &settings) {
  feed_ = &feed;
  boot_settings_ = settings;
  return xTaskCreatePinnedToCore(run, "LoRaMesh", 8192, this, 6, nullptr,
                                 CONFIG_ESP_MAIN_TASK_AFFINITY) == pdPASS;
}

void LoRaMeshGateway::run(void *context) {
  auto &gateway = *static_cast<LoRaMeshGateway *>(context);
  auto &feed = *gateway.feed_;
  auto config = GatewayConfig;
  config.discovery_dio_interval_s = gateway.boot_settings_.discovery_dio_interval_s;
  config.empty_mesh_discovery_interval_s = gateway.boot_settings_.empty_mesh_discovery_interval_s;
  config.empty_mesh_double_pulse = gateway.boot_settings_.empty_mesh_double_pulse;
  config.peer_1pps_holdover_s = gateway.boot_settings_.peer_1pps_holdover_s;
  auto os = std::make_unique<mesh::ports::OsPort>(xTaskGetCurrentTaskHandle());
  auto clock = std::make_unique<mesh::ports::EspClock>(*os);
  if (os->valid() && clock->init() == mesh::Status::Ok) {
    static mesh::NetworkManager network(config, std::make_unique<Sx1262PhyAdapter>(),
                                       std::move(clock), std::move(os),
                                       std::make_unique<mesh::ports::EspRng>(), std::make_unique<GatewayRx>(feed));
    for (;;) {
      const auto status = network.start();
      if (status == mesh::Status::Ok)
        break;
      ESP_LOGW(Tag, "Gateway initialization failed (%u)", static_cast<unsigned>(status));
      vTaskDelay(pdMS_TO_TICKS(5000));
    }
    manager.store(&network, std::memory_order_release);
    ESP_LOGI(Tag, "Gateway ready at SF%u / %lu kHz, %u slots per %u s frame, %s1PPS acquisition",
             config.lora.sf, static_cast<unsigned long>(config.lora.bandwidth_hz / 1000U),
             config.slots, config.frame_seconds, config.has_gps_1pps ? "local and peer " : "peer ");
    network.runLoop();
    manager.store(nullptr, std::memory_order_release);
  } else {
    ESP_LOGE(Tag, "Unable to initialize mesh task synchronization");
  }
  clock.reset();
  os.reset();
  vTaskDelete(nullptr);
}

void LoRaMeshGateway::ppsFromIsr(uint64_t timestamp_us) {
  if (auto *active = manager.load(std::memory_order_acquire))
    active->onPpsFromIsr(timestamp_us);
}

bool LoRaMeshGateway::setDiscoveryIntervalSeconds(uint16_t value) {
  auto *active = manager.load(std::memory_order_acquire);
  return active && active->setDiscoveryDioInterval(value) == mesh::Status::Ok;
}
bool LoRaMeshGateway::setEmptyMeshDiscoveryIntervalSeconds(uint16_t value) {
  auto *active = manager.load(std::memory_order_acquire);
  return active && active->setEmptyMeshDiscoveryInterval(value) == mesh::Status::Ok;
}
bool LoRaMeshGateway::setEmptyMeshDoublePulse(bool value) {
  auto *active = manager.load(std::memory_order_acquire);
  return active && active->setEmptyMeshDoublePulse(value) == mesh::Status::Ok;
}
bool LoRaMeshGateway::setPeer1PpsHoldoverSeconds(uint16_t value) {
  auto *active = manager.load(std::memory_order_acquire);
  return active && active->setPeer1PpsHoldover(value) == mesh::Status::Ok;
}
bool LoRaMeshGateway::triggerNetworkDiscoveryPulse() {
  auto *active = manager.load(std::memory_order_acquire);
  return active && active->triggerNetworkDiscoveryPulse() == mesh::Status::Ok;
}
NetworkControlSnapshot LoRaMeshGateway::getNetworkControlSnapshot() const {
  NetworkControlSnapshot snapshot;
  static_cast<NetworkSettings &>(snapshot) = boot_settings_;
  auto *active = manager.load(std::memory_order_acquire);
  if (!active) return snapshot;
  const auto stats = active->getStats();
  snapshot.discovery_dio_interval_s = stats.discovery_interval_s;
  snapshot.empty_mesh_discovery_interval_s = stats.empty_mesh_discovery_interval_s;
  snapshot.empty_mesh_double_pulse = stats.empty_mesh_double_pulse;
  snapshot.peer_1pps_holdover_s = stats.peer_1pps_holdover_s;
  snapshot.discovery_seq_num = stats.discovery_seq_num;
  snapshot.last_pulse_timestamp_ms = stats.last_discovery_pulse_ms;
  snapshot.empty_mesh_discovery_active = stats.empty_mesh_discovery_active;
  snapshot.gateway_sync_state = view_sync(stats.sync_state);
  snapshot.superframe_epoch = stats.superframe_epoch;
  if (stats.peer_1pps_source_id != mesh::NO_NODE) {
    snapshot.gateway_peer_1pps_node_id = stats.peer_1pps_source_id;
    const auto now = static_cast<Time>(esp_timer_get_time() / 1000);
    const auto age = (now >= stats.last_peer_1pps_sync_ms ? now - stats.last_peer_1pps_sync_ms : 0) / 1000;
    if (age < stats.peer_1pps_holdover_s)
      snapshot.gateway_holdover_remaining_s = stats.peer_1pps_holdover_s - age;
  }
  return snapshot;
}

void LoRaMeshGateway::publishDebug(GatewayFeed &feed) const {
  auto *active = manager.load(std::memory_order_acquire);
  if (!active)
    return;
  const auto s = active->getDebugStats();
  MeshStatus view{};
  view.synced = s.synced;
  view.frame = s.frame;
  view.pps_count = s.pps_count;
  view.last_pps_us = s.last_pps_us;
  view.tx_power_dbm = s.tx_power_dbm;
  view.guard_us = s.guard_us;
  view.slot_count = s.slot_count;
  static_assert(view.slots.size() == mesh::MAX_SLOTS);
  for (size_t i = 0; i < s.slot_count; ++i)
    view.slots[i] = {s.schedule.owner[i], s.schedule.parent[i]};
  view.rx_control = s.rx_control;
  view.tx_control = s.tx_control;
  view.rx_app = s.rx_app;
  view.tx_app = s.tx_app;
  view.dedup_drops = s.dedup_drops;
  view.malformed_rx = s.malformed_rx;
  view.late_tx_drops = s.late_tx_drops;
  view.queue_drops = s.queue_drops;
  view.tx_failures = s.tx_failures;
  view.radio_errors = s.radio_errors;
  view.radio_timeouts = s.radio_timeouts;
  const auto stats = active->getStats();
  Node gateway{};
  gateway.sync_state = view_sync(stats.sync_state);
  gateway.time_source = gateway.sync_state == SyncState::SYNCED_1PPS ? TimeSourceKind::LOCAL_1PPS :
                        gateway.sync_state == SyncState::SYNCED_PEER_1PPS ? TimeSourceKind::PEER_1PPS :
                        TimeSourceKind::GATEWAY_CRYSTAL;
  gateway.time_source_node_id = gateway.time_source == TimeSourceKind::PEER_1PPS ?
                                  stats.peer_1pps_source_id : 0;
  gateway.assigned_slot = stats.assigned_slot;
  gateway.clock_offset_ppm = stats.clock_offset_ppm;
  gateway.last_phase_error_us = stats.last_phase_error_us;
  gateway.last_sync_age_ms = stats.last_sync_age_ms;
  gateway.timing_metrics_available = stats.timing_metrics_available;
  gateway.tx_queue_depth = stats.tx_queue_depth;
  gateway.tx_queue_capacity = stats.tx_queue_capacity;
  gateway.status_busy_count = stats.status_busy_count;
  gateway.pending_leaf_downlinks = stats.pending_leaf_downlinks;
  gateway.reroute_count = std::min<uint32_t>(stats.reroutes, UINT16_MAX);
  gateway.cap_listen_modulo = stats.cap_listen_modulo;
  gateway.parent_cad_modulo = stats.parent_cad_modulo;
  std::vector<GatewayFeed::Route> routes;
  for (const auto &route : s.routes) {
    if (route.node == mesh::NO_NODE) continue;
    uint16_t parent = route.parent;
    int rank = 1;
    while (parent != GatewayConfig.node_id && rank <= int(s.routes.size())) {
      const auto next = std::find_if(s.routes.begin(), s.routes.end(),
                                     [parent](const auto &entry) { return entry.node == parent; });
      if (next == s.routes.end() || parent == mesh::NO_NODE) break;
      parent = next->parent;
      ++rank;
    }
    routes.push_back({view_id(route.node), view_id(route.parent),
                      parent == GatewayConfig.node_id ? rank : -1, route.slot});
  }
  feed.publishNetworkDebug(view, gateway, std::move(routes));
}
} // namespace wk
