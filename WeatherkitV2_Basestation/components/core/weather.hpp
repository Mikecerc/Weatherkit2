#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace wk {
using Time = uint64_t;
struct Geo {
  double lat = 0, lon = 0;
};
struct Fix {
  Geo pos;
  bool fix_valid;
  int sats;
  Time timestamp_ms;
  bool has_position = false;
};
enum class GpsState { Starting, Offline, Waiting, Searching, Fixed };
inline const char *gps_state_name(GpsState state) {
  switch (state) {
  case GpsState::Starting: return "Starting";
  case GpsState::Offline: return "Receiver offline";
  case GpsState::Waiting: return "Waiting for NAV-PVT";
  case GpsState::Searching: return "Connected / searching";
  case GpsState::Fixed: return "Position acquired";
  }
  return "";
}
struct GpsEvent {
  GpsState state{};
  Time at_ms{};
};
struct GpsDebug {
  bool available{}, configured{}, pps_input{};
  unsigned nav_frames{}, sat_frames{}, rf_frames{}, pulses{};
  Time nav_at{}, sat_at{}, rf_at{}, pulse_at{};
  unsigned fix_type{}, horizontal_accuracy_mm{};
  unsigned reported{}, tracked{}, strongest_cno{};
  unsigned noise{}, agc{}, antenna{}, antenna_power{}, interference{};
  std::array<GpsEvent, 3> events{};
  size_t event_count{};
};
struct RemoteGpsStats {
  bool available = false, online = false, fix_valid = false;
  bool nav_fresh = false, pps_active = false, sat_valid = false;
  uint8_t fix_type = 0, sats_used = 0, sats_tracked = 0, sats_visible = 0,
          strongest_cno = 0;
  uint16_t nav_frames = 0, pps_count = 0;
  uint32_t horizontal_accuracy_mm = 0;
  uint32_t vertical_accuracy_mm = 0;
  uint16_t position_dop_centi = 0;
  bool validity_diagnostics_available = false, gnss_fix_ok = false, invalid_llh = false;
  double altitude_m = 0;
  Geo last_pos{};
  bool has_position = false;
};
struct Station {
  int station_id;
  std::string name;
  Geo pos;
  double temp_c, humidity_pct, pressure_hpa, rssi_dbm, snr_db, battery_pct;
  Time last_seen_ms;
  bool online;
  bool has_position = true;
  bool has_temp = true;
  bool has_humidity = true;
  bool has_pressure = true;
  bool has_battery = true;
  RemoteGpsStats gps{};
};
struct Detection {
  int station_id;
  double distance_km, energy;
  Time timestamp_ms;
};
struct Telemetry {
  Fix base{};
  std::vector<Station> stations;
  std::vector<Detection> reports;
  Time now = 0;
  GpsDebug gps{};
};
enum class Link { Up, Probing, Down };
enum class NodeRoleMode { GATEWAY, RELAY_CFP, LEAF_CAP_ONLY, UNKNOWN };
enum class ClockSource { LSE_CRYSTAL, INTERNAL_LSI, XTAL_40MHZ, UNKNOWN, INTERNAL_RC };
enum class SyncState {
  SYNCED_1PPS, SYNCED_PEER_1PPS, SYNCED_PASSIVE, HOLDOVER,
  FREE_RUNNING_MASTER, UNSYNCED_LISTEN, UNKNOWN
};
enum class TimeSourceKind { LOCAL_1PPS, PEER_1PPS, PARENT_CFP_ACK, GATEWAY_CRYSTAL, UNSYNCED, UNKNOWN };
enum class RfEventKind {
  CFP_DATA, CAP_LEAF_UPLINK, DOWNLINK_MORE_DATA, DISCOVERY_DIO_PULSE,
  SYNC_BORROW_1PPS, LINK_PROBE, STATUS_BUSY_BACKPRESSURE
};
struct NetworkSettings {
  uint16_t discovery_dio_interval_s = 180;
  uint16_t empty_mesh_discovery_interval_s = 30;
  bool empty_mesh_double_pulse = true;
  uint16_t peer_1pps_holdover_s = 90;
};
inline constexpr std::array<uint16_t, 6> discovery_intervals{0, 60, 120, 180, 300, 600};
inline constexpr std::array<uint16_t, 4> empty_mesh_intervals{0, 15, 30, 60};
inline constexpr std::array<uint16_t, 4> holdover_intervals{30, 60, 90, 120};
struct NetworkControlSnapshot : NetworkSettings {
  uint32_t discovery_seq_num = 0;
  Time last_pulse_timestamp_ms = 0;
  bool empty_mesh_discovery_active = false;
  SyncState gateway_sync_state = SyncState::UNKNOWN;
  uint16_t gateway_peer_1pps_node_id = 0;
  uint16_t gateway_holdover_remaining_s = 0;
  uint32_t superframe_epoch = 0;
};
struct INetworkControlProvider {
  virtual bool setDiscoveryIntervalSeconds(uint16_t) = 0;
  virtual bool setEmptyMeshDiscoveryIntervalSeconds(uint16_t) = 0;
  virtual bool setEmptyMeshDoublePulse(bool) = 0;
  virtual bool setPeer1PpsHoldoverSeconds(uint16_t) = 0;
  virtual bool triggerNetworkDiscoveryPulse() = 0;
  virtual NetworkControlSnapshot getNetworkControlSnapshot() const = 0;
  virtual ~INetworkControlProvider() = default;
};
enum class HopAckStatus : uint8_t { Unreported, Ok, Dropped, Busy, Timeout };
struct LastHopAck {
  HopAckStatus status{};
  uint8_t message_id{};
  int peer_id{};
  int16_t uplink_rssi{}, ack_rssi{};
  std::optional<int8_t> ack_snr{};
};

struct Node {
  int node_id;
  std::string name, role;
  int preferred_parent_id, backup_id, rank;
  double tx_power_dbm, rssi_dbm, snr_db;
  Link link_state;
  uint32_t tx_packets, rx_packets;
  double ack_rate_pct;
  int hops;
  double battery_pct;
  Time last_seen_ms;
  uint32_t lost_packets = 0, last_seq = 0;
  double packet_rate_hz = 0;
  bool has_battery = true;
  RemoteGpsStats gps{};
  NodeRoleMode role_mode = NodeRoleMode::UNKNOWN;
  ClockSource clock_source = ClockSource::UNKNOWN;
  SyncState sync_state = SyncState::UNKNOWN;
  TimeSourceKind time_source = TimeSourceKind::UNKNOWN;
  uint16_t time_source_node_id = 0;
  bool has_gps_fix = false;
  uint8_t assigned_slot = 0xff;
  int32_t clock_offset_ppm = 0;
  int32_t last_phase_error_us = 0;
  bool phase_metrics_available = false;
  bool tx_phase_available = false;
  int32_t tx_phase_error_us = 0;
  uint32_t last_sync_age_ms = 0;
  uint8_t tx_queue_depth = 0, tx_queue_capacity = 0;
  uint16_t status_busy_count = 0;
  uint8_t pending_leaf_downlinks = 0;
  uint16_t reroute_count = 0;
  uint8_t cap_listen_modulo = 0, parent_cad_modulo = 0;
  bool timing_metrics_available = false;
  bool remote_timing_reported = false;
  bool counters_available = false;
  LastHopAck last_hop_ack{};
  bool has_rx_signal = false;
};
struct RfPacketEvent {
  int src_id, dst_id, next_hop_id;
  std::string pkt_type;
  int tx_power_dbm;
  bool success;
  Time timestamp_ms;
  RfEventKind kind = RfEventKind::CFP_DATA;
};
using Packet = RfPacketEvent;
// Control values mirror the LoRa-ULP wire format. Application types start at 0x80.
enum class DebugPacketType : uint8_t {
  Ack = 1, Probe, Join, RouteError, Dio, Dao, Dis, JoinAck, App = 0x80
};

struct DebugPacket {
  uint64_t timestamp_us{};
  bool is_tx{}, duplicate{}, ack_req{};
  DebugPacketType type{};
  uint16_t source{}, destination{}, previous_hop{};
  uint8_t msg_id{}, length{};
  int16_t rssi{};
  int8_t snr{}, tx_power_dbm{};
};

struct DebugSlot {
  static constexpr uint16_t Free = 0xffff;
  uint16_t owner = Free, parent = Free;

};

struct MeshStatus {
  bool synced{};
  uint32_t frame{}, pps_count{};
  uint64_t last_pps_us{};
  int8_t tx_power_dbm{};
  uint32_t guard_us{};
  uint8_t slot_count{};
  std::array<DebugSlot, 8> slots{};
  std::array<uint32_t, 8> rx_control{}, tx_control{};
  uint32_t rx_app{}, tx_app{}, dedup_drops{}, malformed_rx{}, late_tx_drops{},
           queue_drops{}, tx_failures{}, radio_errors{}, radio_timeouts{};
};

struct NetworkDebug : MeshStatus {
  std::array<DebugPacket, 24> packets{};
  size_t packet_count{}, next_packet{};

  void push(const DebugPacket &packet) {
    packets[next_packet] = packet;
    next_packet = (next_packet + 1) % packets.size();
    if (packet_count < packets.size())
      ++packet_count;
  }

  const DebugPacket &recent(size_t index) const {
    return packets[(next_packet + packets.size() - 1 - index) % packets.size()];
  }
};

struct Network {
  std::vector<Node> nodes;
  std::vector<Packet> packets;
  Time uptime = 0;
  NetworkDebug debug{};
};
// Notifications run after publication, outside provider locks. Read either
// snapshot in a callback.
struct ITelemetryProvider {
  virtual Telemetry telemetry() const = 0;
  virtual void set_retention_ms(Time) = 0;
  virtual unsigned subscribe(std::function<void()> callback) = 0;
  virtual void unsubscribe(unsigned token) = 0;
  virtual ~ITelemetryProvider() = default;
};
struct INetworkStatusProvider {
  virtual Network network() const = 0;
  virtual ~INetworkStatusProvider() = default;
};
enum class Command {
  Pause,
  Speed1,
  Speed2,
  Speed5,
  Strike3,
  Strike2,
  Strike1,
  Clear,
  Dropout,
  Burst,
  Front,
  CycleGatewaySync,
  ToggleRelayPpsLoss,
  TriggerBusy,
  QueueLeafDownlink
};
struct ISimulation : ITelemetryProvider, INetworkStatusProvider, INetworkControlProvider {
  virtual void command(Command) = 0;
  virtual int playback_rate() const = 0; // Zero while paused
  virtual int lightning_sensor_count() const = 0;
  virtual void set_lightning_sensor_count(int count) = 0;
  virtual std::array<int, 3> lightning_stations() const = 0;
  virtual void set_lightning_station(size_t slot, int id) = 0;
  virtual void add_station(Geo) = 0;
  virtual void trigger_strike() = 0;
  virtual void trigger_strike_at(Geo) = 0;
  virtual ~ISimulation() = default;
};
enum ColorSlot {
  Accent,
  Glass,
  Base,
  Sensor,
  Bolt,
  Box,
  Circle,
  Intersection,
  Up,
  Probing,
  Down,
  Tx,
  Rx,
  RoadMajor,
  RoadMinor,
  MapLabel,
  ContourMajor,
  ContourMinor,
  Shoreline,
  NodeGateway, NodeRelay1Pps, NodeRelayPassive, NodeLeafCap, NodeUnsynced,
  LinkCfpTdma, LinkCapLeaf, LinkBackupProbing, LinkDown,
  ArrowCfpData, ArrowCapUplink, ArrowDownlink, ArrowSyncBorrow,
  ArrowBusyBackpressure, PulseDiscoveryDio,
  StateLineColor, CountyLineColor,
  SlotCount
};
using ThemePalette = std::array<uint32_t, SlotCount>;
struct AppSettings : NetworkSettings {
  int imperial = 0, brightness = 85, alert_km = 15, retention_min = 30,
      labels = 1, uncertainty = 1, grid = 0;
  ThemePalette colors = {0xbbbbbb, 0x202020, 0xffffff, 0xdadada, 0xffd066,
                         0xea9657, 0xf5ad69, 0xffede0, 0x69dfa9, 0xf1bb64,
                         0xfe7e83, 0x86d2ff, 0xc1a3ff, 0xb0b0b0, 0x858585,
                         0xe1e1e1, 0x858585, 0x626262, 0xa1afb3,
                         0x86d2ff, 0x69dfa9, 0xc1a3ff, 0xf1bb64, 0xaab1bd,
                         0x69c9bf, 0xe6b674, 0x9b94b7, 0xfa727b,
                         0x81dcff, 0xffcc76, 0xc6a5ff, 0x7affc6,
                         0xff829d, 0x6dc8ff, 0x8ca2ab, 0x52646c};
  int roads = 0, places = 1, contours = 1, legacy_terrain = 1;
  int osm_roads = 0, minor_contours = 0;
  int contour_smooth = 6, state_lines = 1, county_lines = 0;
};
struct ISettingsStore {
  virtual bool load(AppSettings &) = 0;
  virtual bool save(const AppSettings &) = 0;
  virtual ~ISettingsStore() = default;
};
bool valid(const AppSettings &);
ColorSlot node_mode_color(const Node &);
ColorSlot link_color(const Node &, bool backup);
ColorSlot rf_event_color(RfEventKind);
const char *node_mode_name(const Node &);
const char *sync_state_name(SyncState);
const char *clock_source_name(ClockSource);
std::string time_source_name(const Node &);
std::string node_slot(const Node &);
struct TopologyPosition {
  int id, x, y;
  bool operator==(const TopologyPosition &other) const {
    return id == other.id && x == other.x && y == other.y;
  }
};
struct TopologyLayout {
  static constexpr int card_width = 140, card_height = 68;
  int width = 768, height = 380;
  std::vector<TopologyPosition> positions;
};
TopologyLayout layout_topology(const Network &);
struct ITileStorage {
  virtual size_t size() const = 0;
  virtual bool read(size_t, void *, size_t) = 0;
  virtual ~ITileStorage() = default;
};
using Pixels = std::vector<uint16_t>; // Native-endian RGB565, row major.
struct IMapTileDecoder {
  virtual bool decode(const std::vector<uint8_t> &jpeg, Pixels &tile) = 0;
  virtual ~IMapTileDecoder() = default;
};
struct IMapScaler {
  virtual bool scale(const Pixels &tile, int side, Pixels &out) = 0;
  // Map the viewport onto source pixels. Coordinates refer to pixel boundaries.
  virtual bool viewport(const uint16_t *, int, int, double, double, double,
                        uint16_t *, int, int) { return false; }
  virtual bool accelerated_viewport() const { return false; }
  virtual ~IMapScaler() = default;
};
struct BilinearScaler : IMapScaler {
  bool scale(const Pixels &, int, Pixels &) override;
};
struct Bounds {
  double south, north, west, east;
  bool contains(Geo p) const {
    return p.lat >= south && p.lat <= north && p.lon >= west && p.lon <= east;
  }
};
class TilePack {
  struct Entry {
    uint32_t z;
    uint16_t x, y;
    uint32_t offset, size;
  };
  ITileStorage &storage;
  std::vector<Entry> entries;
  const Entry *find(int z, int x, int y) const;

public:
  Bounds bounds{41.6, 48.4, -90.5, -82.3};
  int max_zoom = 0, overview_zoom = 0;
  uint32_t tile_format = 0;
  explicit TilePack(ITileStorage &s) : storage(s) {}
  bool open();
  bool has_tile(int z, int x, int y) const { return find(z, x, y) != nullptr; }
  bool tile(int z, int x, int y, std::vector<uint8_t> &out);
};
double distance(Geo a, Geo b);
struct Range {
  Geo center;
  double km;
};
struct Strike {
  Time time;
  std::vector<Range> ranges;
  std::vector<Geo> points;
  double uncertainty_km = 0;
};
struct LightningSolver {
  static constexpr Time report_window_ms = 2000;
  static std::vector<Strike> solve(const Telemetry &, Time retention_ms,
                                   Time window_ms = report_window_ms);
};
} // namespace wk
