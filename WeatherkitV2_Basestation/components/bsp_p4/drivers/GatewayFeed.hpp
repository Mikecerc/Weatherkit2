#pragma once
#include "hal/IGpsDriver.hpp"
#include "hal/LoRaTestPacket.hpp"
#include "weather.hpp"
#include <algorithm>
#include <cstdio>
#include <iterator>
#include <map>
#include <mutex>

namespace wk {

// Physical gateway feed combining local GNSS telemetry with station telemetry received over the mesh.
class GatewayFeed final : public ITelemetryProvider,
                          public INetworkStatusProvider {
public:
  struct Route {
    int id, parent, rank;
    uint8_t slot;
  };

private:
  struct RemoteTrack {
    uint32_t lastSeq{0};
    Time prevPacketAt{0};
    bool seenOnce{false};
  };

  const Time upTimeoutMs, downTimeoutMs;
  mutable std::mutex mutex;
  Telemetry state;
  Network net;
  std::map<int, RemoteTrack> tracks;
  std::map<unsigned, std::function<void()>> observers;
  unsigned serial = 0;
  std::vector<Route> routes;

  static std::string stationName(int id) {
    char buf[16]{};
    std::snprintf(buf, sizeof(buf), "STN-%03d", id);
    return std::string(buf);
  }

  void ensureBaseNodeLocked() {
    if (!net.nodes.empty() && net.nodes.front().node_id == 0) {
      return;
    }
    Node base{0, "BASE-00", "Gateway", -1, -1, 0, 14., 0., 0., Link::Up,
              0, 0, 100., 0, 0., state.now};
    base.has_battery = false;
    base.role_mode = NodeRoleMode::GATEWAY;
    base.clock_source = ClockSource::XTAL_40MHZ;
    net.nodes.insert(net.nodes.begin(), std::move(base));
  }

  void refreshLocked(Time now) {
    state.now = std::max(state.now, now);
    net.uptime = state.now;
    ensureBaseNodeLocked();

    uint32_t totalRx = 0;
    for (auto &station : state.stations) {
      const Time age = state.now >= station.last_seen_ms
                           ? state.now - station.last_seen_ms
                           : 0;
      station.online = age <= upTimeoutMs;
    }

    for (auto &node : net.nodes) {
      if (node.node_id == 0) {
        node.last_seen_ms = state.now;
        node.has_gps_fix = state.base.fix_valid;
        node.link_state = Link::Up;
        continue;
      }
      totalRx += node.rx_packets;
      const Time age = state.now >= node.last_seen_ms
                           ? state.now - node.last_seen_ms
                           : 0;
      const bool registered = std::any_of(routes.begin(), routes.end(),
                                         [&](const Route &route) { return route.id == node.node_id; });
      if (registered || age <= upTimeoutMs) {
        node.link_state = Link::Up;
      } else if (age <= downTimeoutMs) {
        node.link_state = Link::Probing;
        node.packet_rate_hz = 0.0;
      } else {
        node.link_state = Link::Down;
        node.packet_rate_hz = 0.0;
      }
    }
    net.nodes.front().rx_packets = totalRx;

    net.packets.erase(
        std::remove_if(net.packets.begin(), net.packets.end(),
                       [&](const Packet &p) {
                         return state.now >= p.timestamp_ms &&
                                state.now - p.timestamp_ms > 2400;
                       }),
        net.packets.end());
  }

  void notifyCopy(const std::map<unsigned, std::function<void()>> &copy) const {
    for (const auto &observer : copy) {
      observer.second();
    }
  }

public:
  explicit GatewayFeed(Time upTimeout = 3500, Time downTimeout = 10000)
      : upTimeoutMs(upTimeout), downTimeoutMs(downTimeout) {}

  void publishNetworkDebug(const MeshStatus &status) {
    std::lock_guard<std::mutex> lock(mutex);
    static_cast<MeshStatus &>(net.debug) = status;
  }

  void publishNetworkDebug(const MeshStatus &status, const Node &gateway,
                           std::vector<Route> active_routes) {
    std::lock_guard<std::mutex> lock(mutex);
    static_cast<MeshStatus &>(net.debug) = status;
    ensureBaseNodeLocked();
    auto &base = net.nodes.front();
    base.sync_state = gateway.sync_state;
    base.time_source = gateway.time_source;
    base.time_source_node_id = gateway.time_source_node_id;
    base.assigned_slot = gateway.assigned_slot;
    base.tx_power_dbm = status.tx_power_dbm;
    base.tx_queue_depth = gateway.tx_queue_depth;
    base.tx_queue_capacity = gateway.tx_queue_capacity;
    base.pending_leaf_downlinks = gateway.pending_leaf_downlinks;
    base.reroute_count = gateway.reroute_count;
    base.status_busy_count = gateway.status_busy_count;
    base.cap_listen_modulo = gateway.cap_listen_modulo;
    base.parent_cad_modulo = gateway.parent_cad_modulo;
    base.clock_offset_ppm = gateway.clock_offset_ppm;
    base.last_phase_error_us = gateway.last_phase_error_us;
    base.last_sync_age_ms = gateway.last_sync_age_ms;
    base.timing_metrics_available = gateway.timing_metrics_available;
    base.phase_metrics_available = gateway.timing_metrics_available;
    base.counters_available = true;
    routes = std::move(active_routes);
    for (const auto &route : routes) {
      auto it = std::find_if(net.nodes.begin(), net.nodes.end(),
                             [&](const Node &node) { return node.node_id == route.id; });
      if (it == net.nodes.end()) {
        net.nodes.push_back({route.id, stationName(route.id), "Station", -1, -1, -1,
                             0., 0., 0., Link::Up, 0, 0, 0., 0, 0., state.now});
        it = std::prev(net.nodes.end());
        it->has_battery = false;
      }
      const auto mode = route.slot < 8 ? NodeRoleMode::RELAY_CFP : NodeRoleMode::LEAF_CAP_ONLY;
      if (it->role_mode != mode) {
        it->remote_timing_reported = false;
        it->tx_phase_available = false;
        it->sync_state = SyncState::UNKNOWN;
        it->time_source = TimeSourceKind::UNKNOWN;
        it->time_source_node_id = 0;
      }
      it->role_mode = mode;
      it->assigned_slot = route.slot;
      it->preferred_parent_id = route.parent;
      it->rank = route.rank;
      it->link_state = Link::Up;
    }
  }

  void publishRfEvent(const RfPacketEvent &event) {
    std::lock_guard<std::mutex> lock(mutex);
    net.packets.push_back(event);
    if (net.packets.size() > 128)
      net.packets.erase(net.packets.begin());
  }

  void forgetRemoteStation(int id) {
    std::lock_guard<std::mutex> lock(mutex);
    tracks.erase(id);
    net.nodes.erase(std::remove_if(net.nodes.begin(), net.nodes.end(),
                                   [id](const Node &node) { return node.node_id == id; }), net.nodes.end());
    state.stations.erase(std::remove_if(state.stations.begin(), state.stations.end(),
                                        [id](const Station &station) { return station.station_id == id; }),
                         state.stations.end());
    state.reports.erase(std::remove_if(state.reports.begin(), state.reports.end(),
                                       [id](const Detection &report) { return report.station_id == id; }),
                        state.reports.end());
  }

  void observeRemoteFrame(int sender, Time now, double rssi, double snr, bool scheduled, bool pps_locked, bool phase_valid = false, int32_t phase_us = 0) {
    std::lock_guard<std::mutex> lock(mutex);
    for (auto &node : net.nodes) {
      if (node.node_id != sender) continue;
      node.rssi_dbm = rssi;
      node.snr_db = snr;
      node.has_rx_signal = true;
      node.last_seen_ms = std::max(node.last_seen_ms, now);
      if (phase_valid) {
        node.tx_phase_available = true;
        node.tx_phase_error_us = phase_us;
      }
      if (node.remote_timing_reported) break;
      if (scheduled && pps_locked) {
        node.sync_state = SyncState::SYNCED_1PPS;
        node.time_source = TimeSourceKind::LOCAL_1PPS;
        node.time_source_node_id = 0;
      } else if (scheduled) {
        node.sync_state = SyncState::SYNCED_PASSIVE;
        node.time_source = TimeSourceKind::PARENT_CFP_ACK;
        node.time_source_node_id = node.preferred_parent_id;
      }
      break;
    }
  }

  void pushDebugPacket(const DebugPacket &packet) {
    std::lock_guard<std::mutex> lock(mutex);
    net.debug.push(packet);
  }

  void publish(Time now, const GpsFix *fix, const GpsDebug *debug = nullptr) {
    decltype(observers) notify;
    {
      std::lock_guard<std::mutex> lock(mutex);
      refreshLocked(now);
      if (fix) {
        state.base.fix_valid = fix->valid;
        state.base.sats = fix->num_sv;
        if (fix->valid) {
          state.base.pos = {fix->lat, fix->lon};
          state.base.timestamp_ms = now;
          state.base.has_position = true;
        }
      }
      if (state.now - state.base.timestamp_ms > 3000) {
        state.base.fix_valid = false;
      }
      if (debug) {
        auto events = state.gps.events;
        auto count = state.gps.event_count;
        auto status = GpsState::Starting;
        if (debug->available) {
          if (!debug->configured ||
              (debug->nav_frames && state.now - debug->nav_at > 3000)) {
            status = GpsState::Offline;
          } else if (!debug->nav_frames) {
            status = GpsState::Waiting;
          } else {
            status = state.base.fix_valid ? GpsState::Fixed : GpsState::Searching;
          }
        }
        if (!count || events[0].state != status) {
          for (size_t i = events.size() - 1; i > 0; --i) {
            events[i] = events[i - 1];
          }
          events[0] = {status, state.now};
          if (count < events.size()) {
            ++count;
          }
        }
        state.gps = *debug;
        state.gps.events = events;
        state.gps.event_count = count;
        state.gps.available = true;
      }
      if (fix) {
        notify = observers;
      }
    }
    notifyCopy(notify);
  }

  void publishRemotePacket(Time now, const LoRaTestPacket &pkt,
                           float rssi_dbm, float snr_db, bool show_packet = true, LastHopAck ack = {},
                           bool direct = true, const Node *timing = nullptr) {
    decltype(observers) notify;
    {
      std::lock_guard<std::mutex> lock(mutex);
      const int id = static_cast<int>(pkt.stationId);
      if (id <= 0) {
        return;
      }
      state.now = std::max(state.now, now);
      ensureBaseNodeLocked();

      auto findStation = [&](int sid) -> Station * {
        for (auto &s : state.stations) {
          if (s.station_id == sid) {
            return &s;
          }
        }
        return nullptr;
      };
      auto findNode = [&](int nid) -> Node * {
        for (auto &n : net.nodes) {
          if (n.node_id == nid) {
            return &n;
          }
        }
        return nullptr;
      };

      Station *station = findStation(id);
      if (!station) {
        Station s{id, stationName(id), Geo{}, 0., 0., 0., 0., 0., 0.,
                  now, true, false, false, false, false, false};
        state.stations.push_back(std::move(s));
        station = &state.stations.back();
      }

      Node *node = findNode(id);
      if (!node) {
        // The standalone receiver is a direct hop. A mesh frame can arrive
        // before the registration snapshot supplies the remote route.
        const int rank = show_packet ? 1 : -1;
        Node n{id, stationName(id), "Sensor", show_packet ? 0 : -1, -1, rank,
               static_cast<double>(pkt.txPowerDbm), 0., 0., Link::Up,
               0, 0, 100., rank, 0., now};
        n.has_battery = false;
        net.nodes.push_back(std::move(n));
        node = &net.nodes.back();
      }

      auto &track = tracks[id];
      if (track.seenOnce && pkt.sequence > track.lastSeq) {
        const uint32_t missed = pkt.sequence - track.lastSeq - 1u;
        if (missed <= 3600u) {
          node->lost_packets += missed;
        }
      }
      const Time dt = track.seenOnce && now > track.prevPacketAt
                          ? now - track.prevPacketAt
                          : 0;
      if (dt > 0 && dt < 15000) {
        const double instRate = 1000.0 / static_cast<double>(dt);
        node->packet_rate_hz =
            node->packet_rate_hz > 0.0
                ? 0.7 * node->packet_rate_hz + 0.3 * instRate
                : instRate;
      } else {
        node->packet_rate_hz = 0.0;
      }
      track.lastSeq = pkt.sequence;
      track.prevPacketAt = now;
      track.seenOnce = true;

      ++node->rx_packets;
      node->tx_packets = node->rx_packets + node->lost_packets;
      node->last_seq = pkt.sequence;
      node->ack_rate_pct =
          100.0 * static_cast<double>(node->rx_packets) /
          static_cast<double>(std::max<uint32_t>(1u, node->tx_packets));
      node->tx_power_dbm = static_cast<double>(pkt.txPowerDbm);
      node->last_hop_ack = ack;
      if (timing) {
        node->remote_timing_reported = true;
        node->clock_source = timing->clock_source;
        node->sync_state = timing->sync_state;
        node->time_source = timing->time_source;
        node->time_source_node_id = timing->time_source == TimeSourceKind::PARENT_CFP_ACK ? node->preferred_parent_id : 0;
        node->clock_offset_ppm = timing->clock_offset_ppm;
        node->last_phase_error_us = timing->last_phase_error_us;
        node->timing_metrics_available = timing->timing_metrics_available;
        node->phase_metrics_available = timing->phase_metrics_available;
        node->tx_queue_depth = timing->tx_queue_depth;
        node->tx_queue_capacity = timing->tx_queue_capacity;
      }
      if (direct) {
        node->rssi_dbm = rssi_dbm;
        node->snr_db = snr_db;
        node->has_rx_signal = true;
        station->rssi_dbm = rssi_dbm;
        station->snr_db = snr_db;
      }
      node->last_seen_ms = now;

      station->last_seen_ms = now;
      station->online = true;
      station->has_temp = pkt.tempValid();
      if (pkt.tempValid()) {
        station->temp_c = pkt.tempCentiC / 100.0;
      }
      station->has_humidity = pkt.humidityValid();
      if (pkt.humidityValid()) {
        station->humidity_pct = pkt.humidityCentiPct / 100.0;
      }
      station->has_pressure = pkt.pressureValid();
      if (pkt.pressureValid()) {
        station->pressure_hpa = pkt.pressurePa / 100.0;
      }
      station->has_battery = false;

      RemoteGpsStats gps = station->gps;
      gps.available = true;
      gps.online = pkt.gpsOnline();
      gps.fix_valid = pkt.gpsPosValid();
      gps.nav_fresh = pkt.gpsNavFresh();
      gps.pps_active = pkt.gpsPpsActive();
      gps.sat_valid = pkt.gpsSatValid();
      gps.fix_type = pkt.gpsFixType;
      gps.sats_used = pkt.gpsSatsUsed;
      gps.sats_tracked = pkt.gpsSatsTracked;
      gps.sats_visible = pkt.gpsSatsVisible;
      gps.strongest_cno = pkt.gpsStrongestCno;
      gps.nav_frames = pkt.gpsNavFrames;
      gps.pps_count = pkt.gpsPpsCount;
      gps.horizontal_accuracy_mm = pkt.gpsHAccMm;
      gps.validity_diagnostics_available = pkt.gpsDiagnosticsAvailable && pkt.gpsNavFresh();
      gps.vertical_accuracy_mm = pkt.gpsVAccMm;
      gps.position_dop_centi = pkt.gpsPDopCenti;
      gps.gnss_fix_ok = (pkt.gpsValidityFlags & 1u) != 0;
      gps.invalid_llh = (pkt.gpsValidityFlags & 2u) != 0;
      gps.altitude_m = pkt.gpsAltMslMm / 1000.0;

      const double lat = pkt.gpsLatE7 * 1e-7;
      const double lon = pkt.gpsLonE7 * 1e-7;
      if (pkt.gpsPosValid() && lat >= -90.0 && lat <= 90.0 &&
          lon >= -180.0 && lon <= 180.0) {
        gps.last_pos = {lat, lon};
        gps.has_position = true;
        station->pos = gps.last_pos;
        station->has_position = true;
      } else {
        gps.fix_valid = false;
      }
      station->gps = gps;
      node->gps = gps;
      node->has_gps_fix = gps.fix_valid;

      if (show_packet)
        net.packets.push_back({id, 0, 0, "DATA", pkt.txPowerDbm, true, now});

      refreshLocked(now);
      notify = observers;
    }
    notifyCopy(notify);
  }

  void refreshOnlineStates(Time now) {
    std::lock_guard<std::mutex> lock(mutex);
    refreshLocked(now);
  }

  Telemetry telemetry() const override {
    std::lock_guard<std::mutex> lock(mutex);
    return state;
  }
  Network network() const override {
    std::lock_guard<std::mutex> lock(mutex);
    return net;
  }
  unsigned subscribe(std::function<void()> f) override {
    std::lock_guard<std::mutex> lock(mutex);
    observers[++serial] = std::move(f);
    return serial;
  }
  void unsubscribe(unsigned id) override {
    std::lock_guard<std::mutex> lock(mutex);
    observers.erase(id);
  }
  void set_retention_ms(Time) override {}
};
} // namespace wk
