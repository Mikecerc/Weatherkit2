#include "weather.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>

namespace wk {
bool valid(const AppSettings &s) {
  auto bit = [](int x) { return x == 0 || x == 1; };
  auto preset = [](auto values, uint16_t value) {
    return std::find(values.begin(), values.end(), value) != values.end();
  };
  return preset(discovery_intervals, s.discovery_dio_interval_s) &&
         preset(empty_mesh_intervals, s.empty_mesh_discovery_interval_s) &&
         preset(holdover_intervals, s.peer_1pps_holdover_s) &&
         bit(s.imperial) && bit(s.labels) && bit(s.grid) && bit(s.roads) &&
         bit(s.osm_roads) && bit(s.minor_contours) &&
         bit(s.state_lines) && bit(s.county_lines) &&
         bit(s.places) && bit(s.contours) && bit(s.uncertainty) &&
         s.contour_smooth >= 0 && s.contour_smooth <= 10 &&
         s.brightness >= 0 && s.brightness <= 100 && s.alert_km >= 1 &&
         s.alert_km <= 63 && s.retention_min >= 5 && s.retention_min <= 120 &&
         std::all_of(s.colors.begin(), s.colors.end(),
                     [](auto c) { return c <= 0xffffff; });
}
ColorSlot node_mode_color(const Node &node) {
  if (node.role_mode == NodeRoleMode::GATEWAY) return NodeGateway;
  if (node.role_mode == NodeRoleMode::LEAF_CAP_ONLY) return NodeLeafCap;
  switch (node.sync_state) {
  case SyncState::SYNCED_1PPS:
  case SyncState::SYNCED_PEER_1PPS: return NodeRelay1Pps;
  case SyncState::SYNCED_PASSIVE:
  case SyncState::HOLDOVER: return NodeRelayPassive;
  default: return NodeUnsynced;
  }
}
ColorSlot link_color(const Node &node, bool backup) {
  if (backup) return LinkBackupProbing;
  if (node.link_state == Link::Down) return LinkDown;
  if (node.link_state == Link::Probing) return LinkBackupProbing;
  return node.role_mode == NodeRoleMode::LEAF_CAP_ONLY ? LinkCapLeaf : LinkCfpTdma;
}
ColorSlot rf_event_color(RfEventKind kind) {
  switch (kind) {
  case RfEventKind::CAP_LEAF_UPLINK: return ArrowCapUplink;
  case RfEventKind::DOWNLINK_MORE_DATA: return ArrowDownlink;
  case RfEventKind::DISCOVERY_DIO_PULSE: return PulseDiscoveryDio;
  case RfEventKind::SYNC_BORROW_1PPS: return ArrowSyncBorrow;
  case RfEventKind::LINK_PROBE: return LinkBackupProbing;
  case RfEventKind::STATUS_BUSY_BACKPRESSURE: return ArrowBusyBackpressure;
  default: return ArrowCfpData;
  }
}
const char *node_mode_name(const Node &node) {
  if (node.role_mode == NodeRoleMode::RELAY_CFP && node.sync_state == SyncState::UNKNOWN)
    return node.gps.pps_active ? "TDMA / PPS active" : "TDMA";
  switch (node_mode_color(node)) {
  case NodeGateway: return "GW";
  case NodeRelay1Pps: return "TDMA / 1PPS";
  case NodeRelayPassive: return node.sync_state == SyncState::HOLDOVER ? "TDMA / Holdover" : "TDMA / Passive";
  case NodeLeafCap: return "CAP / Leaf";
  default: return node.sync_state == SyncState::UNKNOWN ? "Mode unknown" : "Unsynced";
  }
}
const char *sync_state_name(SyncState state) {
  switch (state) {
  case SyncState::SYNCED_1PPS: return "Local 1PPS";
  case SyncState::SYNCED_PEER_1PPS: return "Peer 1PPS";
  case SyncState::SYNCED_PASSIVE: return "Passive sync";
  case SyncState::HOLDOVER: return "Holdover";
  case SyncState::FREE_RUNNING_MASTER: return "Free-Run XTAL";
  case SyncState::UNSYNCED_LISTEN: return "Unsynced";
  default: return "Sync unknown";
  }
}
const char *clock_source_name(ClockSource source) {
  switch (source) {
  case ClockSource::LSE_CRYSTAL: return "LSE";
  case ClockSource::INTERNAL_LSI: return "LSI";
  case ClockSource::INTERNAL_RC: return "Internal RC";
  case ClockSource::XTAL_40MHZ: return "40 MHz XTAL";
  default: return "Clock unknown";
  }
}
std::string time_source_name(const Node &node) {
  switch (node.time_source) {
  case TimeSourceKind::LOCAL_1PPS: return "Local 1PPS";
  case TimeSourceKind::PEER_1PPS: return "Station #" + std::to_string(node.time_source_node_id) + " GPS PPS";
  case TimeSourceKind::PARENT_CFP_ACK: return "Parent ACK (#" + std::to_string(node.time_source_node_id) + ")";
  case TimeSourceKind::GATEWAY_CRYSTAL: return "Gateway XTAL";
  case TimeSourceKind::UNSYNCED: return "Unsynced";
  default: return "Source unknown";
  }
}
std::string node_slot(const Node &node) {
  if (node.assigned_slot < 8) return "Slot " + std::to_string(node.assigned_slot);
  return node.role_mode == NodeRoleMode::LEAF_CAP_ONLY ? "CAP" : "Slot --";
}
TopologyLayout layout_topology(const Network &network) {
  constexpr int gap_x = 12, gap_y = 22, margin = 12;
  std::map<int, const Node *> nodes;
  for (const auto &node : network.nodes)
    if (node.link_state != Link::Down || node.role_mode == NodeRoleMode::GATEWAY)
      nodes.emplace(node.node_id, &node);

  std::map<int, std::vector<const Node *>> tiers;
  for (const auto &entry : nodes) {
    const Node *node = entry.second, *parent = node;
    int depth = 0;
    while (parent->role_mode != NodeRoleMode::GATEWAY &&
           depth < int(nodes.size())) {
      const auto next = nodes.find(parent->preferred_parent_id);
      if (next == nodes.end()) break;
      ++depth;
      parent = next->second;
    }
    if (parent->role_mode != NodeRoleMode::GATEWAY)
      depth = std::clamp(node->rank, 1, int(nodes.size()));
    tiers[depth].push_back(node);
  }

  TopologyLayout layout;
  for (const auto &tier : tiers) {
    const int width = int(tier.second.size()) * (layout.card_width + gap_x) - gap_x;
    layout.width = std::max(layout.width, width + 2 * margin);
  }
  std::map<int, int> parent_x;
  for (auto &tier : tiers) {
    auto &siblings = tier.second;
    auto order = [&](const Node *node) {
      const auto parent = parent_x.find(node->preferred_parent_id);
      return std::make_pair(parent == parent_x.end() ? layout.width / 2 : parent->second,
                            node->node_id);
    };
    std::sort(siblings.begin(), siblings.end(), [&](auto a, auto b) { return order(a) < order(b); });
    const int width = int(siblings.size()) * (layout.card_width + gap_x) - gap_x;
    const int y = margin + tier.first * (layout.card_height + gap_y);
    int x = (layout.width - width) / 2;
    for (const auto *node : siblings) {
      layout.positions.push_back({node->node_id, x, y});
      parent_x[node->node_id] = x + layout.card_width / 2;
      x += layout.card_width + gap_x;
    }
    layout.height = std::max(layout.height, y + layout.card_height + margin);
  }
  return layout;
}
bool TilePack::open() {
  entries.clear();
  char magic[4];
  uint32_t version, depth, count;
  Bounds b;
  static_assert(sizeof(Bounds) == 32 && sizeof(Entry) == 16);
  if (!storage.read(0, magic, 4) || std::memcmp(magic, "WKT1", 4) ||
      !storage.read(4, &version, 4) || (version < 1 || version > 3) ||
      !storage.read(8, &b, 32) ||
      !(b.south >= -90 && b.south < b.north && b.north <= 90 &&
        b.west >= -180 && b.west < b.east && b.east <= 180) ||
      !storage.read(40, &depth, 4) || depth < 1 || depth > (version == 3 ? 7u : 5u) ||
      !storage.read(44, &count, 4))
    return false;
  uint32_t format = 0;
  const size_t header = version == 3 ? 56 : version == 2 ? 52 : 48;
  if (version >= 2 && (!storage.read(48, &format, 4) || format > 1))
    return false;
  uint32_t dense_depth = depth;
  if (version == 3 && (!storage.read(52, &dense_depth, 4) || dense_depth < 1 ||
                       dense_depth > depth))
    return false;
  const auto full_count = [](unsigned levels) { return ((1u << (2 * levels)) - 1) / 3; };
  if (count < full_count(dense_depth) || count > full_count(depth) ||
      header + count * sizeof(Entry) > storage.size())
    return false;
  std::vector<Entry> index(count);
  if (!storage.read(header, index.data(), count * sizeof(Entry)))
    return false;
  size_t end = header + count * sizeof(Entry);
  unsigned previous = 0;
  for (size_t i = 0; i < index.size(); ++i) {
    const auto &e = index[i];
    if (e.z >= depth || e.x >= (1u << e.z) || e.y >= (1u << e.z) ||
        e.offset % 16 || e.offset < end || e.size < 4 || e.size > 131072 ||
        e.offset > storage.size() || e.size > storage.size() - e.offset)
      return false;
    const unsigned key = full_count(e.z) + (unsigned(e.y) << e.z) + e.x;
    if ((i && key <= previous) || (i < full_count(dense_depth) && key != i))
      return false;
    previous = key;
    end = size_t(e.offset) + e.size;
  }
  tile_format = format;
  bounds = b;
  max_zoom = int(depth) - 1;
  overview_zoom = int(dense_depth) - 1;
  entries.swap(index);
  return true;
}
const TilePack::Entry *TilePack::find(int z, int x, int y) const {
  if (entries.empty() || z < 0 || z > max_zoom || x < 0 || y < 0 ||
      x >= (1 << z) || y >= (1 << z))
    return nullptr;
  if (z <= overview_zoom)
    return &entries[((1 << (2 * z)) - 1) / 3 + (y << z) + x];
  const auto key = [](unsigned level, unsigned col, unsigned row) {
    return (level << 12) | (row << 6) | col;
  };
  const auto wanted = key(z, x, y);
  const auto it = std::lower_bound(entries.begin(), entries.end(), wanted,
      [&](const Entry &e, unsigned id) { return key(e.z, e.x, e.y) < id; });
  return it != entries.end() && key(it->z, it->x, it->y) == wanted ? &*it : nullptr;
}
bool TilePack::tile(int z, int x, int y, std::vector<uint8_t> &out) {
  const auto *e = find(z, x, y);
  if (!e)
    return false;
  out.resize(e->size);
  return storage.read(e->offset, out.data(), out.size()) &&
         (tile_format == 1 ||
          (out[0] == 255 && out[1] == 216 && out[out.size() - 2] == 255 &&
           out.back() == 217));
}
bool BilinearScaler::scale(const Pixels &src, int side, Pixels &out) {
  if (src.size() != 65536 || side < 1 || side > 1600)
    return false;
  out.resize(size_t(side) * side);
  for (int y = 0; y < side; ++y) {
    double fy = std::clamp((y + .5) * 256 / side - .5, 0., 255.);
    int a = int(fy), b = std::min(255, a + 1);
    for (int x = 0; x < side; ++x) {
      double fx = std::clamp((x + .5) * 256 / side - .5, 0., 255.);
      int l = int(fx), r = std::min(255, l + 1);
      auto gray = [&](int row, int col) {
        return (src[row * 256 + col] >> 5) & 63;
      };
      auto row = [&](int j) {
        return gray(j, l) + (gray(j, r) - gray(j, l)) * (fx - l);
      };
      int g = int(std::round(row(a) + (row(b) - row(a)) * (fy - a)));
      out[y * side + x] = uint16_t(((g >> 1) << 11) | (g << 5) | (g >> 1));
    }
  }
  return true;
}

constexpr double km = 111.195, rad = 0.017453292519943295;
struct Plane {
  Geo origin;
  double kx;
  explicit Plane(Geo p) : origin(p), kx(km * std::cos(p.lat * rad)) {}
  Geo back(double x, double y) const {
    return {origin.lat + y / km, origin.lon + x / kx};
  }
};
double distance(Geo a, Geo b) {
  return km * std::hypot((a.lon - b.lon) * std::cos((a.lat + b.lat) * .5 * rad),
                         a.lat - b.lat);
}
// AS3935 distance estimates are discrete bins. Use half the neighboring spacing
// as range noise.
static double sigma(double r) {
  constexpr int bins[] = {1,  5,  6,  8,  10, 12, 14, 17,
                          20, 24, 27, 31, 34, 37, 40};
  auto it = std::lower_bound(std::begin(bins), std::end(bins), r);
  int i = std::clamp(int(it - bins), 1, 13);
  return std::max(1., (bins[i + 1] - bins[i - 1]) * .25);
}
static void locate(Strike &s) {
  auto &ranges = s.ranges;
  if (ranges.size() < 2)
    return;
  Plane p(ranges[0].center);
  auto x = [&](const Range &r) { return (r.center.lon - p.origin.lon) * p.kx; };
  auto y = [&](const Range &r) { return (r.center.lat - p.origin.lat) * km; };
  if (ranges.size() == 2) {
    double dx = x(ranges[1]), dy = y(ranges[1]), d = std::hypot(dx, dy),
           a = ranges[0].km, b = ranges[1].km;
    if (d < 1e-8 || d > a + b + 1e-8 || d < std::abs(a - b) - 1e-8)
      return;
    double t = (a * a - b * b + d * d) / (2 * d),
           h = std::sqrt(std::max(0., a * a - t * t));
    s.points.push_back(p.back((dx * t - dy * h) / d, (dy * t + dx * h) / d));
    if (h > 1e-6)
      s.points.push_back(p.back((dx * t + dy * h) / d, (dy * t - dx * h) / d));
    return;
  }
  // Weighted linear seed followed by Gauss-Newton range residual refinement.
  double xx = 0, xy = 0, yy = 0, bx = 0, by = 0;
  for (size_t i = 1; i < ranges.size(); ++i) {
    auto r = ranges[i];
    double u = x(r), v = y(r), w = 1 / std::pow(sigma(r.km), 2);
    double rhs =
        (u * u + v * v + ranges[0].km * ranges[0].km - r.km * r.km) / 2;
    xx += w * u * u;
    xy += w * u * v;
    yy += w * v * v;
    bx += w * u * rhs;
    by += w * v * rhs;
  }
  double det = xx * yy - xy * xy;
  if (det <= 1e-10 * xx * yy)
    return;
  double px = (yy * bx - xy * by) / det, py = (xx * by - xy * bx) / det,
         residual = 0;
  for (int i = 0; i < 12; ++i) {
    xx = xy = yy = bx = by = residual = 0;
    for (auto r : ranges) {
      double dx = px - x(r), dy = py - y(r),
             d = std::max(1e-7, std::hypot(dx, dy));
      double u = dx / d, v = dy / d, e = r.km - d,
             w = 1 / std::pow(sigma(r.km), 2);
      xx += w * u * u;
      xy += w * u * v;
      yy += w * v * v;
      bx += w * u * e;
      by += w * v * e;
      residual += w * e * e;
    }
    det = xx * yy - xy * xy;
    if (det <= 1e-12)
      return;
    double dx = (yy * bx - xy * by) / det, dy = (xx * by - xy * bx) / det;
    px += dx;
    py += dy;
    if (std::hypot(dx, dy) < .001)
      break;
  }
  s.points.push_back(p.back(px, py));
  s.uncertainty_km = std::sqrt(std::max(xx, yy) / det *
                               std::max(1., residual / (ranges.size() - 2)));
}
std::vector<Strike> LightningSolver::solve(const Telemetry &t, Time retention,
                                           Time window) {
  auto reports = t.reports;
  std::stable_sort(reports.begin(), reports.end(), [](auto a, auto b) {
    return a.timestamp_ms < b.timestamp_ms;
  });
  std::vector<Strike> out;
  for (size_t i = 0; i < reports.size();) {
    Time anchor = reports[i].timestamp_ms;
    Strike strike{anchor, {}, {}, 0};
    std::map<int, Range> unique;
    do {
      auto d = reports[i++];
      if (d.timestamp_ms > t.now || t.now - d.timestamp_ms > retention ||
          !std::isfinite(d.distance_km) || d.distance_km <= 0)
        continue;
      for (const auto &station : t.stations)
        if (station.station_id == d.station_id && station.has_position)
          unique[d.station_id] = {station.pos, d.distance_km};
    } while (i < reports.size() && reports[i].timestamp_ms - anchor <= window);
    for (auto &item : unique)
      strike.ranges.push_back(item.second);
    if (!unique.empty()) {
      locate(strike);
      out.push_back(std::move(strike));
    }
  }
  return out;
}
} // namespace wk
