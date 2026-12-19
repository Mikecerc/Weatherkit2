#include "VectorMap.hpp"
#include "src/libs/lz4/lz4.h"
#include <algorithm>
#include <cstring>
#ifdef ESP_PLATFORM
#include "esp_memory_utils.h"
#endif
namespace wk {
namespace {
constexpr size_t vector_partition_size = 2 * 1024 * 1024;
constexpr size_t max_uncompressed_size = 4 * 1024 * 1024;

class VectorBuffer final : public ITileStorage {
  const std::vector<char> &bytes;
public:
  explicit VectorBuffer(const std::vector<char> &data) : bytes(data) {}
  size_t size() const override { return bytes.size(); }
  bool read(size_t offset, void *dest, size_t count) override {
    if (offset > bytes.size() || count > bytes.size() - offset)
      return false;
    std::memcpy(dest, bytes.data() + offset, count);
    return true;
  }
};
constexpr bool is_regional_path(unsigned kind) {
  return kind >= RegionalRoad && kind <= CampusPath;
}
} // namespace

bool VectorMap::open(ITileStorage &src) {
  char magic[4];
  if (!src.read(0, magic, sizeof(magic)))
    return false;
  if (std::memcmp(magic, "WKVZ", 4) != 0)
    return open_uncompressed(src, false);

  uint32_t lengths[2];
  constexpr size_t header = sizeof(magic) + sizeof(lengths);
  if (src.size() < header || !src.read(sizeof(magic), lengths, sizeof(lengths)))
    return false;
  const auto raw_size = lengths[0], packed_size = lengths[1];
  if (raw_size < 92 || raw_size > max_uncompressed_size || !packed_size ||
      packed_size > vector_partition_size - header || packed_size > src.size() - header)
    return false;

  std::vector<char> raw(raw_size);
  {
    std::vector<char> packed(packed_size);
    if (!src.read(header, packed.data(), packed.size()) ||
        LZ4_decompress_safe(packed.data(), raw.data(), int(packed_size), int(raw_size)) !=
            int(raw_size))
      return false;
  }
  VectorBuffer archive(raw);
  return open_uncompressed(archive, true);
}

bool VectorMap::open_uncompressed(ITileStorage &src, bool delta_points) {
  static_assert(sizeof(Geometry) == 16 && sizeof(Record) == 48 &&
                sizeof(Cell) == 8 && sizeof(UV) == 4);
  VectorMap m;
  char magic[4];
  uint32_t version, n[3];
  uint16_t dims[2];
  if (!src.read(0, magic, 4) || std::memcmp(magic, "WKVM", 4) ||
      !src.read(4, &version, 4) || (version < 1 || version > 3) ||
      !src.read(8, &m.bounds, 32) || !src.read(40, dims, 4) || dims[0] != 16 ||
      dims[1] != 16 || !src.read(44, n, 12))
    return false;
  auto b = m.bounds;
  if (!(b.south >= -90 && b.south < b.north && b.north <= 90 &&
        b.west >= -180 && b.west < b.east && b.east <= 180))
    return false;
  uint32_t lines = 0;
  if (version >= 2 && !src.read(56, &lines, 4))
    return false;
  const size_t header = version == 3 ? 92 : version == 2 ? 60 : 56;
  if (version == 3) {
    auto &r = m.regional_bounds;
    if (!src.read(60, &r, sizeof(r)) ||
        !(r.south >= b.south && r.south < r.north && r.north <= b.north &&
          r.west >= b.west && r.west < r.east && r.east <= b.east))
      return false;
  }
  uint64_t end = header + 18ull * lines + sizeof(grid) + 4ull * n[1] +
                 48ull * n[0] + 4ull * n[2];
  if (end > src.size() ||
      end > (delta_points ? max_uncompressed_size : vector_partition_size))
    return false;
  size_t offset = header;
  auto read = [&](auto &v) {
    size_t len = v.size() * sizeof(v[0]);
    offset += len;
    return !len || src.read(offset - len, v.data(), len);
  };
  m.refs.resize(n[1]);
  m.features.resize(n[0]);
  m.points.resize(n[2]);
  if (!read(m.grid) || !read(m.refs) || !read(m.features))
    return false;
  // Topographic records share the first 16 bytes of a road record and
  // replace its name with signed elevation. Read in bulk from flash.
  std::vector<uint8_t> packed(lines * 18);
  if (!read(packed))
    return false;
  auto valid_geometry = [&](const Geometry &r) {
    return r.first <= n[2] && r.count <= n[2] - r.first &&
           r.box[0] <= r.box[2] && r.box[1] <= r.box[3];
  };
  m.lines.resize(lines);
  for (size_t i = 0; i < lines; ++i) {
    auto &line = m.lines[i];
    std::memcpy(&line.geometry, packed.data() + 18 * i, 16);
    std::memcpy(&line.elevation_m, packed.data() + 18 * i + 16, 2);
    const auto &r = line.geometry;
    if (!valid_geometry(r) || r.kind < GreatLakesCoast ||
        r.kind > (version >= 3 ? CountyLine : MinorContour) || r.count < 2)
      return false;
  }
  for (auto c : m.grid)
    if (c.first > n[1] || c.count > n[1] - c.first)
      return false;
  for (auto id : m.refs)
    if (id >= m.features.size() + lines)
      return false;
  for (const auto &feature : m.features) {
    const auto &r = feature.geometry;
    if (!valid_geometry(r) || r.kind >= GreatLakesCoast ||
        (r.kind < 4 ? r.count < 2 : r.count != 1) ||
        !std::memchr(feature.name, 0, sizeof(feature.name)))
      return false;
  }
  if (delta_points && !m.points.empty()) {
    // LZ4 compresses small coordinate deltas better with the high bytes together.
    packed.resize(m.points.size() * sizeof(UV));
    if (!read(packed))
      return false;
    const auto *low = packed.data();
    const auto *high = low + packed.size() / 2;
    const auto restore = [&](uint16_t previous, size_t i) {
      const unsigned zz = unsigned(low[i]) | (unsigned(high[i]) << 8);
      const int delta = int(zz >> 1) ^ -int(zz & 1);
      return uint16_t(previous + delta);
    };
    UV point{};
    for (size_t i = 0; i < m.points.size(); ++i) {
      point.x = restore(point.x, 2 * i);
      point.y = restore(point.y, 2 * i + 1);
      m.points[i] = point;
    }
  } else if (!read(m.points)) {
    return false;
  }
  char source[4];
  m.osm = src.read(end, source, 4) && std::memcmp(source, "OSM1", 4) == 0;
  // Older all-OSM packs have their highways in the statewide record table.
  // Hybrid packs keep Census highways there and regional OSM in compact paths.
  m.statewide_osm = m.osm && version < 3;
  const auto note_osm_zoom = [&](double zoom) {
    zoom = std::max(1., zoom);
    if (m.first_osm_zoom == 0. || zoom < m.first_osm_zoom)
      m.first_osm_zoom = zoom;
  };
  for (const auto &line : m.lines)
    if (is_regional_path(line.geometry.kind))
      note_osm_zoom(line.geometry.zoom);
  if (m.statewide_osm)
    for (const auto &feature : m.features)
      if (feature.geometry.kind < 4)
        note_osm_zoom(feature.geometry.zoom / 10.);
  *this = std::move(m);
  return true;
}
bool VectorMap::storage_in_psram() const {
#ifdef ESP_PLATFORM
  const auto external = [](const auto &array) {
    return array.empty() || esp_ptr_external_ram(array.data());
  };
  return external(refs) && external(features) && external(lines) && external(points);
#else
  return false;
#endif
}

std::vector<VectorFeature> VectorMap::visible(Bounds b, double zoom,
                                              Selection selection,
                                              const AppSettings *settings,
                                              const std::atomic<bool> *cancelled) const {
  std::vector<VectorFeature> result;
  if ((features.empty() && lines.empty()) || b.east < bounds.west ||
      b.west > bounds.east || b.north < bounds.south || b.south > bounds.north)
    return result;
  auto u = [&](double lon) {
    return std::clamp(
        (lon - bounds.west) / (bounds.east - bounds.west) * 65535., 0., 65535.);
  };
  auto v = [&](double lat) {
    return std::clamp((bounds.north - lat) / (bounds.north - bounds.south) *
                          65535.,
                      0., 65535.);
  };
  double x0 = u(b.west), x1 = u(b.east), y0 = v(b.north), y1 = v(b.south);
  const auto geometry = [&](uint32_t id) -> const Geometry & {
    return id < features.size() ? features[id].geometry : lines[id - features.size()].geometry;
  };
  const auto visible_kind = [&](uint32_t id) {
    const bool topo = id >= features.size();
    if (topo && selection == Selection::Labels)
      return false;
    const auto &r = geometry(id);
    const bool place = !topo && r.kind >= 4;
    const bool road = r.kind < 4 || is_regional_path(r.kind);
    const bool osm_road = is_regional_path(r.kind) || (r.kind < 4 && statewide_osm);
    const bool water = r.kind == GreatLakesCoast || r.kind == InlandWater;
    if ((selection == Selection::BasePaths && (place || osm_road || water)) ||
        (selection == Selection::OsmPaths && !osm_road) ||
        (selection == Selection::Labels && road &&
         (!features[id].name[0] || zoom < 2.5 || (r.kind >= 2 && zoom < 7))))
      return false;
    return !settings ||
           ((!place || settings->places) &&
            (!road || (osm_road ? settings->osm_roads : settings->roads)) &&
            (r.kind != IndexContour || settings->contours) &&
            (r.kind != MinorContour || (settings->contours && settings->minor_contours)) &&
            (r.kind != StateLine || settings->state_lines) &&
            (r.kind != CountyLine || settings->county_lines));
  };
  // Filter by layer before sorting refs or decoding any vertices.
  std::vector<uint32_t> ids;
  for (int y = int(y0) >> 12; y <= (int(y1) >> 12); ++y)
    for (int x = int(x0) >> 12; x <= (int(x1) >> 12); ++x) {
      if (cancelled && cancelled->load(std::memory_order_relaxed))
        return {};
      const auto c = grid[y * 16 + x];
      for (auto i = c.first; i < c.first + c.count; ++i)
        if (visible_kind(refs[i]))
          ids.push_back(refs[i]);
    }
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  for (auto id : ids) {
    if (cancelled && cancelled->load(std::memory_order_relaxed))
      return {};
    const bool topo = id >= features.size();
    const auto &r = geometry(id);
    const unsigned zoom10 = is_regional_path(r.kind) ? r.zoom * 10u : r.zoom;
    if (zoom10 > zoom * 10 || r.box[2] < x0 || r.box[0] > x1 || r.box[3] < y0 ||
        r.box[1] > y1)
      continue;
    if (topo && (r.kind == IndexContour || r.kind == MinorContour) &&
        settings && settings->contour_smooth > 0 && r.count < 96 &&
        points[r.first].x == points[r.first + r.count - 1].x &&
        points[r.first].y == points[r.first + r.count - 1].y) {
      const double min_px = 6.0 + settings->contour_smooth * 3.0;
      const double uv_span = std::max(r.box[2] - r.box[0], r.box[3] - r.box[1]);
      if (uv_span / 65535.0 * (800.0 * zoom) < min_px)
        continue;
    }
    VectorFeature f{r.kind, zoom10, topo ? "" : features[id].name, {}};
    if (topo)
      f.elevation_m = lines[id - features.size()].elevation_m;
    const auto &extent = is_regional_path(r.kind) ? regional_bounds : bounds;
    const double lat_step = (extent.north - extent.south) / 65535.;
    const double lon_step = (extent.east - extent.west) / 65535.;
    f.vertices.reserve(r.count);
    for (unsigned i = 0; i < r.count; ++i) {
      auto p = points[r.first + i];
      f.vertices.push_back(
          {extent.north - p.y * lat_step, extent.west + p.x * lon_step});
    }
    result.push_back(std::move(f));
  }
  return result;
}
constexpr bool is_regional_path(unsigned kind) {
  return kind >= RegionalRoad && kind <= CampusPath;
}
} // namespace wk
