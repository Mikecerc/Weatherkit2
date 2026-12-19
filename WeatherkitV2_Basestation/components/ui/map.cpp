#include "map.hpp"
#include "src/misc/cache/instance/lv_image_cache.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <cstdlib>
#include <mutex>
#include <optional>
#include <system_error>
#include <thread>
#include <cstdio>
#include <iterator>
#include <set>
#include <new>
namespace wk {
namespace {
constexpr double pi = 3.141592653589793;
constexpr uintptr_t map_buffer_alignment = 128;
constexpr uint16_t map_background = 0x10e4;
constexpr uint32_t map_background_rgb = 0x101c21;

int64_t map_clock_us() {
  using namespace std::chrono;
  return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

Bounds camera_bounds(const Camera &c, int width, int height) {
  const auto lon = c.bounds.east - c.bounds.west;
  const auto lat = c.bounds.north - c.bounds.south;
  return {c.bounds.north - (c.cy + height * .5 / c.span()) * lat,
          c.bounds.north - (c.cy - height * .5 / c.span()) * lat,
          c.bounds.west + (c.cx - width * .5 / c.span()) * lon,
          c.bounds.west + (c.cx + width * .5 / c.span()) * lon};
}
void line(lv_layer_t *l, int x, int y, int ex, int ey, uint32_t color,
          int width = 2, int opacity = 255) {
  lv_draw_line_dsc_t d;
  lv_draw_line_dsc_init(&d);
  d.color = lv_color_hex(color);
  d.width = width;
  d.opa = opacity;
  d.p1.x = x;
  d.p1.y = y;
  d.p2.x = ex;
  d.p2.y = ey;
  lv_draw_line(l, &d);
}
void rect(lv_layer_t *l, int x, int y, int w, int h, uint32_t color,
          int opacity, int radius = 0, int border = 0) {
  lv_draw_rect_dsc_t d;
  lv_draw_rect_dsc_init(&d);
  d.bg_color = d.border_color = lv_color_hex(color);
  d.bg_opa = opacity;
  d.border_width = border;
  d.radius = radius;
  lv_area_t a{x, y, x + w - 1, y + h - 1};
  lv_draw_rect(l, &d, &a);
}
void label(lv_layer_t *l, int x, int y, const std::string &s, uint32_t c) {
  lv_draw_label_dsc_t d;
  lv_draw_label_dsc_init(&d);
  d.text = s.c_str();
  d.text_local = 1;
  d.color = lv_color_hex(c);
  lv_area_t a{x, y, x + 175, y + 20};
  lv_draw_label(l, &d, &a);
}
double px_km_y(const Camera &c) {
  return c.span() / ((c.bounds.north - c.bounds.south) * 111.195);
}
double px_km_x(const Camera &c, double lat) {
  return c.span() /
         ((c.bounds.east - c.bounds.west) * 111.195 * std::cos(lat * pi / 180));
}
void draw_position_accuracy(lv_layer_t *layer, const Camera &camera, const Station &station) {
  const auto &gps = station.gps;
  if (!station.online || !gps.fix_valid || !gps.nav_fresh || gps.horizontal_accuracy_mm == 0)
    return;
  const auto point = camera.project(station.pos);
  const double km = gps.horizontal_accuracy_mm / 1000000.0;
  const double rx = km * px_km_x(camera, station.pos.lat);
  const double ry = km * px_km_y(camera);
  // The map has independent longitude and latitude scales. Project the real
  // horizontal accuracy radius onto both axes so it stays correct as we zoom.
  if (!std::isfinite(rx) || !std::isfinite(ry) || rx <= 0 || ry <= 0 ||
      rx > 1000000 || ry > 1000000 ||
      point.x + rx < 0 || point.x - rx >= Camera::viewport_width ||
      point.y + ry < 0 || point.y - ry >= Camera::viewport_height)
    return;
  // A sub-marker-size uncertainty is already covered by the station marker.
  if (std::max(rx, ry) < 8)
    return;

  constexpr uint32_t blue = 0x8dccff;
  constexpr size_t segments = 32;
  std::array<lv_point_t, segments> perimeter{};
  for (size_t i = 0; i < segments; ++i) {
    const auto angle = 2 * pi * i / segments;
    perimeter[i] = {int(std::round(point.x + rx * std::cos(angle))),
                    int(std::round(point.y + ry * std::sin(angle)))};
  }
  lv_draw_triangle_dsc_t fill;
  lv_draw_triangle_dsc_init(&fill);
  fill.color = lv_color_hex(blue);
  fill.opa = LV_OPA_20;
  fill.p[0].x = point.x;
  fill.p[0].y = point.y;
  for (size_t i = 0; i < segments; ++i) {
    const auto a = perimeter[i], b = perimeter[(i + 1) % segments];
    fill.p[1].x = a.x;
    fill.p[1].y = a.y;
    fill.p[2].x = b.x;
    fill.p[2].y = b.y;
    lv_draw_triangle(layer, &fill);
  }
  for (size_t i = 0; i < segments; ++i) {
    const auto a = perimeter[i], b = perimeter[(i + 1) % segments];
    line(layer, a.x, a.y, b.x, b.y, blue, 1, LV_OPA_70);
  }
}
class GeographicGridLayer : public IMapLayer {
public:
  int order() const override { return 4; }
  void draw(lv_layer_t *l, const MapFrame &f) override {
    if (!f.settings.grid)
      return;
    const auto &c = f.camera;
    const auto nw = c.unproject(0, 0);
    const auto se = c.unproject(Camera::viewport_width - 1,
                                Camera::viewport_height - 1);
    constexpr double steps[] = {.001, .002, .005, .01, .02, .05, .1, .2, .5, 1., 2., 5.};
    const double minimum = 90 * std::max(
        (c.bounds.east - c.bounds.west) / c.span(),
        (c.bounds.north - c.bounds.south) / c.span());
    double step = steps[std::size(steps) - 1];
    for (double candidate : steps)
      if (candidate >= minimum) {
        step = candidate;
        break;
      }
    auto coordinate = [step](double value, char positive, char negative) {
      char text[32];
      int decimals = step >= 1 ? 0 : (step >= .1 ? 1 : (step >= .01 ? 2 : 3));
      std::snprintf(text, sizeof(text), "%.*f°%c", decimals, std::abs(value),
                    value < 0 ? negative : positive);
      return std::string(text);
    };
    constexpr uint32_t color = 0xb8dcd7;
    for (int i = int(std::ceil(nw.lon / step)); i <= int(std::floor(se.lon / step)); ++i) {
      double lon = i * step;
      int x = c.project({nw.lat, lon}).x;
      line(l, x, 0, x, Camera::viewport_height - 1, color, 1, 95);
      if (x >= 68 && x < Camera::viewport_width - 74)
        label(l, x + 4, 58, coordinate(lon, 'E', 'W'), color);
    }
    for (int i = int(std::ceil(se.lat / step)); i <= int(std::floor(nw.lat / step)); ++i) {
      double lat = i * step;
      int y = c.project({lat, nw.lon}).y;
      line(l, 0, y, Camera::viewport_width - 1, y, color, 1, 95);
      if (y >= 74)
        label(l, 5, y - 18, coordinate(lat, 'N', 'S'), color);
    }
  }
};
class LightningLayer : public IMapLayer {
public:
  int order() const override { return 20; }
  void draw(lv_layer_t *l, const MapFrame &f) override {
    if (f.rf)
      return;
    auto &c = f.camera;
    auto &colors = f.settings.colors;
    for (auto &s : f.strikes) {
      int opa =
          int(255 * std::clamp(1. - double(f.t.now - s.time) /
                                        (60000 * f.settings.retention_min),
                               0., 1.));
      if (s.ranges.size() < 3)
        for (auto &r : s.ranges) {
          auto p = c.project(r.center);
          double rx = r.km * px_km_x(c, r.center.lat), ry = r.km * px_km_y(c);
          int steps = std::clamp(int(2 * pi * std::max(rx, ry) / 6), 12, 360);
          for (int i = 0; i < steps; ++i) {
            double a = 2 * pi * i / steps, b = a + pi / steps;
            line(l, int(p.x + rx * std::cos(a)), int(p.y + ry * std::sin(a)),
                 int(p.x + rx * std::cos(b)), int(p.y + ry * std::sin(b)),
                 colors[Circle], 2, opa);
          }
        }
      for (auto g : s.points) {
        auto p = c.project(g);
        if (s.ranges.size() < 3) {
          rect(l, p.x - 6, p.y - 6, 13, 13, colors[Intersection], opa / 4, 8);
          line(l, p.x - 4, p.y, p.x + 4, p.y, colors[Intersection], 2, opa);
          line(l, p.x, p.y - 4, p.x, p.y + 4, colors[Intersection], 2, opa);
        } else {
          int w = std::max(3, int(s.uncertainty_km * px_km_x(c, g.lat))),
              h = std::max(3, int(s.uncertainty_km * px_km_y(c)));
          if (f.settings.uncertainty) {
            rect(l, p.x - w, p.y - h, 2 * w, 2 * h, colors[Box], opa / 3);
            line(l, p.x - w, p.y - h, p.x + w, p.y - h, colors[Box], 1, opa);
            line(l, p.x - w, p.y + h, p.x + w, p.y + h, colors[Box], 1, opa);
            line(l, p.x - w, p.y - h, p.x - w, p.y + h, colors[Box], 1, opa);
            line(l, p.x + w, p.y - h, p.x + w, p.y + h, colors[Box], 1, opa);
          }
          line(l, p.x + 3, p.y - 10, p.x - 5, p.y + 1, colors[Bolt], 3, opa);
          line(l, p.x - 5, p.y + 1, p.x + 4, p.y, colors[Bolt], 3, opa);
          line(l, p.x + 4, p.y, p.x - 3, p.y + 11, colors[Bolt], 3, opa);
        }
      }
    }
  }
};
bool position(const Telemetry &t, int id, Geo &pos) {
  if (id == 0 && t.base.fix_valid) {
    pos = t.base.pos;
    return true;
  }
  for (auto &s : t.stations)
    if (s.station_id == id && s.has_position) {
      pos = s.pos;
      return true;
    }
  return false;
}
const Node *find_node(const Network &network, int id) {
  const auto found = std::find_if(network.nodes.begin(), network.nodes.end(),
                                  [id](const Node &node) { return node.node_id == id; });
  return found == network.nodes.end() ? nullptr : &*found;
}
void topology_link(lv_layer_t *layer, lv_point_t a, lv_point_t b, uint32_t color,
                   int width, int opacity, int dash) {
  if (!dash) {
    line(layer, a.x, a.y, b.x, b.y, color, width, opacity);
    return;
  }
  const double dx = b.x - a.x, dy = b.y - a.y, length = std::hypot(dx, dy);
  if (length < 1) return;
  const double ux = dx / length, uy = dy / length;
  double first = 0, last = length;
  // Clip the dash loop itself so the cost stays bounded when the map is zoomed in.
  const auto clip = [&](int origin, double step, int low, int high) {
    if (step == 0) return origin >= low && origin <= high;
    const double start = (low - origin) / step, end = (high - origin) / step;
    first = std::max(first, std::min(start, end));
    last = std::min(last, std::max(start, end));
    return first <= last;
  };
  const auto &area = layer->_clip_area;
  if (!clip(a.x, ux, area.x1 - width, area.x2 + width) ||
      !clip(a.y, uy, area.y1 - width, area.y2 + width)) return;
  const int step = dash + 4;
  for (double d = std::floor(first / step) * step; d <= last; d += step) {
    const auto end = std::min(d + dash, length);
    line(layer, int(a.x + d * ux), int(a.y + d * uy),
         int(a.x + end * ux), int(a.y + end * uy), color, width, opacity);
  }
}
void ring(lv_layer_t *layer, lv_point_t point, int radius, uint32_t color, int opacity) {
  lv_draw_rect_dsc_t desc;
  lv_draw_rect_dsc_init(&desc);
  desc.bg_opa = LV_OPA_TRANSP;
  desc.border_color = lv_color_hex(color);
  desc.border_opa = opacity;
  desc.border_width = 2;
  desc.radius = LV_RADIUS_CIRCLE;
  const lv_area_t area{point.x - radius, point.y - radius, point.x + radius, point.y + radius};
  lv_draw_rect(layer, &desc, &area);
}
} // namespace

void draw_rf_topology(lv_layer_t *layer, const Network &network,
                      const ThemePalette &colors, Time now,
                      const RfPosition &position, bool labels) {
  for (const auto &node : network.nodes) {
    lv_point_t a{}, b{};
    if (!position(node.node_id, a)) continue;
    for (const bool backup : {true, false}) {
      const int parent = backup ? node.backup_id : node.preferred_parent_id;
      if (parent < 0 || parent == node.node_id || !position(parent, b) ||
          (backup && parent == node.preferred_parent_id)) continue;
      const auto slot = link_color(node, backup);
      topology_link(layer, a, b, colors[slot], backup ? 1 : 2, backup ? 155 : 218,
                    slot == LinkCapLeaf ? 7 : slot == LinkBackupProbing ? 2 : 0);
      if (!backup && labels) {
        char text[40];
        if (parent == 0 && node.has_rx_signal)
          std::snprintf(text, sizeof text, "%.0f / %.0f dBm", node.rssi_dbm, node.tx_power_dbm);
        else
          std::snprintf(text, sizeof text, "TX %.0f dBm", node.tx_power_dbm);
        label(layer, (a.x + b.x) / 2 + 6, (a.y + b.y) / 2, text, colors[slot]);
      }
    }
  }
  for (const auto &event : network.packets) {
    lv_point_t a{}, b{};
    if (event.timestamp_ms > now || !position(event.src_id, a)) continue;
    const double k = double(now - event.timestamp_ms) / 1600;
    if (k >= 1) continue;
    const auto color = colors[event.success ? rf_event_color(event.kind) : LinkDown];
    if (event.kind == RfEventKind::DISCOVERY_DIO_PULSE) {
      ring(layer, a, 12 + int(k * 64), color, int((1 - k) * 225));
      continue;
    }
    if (!position(event.next_hop_id, b)) continue;
    const double dx = b.x - a.x, dy = b.y - a.y, length = std::hypot(dx, dy);
    if (length < 1) continue;
    const double ux = dx / length, uy = dy / length;
    const int x = int(a.x + dx * k), y = int(a.y + dy * k);
    line(layer, x, y, int(x - 10 * ux + 5 * uy), int(y - 10 * uy - 5 * ux), color, 3);
    line(layer, x, y, int(x - 10 * ux - 5 * uy), int(y - 10 * uy + 5 * ux), color, 3);
  }
}

namespace {
class RfTopologyLayer : public IMapLayer {
public:
  int order() const override { return 30; }
  void draw(lv_layer_t *layer, const MapFrame &f) override {
    if (!f.rf) return;
    draw_rf_topology(layer, f.n, f.settings.colors, f.t.now, [&](int id, lv_point_t &point) {
      const auto *node = find_node(f.n, id);
      Geo geo;
      if (!node || !node->has_gps_fix || !position(f.t, id, geo)) return false;
      point = f.camera.project(geo);
      return true;
    }, f.camera.zoom >= 10);
  }
};
bool reserveLabel(const MapFrame &f, int x, int y, const std::string &name,
                  int &width) {
  lv_point_t size{};
  lv_text_get_size(&size, name.c_str(), LV_FONT_DEFAULT, 0, 0, 800,
                   LV_TEXT_FLAG_NONE);
  width = size.x + 10;
  lv_area_t area{x, y, x + width, y + size.y + 4};
  if (x < 0 || y < 0 || area.x2 >= 800 || area.y2 >= 480)
    return false;
  for (auto r : f.occupied)
    if (r.x1 <= area.x2 && r.x2 >= x && r.y1 <= area.y2 && r.y2 >= y)
      return false;
  f.occupied.push_back(area);
  return true;
}
class VectorMapLayer final : public IMapLayer {
  static constexpr int width = Camera::viewport_width;
  static constexpr int height = Camera::viewport_height;
  VectorMap &data;
  Bounds last{};
  double lastZoom = 0;
  std::vector<VectorFeature> features;
  std::vector<uint32_t> path_storage;
  uint32_t *path_pixels = nullptr;
  lv_image_dsc_t path_image{};
  bool paths_dirty = true;
  bool cached_labels = false;
  bool show_contours = false, show_roads = false, show_osm_roads = false;
  bool show_places = false, show_minor_contours = false;
  bool show_state_lines = false, show_county_lines = false;
  int last_contour_smooth = -1;
  bool last_preview = false;
  std::array<uint32_t, 6> path_colors{};

  struct Point {
    float x, y;
  };

  struct PathProjection {
    double lon_origin, lat_origin;
    float lon_scale, lat_scale, half_width, half_height;

    PathProjection(const Camera &camera, int width, int height)
        : lon_origin(camera.bounds.west + camera.cx *
                         (camera.bounds.east - camera.bounds.west)),
          lat_origin(camera.bounds.north - camera.cy *
                         (camera.bounds.north - camera.bounds.south)),
          lon_scale(float(camera.span() / (camera.bounds.east - camera.bounds.west))),
          lat_scale(float(camera.span() / (camera.bounds.north - camera.bounds.south))),
          half_width(width * .5f), half_height(height * .5f) {}

    Point subpixel(Geo point) const {
      return {half_width + float(point.lon - lon_origin) * lon_scale,
              half_height + float(lat_origin - point.lat) * lat_scale};
    }

    lv_point_t operator()(Geo geo) const {
      const auto p = subpixel(geo);
      return {int(std::lround(p.x)), int(std::lround(p.y))};
    }
  };

  struct Raster {
    int width, height;
    uint32_t *argb = nullptr;
    uint16_t *rgb = nullptr;
    uint8_t *mask = nullptr;

    void pixel(int index, uint32_t color, int alpha) const {
      if (mask) {
        mask[index] = std::max(mask[index], uint8_t(alpha));
        return;
      }
      if (argb) {
        auto &value = argb[index];
        if ((value & 0xffffff) != color || unsigned(alpha) > (value >> 24))
          value = (uint32_t(alpha) << 24) | color;
        return;
      }
      const auto r = (color >> 19) & 31, g = (color >> 10) & 63, b = (color >> 3) & 31;
      const auto old = rgb[index];
      if (alpha >= 255) {
        rgb[index] = uint16_t((r << 11) | (g << 5) | b);
      } else {
        const auto mix = [alpha](unsigned src, unsigned dst) {
          return (src * alpha + dst * (256 - alpha) + 128) >> 8;
        };
        rgb[index] = uint16_t((mix(r, old >> 11) << 11) |
                              (mix(g, (old >> 5) & 63) << 5) | mix(b, old & 31));
      }
    }
  };

  static void stroke(const Raster &target, Point start, Point end,
                     uint32_t color, int weight) {
    const auto width = target.width, height = target.height;
    const int pad = (weight + 1) / 2;
    if (std::max(start.x, end.x) < -pad || std::min(start.x, end.x) >= width + pad ||
        std::max(start.y, end.y) < -pad || std::min(start.y, end.y) >= height + pad)
      return;
    const bool steep = std::abs(end.y - start.y) > std::abs(end.x - start.x);
    if (steep) {
      std::swap(start.x, start.y);
      std::swap(end.x, end.y);
    }
    if (start.x > end.x)
      std::swap(start, end);
    const float length = end.x - start.x;
    if (length < .001f)
      return;
    const int first = std::max(0, int(std::floor(start.x + .5f)));
    const int last = std::min(int(std::floor(end.x + .5f)), (steep ? height : width) - 1);
    if (first > last)
      return;
    const int minor_limit = steep ? width : height;
    const float slope = (end.y - start.y) / length;
    constexpr int precision = 65536;
    int64_t ordinate = std::llround((start.y + (first - start.x) * slope) * precision);
    const int step = int(std::lround(slope * precision));
    for (int major = first; major <= last; ++major, ordinate += step) {
      const int center = int(ordinate >> 8);
      const int low = center + 128 - weight * 128;
      const int high = low + weight * 256;
      for (int minor = std::max(0, low / 256);
           minor < minor_limit && minor * 256 < high; ++minor) {
        const int coverage = std::min(high, (minor + 1) * 256) -
                             std::max(low, minor * 256);
        if (coverage > 0)
          target.pixel(steep ? major * width + minor : minor * width + major,
                       color, std::min(255, coverage));
      }
    }
  }

  static void draw_path(const Raster &target, const PathProjection &project,
                        const VectorFeature &feature, uint32_t color,
                        int weight, float smoothing = 0) {
    const auto first = project.subpixel(feature.vertices.front());
    const auto last = project.subpixel(feature.vertices.back());
    const auto count = feature.vertices.size();
    const bool closed = smoothing > 0 && count >= 4 && first.x == last.x && first.y == last.y;
    auto previous = closed ? project.subpixel(feature.vertices[count - 2]) : first;
    // Start a closed loop on its final edge so the first vertex rounds too.
    auto cursor = closed ? Point{(first.x + previous.x) * .5f, (first.y + previous.y) * .5f}
                         : first;
    const auto origin = cursor;
    auto segment = [&](Point end) {
      stroke(target, cursor, end, color, weight);
      cursor = end;
    };
    const size_t begin = closed ? 0 : 1, end = closed ? count - 1 : count;
    auto point = project.subpixel(feature.vertices[begin]);
    for (size_t i = begin; i < end; ++i) {
      const bool has_next = i + 1 < count;
      const auto next = has_next ? project.subpixel(feature.vertices[i + 1]) : point;
      const auto dx = point.x - previous.x, dy = point.y - previous.y;
      const auto nx = next.x - point.x, ny = next.y - point.y;
      // Skip subpixel steps that keep the same direction, without rounding corners.
      if (has_next && std::abs(dx) <= 1 && std::abs(dy) <= 1 &&
          std::abs(dx * ny - dy * nx) < .01f && dx * nx + dy * ny >= 0) {
        point = next;
        continue;
      }
      if (smoothing > 0 && has_next) {
        // Round inside the control triangle, keeping shared chunk endpoints fixed.
        const auto inset = [&](float x, float y) {
          const float t = std::min(.45f, smoothing / std::sqrt(std::max(1.f, x * x + y * y)));
          return Point{point.x + t * x, point.y + t * y};
        };
        const auto entry = inset(-dx, -dy), exit = inset(nx, ny);
        segment(entry);
        const int steps = std::clamp(int(smoothing / 2), 2, 8);
        for (int j = 1; j <= steps; ++j) {
          const float t = float(j) / steps, u = 1.f - t;
          segment({u * u * entry.x + 2 * u * t * point.x + t * t * exit.x,
                   u * u * entry.y + 2 * u * t * point.y + t * t * exit.y});
        }
      } else {
        segment(point);
      }
      previous = point;
      point = next;
    }
    if (closed)
      segment(origin);
  }

  void paint_paths(lv_layer_t *layer, const MapFrame &frame) {
    const auto &settings = frame.settings;
    const auto colors = style_colors(settings);
    if (paths_dirty || last_preview != frame.preview || path_colors != colors) {
      paths_dirty = false;
      last_preview = frame.preview;
      path_colors = colors;
      std::fill_n(path_pixels, width * height, 0u);
      raster_paths({width, height, path_pixels}, frame.camera, settings, features,
                   frame.preview);
      const PathProjection project(frame.camera, width, height);
      for (const auto &road : features)
        if (road.kind >= RegionalRoad && road.kind <= CampusPath)
          draw_path({width, height, path_pixels}, project, road, colors[3],
                    road.kind == CampusPath ? 1 : 2);
      lv_image_cache_drop(&path_image);
    }
    lv_draw_image_dsc_t image;
    lv_draw_image_dsc_init(&image);
    image.src = &path_image;
    const lv_area_t viewport{0, 0, width - 1, height - 1};
    lv_draw_image(layer, &image, &viewport);
  }

public:
  static std::array<uint32_t, 6> style_colors(const AppSettings &settings) {
    return {settings.colors[ContourMajor], settings.colors[ContourMinor],
            settings.colors[RoadMajor], settings.colors[RoadMinor],
            settings.colors[StateLineColor], settings.colors[CountyLineColor]};
  }

  static void draw_smoothed_contours(const Raster &target, const PathProjection &project,
                                     const Camera &camera, const AppSettings &settings,
                                     const std::vector<VectorFeature> &features,
                                     const std::array<uint32_t, 6> &colors, bool preview) {
    if (settings.contour_smooth <= 0) {
      const float smoothing = float(camera.span() / 1600.);
      for (const auto &feature : features)
        if (feature.kind >= IndexContour && feature.kind <= MinorContour &&
            (!preview || feature.kind == IndexContour))
          draw_path(target, project, feature,
                    colors[feature.kind == IndexContour ? 0 : 1],
                    feature.kind == IndexContour ? 2 : 1, smoothing);
      return;
    }

    struct ContourChain {
      unsigned kind;
      int16_t elevation_m;
      std::vector<Point> pts;
      bool used = false;
    };
    constexpr float margin = 40.f;
    std::vector<ContourChain> chains;
    for (const auto &feature : features) {
      if (feature.kind < IndexContour || feature.kind > MinorContour ||
          (preview && feature.kind == MinorContour) || feature.vertices.size() < 2)
        continue;
      std::vector<Point> pts;
      pts.reserve(feature.vertices.size());
      float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f;
      for (const auto &v : feature.vertices) {
        const auto p = project.subpixel(v);
        min_x = std::min(min_x, p.x);
        max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y);
        max_y = std::max(max_y, p.y);
        pts.push_back(p);
      }
      if (max_x < -margin || min_x >= target.width + margin ||
          max_y < -margin || min_y >= target.height + margin)
        continue;
      chains.push_back({feature.kind, feature.elevation_m, std::move(pts), false});
    }

    const auto same_pt = [](Point a, Point b) {
      return std::abs(a.x - b.x) < .01f && std::abs(a.y - b.y) < .01f;
    };
    const float q_step = settings.contour_smooth * (1.1f + .85f * std::sqrt(float(camera.zoom)));
    const float min_span = 6.f + settings.contour_smooth * 3.f;
    const int passes = 1 + settings.contour_smooth / 3;
    std::vector<Point> cur, q, work;

    for (size_t i = 0; i < chains.size(); ++i) {
      if (chains[i].used)
        continue;
      chains[i].used = true;
      const unsigned kind = chains[i].kind;
      const int16_t elev = chains[i].elevation_m;
      cur = std::move(chains[i].pts);

      if (!same_pt(cur.front(), cur.back())) {
        for (int dir = 0; dir < 2; ++dir) {
          for (;;) {
            bool extended = false;
            for (size_t j = 0; j < chains.size(); ++j) {
              if (chains[j].used || chains[j].kind != kind || chains[j].elevation_m != elev)
                continue;
              const auto &cand = chains[j].pts;
              if (same_pt(cand.front(), cur.back())) {
                cur.insert(cur.end(), cand.begin() + 1, cand.end());
              } else if (same_pt(cand.back(), cur.back())) {
                cur.insert(cur.end(), cand.rbegin() + 1, cand.rend());
              } else {
                continue;
              }
              chains[j].used = true;
              extended = true;
              break;
            }
            if (!extended || same_pt(cur.front(), cur.back()))
              break;
          }
          if (same_pt(cur.front(), cur.back()))
            break;
          std::reverse(cur.begin(), cur.end());
        }
      }

      if (cur.size() < 2)
        continue;
      const bool closed = cur.size() >= 4 && same_pt(cur.front(), cur.back());
      const auto fits_min_span = [&](const std::vector<Point> &pts) {
        float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
        for (const auto &p : pts) {
          x0 = std::min(x0, p.x);
          x1 = std::max(x1, p.x);
          y0 = std::min(y0, p.y);
          y1 = std::max(y1, p.y);
        }
        return std::max(x1 - x0, y1 - y0) >= min_span;
      };
      if (!fits_min_span(cur))
        continue;

      q.clear();
      if (!closed)
        q.push_back(cur.front());
      size_t idx = closed ? 0 : 1;
      const size_t end = cur.size() - 1;
      while (idx < end) {
        const float ax = cur[idx].x, ay = cur[idx].y;
        float sx = ax, sy = ay;
        int cnt = 1;
        size_t j = idx + 1;
        while (j < end && std::hypot(cur[j].x - ax, cur[j].y - ay) < q_step) {
          sx += cur[j].x;
          sy += cur[j].y;
          ++cnt;
          ++j;
        }
        q.push_back({sx / cnt, sy / cnt});
        idx = j;
      }
      if (closed) {
        if (q.size() < 3)
          continue;
        q.push_back(q.front());
      } else {
        q.push_back(cur.back());
        if (q.size() < 2)
          continue;
        float length = 0;
        for (size_t k = 1; k < q.size(); ++k)
          length += std::hypot(q[k].x - q[k - 1].x, q[k].y - q[k - 1].y);
        if (length < min_span)
          continue;
      }

      for (int pass = 0; pass < passes; ++pass) {
        work = q;
        if (closed) {
          const size_t n = q.size() - 1;
          for (size_t k = 0; k < n; ++k) {
            const auto a = q[(k + n - 1) % n], b = q[k], c = q[(k + 1) % n];
            work[k] = {.25f * a.x + .5f * b.x + .25f * c.x,
                       .25f * a.y + .5f * b.y + .25f * c.y};
          }
          work[n] = work[0];
        } else {
          for (size_t k = 1; k + 1 < q.size(); ++k) {
            const auto a = q[k - 1], b = q[k], c = q[k + 1];
            work[k] = {.25f * a.x + .5f * b.x + .25f * c.x,
                       .25f * a.y + .5f * b.y + .25f * c.y};
          }
        }
        q.swap(work);
      }

      if (!fits_min_span(q))
        continue;

      const uint32_t color = colors[kind == IndexContour ? 0 : 1];
      const int weight = kind == IndexContour ? 2 : 1;
      if (q.size() == 2) {
        stroke(target, q[0], q[1], color, weight);
        continue;
      }
      const auto mid = [](Point a, Point b) {
        return Point{(a.x + b.x) * .5f, (a.y + b.y) * .5f};
      };
      if (closed) {
        const size_t n = q.size() - 1;
        auto cursor = mid(q[n - 1], q[0]);
        for (size_t k = 0; k < n; ++k) {
          const auto a = q[(k + n - 1) % n], b = q[k], c = q[(k + 1) % n];
          const auto entry = mid(a, b), exit = mid(b, c);
          const int steps = std::clamp(
              int(std::hypot(exit.x - entry.x, exit.y - entry.y) / 4.f) + 1, 2, 6);
          for (int s = 1; s <= steps; ++s) {
            const float t = float(s) / steps, u = 1.f - t;
            const Point next{u * u * entry.x + 2 * u * t * b.x + t * t * exit.x,
                             u * u * entry.y + 2 * u * t * b.y + t * t * exit.y};
            stroke(target, cursor, next, color, weight);
            cursor = next;
          }
        }
      } else {
        auto cursor = q.front();
        for (size_t k = 1; k + 1 < q.size(); ++k) {
          const auto entry = mid(q[k - 1], q[k]), exit = mid(q[k], q[k + 1]);
          stroke(target, cursor, entry, color, weight);
          cursor = entry;
          const int steps = std::clamp(
              int(std::hypot(exit.x - entry.x, exit.y - entry.y) / 4.f) + 1, 2, 6);
          for (int s = 1; s <= steps; ++s) {
            const float t = float(s) / steps, u = 1.f - t;
            const Point next{u * u * entry.x + 2 * u * t * q[k].x + t * t * exit.x,
                             u * u * entry.y + 2 * u * t * q[k].y + t * t * exit.y};
            stroke(target, cursor, next, color, weight);
            cursor = next;
          }
        }
        stroke(target, cursor, q.back(), color, weight);
      }
    }
  }

  static void raster_paths(const Raster &target, const Camera &camera,
                           const AppSettings &settings,
                           const std::vector<VectorFeature> &features, bool preview) {
    const PathProjection project(camera, target.width, target.height);
    const auto colors = style_colors(settings);
    if (settings.county_lines)
      for (const auto &feature : features)
        if (feature.kind == CountyLine)
          draw_path(target, project, feature, colors[5], 1);
    if (settings.contours)
      draw_smoothed_contours(target, project, camera, settings, features, colors, preview);
    if (settings.state_lines)
      for (const auto &feature : features)
        if (feature.kind == StateLine)
          draw_path(target, project, feature, colors[4], 2);
    for (const auto &road : features)
      if (road.kind < 4)
        draw_path(target, project, road, colors[road.kind < 2 ? 2 : 3],
                  road.kind == 0 ? 3 : road.kind == 3 ? 1 : 2);
  }

  static void raster_rgb(VectorMap &data, const Camera &camera,
                         const AppSettings &settings, uint16_t *pixels, int w, int h) {
    const auto features = data.visible(camera_bounds(camera, w + 4, h + 4),
                                       camera.zoom, VectorMap::Selection::BasePaths, &settings);
    raster_paths({w, h, nullptr, pixels}, camera, settings, features, false);
  }

  static void raster_osm(VectorMap &data, const Camera &camera, uint8_t *pixels,
                         const std::atomic<bool> &cancelled) {
    std::fill_n(pixels, width * height, uint8_t{0});
    const auto features = data.visible(camera_bounds(camera, width + 4, height + 4),
                                       camera.zoom, VectorMap::Selection::OsmPaths,
                                       nullptr, &cancelled);
    const PathProjection project(camera, width, height);
    for (const auto &road : features) {
      if (cancelled.load(std::memory_order_relaxed))
        break;
      const int weight = road.kind == 0 ? 3 : (road.kind == 3 || road.kind == CampusPath) ? 1 : 2;
      draw_path({width, height, nullptr, nullptr, pixels}, project, road, 0, weight);
    }
  }

  explicit VectorMapLayer(VectorMap &v) : data(v) {}

  int order() const override { return 5; }
  void draw(lv_layer_t *l, const MapFrame &f) override {
    const auto &c = f.camera;
    if (!f.cached_base && path_storage.empty()) {
      path_storage.resize(width * height + map_buffer_alignment / sizeof(uint32_t));
      path_pixels = reinterpret_cast<uint32_t *>(
          (reinterpret_cast<uintptr_t>(path_storage.data()) + map_buffer_alignment - 1) &
          ~(map_buffer_alignment - 1));
      path_image.header.magic = LV_IMAGE_HEADER_MAGIC;
      path_image.header.cf = LV_COLOR_FORMAT_ARGB8888;
      path_image.header.w = width;
      path_image.header.h = height;
      path_image.header.stride = width * sizeof(*path_pixels);
      path_image.data_size = width * height * sizeof(*path_pixels);
      path_image.data = reinterpret_cast<const uint8_t *>(path_pixels);
    }
    const auto visible = camera_bounds(c, width, height);
    // The cache query covers the whole overscan. Labels use the same geometry
    // subset over the overscan, then project into the live viewport.
    const auto b = camera_bounds(c, f.cached_base ? 1280 : width,
                                 f.cached_base ? 800 : height);
    // Feature visibility changes at tenths of a zoom level. Pinching within the
    // same level can reuse the candidates and project their anchors again.
    const double query_zoom = f.cached_base ? std::floor(c.zoom * 10.) / 10. : c.zoom;
    auto query_settings = f.settings;
    if (f.cached_base)
      query_settings.osm_roads = f.osm_ready && data.has_statewide_osm_roads();
    else if (f.preview)
      query_settings.osm_roads = 0;
    const bool contours = f.settings.contours;
    if (cached_labels != f.cached_base || lastZoom == 0 || query_zoom != lastZoom ||
        show_roads != bool(f.settings.roads) || show_osm_roads != bool(query_settings.osm_roads) ||
        show_contours != contours || show_places != bool(f.settings.places) ||
        show_minor_contours != bool(f.settings.minor_contours) ||
        show_state_lines != bool(f.settings.state_lines) ||
        show_county_lines != bool(f.settings.county_lines) ||
        last_contour_smooth != f.settings.contour_smooth ||
        visible.west < last.west || visible.east > last.east ||
        visible.south < last.south || visible.north > last.north) {
      cached_labels = f.cached_base;
      show_roads = f.settings.roads;
      show_osm_roads = query_settings.osm_roads;
      show_contours = contours;
      show_places = f.settings.places;
      show_minor_contours = f.settings.minor_contours;
      show_state_lines = f.settings.state_lines;
      show_county_lines = f.settings.county_lines;
      last_contour_smooth = f.settings.contour_smooth;
      features = data.visible(b, query_zoom, f.cached_base ? VectorMap::Selection::Labels
                                                         : VectorMap::Selection::All,
                              &query_settings);
      last = b;
      lastZoom = query_zoom;
      paths_dirty = true;
    }
    const PathProjection project(c, width, height);
    auto marker = [&](Geo g) {
      auto p = project(g);
      f.occupied.push_back({p.x - 9, p.y - 9, p.x + 9, p.y + 9});
    };
    for (auto &s : f.t.stations)
      if (s.has_position)
        marker(s.pos);
    if (f.t.base.fix_valid)
      marker(f.t.base.pos);
    f.occupied.push_back({620, 8, 784, 58});
    if (!f.cached_base)
      paint_paths(l, f);
    if (f.settings.places)
      for (auto &place : features) {
        if (place.kind < 4 || place.kind >= GreatLakesCoast)
          continue;
        auto p = project(place.vertices.front());
        int w;
        // Try alternate sides near a station marker.
        for (int dy : {-22, 12})
          if (reserveLabel(f, p.x + 5, p.y + dy, place.label, w)) {
            rect(l, p.x - 2, p.y - 2, 5, 5, f.settings.colors[MapLabel], 200,
                 3);
            label(l, p.x + 8, p.y + dy, place.label,
                  f.settings.colors[MapLabel]);
            break;
          }
      }
    std::set<std::string> shielded;
    std::vector<lv_point_t> shieldPositions;
    if ((show_roads || show_osm_roads) && c.zoom >= 2.5)
      for (auto &road : features) {
        if (road.kind >= 4 || (road.kind >= 2 && c.zoom < 7) ||
            road.label.empty() || shielded.count(road.label))
          continue;
        auto a = project(road.vertices.front());
        for (size_t i = 1; i < road.vertices.size(); ++i) {
          auto b = project(road.vertices[i]);
          int x = (a.x + b.x) / 2, y = (a.y + b.y) / 2, w;
          a = b;
          if (x < 12 || y < 12 || x > 735 || y > 450 ||
              std::any_of(
                  shieldPositions.begin(), shieldPositions.end(), [&](auto p) {
                    return std::abs(x - p.x) < 145 && std::abs(y - p.y) < 75;
                  }))
            continue;
          if (reserveLabel(f, x, y, road.label, w)) {
            shieldPositions.push_back({x, y});
            shielded.insert(road.label);
            rect(l, x, y, w, 20, 0x232323, 245, 6, 1);
            label(l, x + 5, y + 1, road.label, f.settings.colors[MapLabel]);
            break;
          }
        }
      }
  }
};
class MarkerLayer : public IMapLayer {
public:
  int order() const override { return 40; }
  void draw(lv_layer_t *l, const MapFrame &f) override {
    for (const auto &s : f.t.stations) {
      const auto *node = f.rf ? find_node(f.n, s.station_id) : nullptr;
      if (s.has_position && (!f.rf || (node && node->has_gps_fix)))
        draw_position_accuracy(l, f.camera, s);
    }
    for (auto &s : f.t.stations) {
      const auto *node = f.rf ? find_node(f.n, s.station_id) : nullptr;
      if (!s.has_position || (f.rf && (!node || !node->has_gps_fix)))
        continue;
      auto p = f.camera.project(s.pos);
      rect(l, p.x - 8, p.y - 8, 17, 17, f.settings.colors[s.online ? Up : Down],
           65, 9, 1);
      if (node && (node->sync_state == SyncState::HOLDOVER || node->link_state == Link::Probing))
        ring(l, p, 12, f.settings.colors[LinkBackupProbing], 160);
      rect(l, p.x - 4, p.y - 4, 9, 9,
           f.settings.colors[node ? node_mode_color(*node) : Sensor], 255, 1);
      int width;
      if (f.settings.labels && f.camera.zoom >= 2.2 &&
          reserveLabel(f, p.x + 10, p.y - 15, s.name, width))
        label(l, p.x + 10, p.y - 15, s.name, f.settings.colors[MapLabel]);
    }
    if (f.t.base.fix_valid || (!f.rf && f.t.base.has_position)) {
      auto p = f.camera.project(f.t.base.pos);
      if (p.x < -8 || p.x > 808 || p.y < -8 || p.y > 488)
        return;
      if (!f.rf && f.t.base.fix_valid) {
        bool nearby = false;
        for (const auto &strike : f.strikes)
          for (auto g : strike.points)
            nearby |= distance(f.t.base.pos, g) <= f.settings.alert_km;
        if (nearby)
          rect(l, p.x - 12, p.y - 12, 25, 25, f.settings.colors[Bolt], 28, 13,
               1);
      }
      auto c = f.settings.colors[f.rf ? NodeGateway : Base];
      line(l, p.x, p.y - 8, p.x - 7, p.y + 6, c, 3);
      line(l, p.x - 7, p.y + 6, p.x + 7, p.y + 6, c, 3);
      line(l, p.x + 7, p.y + 6, p.x, p.y - 8, c, 3);
      if (f.t.base.has_position) {
        const char *name = f.t.base.fix_valid ? "Base station" : "Base station (last fix)";
        const int x = std::clamp(int(p.x) + 12, 6, 605);
        const int y = std::clamp(int(p.y) - 13, 4, 430);
        label(l, x, y, name, c);
        if (!f.camera.bounds.contains(f.t.base.pos))
          label(l, x, y + 21, "Outside offline map coverage", f.settings.colors[MapLabel]);
      }
    }
  }
};
} // namespace
lv_point_t Camera::project(Geo g) const {
  return {
      int(std::round(
          400 +
          ((g.lon - bounds.west) / (bounds.east - bounds.west) - cx) * span())),
      int(std::round(
          240 + ((bounds.north - g.lat) / (bounds.north - bounds.south) - cy) *
                    span()))};
}
Geo Camera::unproject(int x, int y) const {
  return {bounds.north - (cy + (y - viewport_height / 2.) / span()) *
                             (bounds.north - bounds.south),
          bounds.west + (cx + (x - viewport_width / 2.) / span()) *
                            (bounds.east - bounds.west)};
}
void Camera::center(Geo p, bool allow_outside_coverage) {
  outside_coverage = allow_outside_coverage && !bounds.contains(p);
  cx = (p.lon - bounds.west) / (bounds.east - bounds.west);
  cy = (bounds.north - p.lat) / (bounds.north - bounds.south);
  pan(0, 0);
}
void Camera::pan(double dx, double dy) {
  if (outside_coverage) {
    const double width = bounds.east - bounds.west;
    const double height = bounds.north - bounds.south;
    cx = std::clamp(cx - dx / span(), (-180 - bounds.west) / width,
                    (180 - bounds.west) / width);
    cy = std::clamp(cy - dy / span(), (bounds.north - 90) / height,
                    (bounds.north + 90) / height);
    return;
  }
  double mx = std::min(.5, 400 / span()), my = 240 / span();
  cx = std::clamp(cx - dx / span(), mx, 1 - mx);
  cy = std::clamp(cy - dy / span(), my, 1 - my);
}
void Camera::zoom_at(double factor, int x, int y) {
  double old = span();
  zoom = std::clamp(zoom * factor, viewport_width / overview_extent, maximum_zoom);
  cx += (x - 400) * (1 / old - 1 / span());
  cy += (y - 240) * (1 / old - 1 / span());
  pan(0, 0);
}
namespace {
constexpr int cache_width = 1280, cache_height = 800;
constexpr int view_width = Camera::viewport_width, view_height = Camera::viewport_height;

class MapPixels {
  std::unique_ptr<void, decltype(&std::free)> memory{nullptr, &std::free};

public:
  uint16_t *pixels = nullptr;
  MapPixels(size_t count, const MapPlatform &platform) {
    const size_t bytes = count * sizeof(uint16_t);
    memory.reset(platform.allocate_pixels ? platform.allocate_pixels(map_buffer_alignment, bytes) :
                                             std::malloc(bytes + map_buffer_alignment - 1));
    if (memory)
      pixels = reinterpret_cast<uint16_t *>(
          (reinterpret_cast<uintptr_t>(memory.get()) + map_buffer_alignment - 1) &
          ~(map_buffer_alignment - 1));
  }
};

struct ViewCrop {
  double left, top, step;

  ViewCrop(const Camera &source, const Camera &view)
      : left(cache_width * .5 + (view.cx - source.cx) * source.span() -
             view_width * .5 * source.span() / view.span()),
        top(cache_height * .5 + (view.cy - source.cy) * source.span() -
            view_height * .5 * source.span() / view.span()),
        step(source.span() / view.span()) {}

  bool inside(int margin) const {
    return left >= margin && top >= margin &&
           left + view_width * step <= cache_width - margin &&
           top + view_height * step <= cache_height - margin;
  }

  void sample(const uint16_t *source, uint16_t *output,
              std::array<int, view_width> &columns) const {
    if (step == 1. && inside(0)) {
      const auto x = int(std::lround(left)), y = int(std::lround(top));
      for (int row = 0; row < view_height; ++row)
        std::copy_n(source + (y + row) * cache_width + x, view_width,
                    output + row * view_width);
      return;
    }
    if (step < 1. && inside(0)) {
      // Interpolate magnified lines while the cache catches up to a pinch.
      // Zooming out uses center sampling below to keep the preview responsive.
      constexpr int fraction = 256;
      const auto sample_axis = [](double p, int limit) {
        return int(std::clamp(p, 0., double(limit - 1)) * fraction);
      };
      for (int x = 0; x < view_width; ++x)
        columns[x] = sample_axis(left + (x + .5) * step - .5, cache_width);
      for (int y = 0; y < view_height; ++y) {
        const auto row = sample_axis(top + (y + .5) * step - .5, cache_height);
        const int y0 = row / fraction;
        const auto *above = source + y0 * cache_width;
        const auto *below = source + std::min(y0 + 1, cache_height - 1) * cache_width;
        auto *dst = output + y * view_width;
        for (int x = 0; x < view_width; ++x) {
          const auto col = columns[x];
          const int x0 = col / fraction, x1 = std::min(x0 + 1, cache_width - 1);
          const auto weight = uint8_t(col % fraction);
          const auto a = lv_color_16_16_mix(above[x1], above[x0], weight);
          const auto b = lv_color_16_16_mix(below[x1], below[x0], weight);
          dst[x] = lv_color_16_16_mix(b, a, uint8_t(row % fraction));
        }
      }
      return;
    }
    // Center sampling uses the same geographic transform as marker
    // projection. Index the source columns once for the entire viewport.
    for (int x = 0; x < view_width; ++x)
      columns[x] = int(std::floor(left + (x + .5) * step));
    int first = 0, end = view_width;
    while (first < end && columns[first] < 0)
      ++first;
    while (end > first && columns[end - 1] >= cache_width)
      --end;
    for (int y = 0; y < view_height; ++y) {
      auto *dst = output + y * view_width;
      const int row = int(std::floor(top + (y + .5) * step));
      if (row < 0 || row >= cache_height) {
        std::fill_n(dst, view_width, map_background);
        continue;
      }
      const auto *src = source + row * cache_width;
      std::fill(dst, dst + first, map_background);
      std::fill(dst + end, dst + view_width, map_background);
      for (int x = first; x < end; ++x)
        dst[x] = src[columns[x]];
    }
  }
};
} // namespace

class BaseMapCache {
  struct Job {
    Camera camera;
    AppSettings settings;
    unsigned style;
  };
  struct Complete {
    Job job;
    int64_t vector_us;
  };

  VectorMap &vectors;
  IMapScaler &scaler;
  MapPlatform platform;
  MapPixels surfaces[2];
  MapPixels viewport;
  std::array<int, view_width> columns;
  lv_image_dsc_t view_image{};
  std::unique_ptr<MapPixels> road_surfaces[2];
  lv_image_dsc_t road_images[2]{};
  std::optional<Camera> road_pending, road_building, road_complete, road_displayed;
  int road_front = 0;
  std::atomic<bool> road_cancelled{false};
  std::mutex mutex;
  std::condition_variable changes;
  std::optional<Job> pending, building;
  std::optional<Complete> complete;
  std::optional<Job> displayed;
  Camera last_view{};
  bool last_view_valid = false;
  unsigned style = 0;
  AppSettings active_style{};
  int front = 0;
  bool running = false, stopping = false, exited = false;
  std::atomic<bool> ready{false};
#ifndef ESP_PLATFORM
  std::thread worker;
#endif

  int64_t clock_us() const { return platform.clock_us ? platform.clock_us() : map_clock_us(); }

  static bool same_view(const Camera &a, const Camera &b) {
    return a.zoom == b.zoom && a.cx == b.cx && a.cy == b.cy;
  }

  void run() {
    std::unique_lock<std::mutex> lock(mutex);
    for (;;) {
      changes.wait(lock, [&] {
        return stopping || (!complete && (pending || (road_pending && !road_complete)));
      });
      if (stopping)
        break;
      // Publish the base image before taking any OpenStreetMap work.
      if (!pending) {
        const auto camera = *road_pending;
        road_pending.reset();
        road_building = camera;
        road_cancelled.store(false, std::memory_order_relaxed);
        const int back = 1 - road_front;
        lock.unlock();
        auto &surface = road_surfaces[back];
        if (!surface)
          surface.reset(new (std::nothrow) MapPixels(view_width * view_height / 2, platform));
        if (surface && surface->pixels)
          VectorMapLayer::raster_osm(vectors, camera,
                                    reinterpret_cast<uint8_t *>(surface->pixels), road_cancelled);
        lock.lock();
        road_building.reset();
        if (!road_cancelled.load(std::memory_order_relaxed)) {
          road_complete = camera;
          ready.store(true);
        }
        continue;
      }
      const auto job = *pending;
      pending.reset();
      building = job;
      auto *back = surfaces[1 - front].pixels;
      lock.unlock();
      const auto started = clock_us();
      std::fill_n(back, cache_width * cache_height, map_background);
      VectorMapLayer::raster_rgb(vectors, job.camera, job.settings, back,
                                 cache_width, cache_height);
      const auto paths_done = clock_us();
      lock.lock();
      building.reset();
      if (job.style == style) {
        complete = Complete{job, paths_done - started};
        ready.store(true);
      }
    }
    exited = true;
    changes.notify_all();
  }

public:
  BaseMapCache(VectorMap &vectors, IMapScaler &scaler, MapPlatform hooks)
      : vectors(vectors), scaler(scaler), platform(hooks),
        surfaces{MapPixels(cache_width * cache_height, hooks),
                 MapPixels(cache_width * cache_height, hooks)},
        viewport(view_width * view_height, hooks) {
    if (!surfaces[0].pixels || !surfaces[1].pixels || !viewport.pixels)
      return;
    view_image.header.magic = LV_IMAGE_HEADER_MAGIC;
    view_image.header.cf = LV_COLOR_FORMAT_RGB565;
    view_image.header.w = view_width;
    view_image.header.h = view_height;
    view_image.header.stride = view_width * sizeof(uint16_t);
    view_image.data_size = view_width * view_height * sizeof(uint16_t);
    view_image.data = reinterpret_cast<const uint8_t *>(viewport.pixels);
    if (platform.start_worker) {
      running = platform.start_worker([](void *arg) { static_cast<BaseMapCache *>(arg)->run(); }, this);
    }
#ifndef ESP_PLATFORM
    else {
      try {
        worker = std::thread([this] { run(); });
        running = true;
      } catch (const std::system_error &) {
        running = false;
      }
    }
#endif
  }

  ~BaseMapCache() {
    if (!running)
      return;
    {
      std::unique_lock<std::mutex> lock(mutex);
      stopping = true;
      road_cancelled.store(true, std::memory_order_relaxed);
      changes.notify_all();
      changes.wait(lock, [&] { return exited; });
    }
#ifndef ESP_PLATFORM
    if (worker.joinable()) worker.join();
#endif
    if (lv_is_initialized()) {
      lv_image_cache_drop(&view_image);
      for (auto &image : road_images)
        if (image.data)
          lv_image_cache_drop(&image);
    }
  }

  bool updated() const { return ready.load(); }
  bool available() const { return running; }
  bool covers(const Camera &camera) const {
    return displayed && ViewCrop(displayed->camera, camera).inside(0);
  }
  bool idle() {
    std::lock_guard<std::mutex> lock(mutex);
    return !building && (!pending || complete);
  }

  void draw(lv_layer_t *layer, const MapFrame &f, MapTiming &timing) {
    bool replaced = false;
    if (f.first_draw) {
      std::lock_guard<std::mutex> lock(mutex);
      if (active_style.contours != f.settings.contours || active_style.roads != f.settings.roads ||
          active_style.minor_contours != f.settings.minor_contours ||
          active_style.state_lines != f.settings.state_lines ||
          active_style.county_lines != f.settings.county_lines ||
          active_style.contour_smooth != f.settings.contour_smooth ||
          VectorMapLayer::style_colors(active_style) != VectorMapLayer::style_colors(f.settings)) {
        active_style = f.settings;
        ++style;
      }
      if (complete) {
        if (complete->job.style == style) {
          front = 1 - front;
          displayed = complete->job;
          timing.vectors_us = complete->vector_us;
          timing.cached_zoom = complete->job.camera.zoom;
          ++timing.rebuilds;
          replaced = true;
          if (platform.cache_built)
            platform.cache_built(timing.rebuilds, timing.vectors_us / 1000.);
        }
        complete.reset();
      }
      if (road_complete) {
        if (same_view(*road_complete, f.camera)) {
          road_front = 1 - road_front;
          road_displayed = road_complete;
          const auto &surface = road_surfaces[road_front];
          if (surface && surface->pixels) {
            auto &image = road_images[road_front];
            if (image.data)
              lv_image_cache_drop(&image);
            image.header.magic = LV_IMAGE_HEADER_MAGIC;
            image.header.cf = LV_COLOR_FORMAT_A8;
            image.header.w = view_width;
            image.header.h = view_height;
            image.header.stride = view_width;
            image.data_size = view_width * view_height;
            image.data = reinterpret_cast<const uint8_t *>(surface->pixels);
          }
        }
        road_complete.reset();
      }
      ready.store(false);
      // Trigger before the last 64 source pixels of overscan are consumed.
      // Ignore that guard at a clamped world edge where recentering cannot help.
      const auto suitable = [&](const Job &j) {
        const ViewCrop crop(j.camera, f.camera);
        const bool at_center = std::abs(j.camera.cx - f.camera.cx) < .5 / j.camera.span() &&
                               std::abs(j.camera.cy - f.camera.cy) < .5 / j.camera.span();
        return j.style == style &&
               (crop.inside(64) || (at_center && crop.inside(0))) &&
               (f.preview || j.camera.zoom == f.camera.zoom);
      };
      if (!displayed || !suitable(*displayed)) {
        if (!building || !suitable(*building))
          pending = Job{f.camera, f.settings, style};
        else
          pending.reset();
      } else {
        pending.reset();
      }
      const bool want_roads = f.settings.osm_roads && !f.preview &&
                              vectors.osm_roads_visible(f.camera.zoom) &&
                              displayed && suitable(*displayed);
      if (road_building && (!want_roads || !same_view(*road_building, f.camera)))
        road_cancelled.store(true, std::memory_order_relaxed);
      if (want_roads && (!road_displayed || !same_view(*road_displayed, f.camera)) &&
          (!road_building || road_cancelled.load(std::memory_order_relaxed)))
        road_pending = f.camera;
      else
        road_pending.reset();
      if (pending || road_pending)
        changes.notify_all();
    }
    const auto started = clock_us();
    const auto &c = f.camera;
    if (f.first_draw && (!last_view_valid || replaced || !same_view(last_view, c))) {
      if (displayed) {
        const ViewCrop crop(displayed->camera, c);
        const auto *src = surfaces[front].pixels;
        if (crop.inside(0) &&
            scaler.viewport(src, cache_width, cache_height, crop.left, crop.top, crop.step,
                            viewport.pixels, view_width, view_height)) {
          ++timing.ppa_frames;
        } else {
          if (scaler.accelerated_viewport())
            ++timing.ppa_fallbacks;
          crop.sample(src, viewport.pixels, columns);
        }
      } else {
        std::fill_n(viewport.pixels, view_width * view_height, map_background);
      }
      last_view = c;
      last_view_valid = true;
      lv_image_cache_drop(&view_image);
    }
    lv_draw_image_dsc_t image;
    lv_draw_image_dsc_init(&image);
    image.src = &view_image;
    const lv_area_t area{0, 0, view_width - 1, view_height - 1};
    lv_draw_image(layer, &image, &area);
    timing.viewport_us = clock_us() - started;
  }

  bool draw_roads(lv_layer_t *layer, const MapFrame &f) const {
    if (!f.settings.osm_roads || !road_displayed ||
        !same_view(*road_displayed, f.camera) || !road_images[road_front].data)
      return false;
    lv_draw_image_dsc_t image;
    lv_draw_image_dsc_init(&image);
    image.src = &road_images[road_front];
    image.recolor = lv_color_hex(f.settings.colors[RoadMinor]);
    const lv_area_t area{0, 0, view_width - 1, view_height - 1};
    lv_draw_image(layer, &image, &area);
    return true;
  }
};

Map::Map(IMapScaler &s, VectorMap &vectors, MapPlatform platform)
    : camera{vectors.extent()} {
  if (camera.bounds.south >= camera.bounds.north)
    camera.bounds = {41.6, 48.4, -90.5, -82.3};
  osmAttribution = vectors.fromOsm();
  base = std::make_unique<BaseMapCache>(vectors, s, platform);
  if (!base->available())
    base.reset();
  add(std::make_unique<GeographicGridLayer>());
  add(std::make_unique<VectorMapLayer>(vectors));
  add(std::make_unique<LightningLayer>());
  add(std::make_unique<RfTopologyLayer>());
  add(std::make_unique<MarkerLayer>());
}
void Map::add(std::unique_ptr<IMapLayer> l) {
  layers.push_back(std::move(l));
  std::stable_sort(layers.begin(), layers.end(),
                   [](auto &a, auto &b) { return a->order() < b->order(); });
}
Map::~Map() = default;

bool Map::cache_updated() const { return base && !reference_renderer && base->updated(); }
bool Map::cache_covers(const Camera &camera) const { return base && base->covers(camera); }

bool Map::use_reference_renderer(bool enabled) {
  if (enabled && base && !base->idle())
    return false;
  reference_renderer = enabled;
  return true;
}

void Map::paint(lv_layer_t *l, MapFrame f) {
  const bool cached = base && !reference_renderer;
  if (cached)
    base->draw(l, f, timing);
  f.cached_base = cached;
  f.osm_ready = cached && base->draw_roads(l, f);
  if (!cached)
    rect(l, 0, 0, Camera::viewport_width, Camera::viewport_height, map_background_rgb,
         LV_OPA_COVER);
  const auto overlays_started = map_clock_us();
  for (auto &layer : layers) {
    const auto started = map_clock_us();
    layer->draw(l, f);
    if (!cached && layer->order() == 5)
      timing.vectors_us = map_clock_us() - started;
  }
  timing.overlay_us = map_clock_us() - overlays_started;
  if (!cached)
    timing.overlay_us -= timing.vectors_us;
}
int Map::pick(const Telemetry &t, int x, int y) const {
  double best = 22;
  int id = -1;
  auto test = [&](Geo g, int n) {
    auto p = camera.project(g);
    double d = std::hypot(p.x - x, p.y - y);
    if (d < best) {
      best = d;
      id = n;
    }
  };
  for (auto &s : t.stations)
    if (s.has_position)
      test(s.pos, s.station_id);
  if (t.base.fix_valid || t.base.has_position)
    test(t.base.pos, 0);
  return id;
}
} // namespace wk
