#pragma once
#include "VectorMap.hpp"
#include "lvgl.h"
#include <atomic>
#include <memory>
namespace wk {
struct Camera {
  Bounds bounds;
  double zoom = 1, cx = .5, cy = .5;
  lv_point_t project(Geo) const;
  Geo unproject(int x, int y) const;
  void center(Geo, bool allow_outside_coverage = false);
  void pan(double dx, double dy);
  void zoom_at(double factor, int x, int y);
  static constexpr int viewport_width = 800, viewport_height = 480;
  static constexpr double overview_extent = 800;
  static constexpr double maximum_zoom = 1024;
  double span() const { return overview_extent * zoom; }
  bool outside_coverage = false;
};
struct MapFrame {
  const Camera &camera;
  const Telemetry &t;
  const Network &n;
  const AppSettings &settings;
  const std::vector<Strike> &strikes;
  bool rf;
  bool preview = false;
  bool cached_base = false;
  bool first_draw = true;
  bool osm_ready = false;
  mutable std::vector<lv_area_t> occupied{};
};
using RfPosition = std::function<bool(int, lv_point_t &)>;
void draw_rf_topology(lv_layer_t *, const Network &, const ThemePalette &,
                      Time now, const RfPosition &, bool labels);
struct MapPlatform {
  void *(*allocate_pixels)(size_t alignment, size_t bytes) = nullptr;
  bool (*start_worker)(void (*run)(void *), void *context) = nullptr;
  int64_t (*clock_us)() = nullptr;
  void (*cache_built)(unsigned, double) = nullptr;
};
struct IMapLayer {
  virtual int order() const = 0;
  virtual void draw(lv_layer_t *, const MapFrame &) = 0;
  virtual ~IMapLayer() = default;
};
struct MapTiming {
  int64_t vectors_us = 0, viewport_us = 0, overlay_us = 0;
  unsigned rebuilds = 0, ppa_frames = 0, ppa_fallbacks = 0;
  double cached_zoom = 0;
};
class BaseMapCache;
class Map {
  std::vector<std::unique_ptr<IMapLayer>> layers;
  std::unique_ptr<BaseMapCache> base;
  bool reference_renderer = false;

public:
  bool osmAttribution = false;
  Camera camera;
  MapTiming timing;
  Map(IMapScaler &, VectorMap &, MapPlatform = {});
  ~Map();
  void
      add(std::unique_ptr<IMapLayer>); // 10..19: weather fields below lightning
  void paint(lv_layer_t *, MapFrame);
  bool cache_updated() const;
  bool cache_covers(const Camera &) const;
  bool use_reference_renderer(bool enabled);
  int pick(const Telemetry &, int x, int y) const;
};
} // namespace wk
