#include "ui.hpp"
#include <chrono>
#include <algorithm>
#include <cstdio>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <sstream>
namespace wk {
namespace {
using Callback = std::function<void(lv_event_t *)>;
void bind(lv_obj_t *o, lv_event_code_t code, Callback fn) {
  auto *f = new Callback(std::move(fn));
  lv_obj_add_event_cb(
      o,
      [](lv_event_t *e) {
        (*static_cast<Callback *>(lv_event_get_user_data(e)))(e);
      },
      code, f);
  lv_obj_add_event_cb(
      o,
      [](lv_event_t *e) {
        delete static_cast<Callback *>(lv_event_get_user_data(e));
      },
      LV_EVENT_DELETE, f);
}
void place(lv_obj_t *o, int x, int y, int w, int h) {
  lv_obj_set_pos(o, x, y);
  lv_obj_set_size(o, w, h);
}
lv_obj_t *box(lv_obj_t *p, int x, int y, int w, int h,
              lv_style_t *style = nullptr) {
  auto *o = lv_obj_create(p);
  lv_obj_remove_style_all(o);
  place(o, x, y, w, h);
  lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
  if (style)
    lv_obj_add_style(o, style, 0);
  return o;
}
lv_obj_t *txt(lv_obj_t *p, int x, int y, const char *s) {
  auto *l = lv_label_create(p);
  lv_label_set_text(l, s);
  lv_obj_set_pos(l, x, y);
  lv_obj_set_style_text_color(l, lv_color_hex(0xeaeaea), 0);
  return l;
}
lv_obj_t *button(lv_obj_t *p, int x, int y, int w, const char *name,
                 lv_style_t *style, std::function<void()> fn) {
  auto *b = lv_button_create(p);
  lv_obj_remove_style_all(b);
  place(b, x, y, w, 42);
  lv_obj_add_style(b, style, 0);
  lv_obj_center(txt(b, 0, 0, name));
  bind(b, LV_EVENT_CLICKED, [fn](auto *) { fn(); });
  return b;
}
lv_obj_t *slider(lv_obj_t *p, int x, int y, int width, int low, int high,
                 int value, std::function<void(int)> fn) {
  auto *s = lv_slider_create(p);
  place(s, x, y, width, 14);
  lv_obj_set_ext_click_area(s, 15);
  lv_slider_set_range(s, low, high);
  lv_slider_set_value(s, value, LV_ANIM_OFF);
  bind(s, LV_EVENT_VALUE_CHANGED,
       [s, fn](auto *) { fn(lv_slider_get_value(s)); });
  return s;
}
std::string num(double n, int precision = 0) {
  std::ostringstream s;
  s << std::fixed << std::setprecision(precision) << n;
  return s.str();
}
std::string signal_text(std::optional<double> rssi, std::optional<double> snr) {
  return "RSSI " + (rssi ? num(*rssi) + " dBm" : "--") +
         "    SNR " + (snr ? num(*snr, 1) + " dB" : "--");
}
std::string sensor_signal(const Node &node) {
  return "Sensor at base    " +
         (node.has_rx_signal ? signal_text(node.rssi_dbm, node.snr_db) : signal_text({}, {}));
}
std::string base_signal(const Node &node) {
  const auto &ack = node.last_hop_ack;
  const bool from_base = ack.peer_id == 0 && ack.status != HopAckStatus::Unreported &&
                         ack.status != HopAckStatus::Timeout;
  return "Base ACK at sensor    " +
         (from_base ? signal_text(ack.ack_rssi, ack.ack_snr) : signal_text({}, {}));
}
const char *slot_names[] = {
    "UI accent",      "Glass panel",     "Base triangle", "Sensor square",
    "Lightning bolt", "Uncertainty box", "Range circles", "Intersection",
    "Link up",        "Link probing",    "Link down",     "TX arrow",
    "RX arrow",       "Major road",      "Minor road",    "Map label",
    "Major contour",  "Minor contour",   "Shoreline",
    "Gateway node", "1PPS relay", "Passive / holdover relay", "CAP leaf", "Unsynced node",
    "CFP / TDMA link", "CAP leaf link", "Backup / probing link", "Failed link",
    "CFP data arrow", "CAP uplink arrow", "Downlink arrow", "Peer 1PPS arrow",
    "Busy backpressure arrow", "Discovery DIO ring",
    "State lines", "County lines"};
static_assert(std::size(slot_names) == SlotCount);

const Node *find_node(const Network &network, int id) {
  const auto found = std::find_if(network.nodes.begin(), network.nodes.end(),
                                  [id](const Node &node) { return node.node_id == id; });
  return found == network.nodes.end() ? nullptr : &*found;
}
const Station *find_station(const Telemetry &telemetry, int id) {
  const auto found = std::find_if(telemetry.stations.begin(), telemetry.stations.end(),
                                  [id](const Station &s) { return s.station_id == id; });
  return found == telemetry.stations.end() ? nullptr : &*found;
}
enum class DataFreshness { Fresh, Stale, Lost };
struct NodeDataStatus {
  DataFreshness freshness = DataFreshness::Fresh;
  Time age_ms = 0;
};
NodeDataStatus node_data_status(const Node &node, const Station *station, Time now) {
  if (node.node_id <= 0)
    return {};
  const Time last = station ? station->last_seen_ms : node.last_seen_ms;
  const Time age = now >= last ? now - last : 0;
  if (age >= 60000)
    return {DataFreshness::Lost, age};
  if (age >= 30000)
    return {DataFreshness::Stale, age};
  return {DataFreshness::Fresh, age};
}
ColorSlot node_status_color(const Node &node, DataFreshness freshness) {
  if (freshness == DataFreshness::Lost || node.link_state == Link::Down)
    return Down;
  if (freshness == DataFreshness::Stale || node.link_state == Link::Probing)
    return Probing;
  return node_mode_color(node);
}
void style_badge(lv_obj_t *label, uint32_t color) {
  lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
  lv_obj_set_style_bg_color(label, lv_color_hex(color), 0);
  lv_obj_set_style_bg_opa(label, 36, 0);
  lv_obj_set_style_pad_hor(label, 8, 0);
  lv_obj_set_style_radius(label, 6, 0);
}
const char *time_tag(TimeSourceKind source) {
  switch (source) {
  case TimeSourceKind::LOCAL_1PPS: return "1PPS";
  case TimeSourceKind::PEER_1PPS: return "Peer 1PPS";
  case TimeSourceKind::PARENT_CFP_ACK: return "ACK";
  case TimeSourceKind::GATEWAY_CRYSTAL: return "XTAL";
  case TimeSourceKind::UNSYNCED: return "Unsynced";
  default: return "--";
  }
}
std::string node_timing(const Node &node) {
  return std::string(clock_source_name(node.clock_source)) + "  / " + time_source_name(node) +
         (node.role_mode == NodeRoleMode::LEAF_CAP_ONLY && node.clock_source == ClockSource::INTERNAL_LSI
              ? "   No XTAL / No PPS" : "");
}
std::string drift(const Node &node) {
  return node.timing_metrics_available ?
      std::to_string(node.clock_offset_ppm) + " ppm (" + num(node.clock_offset_ppm / 10000., 3) + "%)" : "--";
}
std::string queue(const Node &node) {
  return node.tx_queue_capacity ? std::to_string(node.tx_queue_depth) + "/" +
                                 std::to_string(node.tx_queue_capacity) : "--";
}
std::string battery(const Node &node) {
  return node.has_battery ? num(node.battery_pct) + "%" : "--";
}
} // namespace
struct App::MapBenchmark {
  static constexpr const char *phases[]{"warmup", "pan", "cache-edge", "pinch-in",
                                        "pinch-out", "RF-overlay"};
  Camera saved_camera;
  bool saved_rf, saved_simulation;
  bool reference = true;
  unsigned phase = 0;
  uint32_t started = 0;
  unsigned frames = 0;
  int64_t last = 0, viewport_us = 0, overlays_us = 0, flush_us = 0;
  MapTiming initial;
  std::array<int64_t, 256> intervals{}, render_times{};

  void begin(uint32_t now, const MapTiming &timing) {
    started = now;
    initial = timing;
    frames = 0;
    last = viewport_us = overlays_us = flush_us = 0;
  }

  void frame(int64_t now, const App &app) {
    if (!phase || frames >= intervals.size())
      return;
    if (last) {
      intervals[frames] = now - last;
      render_times[frames] = app.map_frame_us;
      viewport_us += app.map.timing.viewport_us;
      overlays_us += app.map.timing.overlay_us;
      flush_us += app.map_flush_us;
      ++frames;
    }
    last = now;
  }

  void report(const MapTiming &timing) {
    if (!phase || !frames)
      return;
    int64_t interval_sum = 0;
    for (unsigned i = 0; i < frames; ++i)
      interval_sum += intervals[i];
    std::sort(intervals.begin(), intervals.begin() + frames);
    std::sort(render_times.begin(), render_times.begin() + frames);
    const auto p95 = (frames * 95 + 99) / 100 - 1;
    std::printf("WK_MAP_BENCH %s %s frames=%u fps=%.2f interval_ms[p50/p95/max]=%.2f/%.2f/%.2f "
                "render_ms[p50/p95/max]=%.2f/%.2f/%.2f "
                "vector_ms=%.2f viewport_ms=%.2f overlays_ms=%.2f flush_ms=%.2f "
                "rebuilds=%u ppa=%u fallback=%u\n",
                reference ? "reference" : "cached", phases[phase], frames + 1,
                1e6 * frames / interval_sum,
                intervals[frames / 2] / 1000., intervals[p95] / 1000., intervals[frames - 1] / 1000.,
                render_times[frames / 2] / 1000., render_times[p95] / 1000.,
                render_times[frames - 1] / 1000.,
                timing.vectors_us / 1000.,
                viewport_us / (frames * 1000.), overlays_us / (frames * 1000.),
                flush_us / (frames * 1000.), timing.rebuilds - initial.rebuilds,
                timing.ppa_frames - initial.ppa_frames, timing.ppa_fallbacks - initial.ppa_fallbacks);
  }
};

App::App(ITelemetryProvider &tp, INetworkStatusProvider &np, ISimulation *sm,
         ISettingsStore &st, PlatformUi platform_ui, IMapScaler &scaler, VectorMap &vectors,
         INetworkControlProvider *control)
    : provider(tp), mesh(np), sim(sm), live_control(control), simulation_active(sm && sm == &tp),
      store(st),
      platform(std::move(platform_ui)), map(scaler, vectors, platform.map_hooks) {
  AppSettings saved;
  if (store.load(saved) && valid(saved))
    settings = saved;
  apply_sim_settings();
  lv_style_init(&glass);
  lv_style_init(&accent);
  for (auto *style : {&glass, &accent}) {
    lv_style_set_radius(style, 12);
    lv_style_set_border_width(style, 1);
    lv_style_set_bg_opa(style, 210);
    lv_style_set_border_opa(style, 120);
  }
  auto *display = lv_display_get_default();
  lv_display_set_theme(display,
                       lv_theme_default_init(display, lv_color_hex(0x909090),
                                             lv_color_hex(0x555555), true,
                                             LV_FONT_DEFAULT));
  root = lv_obj_create(nullptr);
  lv_obj_remove_style_all(root);
  lv_obj_set_style_bg_color(root, lv_color_hex(0x171717), 0);
  lv_obj_set_style_bg_opa(root, 255, 0);
  lv_screen_load(root);
  apply();
  map.camera.zoom = 4.5;
  map.camera.center({43.0125, -83.6875});
  refresh_data();
  if (t.base.fix_valid && !centered_on_gps)
    map.camera.center(t.base.pos);
  for (auto event : {LV_EVENT_REFR_START, LV_EVENT_REFR_READY, LV_EVENT_FLUSH_START,
                     LV_EVENT_FLUSH_FINISH, LV_EVENT_FLUSH_WAIT_START,
                     LV_EVENT_FLUSH_WAIT_FINISH})
    lv_display_add_event_cb(lv_display_get_default(), rendered, event, this);
#ifndef ESP_PLATFORM
  lv_timer_set_period(lv_display_get_refr_timer(lv_display_get_default()), 16);
#endif
  layout();
  animation_at = lv_tick_get();
  timer = lv_timer_create(
      [](lv_timer_t *tm) {
        static_cast<App *>(lv_timer_get_user_data(tm))->tick();
      },
      16, this);
}

void App::rendered(lv_event_t *event) {
  auto &app = *static_cast<App *>(lv_event_get_user_data(event));
  using namespace std::chrono;
  const auto now = app.platform.map_hooks.clock_us ? app.platform.map_hooks.clock_us() :
      duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
  switch (lv_event_get_code(event)) {
  case LV_EVENT_REFR_START:
    app.frame_start = now;
    app.frame_flush = app.frame_wait = 0;
    app.map_painted = false;
    break;
  case LV_EVENT_FLUSH_START:
    app.flush_start = now;
    break;
  case LV_EVENT_FLUSH_FINISH:
    app.frame_flush += now - app.flush_start;
    break;
  case LV_EVENT_FLUSH_WAIT_START:
    app.flush_wait_start = now;
    break;
  case LV_EVENT_FLUSH_WAIT_FINISH:
    app.frame_wait += now - app.flush_wait_start;
    break;
  case LV_EVENT_REFR_READY:
    if (app.map_painted) {
      app.map_frame_us = now - app.frame_start;
      app.map_flush_us = app.frame_flush;
      app.map_wait_us = app.frame_wait;
      const auto elapsed = now - app.last_frame_at;
      if (app.last_frame_at && elapsed > 0) {
        const auto rate = 1e6 / elapsed;
        app.fps = elapsed > 100000 || app.fps == 0 ? rate : .8 * app.fps + .2 * rate;
      }
      app.last_frame_at = now;
      if (app.benchmark)
        app.benchmark->frame(now, app);
    }
    break;
  default:
    break;
  }
}

App::~App() {
  lv_display_remove_event_cb_with_user_data(lv_display_get_default(), rendered, this);
  if (pending_save)
    store.save(settings);
  lv_timer_delete(timer);
  auto *blank = lv_obj_create(nullptr);
  lv_screen_load(blank);
  lv_obj_delete(root);
  lv_style_reset(&accent);
  lv_style_reset(&glass);
}
void App::apply() {
  provider.set_retention_ms(Time(settings.retention_min) * 60000);
  if (sim && sim != &provider)
    sim->set_retention_ms(Time(settings.retention_min) * 60000);
  lv_style_set_bg_color(&glass, lv_color_hex(settings.colors[Glass]));
  lv_style_set_border_color(&glass, lv_color_hex(settings.colors[Accent]));
  lv_style_set_bg_color(&accent,
                        lv_color_mix(lv_color_hex(settings.colors[Accent]),
                                     lv_color_hex(settings.colors[Glass]), 90));
  lv_style_set_border_color(&accent, lv_color_hex(settings.colors[Accent]));
  lv_obj_report_style_change(&glass);
  lv_obj_report_style_change(&accent);
  if (platform.brightness)
    platform.brightness(settings.brightness);
}
void App::changed() {
  pending_save = true;
  save_at = lv_tick_get();
  apply();
}
void App::navigate(Page p) {
  if (benchmark && p != Page::Weather)
    stop_benchmark();
  placement = Placement::None;
  page = p;
  rebuild = true;
  vx = vy = 0;
  dragging = false;
}
void App::layout() {
  lv_obj_clean(root);
  rows.clear();
  station_rows.clear();
  map_obj = card = details = kpi = nodes = diag = swatch = layer_menu = nullptr;
  station_btn = station_menu = station_list = nullptr;
  gps_summary = gps_rf = gps_history = gps_map_button = nullptr;
  net_summary = net_slots = net_rx = net_tx = net_log = nullptr;
  graph = graph_canvas = inspector = inspector_text = no_gps = mesh_feedback = gateway_info = nullptr;
  graph_cards.clear();
  map_preview = false;
  selected = -1;
  rebuild = false;
  if (page == Page::Weather)
    map_page();
  else if (page == Page::Status)
    status_page();
  else if (page == Page::Graph) {
    graph_page();
    return;
  } else
    settings_page();
  button(root, 680, 12, 44, LV_SYMBOL_WIFI, &glass, [this] {
    navigate(page == Page::Status ? Page::Weather : Page::Status);
  });
  button(root, 736, 12, 44, LV_SYMBOL_SETTINGS, &glass, [this] {
    navigate(page == Page::Settings ? Page::Weather : Page::Settings);
  });
}
void App::zoom(double factor, int x, int y) {
  if (page != Page::Weather)
    return;
  map.camera.zoom_at(factor, x, y);
  position_card();
  if (map_obj)
    map_moved();
}
void App::map_moved() {
  map_preview = true;
  map_motion_at = lv_tick_get();
  lv_obj_invalidate(map_obj);
}
void App::pointer(lv_event_code_t e) {
  lv_point_t p;
  lv_indev_get_point(lv_indev_active(), &p);
  if (e == LV_EVENT_PRESSED) {
    down = last = p;
    dragging = true;
    dragged = false;
    pinch_distance = 0;
    vx = vy = 0;
  } else if (e == LV_EVENT_PRESSING && dragging) {
    lv_point_t first, second;
    if (platform.touch_pair && platform.touch_pair(first, second)) {
      const double dx = first.x - second.x, dy = first.y - second.y;
      const auto distance = std::sqrt(dx * dx + dy * dy);
      const lv_point_t center{(first.x + second.x) / 2, (first.y + second.y) / 2};
      // Ignore the unstable scale from contacts that land nearly together.
      if (distance >= 12. && (!pinch_distance || std::abs(distance - pinch_distance) >= 2. ||
                              center.x != pinch_center.x || center.y != pinch_center.y)) {
        if (pinch_distance) {
          map.camera.zoom_at(distance / pinch_distance, pinch_center.x, pinch_center.y);
          map.camera.pan(center.x - pinch_center.x, center.y - pinch_center.y);
          position_card();
          map_moved();
        }
        pinch_distance = distance;
        pinch_center = center;
      }
      dragged = true;
      vx = vy = 0;
      return;
    }
    // A pinch can leave one finger down. Wait for its release before panning again.
    if (pinch_distance)
      return;
    if (std::hypot(p.x - down.x, p.y - down.y) > 4)
      dragged = true;
    if (dragged) {
      if (p.x != last.x || p.y != last.y) {
        vx = p.x - last.x;
        vy = p.y - last.y;
        map.camera.pan(vx, vy);
        position_card();
        map_moved();
      } else {
        vx *= .8;
        vy *= .8;
      }
    }
    last = p;
  } else if (e == LV_EVENT_RELEASED) {
    dragging = false;
    pinch_distance = 0;
    if (dragged)
      return;
    if (!lv_obj_has_flag(layer_menu, LV_OBJ_FLAG_HIDDEN)) {
      lv_obj_add_flag(layer_menu, LV_OBJ_FLAG_HIDDEN);
    } else if (station_menu && !lv_obj_has_flag(station_menu, LV_OBJ_FLAG_HIDDEN)) {
      lv_obj_add_flag(station_menu, LV_OBJ_FLAG_HIDDEN);
    } else if (placement == Placement::Station) {
      sim->add_station(map.camera.unproject(p.x, p.y));
      refresh_data();
    } else if (placement == Placement::Strike) {
      sim->trigger_strike_at(map.camera.unproject(p.x, p.y));
      refresh_data();
    } else {
      const auto id = map.pick(t, p.x, p.y);
      const auto *node = find_node(n, id);
      show_card(!rf || (node && node->has_gps_fix) ? id : -1);
    }
  }
}
void App::map_page() {
  map_obj = box(root, 0, 0, 800, 480);
  lv_obj_remove_flag(map_obj, LV_OBJ_FLAG_GESTURE_BUBBLE);
  lv_obj_add_flag(map_obj, LV_OBJ_FLAG_CLICKABLE);
  bind(map_obj, LV_EVENT_DRAW_MAIN, [this](auto *e) {
    if (platform.map_draw_timing)
      platform.map_draw_timing(true);
    map.paint(lv_event_get_layer(e),
              {map.camera, t, n, settings, strikes, rf, map_preview, false, !map_painted});
    map_painted = true;
    if (platform.map_draw_timing)
      platform.map_draw_timing(false);
  });
#if LV_USE_GESTURE_RECOGNITION
  bind(map_obj, LV_EVENT_GESTURE, [this, initial = 0.0](lv_event_t *e) mutable {
    if (platform.touch_pair || lv_event_get_gesture_type(e) != LV_INDEV_GESTURE_PINCH)
      return;
    auto state = lv_event_get_gesture_state(e, LV_INDEV_GESTURE_PINCH);
    if (state == LV_INDEV_GESTURE_STATE_ENDED) {
      initial = 0;
      return;
    }
    if (state == LV_INDEV_GESTURE_STATE_RECOGNIZED) {
      const auto scale = lv_event_get_pinch_scale(e);
      if (!std::isfinite(scale) || scale <= 0.f)
        return;
      if (!initial)
        initial = map.camera.zoom;
      dragging = false;
      dragged = true;
      vx = vy = 0;
      zoom(initial * scale / map.camera.zoom, last.x,
           last.y);
    }
  });
#endif
  for (auto code : {LV_EVENT_PRESSED, LV_EVENT_PRESSING, LV_EVENT_RELEASED})
    bind(map_obj, code, [this, code](auto *) { pointer(code); });
  layer_menu = box(root, 548, 62, 244, 363, &glass);
  lv_obj_set_style_bg_opa(layer_menu, 244, 0);
  lv_obj_add_flag(layer_menu, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_flag(layer_menu, LV_OBJ_FLAG_HIDDEN);
  txt(layer_menu, 14, 10, "Map layers");
  toggle_setting(layer_menu, 14, 35, 212, "Major roads", settings.roads);
  toggle_setting(layer_menu, 14, 75, 212, "OpenStreetMap roads", settings.osm_roads);
  toggle_setting(layer_menu, 14, 115, 212, "Cities and landmarks", settings.places);
  toggle_setting(layer_menu, 14, 155, 212, "Lat/Long gridlines", settings.grid);
  toggle_setting(layer_menu, 14, 195, 212, "Uncertainty boundaries", settings.uncertainty);
  toggle_setting(layer_menu, 14, 235, 212, "Contour lines", settings.contours);
  toggle_setting(layer_menu, 14, 275, 212, "State lines", settings.state_lines);
  toggle_setting(layer_menu, 14, 315, 212, "County lines", settings.county_lines);
  button(root, 624, 12, 44, LV_SYMBOL_LIST, &glass, [this] {
    if (lv_obj_has_flag(layer_menu, LV_OBJ_FLAG_HIDDEN)) {
      if (station_menu)
        lv_obj_add_flag(station_menu, LV_OBJ_FLAG_HIDDEN);
      lv_obj_remove_flag(layer_menu, LV_OBJ_FLAG_HIDDEN);
    } else {
      lv_obj_add_flag(layer_menu, LV_OBJ_FLAG_HIDDEN);
    }
  });
  button(root, 736, 366, 44, LV_SYMBOL_PLUS, &glass,
         [this] { zoom(1.25, 400, 240); });
  button(root, 736, 420, 44, LV_SYMBOL_MINUS, &glass,
         [this] { zoom(0.8, 400, 240); });
  lv_obj_move_foreground(layer_menu);
  if (rf) {
    button(root, 16, 12, 96, "Legend", geo_legend ? &accent : &glass,
                          [this] { geo_legend = !geo_legend; rebuild = true; });
    button(root, 120, 12, 142, "Logical RF Graph", &glass, [this] { open_graph(Page::Weather); });
    button(root, 272, 12, 128, "Weather View", &glass, [this] {
      rf = false;
      navigate(Page::Weather);
    });
    no_gps = button(root, 16, 420, 340, "", &glass, [this] { open_graph(Page::Weather); });
    if (geo_legend) show_legend(16, 64);
  } else {
    station_btn = button(root, 16, 420, 224, "Stations", &glass, [this] {
      if (!station_menu)
        return;
      if (lv_obj_has_flag(station_menu, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_add_flag(layer_menu, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(station_menu, LV_OBJ_FLAG_HIDDEN);
        refresh_station_menu();
      } else {
        lv_obj_add_flag(station_menu, LV_OBJ_FLAG_HIDDEN);
      }
    });
    station_menu = box(root, 16, 68, 468, 342, &glass);
    lv_obj_set_style_bg_opa(station_menu, 238, 0);
    lv_obj_add_flag(station_menu, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(station_menu, LV_OBJ_FLAG_HIDDEN);
    txt(station_menu, 14, 14, "Weather stations");
    button(station_menu, 386, 6, 72, "Close", &glass, [this] {
      lv_obj_add_flag(station_menu, LV_OBJ_FLAG_HIDDEN);
    });
    station_list = box(station_menu, 8, 52, 452, 282);
    lv_obj_add_flag(station_list, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(station_list, LV_DIR_VER);
  }
  if (placement != Placement::None) {
    auto *hint = box(root, 16, 12, 406, 42, &glass);
    txt(hint, 12, 11, placement == Placement::Station
                           ? "Tap the map to add a station"
                           : "Tap the map to simulate a strike");
    button(hint, 326, 0, 80, "Done", &accent, [this] { navigate(Page::Settings); });
  }
  refresh_data();
}
void App::show_card(int id) {
  if (card)
    lv_obj_delete_async(card);
  card = details = nullptr;
  selected = id;
  if (id < 0)
    return;
  card = box(map_obj, 0, 0, 324, rf ? 150 : id == 0 ? 145 : 112, &glass);
  lv_obj_add_flag(card, LV_OBJ_FLAG_CLICKABLE);
  details = txt(card, 10, 8, "");
  bind(card, LV_EVENT_CLICKED, [this](auto *) { show_card(-1); });
  update_card();
  position_card();
  lv_obj_fade_in(card, 150, 0);
}

void App::position_card() {
  if (!card)
    return;
  Geo pos = t.base.pos;
  bool found = selected == 0 && (t.base.fix_valid || t.base.has_position);
  for (const auto &station : t.stations) {
    if (station.station_id != selected)
      continue;
    pos = station.pos;
    found = station.has_position;
    break;
  }
  auto anchor = map.camera.project(pos);
  if (!found || anchor.x < 0 || anchor.x >= 800 || anchor.y < 0 ||
      anchor.y >= 480) {
    lv_obj_add_flag(card, LV_OBJ_FLAG_HIDDEN);
    return;
  }
  lv_obj_remove_flag(card, LV_OBJ_FLAG_HIDDEN);
  const int h = rf ? 150 : selected == 0 ? 145 : 112;
  int x = std::clamp(int(anchor.x) - 162, 2, 474);
  int y = anchor.y >= h + 7 ? anchor.y - h - 6 : anchor.y + 6;
  lv_obj_set_pos(card, x, y);
}
void App::update_card() {
  if (!details)
    return;
  std::ostringstream a;
  if (rf) {
    if (const auto *node = find_node(n, selected)) {
      const auto status = node_data_status(*node, find_station(t, node->node_id), t.now);
      a << node->name << "   #" << node->node_id << "   " << node_mode_name(*node)
        << (status.freshness == DataFreshness::Lost ? "  LOST" :
            status.freshness == DataFreshness::Stale ? "  STALE" : "")
        << "\n" << clock_source_name(node->clock_source) << "   /  " << sync_state_name(node->sync_state)
        << "\n" << time_source_name(*node) << "   /  " << node_slot(*node)
        << "\nDrift " << drift(*node);
      if (node->node_id != 0)
        a << "\n" << sensor_signal(*node);
    }
    lv_label_set_text(details, a.str().c_str());
    return;
  }
  if (selected == 0) {
    a << "BASE-00\nGPS " << (t.base.fix_valid ? "fixed" : "last known position") << "   "
      << t.base.sats << " satellites\n"
      << num(t.base.pos.lat, 6) << ", " << num(t.base.pos.lon, 6)
      << "\nLast fix " << (t.now - t.base.timestamp_ms) / 1000 << " s ago";
    if (const auto *node = find_node(n, 0); node && node->has_battery)
      a << "   Battery " << num(node->battery_pct) << "%";
    a << "\nTemperature / RH / pressure   --";
    if (!rf) {
      double nearest = 1e9;
      for (const auto &strike : strikes)
        for (Geo p : strike.points)
          nearest = std::min(nearest, distance(t.base.pos, p));
      a << "\nNearest lightning   "
        << (nearest == 1e9
                ? "--"
                : num(nearest * (settings.imperial ? .62137 : 1), 1) +
                      (settings.imperial ? " mi" : " km"));
    }
  }
  for (auto &s : t.stations)
    if (s.station_id == selected) {
      a << s.name << "\n";
      if (s.has_temp)
        a << num(settings.imperial ? s.temp_c * 1.8 + 32 : s.temp_c, 1)
          << (settings.imperial ? " °F" : " °C");
      else
        a << "--" << (settings.imperial ? " °F" : " °C");
      a << "   ";
      if (s.has_humidity)
        a << num(s.humidity_pct, s.gps.available ? 1 : 0) << "% RH";
      else
        a << "--% RH";
      if (s.has_pressure)
        a << "   "
          << num(settings.imperial ? s.pressure_hpa * .02953 : s.pressure_hpa, 2)
          << (settings.imperial ? " inHg" : " hPa");
      a << "\n";
      if (const auto *node = find_node(n, selected))
        a << sensor_signal(*node) << "\n";
      if (s.has_battery) {
        a << "Battery " << num(s.battery_pct) << "%   ";
      } else if (s.gps.available) {
        const char *fixes[] = {"No fix", "DR", "2D", "3D", "GNSS+DR", "Time"};
        a << "GPS " << fixes[std::min<unsigned>(s.gps.fix_type, 5u)]
          << " (" << unsigned(s.gps.sats_used) << " sats)   ";
      }
      const Time seen_ms = t.now >= s.last_seen_ms ? t.now - s.last_seen_ms : 0;
      a << "Seen " << seen_ms / 1000 << " s ago"
        << (seen_ms >= 60000 ? " (lost)" : seen_ms >= 30000 ? " (stale)" : "");
      double nearest = 1e9;
      for (auto &d : t.reports)
        if (d.station_id == selected && d.timestamp_ms <= t.now &&
            t.now - d.timestamp_ms <= Time(settings.retention_min) * 60000)
          nearest = std::min(nearest, d.distance_km);
      if (!rf && (!s.gps.available || nearest != 1e9))
        a << "\nNearest lightning   "
          << (nearest == 1e9
                  ? "--"
                  : num(nearest * (settings.imperial ? .62137 : 1), 1) +
                        (settings.imperial ? " mi" : " km"));
    }
  lv_label_set_text(details, a.str().c_str());
}
void App::status_page() {
  button(root, 16, 12, 175, "RF Topology on Map", &glass, [this] { open_geo(); });
  button(root, 201, 12, 154, "Logical RF Graph", &glass, [this] { open_graph(Page::Status); });
  button(root, 520, 12, 144, net_debug ? "Nodes" : "Net Debug", &glass, [this] {
    net_debug = !net_debug;
    rebuild = true;
  });
  auto *strip = box(root, 16, 64, 768, 57, &glass);
  kpi = txt(strip, 14, net_debug ? 18 : 7, "");
  if (!net_debug) {
    gateway_info = txt(strip, 14, 32, "");
    lv_obj_set_style_text_color(gateway_info, lv_color_hex(settings.colors[NodeGateway]), 0);
    txt(root, 18, 144, "Discovery DIO");
    discovery_selector(root, 132, 132);
    auto *send = button(root, 246, 132, 180, "Send Discovery Pulse", &accent, [this] { send_discovery(); });
    if (!network_control()) lv_obj_add_state(send, LV_STATE_DISABLED);
    mesh_feedback = txt(root, 442, 144, "");
  }
  const int top = net_debug ? 134 : 184;
  auto *scroll = box(root, 16, top, 768, 466 - top, &glass);
  lv_obj_add_flag(scroll, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_scroll_dir(scroll, LV_DIR_VER);
  if (net_debug)
    net_debug_page(scroll);
  else
    nodes = scroll;
  refresh_data();
}
INetworkControlProvider *App::network_control() const {
  return simulation_active ? sim : live_control;
}
void App::apply_sim_settings() {
  if (!sim) return;
  sim->setDiscoveryIntervalSeconds(settings.discovery_dio_interval_s);
  sim->setEmptyMeshDiscoveryIntervalSeconds(settings.empty_mesh_discovery_interval_s);
  sim->setEmptyMeshDoublePulse(settings.empty_mesh_double_pulse);
  sim->setPeer1PpsHoldoverSeconds(settings.peer_1pps_holdover_s);
}
void App::send_discovery() {
  if (pulse_requested && lv_tick_elaps(pulse_requested_at) < 2000) return;
  pulse_requested_at = lv_tick_get();
  pulse_requested = true;
  auto *control = network_control();
  mesh_message = control && control->triggerNetworkDiscoveryPulse() ?
                 "Pulse requested" : "Mesh busy or unavailable";
  refresh_data();
}
lv_obj_t *App::mesh_selector(lv_obj_t *parent, int x, int y, int width, const char *options,
                             int current, std::function<bool(unsigned)> apply_value) {
  auto *dropdown = lv_dropdown_create(parent);
  place(dropdown, x, y, width, 42);
  lv_dropdown_set_options(dropdown, options);
  lv_dropdown_set_selected(dropdown, current);
  lv_obj_add_style(dropdown, &glass, 0);
  lv_obj_set_style_text_color(dropdown, lv_color_hex(0xeeeeee), 0);
  if (!network_control()) lv_obj_add_state(dropdown, LV_STATE_DISABLED);
  bind(dropdown, LV_EVENT_VALUE_CHANGED, [this, dropdown, current, apply_value](auto *) mutable {
    const auto selected = lv_dropdown_get_selected(dropdown);
    if (apply_value(selected)) {
      current = selected;
      if (!simulation_active) apply_sim_settings();
      mesh_message.clear();
      changed();
    } else {
      lv_dropdown_set_selected(dropdown, current);
      mesh_message = "Mesh busy or unavailable";
    }
    refresh_mesh_controls();
  });
  return dropdown;
}
void App::discovery_selector(lv_obj_t *parent, int x, int y) {
  const auto index = std::find(discovery_intervals.begin(), discovery_intervals.end(),
                               settings.discovery_dio_interval_s) - discovery_intervals.begin();
  mesh_selector(parent, x, y, 100, "Off\n1m\n2m\n3m\n5m\n10m", index,
      [this](unsigned selected) {
        auto *control = network_control();
        const auto seconds = discovery_intervals[selected];
        if (!control || !control->setDiscoveryIntervalSeconds(seconds)) return false;
        settings.discovery_dio_interval_s = seconds;
        return true;
      });
}
void App::mesh_settings_page(lv_obj_t *panel) {
  txt(panel, 18, 16, "Mesh / Network");
  txt(panel, 18, 68, "Discovery DIO interval");
  discovery_selector(panel, 230, 54);
  txt(panel, 18, 120, "Empty-Mesh Fast DIO");
  mesh_selector(panel, 230, 106, 100, "Off\n15s\n30s\n60s",
      std::find(empty_mesh_intervals.begin(), empty_mesh_intervals.end(),
                settings.empty_mesh_discovery_interval_s) - empty_mesh_intervals.begin(),
      [this](unsigned selected) {
        auto *control = network_control();
        const auto seconds = empty_mesh_intervals[selected];
        if (!control || !control->setEmptyMeshDiscoveryIntervalSeconds(seconds)) return false;
        settings.empty_mesh_discovery_interval_s = seconds;
        return true;
      });
  txt(panel, 18, 172, "Empty-Mesh Double Pulse");
  mesh_selector(panel, 230, 158, 100, "Off\nOn", settings.empty_mesh_double_pulse,
      [this](unsigned selected) {
        auto *control = network_control();
        if (!control || !control->setEmptyMeshDoublePulse(selected != 0)) return false;
        settings.empty_mesh_double_pulse = selected != 0;
        return true;
      });
  txt(panel, 18, 224, "Gateway Peer 1PPS Holdover");
  mesh_selector(panel, 230, 210, 100, "30s\n60s\n90s\n120s",
      std::find(holdover_intervals.begin(), holdover_intervals.end(),
                settings.peer_1pps_holdover_s) - holdover_intervals.begin(),
      [this](unsigned selected) {
        auto *control = network_control();
        const auto seconds = holdover_intervals[selected];
        if (!control || !control->setPeer1PpsHoldoverSeconds(seconds)) return false;
        settings.peer_1pps_holdover_s = seconds;
        return true;
      });
  auto *send = button(panel, 18, 272, 182, "Send Discovery Pulse", &accent, [this] { send_discovery(); });
  if (!network_control()) lv_obj_add_state(send, LV_STATE_DISABLED);
  mesh_feedback = txt(panel, 18, 330, "");
  if (simulation_active) {
    txt(panel, 385, 16, "Simulator");
    button(panel, 385, 54, 340, "Cycle GW Sync Mode", &glass, [this] { sim->command(Command::CycleGatewaySync); });
    button(panel, 385, 106, 340, "Toggle Relay 1PPS Loss", &glass, [this] { sim->command(Command::ToggleRelayPpsLoss); });
    button(panel, 385, 158, 340, "Trigger STATUS_BUSY Congestion", &glass, [this] { sim->command(Command::TriggerBusy); });
    button(panel, 385, 210, 340, "Queue Leaf Downlink (MORE_DATA)", &glass, [this] { sim->command(Command::QueueLeafDownlink); });
  }
  refresh_mesh_controls();
}
bool App::station_has_gps(const Station &s) const {
  const auto *node = find_node(n, s.station_id);
  return s.gps.available ? s.gps.fix_valid
                         : (s.has_position && (!node || node->has_gps_fix));
}
void App::refresh_station_menu() {
  const auto missing = std::count_if(t.stations.begin(), t.stations.end(),
                                     [this](const Station &s) { return !station_has_gps(s); });
  if (station_btn) {
    const std::string text = missing
        ? "Stations (" + std::to_string(missing) + " no GPS)"
        : "Stations";
    lv_label_set_text(lv_obj_get_child(station_btn, 0), text.c_str());
  }
  if (!station_menu || !station_list || lv_obj_has_flag(station_menu, LV_OBJ_FLAG_HIDDEN))
    return;
  if (t.stations.empty()) {
    if (!station_rows.empty() || lv_obj_get_child_count(station_list) == 0) {
      station_rows.clear();
      lv_obj_clean(station_list);
      txt(station_list, 12, 12, "No weather stations yet");
    }
    return;
  }
  if (station_rows.size() != t.stations.size()) {
    station_rows.clear();
    lv_obj_clean(station_list);
    for (size_t i = 0; i < t.stations.size(); ++i) {
      auto *row = box(station_list, 2, 2 + int(i) * 46, 434, 40, &glass);
      auto *name = txt(row, 12, 11, "");
      auto *status = txt(row, 102, 11, "");
      auto *readings = txt(row, 274, 11, "");
      lv_obj_set_width(readings, 148);
      lv_obj_set_style_text_align(readings, LV_TEXT_ALIGN_RIGHT, 0);
      station_rows.push_back({row, name, status, readings});
    }
  }
  std::vector<const Station *> ordered;
  ordered.reserve(t.stations.size());
  for (const auto &s : t.stations)
    ordered.push_back(&s);
  std::stable_sort(ordered.begin(), ordered.end(), [this](const Station *a, const Station *b) {
    const bool ag = station_has_gps(*a), bg = station_has_gps(*b);
    if (ag != bg)
      return !ag;
    return a->station_id < b->station_id;
  });
  for (size_t i = 0; i < ordered.size(); ++i) {
    const auto &s = *ordered[i];
    const auto *node = find_node(n, s.station_id);
    const bool gps_ok = station_has_gps(s);
    const bool cap_leaf = node && node->role_mode == NodeRoleMode::LEAF_CAP_ONLY;
    auto &row = station_rows[i];
    lv_label_set_text(row.name, s.name.c_str());
    std::string status = gps_ok ? "GPS: Yes" : "GPS: No";
    if (cap_leaf)
      status += "  CAP/Leaf";
    lv_label_set_text(row.status, status.c_str());
    lv_obj_set_style_text_color(
        row.status, lv_color_hex(gps_ok ? settings.colors[Up] :
            (node && node->role_mode == NodeRoleMode::RELAY_CFP &&
             (node->sync_state == SyncState::SYNCED_1PPS || node->sync_state == SyncState::SYNCED_PEER_1PPS)
             ? 0x86d2ff : settings.colors[Probing])), 0);
    std::ostringstream rd;
    if (s.has_temp)
      rd << num(settings.imperial ? s.temp_c * 1.8 + 32 : s.temp_c, 1)
         << (settings.imperial ? " °F" : " °C");
    else
      rd << "--" << (settings.imperial ? " °F" : " °C");
    rd << "   ";
    if (s.has_humidity)
      rd << num(s.humidity_pct, 0) << "% RH";
    else
      rd << "--% RH";
    lv_label_set_text(row.readings, rd.str().c_str());
  }
}
void App::refresh_mesh_controls() {
  if (no_gps) {
    const auto missing = std::count_if(n.nodes.begin(), n.nodes.end(), [](const Node &node) {
      return node.link_state != Link::Down && !node.has_gps_fix;
    });
    if (missing) {
      const auto text = std::to_string(missing) + (missing == 1 ? " node" : " nodes") +
                        " without GPS / Open Logical Graph";
      lv_label_set_text(lv_obj_get_child(no_gps, 0), text.c_str());
      lv_obj_remove_flag(no_gps, LV_OBJ_FLAG_HIDDEN);
    } else {
      lv_obj_add_flag(no_gps, LV_OBJ_FLAG_HIDDEN);
    }
  }
  if (station_menu && station_btn)
    refresh_station_menu();
  if (!mesh_feedback && !gateway_info) return;
  auto *control = network_control();
  const auto snapshot = control ? control->getNetworkControlSnapshot() : NetworkControlSnapshot{};
  if (mesh_feedback) {
    if (pulse_requested && lv_tick_elaps(pulse_requested_at) >= 2000) {
      pulse_requested = false;
      mesh_message.clear();
    }
    std::string value = mesh_message;
    if (!value.empty()) value += "   ";
    value += "Seq #" + std::to_string(snapshot.discovery_seq_num) + "   Last ";
    if (!snapshot.last_pulse_timestamp_ms) value += "--";
    else value += std::to_string(t.now >= snapshot.last_pulse_timestamp_ms ?
                                 (t.now - snapshot.last_pulse_timestamp_ms) / 1000 : 0) + "s ago";
    lv_label_set_text(mesh_feedback, value.c_str());
  }
  if (gateway_info) {
    std::string value = std::string("GW  / ") + sync_state_name(snapshot.gateway_sync_state);
    if (snapshot.gateway_sync_state == SyncState::SYNCED_PEER_1PPS) {
      value = "GW  /  Station #" + std::to_string(snapshot.gateway_peer_1pps_node_id) + " GPS PPS   Holdover " +
               std::to_string(snapshot.gateway_holdover_remaining_s) + "s";
    }
    if (snapshot.empty_mesh_discovery_active) value += "    /   Empty-Mesh Fast DIO";
    lv_label_set_text(gateway_info, value.c_str());
  }
}
void App::open_graph(Page from) {
  graph_back = from;
  inspected = -1;
  navigate(Page::Graph);
}
void App::open_geo() {
  rf = true;
  navigate(Page::Weather);
}
void App::show_legend(int x, int y) {
  auto *legend = box(root, x, y, 328, 180, &glass);
  lv_obj_add_flag(legend, LV_OBJ_FLAG_CLICKABLE);
  for (int i = NodeGateway; i < SlotCount; ++i) {
    const auto offset = i - NodeGateway;
    auto *item = txt(legend, 10 + (offset / 8) * 156, 8 + (offset % 8) * 21, slot_names[i]);
    if (i == NodeRelayPassive) lv_label_set_text(item, "Passive / holdover");
    if (i == ArrowBusyBackpressure) lv_label_set_text(item, "BUSY arrow");
    lv_obj_set_style_text_color(item, lv_color_hex(settings.colors[i]), 0);
  }
}
void App::graph_page() {
  button(root, 16, 12, 78, "Back", &glass, [this] { navigate(graph_back); });
  auto *send = button(root, 104, 12, 180, "Send Discovery Pulse", &accent, [this] { send_discovery(); });
  if (!network_control()) lv_obj_add_state(send, LV_STATE_DISABLED);
  button(root, 294, 12, 90, "Labels", graph_labels ? &accent : &glass, [this] {
    graph_labels = !graph_labels;
    rebuild = true;
  });
  button(root, 394, 12, 90, "Legend", graph_legend ? &accent : &glass, [this] {
    graph_legend = !graph_legend;
    rebuild = true;
  });
  button(root, 494, 12, 150, "Switch to Geo Map", &glass, [this] { open_geo(); });
  txt(root, 18, 62, "Logical RF Graph");
  mesh_feedback = txt(root, 324, 62, "");
  graph = box(root, 16, 86, 768, 382, &glass);
  lv_obj_add_flag(graph, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_scroll_dir(graph, LV_DIR_ALL);
  graph_canvas = box(graph, 0, 0, 768, 382);
  lv_obj_remove_flag(graph_canvas, LV_OBJ_FLAG_CLICKABLE);
  bind(graph_canvas, LV_EVENT_DRAW_MAIN, [this](auto *event) {
    lv_area_t area;
    lv_obj_get_coords(graph_canvas, &area);
    draw_rf_topology(lv_event_get_layer(event), n, settings.colors, t.now,
        [&](int id, lv_point_t &position) {
          for (const auto &entry : graph_layout.positions) {
            if (entry.id != id) continue;
            position = {area.x1 + entry.x + TopologyLayout::card_width / 2,
                        area.y1 + entry.y + TopologyLayout::card_height / 2};
            return true;
          }
          return false;
        }, graph_labels);
  });
  refresh_data();
  if (graph_legend) show_legend(16, 85);
  if (inspected >= 0) inspect_node(inspected);
}
void App::inspect_node(int id) {
  if (!find_node(n, id)) return;
  inspected = id;
  if (!inspector) {
    inspector = box(root, 448, 90, 336, 376, &glass);
    lv_obj_set_style_bg_opa(inspector, 238, 0);
    lv_obj_add_flag(inspector, LV_OBJ_FLAG_CLICKABLE);
    inspector_text = txt(inspector, 12, 52, "");
    lv_obj_set_width(inspector_text, 308);
    lv_obj_set_style_text_line_space(inspector_text, 3, 0);
    button(inspector, 246, 5, 80, "Close", &glass, [this] {
      inspected = -1;
      lv_obj_add_flag(inspector, LV_OBJ_FLAG_HIDDEN);
    });
  }
  lv_obj_remove_flag(inspector, LV_OBJ_FLAG_HIDDEN);
  lv_anim_t animation;
  lv_anim_init(&animation);
  lv_anim_set_var(&animation, inspector);
  lv_anim_set_values(&animation, 800, 448);
  lv_anim_set_duration(&animation, 180);
  lv_anim_set_path_cb(&animation, lv_anim_path_ease_out);
  lv_anim_set_exec_cb(&animation, [](void *object, int32_t x) {
    lv_obj_set_x(static_cast<lv_obj_t *>(object), x);
  });
  lv_anim_start(&animation);
  refresh_graph();
}
void App::refresh_graph() {
  if (!graph_canvas) return;
  auto layout = layout_topology(n);
  const bool first_layout = graph_cards.empty();
  if (first_layout || layout.positions != graph_layout.positions) {
    graph_cards.clear();
    lv_obj_clean(graph_canvas);
    graph_layout = std::move(layout);
    lv_obj_set_size(graph_canvas, graph_layout.width - 2, graph_layout.height);
    if (graph_layout.positions.empty()) {
      txt(graph_canvas, 16, 16, "Waiting for mesh nodes");
    }
    for (const auto &point : graph_layout.positions) {
      auto *card = button(graph_canvas, point.x, point.y, TopologyLayout::card_width, "",
                          &glass, [this, id = point.id] { inspect_node(id); });
      lv_obj_set_height(card, TopologyLayout::card_height);
      auto *title = lv_obj_get_child(card, 0);
      lv_obj_set_width(title, TopologyLayout::card_width - 12);
      lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
      lv_obj_set_style_text_line_space(title, 3, 0);
      graph_cards.push_back(card);
    }
    if (first_layout && graph_layout.width > 768) {
      lv_obj_update_layout(graph);
      lv_obj_scroll_to_x(graph, (graph_layout.width - 768) / 2, LV_ANIM_OFF);
    }
  }
  for (size_t i = 0; i < graph_cards.size(); ++i) {
    const auto *node = find_node(n, graph_layout.positions[i].id);
    if (!node) continue;
    const auto status = node_data_status(*node, find_station(t, node->node_id), t.now);
    const auto color = lv_color_hex(settings.colors[node_status_color(*node, status.freshness)]);
    auto *card = graph_cards[i];
    auto *title = lv_obj_get_child(card, 0);
    lv_obj_set_style_border_color(card, color, 0);
    lv_obj_set_style_text_color(title, color, 0);
    const char *tag = status.freshness == DataFreshness::Lost ? "LOST" :
                      status.freshness == DataFreshness::Stale ? "STALE" : nullptr;
    const std::string line3 = node->has_gps_fix
        ? time_tag(node->time_source) + (tag ? std::string("  ") + tag : "")
        : (tag ? std::string(tag) + "  NO GPS" : time_tag(node->time_source) + std::string("   NO GPS"));
    const std::string text = node->name + " #" + std::to_string(node->node_id) +
        "\n" + (node->role_mode == NodeRoleMode::GATEWAY ? "GW " :
                  node->role_mode == NodeRoleMode::RELAY_CFP ? "TDMA " : "") +
        (node->assigned_slot < 8 ? "S" + std::to_string(node->assigned_slot) : node_slot(*node)) + "\n" +
        line3;
    lv_label_set_text(title, text.c_str());
  }
  lv_obj_invalidate(graph_canvas);
  if (!inspector_text || inspected < 0) return;
  const auto *node = find_node(n, inspected);
  if (!node) {
    lv_label_set_text(inspector_text, "Node unavailable");
    return;
  }
  const auto status = node_data_status(*node, find_station(t, node->node_id), t.now);
  const Time seen_s = t.now >= node->last_seen_ms ? (t.now - node->last_seen_ms) / 1000 : 0;
  const auto count = [&](unsigned value) { return node->counters_available ? std::to_string(value) : "--"; };
  const auto timing = [&](auto value) { return node->timing_metrics_available ? std::to_string(value) : "--"; };
  std::ostringstream text;
  text << node->name << "   #" << node->node_id << "   " << node_mode_name(*node)
       << "\nClock " << clock_source_name(node->clock_source)
       << "\nSync " << sync_state_name(node->sync_state) << "   /  " << node_slot(*node)
       << "\nSource " << time_source_name(*node)
       << "\nDrift " << drift(*node)
       << "\nSync phase " << (node->phase_metrics_available ? std::to_string(node->last_phase_error_us) : "--") << " us"
       << "   Age " << (node->remote_timing_reported ? "--" : timing(node->last_sync_age_ms)) << " ms"
       << "\nTX phase error " << (node->tx_phase_available ? std::to_string(node->tx_phase_error_us) + " us" : "--")
       << "\nTX queue " << queue(*node) << "    STATUS_BUSY " << count(node->status_busy_count)
       << "\nLeaf downlinks " << count(node->pending_leaf_downlinks) << "    Reroutes " << count(node->reroute_count);
  if (node->node_id != 0)
    text << "\n" << sensor_signal(*node);
  text << "\nTX " << num(node->tx_power_dbm) << " dBm    Battery " << battery(*node)
       << "\nGPS " << (node->has_gps_fix ? "Fixed" : "NO GPS")
       << "\nCAP listen / parent CAD " << count(node->cap_listen_modulo) << " / " << count(node->parent_cad_modulo)
       << "\nSeen " << num(seen_s) << " s ago"
       << (status.freshness == DataFreshness::Lost ? "    Data lost" :
           status.freshness == DataFreshness::Stale ? "    Data stale" : "");
  const auto &ack = node->last_hop_ack;
  if (node->role_mode != NodeRoleMode::GATEWAY) {
    text << "\nLast uplink HBH ACK ";
    switch (ack.status) {
    case HopAckStatus::Unreported: text << "Awaiting sensor report"; break;
    case HopAckStatus::Ok: text << "OK"; break;
    case HopAckStatus::Dropped: text << "DROPPED"; break;
    case HopAckStatus::Busy: text << "BUSY"; break;
    case HopAckStatus::Timeout: text << "TIMEOUT"; break;
    }
    if (ack.status != HopAckStatus::Unreported)
      text << "   Msg " << int(ack.message_id) << "   Peer #" << ack.peer_id;
    if (ack.status != HopAckStatus::Unreported && ack.status != HopAckStatus::Timeout)
      text << "\nUplink at peer " << ack.uplink_rssi << " dBm"
           << "\nACK at sensor    " << signal_text(ack.ack_rssi, ack.ack_snr);
  }
  lv_label_set_text(inspector_text, text.str().c_str());
}

namespace {
constexpr const char *ControlNames[] = {
    "HBH_ACK", "LINK_PROBE", "JOIN_REQ", "ROUTE_ERROR", "DIO", "DAO", "DIS", "JOIN_ACK"};
constexpr DebugPacketType ControlDisplayOrder[] = {
    DebugPacketType::JoinAck, DebugPacketType::Dio, DebugPacketType::Dis, DebugPacketType::Join,
    DebugPacketType::Dao, DebugPacketType::Probe, DebugPacketType::RouteError, DebugPacketType::Ack};

std::string debug_node(uint16_t id) {
  return id == DebugSlot::Free ? "all" : "#" + std::to_string(id);
}
} // namespace

void App::net_debug_page(lv_obj_t *scroll) {
  lv_obj_set_scroll_dir(scroll, LV_DIR_VER);
  net_summary = txt(scroll, 16, 12, "");
  txt(scroll, 16, 90, "TDMA Schedule Slots");
  net_slots = txt(scroll, 16, 122, "");
  auto *types = txt(scroll, 330, 90, "Packet type");
  std::string names = "Packet type";
  for (auto type : ControlDisplayOrder) {
    names += '\n';
    names += ControlNames[static_cast<unsigned>(type) - 1];
  }
  names += "\nAPP DATA";
  lv_label_set_text(types, names.c_str());
  net_rx = txt(scroll, 540, 90, "");
  net_tx = txt(scroll, 640, 90, "");
  txt(scroll, 16, 349, "Recent Packets");
  net_log = txt(scroll, 16, 381, "");
  lv_obj_set_width(net_log, 728);
  for (auto *label : {net_summary, net_slots, types, net_rx, net_tx, net_log})
    lv_obj_set_style_text_line_space(label, 6, 0);
}

void App::update_net_debug() {
  const auto &d = n.debug;
  const auto pps_ms = d.last_pps_us / 1000;
  const auto age = !d.pps_count ? std::string("--") : std::to_string(t.now >= pps_ms ? t.now - pps_ms : 0) + " ms";
  lv_label_set_text_fmt(kpi, "Network Debug     %s     Frame #%lu", d.synced ? "SYNCED" : "WAITING 1PPS",
                        static_cast<unsigned long>(d.frame));
  std::ostringstream summary;
  summary << "1PPS  " << d.pps_count << "  |  Age  " << age << "  |  TX power  " << int(d.tx_power_dbm)
          << " dBm  |  Guard  " << d.guard_us << " us"
          << "\nLate windows  " << d.late_tx_drops << "  |  Queue drops  " << d.queue_drops
          << "  |  CRC/Hdr & radio errors  " << d.radio_errors << "  |  Timeouts  " << d.radio_timeouts
          << "\nTX failures  " << d.tx_failures << "  |  Dedup  " << d.dedup_drops
          << "  |  Malformed  " << d.malformed_rx;
  lv_label_set_text(net_summary, summary.str().c_str());

  std::ostringstream slots;
  for (size_t i = 0; i < d.slot_count; ++i) {
    const auto &slot = d.slots[i];
    if (i)
      slots << '\n';
    slots << 'S' << i << "    ";
    if (slot.owner == DebugSlot::Free)
      slots << "free";
    else
      slots << debug_node(slot.owner) << " -> " << debug_node(slot.parent);
  }
  lv_label_set_text(net_slots, d.slot_count ? slots.str().c_str() : "Waiting for radio");

  std::ostringstream rx, tx;
  rx << "RX";
  tx << "TX";
  for (auto type : ControlDisplayOrder) {
    const auto i = static_cast<unsigned>(type) - 1;
    rx << '\n' << d.rx_control[i];
    tx << '\n' << d.tx_control[i];
  }
  rx << '\n' << d.rx_app;
  tx << '\n' << d.tx_app;
  lv_label_set_text(net_rx, rx.str().c_str());
  lv_label_set_text(net_tx, tx.str().c_str());

  std::ostringstream log;
  for (size_t i = 0; i < d.packet_count; ++i) {
    const auto &p = d.recent(i);
    const auto type = static_cast<unsigned>(p.type);
    log << '+' << num(p.timestamp_us / 1000000., 2) << "s  " << (p.is_tx ? "TX" : "RX") << "  "
        << (type >= 1 && type <= std::size(ControlNames) ? ControlNames[type - 1] : "APP DATA") << "  "
        << debug_node(p.source) << "->" << debug_node(p.destination) << " (via " << debug_node(p.previous_hop)
        << ")  seq=" << unsigned(p.msg_id) << "  " << unsigned(p.length) << "B  ";
    if (p.is_tx)
      log << int(p.tx_power_dbm) << " dBm";
    else
      log << p.rssi << " dBm  " << int(p.snr) << " dB";
    if (p.duplicate)
      log << "  DUP";
    log << '\n';
  }
  const auto text = log.str();
  lv_label_set_text(net_log, text.empty() ? "No matching packets" : text.c_str());
}

void App::toggle_setting(lv_obj_t *parent, int x, int y, int w,
                         const char *title, int &field) {
  auto *check = lv_checkbox_create(parent);
  place(check, x, y, w, 42);
  lv_checkbox_set_text(check, title);
  lv_obj_set_style_text_color(check, lv_color_hex(0xdddddd), 0);
  if (field)
    lv_obj_add_state(check, LV_STATE_CHECKED);
  bind(check, LV_EVENT_VALUE_CHANGED, [this, check, &field](auto *) {
    field = lv_obj_has_state(check, LV_STATE_CHECKED);
    changed();
    if (map_obj)
      lv_obj_invalidate(map_obj);
  });
}
void App::settings_page() {
  auto select = [&](lv_obj_t *parent, int x, int y, int w, const char *options,
                    int current, auto fn) {
    auto *d = lv_dropdown_create(parent);
    place(d, x, y, w, 42);
    lv_dropdown_set_options(d, options);
    lv_dropdown_set_selected(d, current);
    lv_obj_add_style(d, &glass, 0);
    lv_obj_set_style_text_color(d, lv_color_hex(0xeeeeee), 0);
    bind(d, LV_EVENT_VALUE_CHANGED,
         [d, fn](auto *) { fn(lv_dropdown_get_selected(d)); });
    return d;
  };
  const char *tabs[] = {"General", "Theme", "Simulation", "Debug", "GPS Debug", "Mesh"};
  for (size_t i = 0; i < std::size(tabs); ++i)
    button(root, i == 5 ? 550 : 16 + int(i) * 106, 12, i == 5 ? 112 : 100, tabs[i],
           tab == int(i) ? &accent : &glass, [this, i] {
             tab = int(i);
             rebuild = true;
           });
  auto *p = box(root, 16, 70, 768, 394, &glass);
  if (tab == 0) {
    auto setting = [&](int y, const char *title, int &field, int lo, int hi,
                       const char *suffix) {
      auto *name = txt(p, 18, y, title);
      (void)name;
      auto *v = txt(p, 660, y, (num(field) + suffix).c_str());
      auto *ptr = &field;
      slider(p, 255, y + 3, 365, lo, hi, field, [this, ptr, v, suffix](int n) {
        *ptr = n;
        lv_label_set_text(v, (num(n) + suffix).c_str());
        changed();
      });
    };
    setting(18, "Display brightness", settings.brightness, 0, 100, "%");
    setting(66, "Lightning alert distance (km)", settings.alert_km, 1, 63,
            " km");
    setting(114, "Strike retention", settings.retention_min, 5, 120, " min");
    setting(162, "Contour smoothing", settings.contour_smooth, 0, 10, "");
    select(p, 18, 204, 220, "Metric\nImperial", settings.imperial,
           [this](int i) {
             settings.imperial = i;
             changed();
           });
    toggle_setting(p, 260, 204, 174, "Major roads", settings.roads);
    toggle_setting(p, 452, 204, 265, "Cities and landmarks", settings.places);
    toggle_setting(p, 18, 250, 187, "Station labels", settings.labels);
    toggle_setting(p, 219, 250, 212, "Uncertainty boundaries", settings.uncertainty);
    toggle_setting(p, 452, 250, 210, "Lat/Long gridlines", settings.grid);
    toggle_setting(p, 18, 296, 205, "Show contours", settings.contours);
    toggle_setting(p, 260, 296, 230, "OpenStreetMap roads", settings.osm_roads);
    toggle_setting(p, 510, 296, 220, "Intermediate contours", settings.minor_contours);
    toggle_setting(p, 18, 342, 174, "State lines", settings.state_lines);
    toggle_setting(p, 260, 342, 180, "County lines", settings.county_lines);
  } else if (tab == 1) {
    auto *dropdown = lv_dropdown_create(p);
    place(dropdown, 18, 20, 238, 44);
    std::string options;
    for (auto name : slot_names) {
      if (!options.empty())
        options += '\n';
      options += name;
    }
    lv_dropdown_set_options(dropdown, options.c_str());
    lv_dropdown_set_selected(dropdown, slot);
    bind(dropdown, LV_EVENT_VALUE_CHANGED, [this, dropdown](auto *) {
      slot = lv_dropdown_get_selected(dropdown);
      rebuild = true;
    });
    swatch = box(p, 288, 20, 448, 44, &glass);
    lv_obj_set_style_bg_opa(swatch, 255, 0);
    lv_obj_set_style_bg_color(swatch, lv_color_hex(settings.colors[slot]), 0);
    const char *names[] = {"Red", "Green", "Blue"};
    for (int i = 0; i < 3; ++i) {
      int shift = 16 - 8 * i;
      int value = (settings.colors[slot] >> shift) & 255;
      txt(p, 20, 95 + 55 * i, names[i]);
      auto *val = txt(p, 667, 95 + 55 * i, num(value).c_str());
      rgb[i] = slider(p, 135, 98 + 55 * i, 485, 0, 255, value,
                      [this, shift, val](int n) {
                        auto &c = settings.colors[slot];
                        c = (c & ~(255u << shift)) | (unsigned(n) << shift);
                        changed();
                        lv_obj_set_style_bg_color(swatch, lv_color_hex(c), 0);
                        lv_label_set_text(val, num(n).c_str());
                      });
    }
    select(p, 18, 274, 248, "Palette actions\nReset defaults", 0,
           [this](int i) {
             if (i) {
               settings.colors = AppSettings{}.colors;
               changed();
               rebuild = true;
             }
           });
  } else if (tab == 2) {
    simulation_page(p);
  } else if (tab == 3) {
    diag = txt(p, 18, 24, diagnostics().c_str());
    button(p, 18, 240, 224, "Run map benchmark", &glass,
           [this] { start_benchmark(); });
    button(p, 258, 240, 200, "Net Debug", &glass, [this] {
      net_debug = true;
      navigate(Page::Status);
    });
  } else if (tab == 4) {
    gps_debug_page(p);
  } else {
    mesh_settings_page(p);
  }
}

void App::gps_debug_page(lv_obj_t *p) {
  gps_summary = txt(p, 18, 22, "");
  gps_rf = txt(p, 18, 181, "");
  gps_history = txt(p, 420, 181, "");
  for (auto *label : {gps_summary, gps_rf, gps_history})
    lv_obj_set_style_text_line_space(label, 5, 0);
  gps_map_button = button(p, 18, 326, 215, "Show base station on map", &accent,
                          [this] {
                            if (!t.base.has_position)
                              return;
                            map.camera.center(t.base.pos, true);
                            rf = false;
                            navigate(Page::Weather);
                          });
  update_gps_debug();
}

void App::update_gps_debug() {
  const auto &d = t.gps;
  if (t.base.has_position)
    lv_obj_remove_state(gps_map_button, LV_STATE_DISABLED);
  else
    lv_obj_add_state(gps_map_button, LV_STATE_DISABLED);
  if (!d.available) {
    lv_label_set_text(gps_summary, "Live GPS diagnostics unavailable");
    lv_label_set_text(gps_rf, "");
    lv_label_set_text(gps_history, "");
    return;
  }
  const auto age = [&](Time at) { return t.now >= at ? t.now - at : 0; };
  std::ostringstream status;
  status << "MAX-M10N   " << gps_state_name(d.events[0].state)
         << "\nUART 115200   |   NAV-PVT frames  " << d.nav_frames;
  if (d.nav_frames)
    status << "   |   Last frame  " << age(d.nav_at) << " ms ago";
  const char *fix_types[] = {"No fix", "Dead reckoning", "2D", "3D", "GNSS + DR", "Time only"};
  if (d.nav_frames && age(d.nav_at) <= 3000)
    status << "\nSolution  " << fix_types[std::min(d.fix_type, 5u)]
           << "   |   Satellites used  " << t.base.sats;
  else
    status << "\nSolution unavailable";
  status << "   |   1 PPS  ";
  if (!d.pps_input)
    status << "unavailable";
  else if (!d.pulses)
    status << "waiting";
  else
    status << (age(d.pulse_at) <= 2000 ? "active" : "stale") << " (" << d.pulses << ")";
  if (t.base.has_position) {
    status << "\n" << (t.base.fix_valid ? "Position  " : "Last position  ")
           << num(t.base.pos.lat, 6) << ", " << num(t.base.pos.lon, 6);
    if (t.base.fix_valid)
      status << "   |   Horizontal accuracy  " << num(d.horizontal_accuracy_mm / 1000., 1) << " m";
  } else {
    status << "\nWaiting for a valid position";
  }
  lv_label_set_text(gps_summary, status.str().c_str());

  std::ostringstream rf_data;
  rf_data << "SATELLITE AND RF SIGNAL";
  if (d.sat_frames && age(d.sat_at) <= 3000) {
    rf_data << "\nSatellites  " << d.tracked << " tracked / " << d.reported << " reported"
            << "\nStrongest C/N0  ";
    if (d.strongest_cno)
      rf_data << d.strongest_cno << " dB-Hz";
    else
      rf_data << "--";
  } else {
    rf_data << "\nWaiting for satellite data";
  }
  if (d.rf_frames && age(d.rf_at) <= 3000) {
    const char *antenna[] = {"Starting", "Unknown", "OK", "Short", "Open"};
    const char *power[] = {"Off", "On", "Unknown"};
    rf_data << "\nRF noise  " << d.noise << " (raw)   |   AGC  " << num(d.agc * 100. / 8191.) << "%"
            << "\nCW suppression  " << d.interference << " / 255"
            << "\nAntenna  " << (d.antenna < std::size(antenna) ? antenna[d.antenna] : "Unknown")
            << "   |   Bias power  " << power[std::min(d.antenna_power, 2u)];
  } else {
    rf_data << "\nWaiting for RF data";
  }
  lv_label_set_text(gps_rf, rf_data.str().c_str());
  std::ostringstream history;
  history << "CONNECTION HISTORY (SINCE BOOT)";
  for (size_t i = 0; i < d.event_count; ++i)
    history << "\n+" << num(d.events[i].at_ms / 1000., 1) << " s   "
            << gps_state_name(d.events[i].state);
  lv_label_set_text(gps_history, history.str().c_str());
}

std::string App::diagnostics() const {
  const auto &timing = map.timing;
  const auto ms = [](int64_t us) { return num(us / 1000., 2) + " ms"; };
  std::string value = "Last map refresh  " + ms(map_frame_us) +
                      "    Map FPS  " + num(fps, 1) +
                      "    Vector rebuild  " + ms(timing.vectors_us) +
                      "\nViewport crop or scale  " + ms(timing.viewport_us) +
                      "    Overlay submission  " + ms(timing.overlay_us) +
                      "\nFlush callback  " + ms(map_flush_us) +
                      "    Flush wait  " + ms(map_wait_us) +
                      "\nCache rebuilds  " + num(timing.rebuilds) +
                      "    PPA viewport transforms  " + num(timing.ppa_frames) +
                      "    Software fallbacks  " + num(timing.ppa_fallbacks);
  if (platform.memory)
    value += "\n" + platform.memory();
  return value;
}

void App::start_benchmark() {
  if (benchmark || !map.use_reference_renderer(true))
    return;
  benchmark = std::make_unique<MapBenchmark>();
  benchmark->saved_camera = map.camera;
  benchmark->saved_rf = rf;
  benchmark->saved_simulation = simulation_active;
  simulation_active = sim != nullptr;
  rf = false;
  navigate(Page::Weather);
  benchmark->begin(lv_tick_get(), map.timing);
  std::printf("WK_MAP_BENCH start\n");
}

void App::stop_benchmark() {
  map.use_reference_renderer(false);
  map.camera = benchmark->saved_camera;
  rf = benchmark->saved_rf;
  simulation_active = benchmark->saved_simulation;
  map_preview = false;
  benchmark.reset();
  refresh_data();
}

void App::tick_benchmark() {
  auto &run = *benchmark;
  const auto elapsed = lv_tick_elaps(run.started);
  const uint32_t duration = run.phase ? 2400 : 1100;
  if (elapsed >= duration) {
    run.report(map.timing);
    if (++run.phase == std::size(MapBenchmark::phases)) {
      if (!run.reference) {
        std::printf("WK_MAP_BENCH done\n");
        stop_benchmark();
        lv_obj_invalidate(map_obj);
        return;
      }
      run.reference = false;
      map.use_reference_renderer(false);
      run.phase = 0;
    }
    run.begin(lv_tick_get(), map.timing);
  }
  const double fraction = std::clamp(lv_tick_elaps(run.started) / double(duration), 0., 1.);
  auto &camera = map.camera;
  camera.zoom = 4.5;
  camera.cx = camera.cy = .5;
  rf = run.phase == 5;
  if (run.phase == 1 || run.phase == 2) {
    const double travel = run.phase == 1 ? 100. : 430.;
    camera.pan(-travel * std::sin(fraction * 6.28318530718), 0.);
  } else if (run.phase == 3 || run.phase == 4) {
    const double scale = std::exp(std::log(2.) * (run.phase == 3 ? fraction : 1. - fraction));
    camera.zoom_at(scale, 380, 250);
  }
  if (lv_tick_elaps(refresh) >= 200) {
    refresh_data();
    refresh = lv_tick_get();
  }
  map_preview = run.phase >= 1 && run.phase <= 4;
  position_card();
  lv_obj_invalidate(map_obj);
}

void App::simulation_page(lv_obj_t *p) {
  if (!sim) {
    txt(p, 18, 24, "Simulation unavailable");
    return;
  }
  if (sim != &provider) {
    button(p, 18, 16, 180, simulation_active ? "Return to live data" : "Start simulation",
           &accent, [this] {
             simulation_active = !simulation_active;
             expanded_node_auto = true;
             expanded_node_id = -1;
             rf = false;
             refresh_data();
             if (t.base.fix_valid || t.base.has_position)
               map.camera.center(t.base.pos, t.base.has_position);
             rebuild = true;
           });
    if (!simulation_active)
      return;
  }
  button(p, 214, 16, 162, "Place stations", &glass, [this] {
    rf = false;
    navigate(Page::Weather);
    placement = Placement::Station;
  });
  button(p, 389, 16, 156, "Place strike", &glass, [this] {
    rf = false;
    navigate(Page::Weather);
    placement = Placement::Strike;
  });
  button(p, 558, 16, 180, "Trigger demo strike", &glass, [this] {
    sim->trigger_strike();
    rf = false;
    navigate(Page::Weather);
  });

  const int count = sim->lightning_sensor_count();
  txt(p, 18, 90, "Lightning sensors");
  for (int i : {2, 3})
    button(p, 173 + (i - 2) * 132, 76, 122,
           i == 2 ? "2 sensors" : "3 sensors",
           count == i ? &accent : &glass, [this, i] {
             sim->set_lightning_sensor_count(i);
             rebuild = true;
           });

  refresh_data();
  const auto ids = sim->lightning_stations();
  std::string stations;
  for (const auto &station : t.stations) {
    if (!stations.empty())
      stations += '\n';
    stations += station.name;
  }
  for (int i = 0; i < count; ++i) {
    const int x = 18 + i * 243;
    txt(p, x, 136, ("Sensor " + std::to_string(i + 1)).c_str());
    auto *d = lv_dropdown_create(p);
    place(d, x, 160, 220, 42);
    lv_dropdown_set_options(d, stations.c_str());
    auto selected = std::find_if(t.stations.begin(), t.stations.end(),
                                 [&](const Station &s) { return s.station_id == ids[i]; });
    if (selected != t.stations.end())
      lv_dropdown_set_selected(d, selected - t.stations.begin());
    bind(d, LV_EVENT_VALUE_CHANGED, [this, d, i](auto *) {
      size_t index = lv_dropdown_get_selected(d);
      if (index < t.stations.size())
        sim->set_lightning_station(i, t.stations[index].station_id);
      rebuild = true;
    });
  }
  auto *actions = lv_dropdown_create(p);
  place(actions, 18, 231, 340, 42);
  lv_dropdown_set_options(actions,
      "Simulation actions\nPause / resume\n1x speed\n2x speed\n5x speed\n"
      "Trigger 1-sensor strike\nClear strikes\nLink dropout / reroute\n"
      "Burst RF traffic\nStorm front / pressure drop");
  bind(actions, LV_EVENT_VALUE_CHANGED, [this, actions](auto *) {
    constexpr Command commands[] = {Command::Pause, Command::Speed1,
        Command::Speed2, Command::Speed5, Command::Strike1, Command::Clear,
        Command::Dropout, Command::Burst, Command::Front};
    int i = lv_dropdown_get_selected(actions);
    if (i > 0 && i <= int(std::size(commands)))
      sim->command(commands[i - 1]);
    lv_dropdown_set_selected(actions, 0);
    refresh_data();
  });
  diag = txt(p, 18, 302, "");
  refresh_data();
}
void App::refresh_data() {
  t = simulation_active ? sim->telemetry() : provider.telemetry();
  n = simulation_active ? sim->network() : mesh.network();
  if (t.base.has_position && !centered_on_gps) {
    centered_on_gps = true;
    map.camera.center(t.base.pos, true);
    vx = vy = 0;
  }
  if (gps_summary)
    update_gps_debug();
  if (net_summary)
    update_net_debug();
  strikes = LightningSolver::solve(t, Time(settings.retention_min) * 60000);
  if (nodes) {
    int count = 0;
    double ack = 0;
    if (expanded_node_auto) {
      for (const auto &node : n.nodes) {
        if (node.node_id > 0 && node.gps.available) {
          expanded_node_id = node.node_id;
          expanded_node_auto = false;
          break;
        }
      }
    }
    if (rows.size() != n.nodes.size()) {
      rows.clear();
      lv_obj_clean(nodes);
      for (size_t i = 0; i < n.nodes.size(); ++i) {
        auto *row = box(nodes, 8, 8, 744, 102, &glass);
        lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);
        auto *name = txt(row, 12, 8, "");
        auto *state = txt(row, 0, 8, "");
        lv_obj_align(state, LV_ALIGN_TOP_RIGHT, -12, 8);
        auto *data_badge = txt(row, 0, 33, "");
        lv_obj_align(data_badge, LV_ALIGN_TOP_RIGHT, -12, 33);
        lv_obj_add_flag(data_badge, LV_OBJ_FLAG_HIDDEN);
        auto *metrics = txt(row, 12, 57, "");
        auto *downlink = txt(row, 12, 79, "");
        auto *traffic = txt(row, 12, 101, "");
        auto *gps_panel = box(row, 10, 100, 724, 174, &glass);
        lv_obj_add_flag(gps_panel, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(gps_panel, LV_OBJ_FLAG_HIDDEN);
        auto *gps_text = txt(gps_panel, 10, 6, "");
        lv_obj_set_style_text_line_space(gps_text, 4, 0);
        auto *map_btn = button(gps_panel, 576, 128, 138, "Show on map", &accent,
                               [this, i] {
                                 if (i < n.nodes.size() && n.nodes[i].gps.has_position) {
                                   map.camera.center(n.nodes[i].gps.last_pos, true);
                                   rf = false;
                                   navigate(Page::Weather);
                                 }
                               });
        bind(row, LV_EVENT_CLICKED, [this, i](auto *) {
          if (i < n.nodes.size()) {
            const int nodeId = n.nodes[i].node_id;
            expanded_node_auto = false;
            expanded_node_id = (expanded_node_id == nodeId) ? -1 : nodeId;
            refresh_data();
          }
        });
        rows.push_back({row, name, state, data_badge, metrics, downlink, traffic,
                        gps_panel, gps_text, map_btn, txt(row, 12, 33, "")});
      }
    }
    int y = 8;
    for (size_t i = 0; i < n.nodes.size(); ++i) {
      auto &node = n.nodes[i];
      auto &row = rows[i];
      const Station *station = find_station(t, node.node_id);
      if (node.node_id && node.link_state != Link::Down) {
        ++count;
        ack += node.ack_rate_pct;
      }
      const auto status = node_data_status(node, station, t.now);
      const auto state_color = settings.colors[node_status_color(node, status.freshness)];
      const std::string state = std::string(node_mode_name(node)) +
          (node.link_state == Link::Down ? " / Down" : node.link_state == Link::Probing ? " / Probing" : "");
      lv_label_set_text(row.state, state.c_str());
      style_badge(row.state, state_color);

      const uint32_t border_color =
          (status.freshness == DataFreshness::Lost || node.link_state == Link::Down)
              ? settings.colors[Down]
              : (status.freshness == DataFreshness::Stale || node.link_state == Link::Probing)
                    ? settings.colors[Probing]
                    : settings.colors[Accent];
      lv_obj_set_style_border_color(row.box_obj, lv_color_hex(border_color), 0);
      lv_obj_set_style_border_color(row.gps_panel, lv_color_hex(border_color), 0);

      if (status.freshness == DataFreshness::Lost) {
        lv_label_set_text(row.data_badge, "DATA LOST");
        style_badge(row.data_badge, settings.colors[Down]);
        lv_obj_remove_flag(row.data_badge, LV_OBJ_FLAG_HIDDEN);
      } else if (status.freshness == DataFreshness::Stale) {
        lv_label_set_text(row.data_badge, "DATA STALE");
        style_badge(row.data_badge, settings.colors[Probing]);
        lv_obj_remove_flag(row.data_badge, LV_OBJ_FLAG_HIDDEN);
      } else {
        lv_obj_add_flag(row.data_badge, LV_OBJ_FLAG_HIDDEN);
      }

      const bool hasGpsDetails = node.gps.available;
      const bool expanded = hasGpsDetails && expanded_node_id == node.node_id;
      const bool sensor = node.node_id != 0;
      const int extra_row = sensor ? 22 : 0;
      const int height = (expanded ? 284 : 102) + extra_row;
      lv_obj_set_pos(row.box_obj, 8, y);
      lv_obj_set_height(row.box_obj, height);
      lv_obj_set_y(row.traffic, 79 + extra_row);
      lv_obj_set_y(row.gps_panel, 100 + extra_row);
      if (sensor) {
        lv_obj_remove_flag(row.downlink, LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text(row.downlink, base_signal(node).c_str());
      } else {
        lv_obj_add_flag(row.downlink, LV_OBJ_FLAG_HIDDEN);
      }

      const std::string title = node.name + "   #" + std::to_string(node.node_id) +
          "     Parent " + (node.preferred_parent_id < 0 ? "--" : "#" + std::to_string(node.preferred_parent_id)) +
          "     Rank " + (node.rank < 0 ? "--" : std::to_string(node.rank)) +
          "     " + node_slot(node) + (node.has_gps_fix ? "" : "     NO GPS");
      lv_label_set_text(row.name, title.c_str());
      const std::string hardware = node_timing(node) + (sensor ?
          (node.tx_phase_available ? "    TX phase " + std::to_string(node.tx_phase_error_us) + " us" :
           node.phase_metrics_available ? "    Sync phase " + std::to_string(node.last_phase_error_us) + " us" :
           "    TX phase --") : "");
      lv_label_set_text(row.hardware, hardware.c_str());
      const std::string metrics = (sensor ? sensor_signal(node) + "    " : "") +
          "TX " + num(node.tx_power_dbm) + " dBm    Drift " + drift(node);
      lv_label_set_text(row.metrics, metrics.c_str());
      const Time seen_s = t.now >= node.last_seen_ms ? (t.now - node.last_seen_ms) / 1000 : 0;
      const Time data_s = status.age_ms / 1000;
      std::string dataStatus;
      if (status.freshness == DataFreshness::Lost) {
        dataStatus = "    Data lost";
        if (station && data_s != seen_s)
          dataStatus += " (" + num(data_s) + " s)";
      } else if (status.freshness == DataFreshness::Stale) {
        dataStatus = "    Data stale";
        if (station && data_s != seen_s)
          dataStatus += " (" + num(data_s) + " s)";
      }
      const std::string traffic = "Queue " + queue(node) + "    BUSY " +
          (node.counters_available ? std::to_string(node.status_busy_count) : "--") +
          "    Battery " + battery(node) + "    Seen " + num(seen_s) + " s ago" + dataStatus;
      lv_label_set_text(row.traffic, traffic.c_str());
      lv_obj_set_style_text_color(
          row.traffic,
          lv_color_hex(status.freshness == DataFreshness::Lost ? settings.colors[Down] :
                       status.freshness == DataFreshness::Stale ? settings.colors[Probing] : 0xeaeaea),
          0);

      if (expanded) {
        lv_obj_remove_flag(row.gps_panel, LV_OBJ_FLAG_HIDDEN);
        const auto &g = node.gps;
        const auto accuracy = [&](uint32_t mm) {
          return (g.validity_diagnostics_available && mm == 6553500u ? ">= " : "") + num(mm / 1000., 1) + " m";
        };
        const char *fixes[] = {"No fix", "Dead reckoning", "2D", "3D", "GNSS + DR", "Time only"};
        std::ostringstream gs;
        gs << "GPS Receiver: " << (g.online ? "MAX-M10S Online" : "Offline / No UART")
           << "   |   Fix: " << fixes[std::min<unsigned>(g.fix_type, 5u)]
           << (g.fix_valid ? " (Valid)" : " (No position)")
           << "\nSatellites: Used " << unsigned(g.sats_used)
           << "   |   Tracked ";
        if (g.sat_valid)
          gs << unsigned(g.sats_tracked) << " / " << unsigned(g.sats_visible)
             << " visible   |   Best C/N0: " << unsigned(g.strongest_cno) << " dB-Hz";
        else
          gs << "-- (waiting for NAV-SAT)";
        if (g.has_position) {
          gs << "\n" << (g.fix_valid ? "Position: " : "Last position: ")
             << num(g.last_pos.lat, 6) << ", " << num(g.last_pos.lon, 6)
             << "   |   Alt: " << num(g.altitude_m, 1) << " m"
             << "   |   HAcc: " << accuracy(g.horizontal_accuracy_mm);
        } else {
          gs << "\nPosition: Waiting for GPS fix   |   HAcc: "
             << (g.nav_fresh ? accuracy(g.horizontal_accuracy_mm) : "--");
        }
        if (g.validity_diagnostics_available && g.nav_fresh) {
          gs << "\nPDOP: " << num(g.position_dop_centi / 100., 2)
             << "   |   VAcc: " << accuracy(g.vertical_accuracy_mm)
             << "\nGNSS fix OK: " << (g.gnss_fix_ok ? "Yes" : "No")
             << "   |   Invalid LLH: " << (g.invalid_llh ? "Yes" : "No");
        } else {
          gs << "\nPDOP / VAcc: --\nGNSS validity flags: unavailable";
        }
        gs << "\nNAV-PVT frames: " << unsigned(g.nav_frames)
           << "   |   1PPS: " << (g.pps_active ? "active" : "waiting")
           << " (" << unsigned(g.pps_count) << ")";
        if (g.online && !g.nav_fresh)
          gs << "   |   NAV stale";
        gs << "\nSHT4x: ";
        if (station && station->has_temp)
          gs << num(settings.imperial ? station->temp_c * 1.8 + 32 : station->temp_c, 2)
             << (settings.imperial ? " °F" : " °C");
        else
          gs << "--";
        gs << " / ";
        if (station && station->has_humidity)
          gs << num(station->humidity_pct, 2) << "% RH";
        else
          gs << "--";
        if (station && station->has_pressure)
          gs << "   |   "
             << num(settings.imperial ? station->pressure_hpa * .02953 : station->pressure_hpa, 2)
             << (settings.imperial ? " inHg" : " hPa");
        if (status.freshness == DataFreshness::Lost)
          gs << "   (Data lost, " << num(data_s) << " s)";
        else if (status.freshness == DataFreshness::Stale)
          gs << "   (Data stale, " << num(data_s) << " s)";
        lv_label_set_text(row.gps_text, gs.str().c_str());
        if (g.has_position)
          lv_obj_remove_state(row.map_btn, LV_STATE_DISABLED);
        else
          lv_obj_add_state(row.map_btn, LV_STATE_DISABLED);
      } else {
        lv_obj_add_flag(row.gps_panel, LV_OBJ_FLAG_HIDDEN);
      }
      y += height + 8;
    }
    lv_label_set_text(kpi, ("Active nodes  " + num(count) + "      Delivery  " +
                            (count ? num(ack / count, 1) + "%" : std::string("--")) +
                            "      Uptime  " + num(n.uptime / 1000) + " s")
                               .c_str());
  }
  if (diag && tab == 3) {
    lv_label_set_text(diag, diagnostics().c_str());
  } else if (diag && sim) {
    const int rate = sim->playback_rate();
    const std::string playback = rate ? "Running at " + num(rate) + "x" : "Paused";
    lv_label_set_text(diag, playback.c_str());
  }
  refresh_mesh_controls();
  refresh_graph();
  update_card();
}
void App::tick() {
  if (rebuild)
    layout();
  if (pending_save && lv_tick_elaps(save_at) > 350) {
    pending_save = !store.save(settings);
    save_at = lv_tick_get();
  }
#ifdef WK_MAP_BENCHMARK_ON_BOOT
  static bool benchmark_pending = true;
  if (benchmark_pending && map_obj && last_frame_at) {
    start_benchmark();
    benchmark_pending = !benchmark;
  }
#endif
  const auto animation_elapsed = std::min<uint32_t>(lv_tick_elaps(animation_at), 80);
  animation_at = lv_tick_get();
  if (benchmark && map_obj) {
    tick_benchmark();
    return;
  }
  bool redraw = map_obj && map.cache_updated();
  if (map_obj && !dragging && (std::abs(vx) + std::abs(vy) > .5)) {
    const double decay = std::pow(.8, animation_elapsed / 40.);
    const double distance = (1 - decay) / .2;
    map.camera.pan(vx * distance, vy * distance);
    vx *= decay;
    vy *= decay;
    map_moved();
  }
  if (map_obj && map_preview && !dragging && lv_tick_elaps(map_motion_at) >= 150) {
    map_preview = false;
    redraw = true;
  }
  if (lv_tick_elaps(refresh) >= 200) {
    refresh_data();
    refresh = lv_tick_get();
    redraw = true;
  } else if ((map_obj && (rf || !strikes.empty())) || graph_canvas) {
    t.now = simulation_active ? sim->telemetry().now : provider.telemetry().now;
    redraw = true;
  }
  position_card();
  if (map_obj && redraw)
    lv_obj_invalidate(map_obj);
  if (graph_canvas && !n.packets.empty()) lv_obj_invalidate(graph_canvas);
}
} // namespace wk
