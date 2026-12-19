#pragma once
#include "map.hpp"
namespace wk {
struct PlatformUi {
  std::function<void(int)> brightness;
  std::function<std::string()> memory;
  void (*map_draw_timing)(bool starting) = nullptr;
  bool (*touch_pair)(lv_point_t &first, lv_point_t &second) = nullptr;
  MapPlatform map_hooks{};
};
class App {
  ITelemetryProvider &provider;
  INetworkStatusProvider &mesh;
  ISimulation *sim;
  INetworkControlProvider *live_control;
  bool simulation_active;
  ISettingsStore &store;
  PlatformUi platform;
  AppSettings settings;
  Telemetry t;
  Network n;
  std::vector<Strike> strikes;
  enum class Page { Weather, Status, Settings, Graph };
  Page page = Page::Weather, graph_back = Page::Status;
  lv_obj_t *graph = nullptr, *graph_canvas = nullptr, *inspector = nullptr,
           *inspector_text = nullptr, *no_gps = nullptr, *mesh_feedback = nullptr,
           *gateway_info = nullptr;
  bool graph_labels = false, graph_legend = false, geo_legend = false;
  bool pulse_requested = false;
  uint32_t pulse_requested_at = 0;
  int inspected = -1;
  TopologyLayout graph_layout;
  std::vector<lv_obj_t *> graph_cards;
  std::string mesh_message;
  lv_style_t glass{}, accent{};
  lv_obj_t *root = nullptr, *map_obj = nullptr, *card = nullptr,
           *details = nullptr, *kpi = nullptr, *nodes = nullptr,
           *diag = nullptr, *swatch = nullptr, *layer_menu = nullptr,
           *station_btn = nullptr, *station_menu = nullptr,
           *station_list = nullptr;
  struct StationListRow {
    lv_obj_t *row, *name, *status, *readings;
  };
  std::vector<StationListRow> station_rows;
  lv_obj_t *rgb[3]{};
  lv_obj_t *gps_summary = nullptr, *gps_rf = nullptr, *gps_history = nullptr,
           *gps_map_button = nullptr;
  lv_obj_t *net_summary = nullptr, *net_slots = nullptr, *net_rx = nullptr,
           *net_tx = nullptr, *net_log = nullptr;
  bool net_debug = false;
  bool centered_on_gps = false;
  lv_timer_t *timer = nullptr;
  struct NodeRow {
    lv_obj_t *box_obj, *name, *state, *data_badge, *metrics, *downlink, *traffic;
    lv_obj_t *gps_panel, *gps_text, *map_btn, *hardware;
  };
  std::vector<NodeRow> rows;
  int expanded_node_id = -1;
  bool expanded_node_auto = true;
  bool rf = false, rebuild = true, dragged = false, dragging = false,
       pending_save = false, map_preview = false;
  int tab = 0, slot = 0, selected = -1;
  enum class Placement { None, Station, Strike };
  Placement placement = Placement::None;
  double vx = 0, vy = 0;
  double pinch_distance = 0;
  lv_point_t pinch_center{};
  lv_point_t down{}, last{};
  uint32_t refresh = 0, save_at = 0, animation_at = 0;
  uint32_t map_motion_at = 0;
  int64_t frame_start = 0, flush_start = 0, flush_wait_start = 0;
  int64_t frame_flush = 0, frame_wait = 0, last_frame_at = 0;
  int64_t map_frame_us = 0, map_flush_us = 0, map_wait_us = 0;
  double fps = 0;
  bool map_painted = false;
  struct MapBenchmark;
  std::unique_ptr<MapBenchmark> benchmark;
  static void rendered(lv_event_t *);
  void layout();
  void map_page();
  void status_page();
  void graph_page();
  void mesh_settings_page(lv_obj_t *);
  void refresh_graph();
  void inspect_node(int);
  void open_graph(Page);
  void open_geo();
  void send_discovery();
  INetworkControlProvider *network_control() const;
  void apply_sim_settings();
  void discovery_selector(lv_obj_t *, int x, int y);
  lv_obj_t *mesh_selector(lv_obj_t *, int x, int y, int width, const char *options,
                          int current, std::function<bool(unsigned)>);
  void show_legend(int x, int y);
  void refresh_mesh_controls();
  void refresh_station_menu();
  bool station_has_gps(const Station &) const;
  void net_debug_page(lv_obj_t *);
  void update_net_debug();
  void settings_page();
  void gps_debug_page(lv_obj_t *);
  void update_gps_debug();
  void simulation_page(lv_obj_t *);
  std::string diagnostics() const;
  void start_benchmark();
  void stop_benchmark();
  void tick_benchmark();
  void toggle_setting(lv_obj_t *, int x, int y, int w, const char *, int &);
  void refresh_data();
  void show_card(int);
  void update_card();
  void position_card();
  void apply();
  void changed();
  void tick();
  void pointer(lv_event_code_t);
  void map_moved();
  void navigate(Page);

public:
  Map map;
  App(ITelemetryProvider &, INetworkStatusProvider &, ISimulation *,
      ISettingsStore &, PlatformUi, IMapScaler &,
      VectorMap &, INetworkControlProvider * = nullptr);
  ~App();
  void zoom(double factor, int x = 400,
            int y = 240); // desktop wheel or multi-touch gesture bridge
};
} // namespace wk
