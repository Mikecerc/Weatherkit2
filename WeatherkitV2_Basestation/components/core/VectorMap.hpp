#pragma once
#include "weather.hpp"
#include <atomic>
namespace wk {
enum TopographyKind : unsigned {
  GreatLakesCoast = 8,
  InlandWater,
  IndexContour,
  MinorContour,
  RegionalRoad,
  LocalStreet,
  CampusPath,
  StateLine,
  CountyLine
};
struct VectorFeature {
  unsigned kind, zoom10;
  std::string label;
  std::vector<Geo> vertices;
  int16_t elevation_m = 0;
};
class VectorMap {
  bool open_uncompressed(ITileStorage &, bool delta_points);
  struct Geometry {
    uint8_t kind, zoom;
    uint16_t count;
    uint32_t first;
    uint16_t box[4];
  };
  struct Record {
    Geometry geometry;
    char name[32];
  };
  struct Topography {
    Geometry geometry;
    int16_t elevation_m;
  };
  struct Cell {
    uint32_t first, count;
  };
  struct UV {
    uint16_t x, y;
  };
  bool osm = false, statewide_osm = false;
  double first_osm_zoom = 0;
  Bounds bounds{}, regional_bounds{};
  std::array<Cell, 256> grid{};
  std::vector<uint32_t> refs;
  std::vector<Record> features;
  std::vector<Topography> lines;
  std::vector<UV> points;

public:
  enum class Selection { All, BasePaths, OsmPaths, Labels };
  bool open(ITileStorage &);
  std::vector<VectorFeature> visible(Bounds viewport, double zoom,
                                     Selection = Selection::All,
                                     const AppSettings *settings = nullptr,
                                     const std::atomic<bool> *cancelled = nullptr) const;
  bool storage_in_psram() const;
  bool fromOsm() const { return osm; }
  bool osm_roads_visible(double zoom) const { return first_osm_zoom > 0 && zoom >= first_osm_zoom; }
  bool has_statewide_osm_roads() const { return statewide_osm; }
  Bounds extent() const { return bounds; }
};
} // namespace wk
