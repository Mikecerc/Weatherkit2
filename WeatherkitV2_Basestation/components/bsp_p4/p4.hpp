#pragma once
#include "driver/jpeg_decode.h"
#include "driver/ppa.h"
#include "esp_partition.h"
#include "ui.hpp"
namespace wk {
class Partition final : public ITileStorage {
  const esp_partition_t *part;
  unsigned reads = 0;

public:
  explicit Partition(const char *name = "map_tiles")
      : part(esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                      ESP_PARTITION_SUBTYPE_ANY, name)) {}

public:
  size_t size() const override { return part ? part->size : 0; }
  unsigned read_count() const { return reads; }
  bool read(size_t off, void *data, size_t count) override {
    ++reads;
    return part && esp_partition_read(part, off, data, count) == ESP_OK;
  }
};
class HardwareDecoder final : public IMapTileDecoder {
  jpeg_decoder_handle_t engine = nullptr;
  uint8_t *input = nullptr, *gray = nullptr;
  size_t input_bytes = 0, gray_bytes = 0;

public:
  HardwareDecoder();
  ~HardwareDecoder();
  bool decode(const std::vector<uint8_t> &, Pixels &) override;
};
class HardwareScaler final : public IMapScaler {
  BilinearScaler software;
  ppa_client_handle_t client = nullptr;
  uint16_t *input = nullptr, *output = nullptr;
  size_t capacity = 0;

public:
  HardwareScaler();
  ~HardwareScaler();
  bool scale(const Pixels &, int, Pixels &) override;
  bool viewport(const uint16_t *, int, int, double, double, double,
                uint16_t *, int, int) override;
  bool accelerated_viewport() const override { return client != nullptr; }
};
struct NvsStore final : ISettingsStore {
  bool load(AppSettings &) override;
  bool save(const AppSettings &) override;
};
bool start_display();
bool touch_calibration_pending();
PlatformUi platform_ui();
bool lock_display();
void unlock_display();
} // namespace wk
