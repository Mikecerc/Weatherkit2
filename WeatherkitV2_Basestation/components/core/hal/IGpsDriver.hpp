#pragma once
#include <cstdint>
namespace wk {
struct GpsFix {
  double lat{}, lon{}, altitude_m{};
  uint8_t fix_type{}, num_sv{};
  uint64_t utc_timestamp_s{};
  uint32_t time_acc_ns{};
  bool valid{};
  uint32_t horizontal_accuracy_mm{};
};
using PpsCallback = void (*)(uint64_t monotonic_us); // ISR context.
struct IGpsDriver {
  virtual ~IGpsDriver() = default;
  [[nodiscard]] virtual bool init() = 0;
  [[nodiscard]] virtual bool poll() = 0;
  [[nodiscard]] virtual bool getLatestFix(GpsFix &) const = 0;
  virtual void setPpsCallback(PpsCallback) = 0;
};
} // namespace wk
