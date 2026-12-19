#pragma once
#include "src/libs/lz4/lz4.h"
#include "weather.hpp"
namespace wk {
inline bool decodeI4(const std::vector<uint8_t> &block, Pixels &pixels) {
  constexpr size_t bytes = 256 * 256 / 2;
  std::vector<char> raw(
      bytes); // Avoid a 32 KiB allocation on the LVGL task stack.
  if (block.empty() || block.size() > 131072 ||
      LZ4_decompress_safe(reinterpret_cast<const char *>(block.data()),
                          raw.data(), int(block.size()), bytes) != int(bytes))
    return false;
  constexpr auto lut = [] {
    std::array<uint16_t, 16> result{};
    for (unsigned i = 0; i < 16; ++i) {
      unsigned g = 12 + 12 * i;
      result[i] = ((g >> 3) << 11) | ((g >> 2) << 5) | (g >> 3);
    }
    return result;
  }();
  pixels.resize(bytes * 2);
  for (size_t i = 0; i < bytes; ++i) {
    auto n = uint8_t(raw[i]);
    pixels[i * 2] = lut[n >> 4];
    pixels[i * 2 + 1] = lut[n & 15];
  }
  return true;
}
} // namespace wk
