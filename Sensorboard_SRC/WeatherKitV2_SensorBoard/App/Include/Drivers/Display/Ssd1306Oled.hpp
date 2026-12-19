#pragma once

#include "../Common/BusInterfaces.hpp"

#include <array>

namespace wk {

// A single task owns the display and framebuffer. Other devices can share the bus.
class Ssd1306Oled {
public:
    static constexpr int kWidth = 128;
    static constexpr int kHeight = 32;

    Ssd1306Oled(I2cBus& bus, GpioPin reset) noexcept : bus_{bus}, reset_{reset} {}
    Ssd1306Oled(const Ssd1306Oled&) = delete;
    Ssd1306Oled& operator=(const Ssd1306Oled&) = delete;

    [[nodiscard]] Status init() noexcept; // Call from the owning FreeRTOS task.
    [[nodiscard]] Status flush() noexcept;

    void clear(bool on = false) noexcept;
    void setPixel(int x, int y, bool on = true) noexcept;
    void drawLine(int x0, int y0, int x1, int y1, bool on = true) noexcept;
    void drawRect(int x, int y, int width, int height, bool on = true) noexcept;
    void fillRect(int x, int y, int width, int height, bool on = true) noexcept;
    // Text draws only glyph pixels, with a one-pixel gap between glyphs.
    void drawChar(int x, int y, char character, bool on = true) noexcept;
    void drawString(int x, int y, const char* text, bool on = true) noexcept;

private:
    [[nodiscard]] Status writeFrame() noexcept;

    I2cBus& bus_;
    GpioPin reset_;
    std::array<std::uint8_t, kWidth * kHeight / 8> frame_{};
    std::uint8_t address_{0};
    bool ready_{false};
};

} // namespace wk
