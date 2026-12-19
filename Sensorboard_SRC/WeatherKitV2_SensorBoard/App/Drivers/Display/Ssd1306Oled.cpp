#include "Drivers/Display/Ssd1306Oled.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace wk {
namespace {

constexpr int kPageHeight = 8;
constexpr int kChunkBytes = 16;
constexpr int kGlyphWidth = 5;
constexpr int kGlyphHeight = 7;
constexpr int kGlyphAdvance = kGlyphWidth + 1;
constexpr int kFirstAscii = 0x20;
constexpr int kLastAscii = 0x7E;
static_assert(Ssd1306Oled::kWidth % kChunkBytes == 0);
static_assert(Ssd1306Oled::kHeight % kPageHeight == 0);

// Printable glyphs adapted to seven rows from Adafruit GFX 1.11.11 glcdfont.c.
// https://github.com/adafruit/Adafruit-GFX-Library/blob/1.11.11/glcdfont.c
//
// Copyright (c) 2012 Adafruit Industries.  All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// - Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// - Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
constexpr std::uint8_t kFont[][kGlyphWidth] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // space
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // !
    {0x00, 0x07, 0x00, 0x07, 0x00}, // "
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // #
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // $
    {0x23, 0x13, 0x08, 0x64, 0x62}, // %
    {0x36, 0x49, 0x56, 0x20, 0x50}, // &
    {0x00, 0x08, 0x07, 0x03, 0x00}, // '
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // (
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // )
    {0x2A, 0x1C, 0x7F, 0x1C, 0x2A}, // *
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // +
    {0x00, 0x40, 0x30, 0x10, 0x00}, // ,
    {0x08, 0x08, 0x08, 0x08, 0x08}, // -
    {0x00, 0x00, 0x60, 0x60, 0x00}, // .
    {0x20, 0x10, 0x08, 0x04, 0x02}, // /
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 1
    {0x72, 0x49, 0x49, 0x49, 0x46}, // 2
    {0x21, 0x41, 0x49, 0x4D, 0x33}, // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 4
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 5
    {0x3C, 0x4A, 0x49, 0x49, 0x31}, // 6
    {0x41, 0x21, 0x11, 0x09, 0x07}, // 7
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 8
    {0x46, 0x49, 0x49, 0x29, 0x1E}, // 9
    {0x00, 0x00, 0x14, 0x00, 0x00}, // :
    {0x00, 0x40, 0x34, 0x00, 0x00}, // ;
    {0x00, 0x08, 0x14, 0x22, 0x41}, // <
    {0x14, 0x14, 0x14, 0x14, 0x14}, // =
    {0x00, 0x41, 0x22, 0x14, 0x08}, // >
    {0x02, 0x01, 0x59, 0x09, 0x06}, // ?
    {0x3E, 0x41, 0x5D, 0x59, 0x4E}, // @
    {0x7C, 0x12, 0x11, 0x12, 0x7C}, // A
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // B
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // C
    {0x7F, 0x41, 0x41, 0x41, 0x3E}, // D
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // E
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // F
    {0x3E, 0x41, 0x41, 0x51, 0x73}, // G
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // H
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // I
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // J
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // K
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // L
    {0x7F, 0x02, 0x1C, 0x02, 0x7F}, // M
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // N
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // O
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // P
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // Q
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // R
    {0x26, 0x49, 0x49, 0x49, 0x32}, // S
    {0x03, 0x01, 0x7F, 0x01, 0x03}, // T
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // U
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // V
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // W
    {0x63, 0x14, 0x08, 0x14, 0x63}, // X
    {0x03, 0x04, 0x78, 0x04, 0x03}, // Y
    {0x61, 0x59, 0x49, 0x4D, 0x43}, // Z
    {0x00, 0x7F, 0x41, 0x41, 0x41}, // [
    {0x02, 0x04, 0x08, 0x10, 0x20}, // backslash
    {0x00, 0x41, 0x41, 0x41, 0x7F}, // ]
    {0x04, 0x02, 0x01, 0x02, 0x04}, // ^
    {0x40, 0x40, 0x40, 0x40, 0x40}, // _
    {0x00, 0x03, 0x07, 0x08, 0x00}, // `
    {0x20, 0x54, 0x54, 0x78, 0x40}, // a
    {0x7F, 0x28, 0x44, 0x44, 0x38}, // b
    {0x38, 0x44, 0x44, 0x44, 0x28}, // c
    {0x38, 0x44, 0x44, 0x28, 0x7F}, // d
    {0x38, 0x54, 0x54, 0x54, 0x18}, // e
    {0x00, 0x08, 0x7E, 0x09, 0x02}, // f
    {0x08, 0x14, 0x54, 0x54, 0x3C}, // g
    {0x7F, 0x08, 0x04, 0x04, 0x78}, // h
    {0x00, 0x44, 0x7D, 0x40, 0x00}, // i
    {0x20, 0x40, 0x40, 0x3D, 0x00}, // j
    {0x7F, 0x10, 0x28, 0x44, 0x00}, // k
    {0x00, 0x41, 0x7F, 0x40, 0x00}, // l
    {0x7C, 0x04, 0x78, 0x04, 0x78}, // m
    {0x7C, 0x08, 0x04, 0x04, 0x78}, // n
    {0x38, 0x44, 0x44, 0x44, 0x38}, // o
    {0x7C, 0x14, 0x14, 0x14, 0x08}, // p
    {0x08, 0x14, 0x14, 0x18, 0x7C}, // q
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // r
    {0x48, 0x54, 0x54, 0x54, 0x24}, // s
    {0x04, 0x04, 0x3F, 0x44, 0x24}, // t
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // u
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, // v
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, // w
    {0x44, 0x28, 0x10, 0x28, 0x44}, // x
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, // y
    {0x44, 0x64, 0x54, 0x4C, 0x44}, // z
    {0x00, 0x08, 0x36, 0x41, 0x00}, // {
    {0x00, 0x00, 0x77, 0x00, 0x00}, // |
    {0x00, 0x41, 0x36, 0x08, 0x00}, // }
    {0x02, 0x01, 0x02, 0x04, 0x02}, // ~
};
static_assert(sizeof(kFont) == (kLastAscii - kFirstAscii + 1) * kGlyphWidth);

} // namespace

Status Ssd1306Oled::init() noexcept {
    ready_ = false;
    reset_.write(false);
    vTaskDelay(ticksForMs(1) + 1U);
    reset_.write(true);
    vTaskDelay(ticksForMs(10) + 1U);

    address_ = 0x3C;
    const Status firstProbe = bus_.probe(address_);
    if (firstProbe != Status::Ok) {
        address_ = 0x3D;
        const Status secondProbe = bus_.probe(address_);
        if (secondProbe != Status::Ok) {
            return firstProbe == Status::NotFound ? secondProbe : firstProbe;
        }
    }

    // SSD1306 datasheet §8.1.5 and §10. Commands use D/C=0.
    constexpr std::uint8_t configure[]{
        0x00,
        0xAE,       // Display off during setup
        0xD5, 0x80, // Display clock
        0xA8, 0x1F, // 32 multiplexed rows
        0xD3, 0x00, // No display offset
        0x40,       // Start line zero
        0x8D, 0x14, // Enable internal charge pump
        0x20, 0x02, // Page addressing
        0xA1,       // Reverse SEG mapping
        0xC8,       // Reverse COM scan
        0xDA, 0x02, // Sequential COM pins for the 128x32 panel
        0x81, 0x8F, // Contrast
        0xD9, 0xF1, // Precharge timing for the internal charge pump
        0xDB, 0x20, // VCOMH level (~0.77 VCC)
        0xA4,       // Use framebuffer data
        0xA6,       // Normal polarity
        0x2E,       // Disable scrolling
    };
    auto status = bus_.write(address_, configure, sizeof(configure));
    if (status != Status::Ok) {
        return status;
    }

    clear();
    status = writeFrame();
    if (status != Status::Ok) {
        return status;
    }

    constexpr std::uint8_t displayOn[]{0x00, 0xAF};
    status = bus_.write(address_, displayOn, sizeof(displayOn));
    ready_ = status == Status::Ok;
    return status;
}

Status Ssd1306Oled::flush() noexcept {
    return ready_ ? writeFrame() : Status::NotReady;
}

Status Ssd1306Oled::writeFrame() noexcept {
    for (int page = 0; page < kHeight / kPageHeight; ++page) {
        for (int column = 0; column < kWidth; column += kChunkBytes) {
            // Each 0x80 prefix selects one command and another control byte.
            // The 0x40 prefix switches to display data until the stop condition.
            // Repositioning before every chunk lets a failed flush restart safely.
            std::uint8_t packet[7 + kChunkBytes]{
                0x80, static_cast<std::uint8_t>(0xB0 | page),
                0x80, static_cast<std::uint8_t>(column & 0x0F),
                0x80, static_cast<std::uint8_t>(0x10 | (column >> 4)),
                0x40,
            };
            const auto offset = static_cast<std::size_t>(page * kWidth + column);
            std::copy_n(frame_.data() + offset, kChunkBytes, packet + 7);
            const auto status = bus_.write(address_, packet, sizeof(packet));
            if (status != Status::Ok) {
                return status;
            }
        }
    }
    return Status::Ok;
}

void Ssd1306Oled::clear(bool on) noexcept {
    frame_.fill(on ? 0xFF : 0x00);
}

void Ssd1306Oled::setPixel(int x, int y, bool on) noexcept {
    if (x < 0 || x >= kWidth || y < 0 || y >= kHeight) {
        return;
    }
    const auto index = static_cast<std::size_t>((y / kPageHeight) * kWidth + x);
    const auto mask = static_cast<std::uint8_t>(1U << (y % kPageHeight));
    if (on) {
        frame_[index] |= mask;
    } else {
        frame_[index] &= static_cast<std::uint8_t>(~mask);
    }
}

void Ssd1306Oled::drawLine(int x0, int y0, int x1, int y1, bool on) noexcept {
    const auto dx = std::int64_t{x1} - x0;
    const auto dy = std::int64_t{y1} - y0;
    const bool steep = std::max(dy, -dy) > std::max(dx, -dx);
    if (steep) {
        std::swap(x0, y0);
        std::swap(x1, y1);
    }
    if (x0 > x1) {
        std::swap(x0, x1);
        std::swap(y0, y1);
    }
    if (x0 == x1) {
        setPixel(x0, y0, on);
        return;
    }

    const auto run = static_cast<std::uint64_t>(std::int64_t{x1} - x0);
    const auto rise = std::int64_t{y1} - y0;
    const auto magnitude = static_cast<std::uint64_t>(std::max(rise, -rise));
    // Iterate only the visible part of the major axis. Calculate each minor
    // coordinate from the original endpoints so clipping preserves the slope.
    for (int x = std::max(0, x0); x <= std::min(x1, (steep ? kHeight : kWidth) - 1); ++x) {
        const auto distance = static_cast<std::uint64_t>(std::int64_t{x} - x0);
        const auto offset = static_cast<std::int64_t>((distance * magnitude + run / 2) / run);
        const auto y = static_cast<int>(y0 + (rise < 0 ? -offset : offset));
        if (steep) {
            setPixel(y, x, on);
        } else {
            setPixel(x, y, on);
        }
    }
}

void Ssd1306Oled::drawRect(int x, int y, int width, int height, bool on) noexcept {
    if (width <= 0 || height <= 0) {
        return;
    }
    const auto right = std::int64_t{x} + width - 1;
    const auto bottom = std::int64_t{y} + height - 1;
    fillRect(x, y, width, 1, on);
    if (height > 1 && bottom >= 0 && bottom < kHeight) {
        fillRect(x, static_cast<int>(bottom), width, 1, on);
    }
    fillRect(x, y, 1, height, on);
    if (width > 1 && right >= 0 && right < kWidth) {
        fillRect(static_cast<int>(right), y, 1, height, on);
    }
}

void Ssd1306Oled::fillRect(int x, int y, int width, int height, bool on) noexcept {
    if (width <= 0 || height <= 0) {
        return;
    }
    const auto endX = std::min<std::int64_t>(std::int64_t{x} + width, kWidth);
    const auto endY = std::min<std::int64_t>(std::int64_t{y} + height, kHeight);
    for (int row = std::max(0, y); row < endY; ++row) {
        for (int column = std::max(0, x); column < endX; ++column) {
            setPixel(column, row, on);
        }
    }
}

void Ssd1306Oled::drawChar(int x, int y, char character, bool on) noexcept {
    if (x <= -kGlyphWidth || x >= kWidth || y <= -kGlyphHeight || y >= kHeight) {
        return;
    }
    auto code = static_cast<unsigned char>(character);
    if (code < kFirstAscii || code > kLastAscii) {
        code = '?';
    }
    const auto& glyph = kFont[code - kFirstAscii];
    for (int column = 0; column < kGlyphWidth; ++column) {
        for (int row = 0; row < kGlyphHeight; ++row) {
            if ((glyph[column] & (1U << row)) != 0U) {
                setPixel(x + column, y + row, on);
            }
        }
    }
}

void Ssd1306Oled::drawString(int x, int y, const char* text, bool on) noexcept {
    if (text == nullptr || y <= -kGlyphHeight || y >= kHeight) {
        return;
    }
    while (x < kWidth && *text != '\0') {
        drawChar(x, y, *text++, on);
        x += kGlyphAdvance;
    }
}

} // namespace wk
