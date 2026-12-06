#pragma once

// fork (maxa4turbo.20): picture and touch for a square panel whose board is mounted turned.
//
// "turns" is how far the board is turned clockwise, seen from the front, in quarter turns:
//   0 = as built, 1 = 90 degrees, 2 = 180 degrees, 3 = 270 degrees.
// On the Waveshare ESP32-S3-Touch-AMOLED-1.75 the USB-C port is at 9 o'clock (on the left) as built, so
//   1 puts it on top, 2 on the right, 3 at the bottom.
//
// LVGL keeps drawing an upright frame of n x n pixels (the "logical" frame). The panel gets that frame turned the
// other way, and a touch point from the panel is turned back with the same mapping. "Panel" coordinates are the
// ones the panel had before this existed, so everything else in the driver stays as it was.
//
// No Arduino and no LVGL in here: the host tests in test/test_screen_rotation run the code the board runs.

#include <stddef.h>
#include <stdint.h>

namespace screen_rotation {

inline uint8_t normalize(int turns) { return static_cast<uint8_t>(((turns % 4) + 4) % 4); }

// The logical pixel that is shown at panel pixel (px, py). A touch at panel point (px, py) is that logical point too.
inline void panelToLogical(uint8_t turns, int16_t n, int16_t px, int16_t py, int16_t &x, int16_t &y) {
    switch (turns & 3) {
    case 1:
        x = static_cast<int16_t>(n - 1 - py);
        y = px;
        break;
    case 2:
        x = static_cast<int16_t>(n - 1 - px);
        y = static_cast<int16_t>(n - 1 - py);
        break;
    case 3:
        x = py;
        y = static_cast<int16_t>(n - 1 - px);
        break;
    default:
        x = px;
        y = py;
        break;
    }
}

// A touch point from the panel, clamped onto the panel and turned into the logical frame.
inline void touchToLogical(uint8_t turns, int16_t n, int16_t &x, int16_t &y) {
    int16_t px = x < 0 ? 0 : (x > n - 1 ? static_cast<int16_t>(n - 1) : x);
    int16_t py = y < 0 ? 0 : (y > n - 1 ? static_cast<int16_t>(n - 1) : y);
    panelToLogical(turns, n, px, py, x, y);
}

// Rows y0 .. y0 + rows - 1 of the panel frame, built from the logical frame `src` (n x n, row after row).
// `dst` takes rows * n pixels.
//
// `src` is the LVGL frame buffer in PSRAM, read through a small cache. For the quarter turns the loops therefore
// walk `src` row by row and take the few neighbouring pixels of each row that fall into this strip, instead of
// running down a column (one cache miss per pixel). `dst` is meant to be internal RAM.
inline void fillRows(uint8_t turns, int16_t n, const uint16_t *src, int16_t y0, int16_t rows, uint16_t *dst) {
    switch (turns & 3) {
    case 1: // panel (px, py) shows logical (n - 1 - py, px)
        for (int16_t px = 0; px < n; px++) {
            const uint16_t *row = src + static_cast<size_t>(px) * n + (n - 1 - y0);
            uint16_t *d = dst + px;
            for (int16_t j = 0; j < rows; j++) {
                *d = *(row - j);
                d += n;
            }
        }
        break;
    case 2: // panel (px, py) shows logical (n - 1 - px, n - 1 - py)
        for (int16_t j = 0; j < rows; j++) {
            const uint16_t *row = src + static_cast<size_t>(n - 1 - (y0 + j)) * n + (n - 1);
            uint16_t *d = dst + static_cast<size_t>(j) * n;
            for (int16_t px = 0; px < n; px++) {
                d[px] = *(row - px);
            }
        }
        break;
    case 3: // panel (px, py) shows logical (py, n - 1 - px)
        for (int16_t px = 0; px < n; px++) {
            const uint16_t *row = src + static_cast<size_t>(n - 1 - px) * n + y0;
            uint16_t *d = dst + px;
            for (int16_t j = 0; j < rows; j++) {
                *d = row[j];
                d += n;
            }
        }
        break;
    default:
        for (size_t i = 0; i < static_cast<size_t>(rows) * n; i++) {
            dst[i] = src[static_cast<size_t>(y0) * n + i];
        }
        break;
    }
}

} // namespace screen_rotation
