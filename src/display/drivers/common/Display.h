#pragma once

#include <stdint.h>

class Display {
  public:
    virtual ~Display() = default;

    Display() : _rotation(0) {};
    virtual void pushColors(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint16_t *data) = 0;
    virtual uint16_t width() = 0;
    virtual uint16_t height() = 0;
    virtual uint8_t getPoint(int16_t *x, int16_t *y, uint8_t get_point) = 0;
    virtual bool supportsDirectMode() = 0;
    // fork (maxa4turbo.20): true = push the frame once per refresh, at LVGL's last flush of it. Only for a panel in
    // direct mode, where every flush hands over the whole frame and the frame is complete at the last one.
    virtual bool pushesOncePerRefresh() { return false; }

  protected:
    uint8_t _rotation;
};
