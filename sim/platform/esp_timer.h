// Host shim for esp_timer.h.
#pragma once

#include <stdint.h>

// fork (maxa4turbo.25): C linkage, as arduino_shim.cpp defines it; upstream's #956 is the first C++ file to call it directly.
#ifdef __cplusplus
extern "C" {
#endif
int64_t esp_timer_get_time(void); // microseconds since start (impl in arduino_shim.cpp)
#ifdef __cplusplus
}
#endif
