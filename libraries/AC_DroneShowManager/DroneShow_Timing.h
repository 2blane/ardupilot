#pragma once
#include <stdint.h>

namespace DroneShowTiming {
// Skybrush 4d02be356f: do not let a temporary GPS week rollback rewind a show.
inline uint64_t monotonic_gps_usec(uint64_t current, uint64_t &last)
{
    if (current > last) {
        last = current;
    }
    return last;
}

// Skybrush 895ebbfb01: select the nearest week, including a recently past start.
inline uint16_t nearest_start_week(uint16_t week, uint32_t now_ms, uint32_t start_ms)
{
    constexpr int64_t half_week_ms = 302400000;
    const int64_t diff = int64_t(start_ms) - int64_t(now_ms);
    if (diff > half_week_ms && week > 0) {
        --week;
    } else if (diff < -half_week_ms && week < UINT16_MAX) {
        ++week;
    }
    return week;
}
}
