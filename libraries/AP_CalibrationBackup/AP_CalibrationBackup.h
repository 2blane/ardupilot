#pragma once
#include <AP_HAL/AP_HAL_Boards.h>
#include <stdint.h>
#ifndef AP_CALIBRATION_BACKUP_ENABLED
#define AP_CALIBRATION_BACKUP_ENABLED 0
#endif

// Versioned, board-bound SD recovery records. Never used to bypass sensor checks.
namespace AP_CalibrationBackup {
enum class Kind : uint32_t { Accel = 1, Compass = 2 };
struct Payload { float value[16]; };
#if AP_CALIBRATION_BACKUP_ENABLED
bool load(Kind kind, uint32_t device_id, Payload &payload);
bool save(Kind kind, uint32_t device_id, const Payload &payload);
bool valid(Kind kind, const Payload &payload);
#endif
}
