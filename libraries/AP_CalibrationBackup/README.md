# Starbound SD calibration recovery

Enabled only by `AP_CALIBRATION_BACKUP_ENABLED` in Starbound's hwdef. Other
boards retain their existing behavior. This is a calibration recovery path,
not a replacement for normal parameter persistence or pre-arm checks.

## Files and lifecycle

- `/APM/CALIB/accel_<device-id>_0.bin` and `_1.bin`
- `/APM/CALIB/compass_<device-id>_0.bin` and `_1.bin`

Each record has a schema version, sensor kind/device ID, STM32 unique ID,
AHRS board orientation, sequence number and CRC32. Each sensor is independent.
A new successful calibration writes the older slot, syncs/closes it, and reads
it back. The previous valid slot stays intact during an interrupted write.
Identical data is not rewritten. Incomplete/oversized files, CRC errors,
unsupported schema, nonfinite/out-of-range values, wrong controller/sensor or
board orientation are rejected. Explicit I/O errors fail closed instead of
silently selecting an older copy from an unreadable slot.

At startup, after each actual sensor is discovered, missing calibration may be
restored for that matching sensor. Existing valid parameter calibration takes
precedence and is backed up, providing migration without recalibrating if it
survives installation of this firmware. Restored calibration is saved back to
normal parameters with forced device-ID writes. Compass internal/external
installation must match. No restoration occurs during flight or a calibration.
Failed/cancelled calibrations never overwrite the good backup; a later boot
can recover the previous successful calibration. Removing all backup files
before a parameter reset is required if old calibration must not be restored.

Accelerometer records preserve offsets, scales, calibration temperature and
level trim; the primary accelerometer restores the shared trim. Compass
records preserve offsets, soft-iron matrix, scale and orientation. Standard
board/compass orientations are supported; custom rotation parameter sets are
not restored. Normal gyro startup calibration is unchanged, as are sensor
health, arming checks and missing-sensor requirements. Thermal calibration
coefficient sets and compass motor compensation are outside this feature.

If SD storage is unavailable, calibration still saves to normal parameters and
a warning reports the failed SD backup. If parameters and valid backups are
both missing, calibration remains required. You may need to calibrate once
after initially installing this firmware if that installation erases the old
parameters before any backup has been created. Keep this SD card with its
flight controller. Device IDs identify bus/model/address, not individual
sensor serial numbers: replacing a sensor with an identical model at the same
address still requires recalibration, even if its ID is unchanged.

The Starbound board uses flash sectors 14/15 for parameter storage. Its
bootloader hwdef does not reserve an end-of-flash region; update/erase tools
can erase parameters depending on their erase policy. This feature also
recovers calibration after a deliberate parameter reset. It does not change
the bootloader erase policy or preserve unrelated parameters.

## Validation

`python3 tests/test_calibration_backup.py` compiles the production store and
sensor hook implementations with ASan/UBSan. It exercises every torn-write
byte boundary, individual I/O failures, CRC corruption, wrong identities,
existing-calibration precedence, slot reordering, rejected failed calibration,
trim restoration and independent sensor recovery. Build Starbound Copter
with its normal Waf configuration. A physical calibrate/reboot/update test
remains necessary to confirm the complete hardware path.

## Same-boot application after an update

SD restoration sets the live parameter values as well as saving them. The
accelerometer restores during registration, before the Starbound ICM42688
backend starts its periodic sampling callback. Copter then performs its normal
gyro startup calibration and AHRS reset. Compass restoration runs after sensor
detection but before initial health sampling; detection-time samples are
drained and fresh samples collected during the existing 100 ms startup delay.
Neither restore path invokes a manual calibration or sets its reboot-required
flag. No extra user reboot is required for successful recovery. Real manual
calibration keeps its existing reboot requirement. Normal gyro settling, EKF
initialization, GPS/home and all pre-arm checks still apply; SD recovery does
not declare an unhealthy vehicle ready to fly.
