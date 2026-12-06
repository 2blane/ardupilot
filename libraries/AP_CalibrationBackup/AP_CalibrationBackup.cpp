#include "AP_CalibrationBackup.h"
#if AP_CALIBRATION_BACKUP_ENABLED
#include <AP_HAL/AP_HAL.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/crc.h>
#include <AP_Math/rotations.h>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cerrno>
#include <fcntl.h>

extern const AP_HAL::HAL &hal;
namespace AP_CalibrationBackup {
namespace {
constexpr uint32_t magic = 0x43414C31;
struct Record {
    uint32_t magic_value, version, kind, device_id, sequence;
    uint8_t board_id[12];
    int32_t board_orientation;
    Payload payload;
    uint32_t crc;
};
static_assert(sizeof(Record) == 104, "Calibration file layout changed; bump schema");
HAL_Semaphore semaphore;
enum class ReadResult { Missing, Invalid, IOError, Valid };

bool identity(Record &record, Kind kind, uint32_t id)
{
    if (id == 0 || hal.util->get_soft_armed()) return false;
    uint8_t length = sizeof(record.board_id);
    if (!hal.util->get_system_id_unformatted(record.board_id, length) ||
        length != sizeof(record.board_id)) return false;
    ap_var_type type;
    AP_Param *p = AP_Param::find("AHRS_ORIENTATION", &type);
    if (p == nullptr || type != AP_PARAM_INT8) return false;
    record.board_orientation = ((AP_Int8 *)p)->get();
    // Custom rotations have additional parameters; do not restore them blindly.
    if (record.board_orientation < 0 || record.board_orientation >= ROTATION_MAX) return false;
    record.magic_value = magic;
    record.version = 1;
    record.kind = uint32_t(kind);
    record.device_id = id;
    return true;
}
void filename(char *path, size_t size, Kind kind, uint32_t id, uint8_t slot)
{
    hal.util->snprintf(path, size, "/APM/CALIB/%s_%08lX_%u.bin",
             kind == Kind::Accel ? "accel" : "compass", (unsigned long)id, slot);
}
ReadResult read_record(const char *path, const Record &expected, Record &out)
{
    int fd = AP::FS().open(path, O_RDONLY);
    if (fd < 0) return errno == ENOENT ? ReadResult::Missing : ReadResult::IOError;
    size_t done = 0;
    bool io_error = false;
    while (done < sizeof(out)) {
        int n = AP::FS().read(fd, ((uint8_t *)&out) + done, sizeof(out) - done);
        if (n <= 0) { io_error = n < 0; break; }
        done += n;
    }
    uint8_t extra;
    int tail = AP::FS().read(fd, &extra, 1);
    if (AP::FS().close(fd) != 0 || tail < 0 || io_error) return ReadResult::IOError;
    if (done != sizeof(out) || tail != 0 ||
        out.magic_value != magic || out.version != 1 ||
        out.kind != expected.kind || out.device_id != expected.device_id ||
        out.board_orientation != expected.board_orientation ||
        memcmp(out.board_id, expected.board_id, sizeof(out.board_id)) != 0 ||
        crc32_small(0, (const uint8_t *)&out, offsetof(Record, crc)) != out.crc ||
        !valid(Kind(out.kind), out.payload)) return ReadResult::Invalid;
    return ReadResult::Valid;
}
int newest(const Record (&r)[2], const ReadResult (&result)[2])
{
    if (result[0] != ReadResult::Valid) return result[1] == ReadResult::Valid ? 1 : -1;
    if (result[1] != ReadResult::Valid) return 0;
    return int32_t(r[1].sequence - r[0].sequence) > 0 ? 1 : 0;
}
}

bool valid(Kind kind, const Payload &p)
{
    for (float v : p.value) if (!std::isfinite(v)) return false;
    if (kind == Kind::Accel) {
        for (uint8_t i=0; i<3; i++) {
            if (fabsf(p.value[i]) > 20 || p.value[i+3] < 0.5f || p.value[i+3] > 1.5f ||
                fabsf(p.value[i+7]) > 0.3f) return false;
        }
        return p.value[0] != 0 || p.value[1] != 0 || p.value[2] != 0;
    }
    if (kind != Kind::Compass) return false;
    for (uint8_t i=0; i<3; i++) {
        if (fabsf(p.value[i]) > 3000 || p.value[i+3] < 0.1f || p.value[i+3] > 10 ||
            fabsf(p.value[i+6]) > 10) return false;
    }
    return (p.value[0] != 0 || p.value[1] != 0 || p.value[2] != 0) &&
        p.value[9] >= 0 && p.value[9] <= 10 && p.value[10] >= 0 && p.value[10] < ROTATION_MAX &&
        floorf(p.value[10]) == p.value[10] && (p.value[11] == 0 || p.value[11] == 1 || p.value[11] == 2);
}

bool load(Kind kind, uint32_t id, Payload &payload)
{
    WITH_SEMAPHORE(semaphore);
    Record expected{};
    if (!identity(expected, kind, id)) return false;
    Record records[2]{};
    ReadResult result[2];
    for (uint8_t i=0; i<2; i++) {
        char path[64]; filename(path, sizeof(path), kind, id, i);
        result[i] = read_record(path, expected, records[i]);
        if (result[i] == ReadResult::IOError) return false;
    }
    int slot = newest(records, result);
    if (slot < 0) return false;
    payload = records[slot].payload;
    return true;
}

bool save(Kind kind, uint32_t id, const Payload &payload)
{
    WITH_SEMAPHORE(semaphore);
    Record next{};
    if (!identity(next, kind, id) || !valid(kind, payload)) return false;
    Record records[2]{};
    ReadResult result[2];
    char paths[2][64];
    for (uint8_t i=0; i<2; i++) {
        filename(paths[i], sizeof(paths[i]), kind, id, i);
        result[i] = read_record(paths[i], next, records[i]);
        if (result[i] == ReadResult::IOError) return false;
    }
    int latest = newest(records, result);
    if (latest >= 0 && memcmp(&records[latest].payload, &payload, sizeof(payload)) == 0) return true;
    next.sequence = latest < 0 ? 1 : records[latest].sequence + 1;
    next.payload = payload;
    next.crc = crc32_small(0, (const uint8_t *)&next, offsetof(Record, crc));
    AP::FS().mkdir("/APM");
    AP::FS().mkdir("/APM/CALIB");
    // Only overwrite the older slot. Power loss leaves the newest valid copy.
    uint8_t slot = latest == 0 ? 1 : 0;
    int fd = AP::FS().open(paths[slot], O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0) return false;
    size_t done = 0;
    while (done < sizeof(next)) {
        int n = AP::FS().write(fd, ((const uint8_t *)&next) + done, sizeof(next) - done);
        if (n <= 0) break;
        done += n;
    }
    bool synced = done == sizeof(next) && AP::FS().fsync(fd) == 0;
    bool closed = AP::FS().close(fd) == 0;
    Record verify{};
    return synced && closed && read_record(paths[slot], next, verify) == ReadResult::Valid &&
        memcmp(&verify, &next, sizeof(next)) == 0;
}
}
#endif
