#include "AC_DroneShowManager_Firmware.h"
#include "firmware_update_contract.h"
#include "firmware_download_link.h"
#include <AP_Param/AP_Param.h>
#include <AP_Motors/AP_Motors.h>

#include <AP_Filesystem/AP_Filesystem.h>
#include <GCS_MAVLink/GCS.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#include <AP_HAL_ChibiOS/hwdef/common/stm32_util.h>
#include <hwdef.h>
#endif

#include <stdarg.h>
#include <fcntl.h>
#include <sys/stat.h>

extern const AP_HAL::HAL &hal;

extern "C" {
#include "esp_loader.h"
#include "esp_loader_io.h"
#include "esp_stubs.h"
#include "md5_hash.h"
}

namespace DroneShowFirmware {

#ifndef HAL_DRONESHOW_FIRMWARE_PROGRAMMER_ENABLED
#define HAL_DRONESHOW_FIRMWARE_PROGRAMMER_ENABLED (CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS)
#endif

static constexpr MAV_CMD PROGRAM_COMMAND = MAV_CMD_USER_1;
static constexpr uint32_t PROGRAM_BAUD = 460800;
static constexpr uint16_t CHUNK_SIZE = 1024;
static constexpr uint32_t UART_KEY = 0x53465550;

static uint8_t file_chunk[CHUNK_SIZE];
static uint8_t flash_chunk[CHUNK_SIZE];

struct TargetConfig {
    Target target;
    const char *name;
    const char *path;
    const char *alternate_path;
    uint8_t serial_index;
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    ioline_t en_line;
    ioline_t io_line;
#endif
    bool en_active_high;
    bool io_active_high;
};

#if HAL_DRONESHOW_FIRMWARE_PROGRAMMER_ENABLED && defined(HAL_GPIO_PIN_ELRS_EN) && defined(HAL_GPIO_PIN_ELRS_IO) && defined(HAL_GPIO_PIN_OLED_EN) && defined(HAL_GPIO_PIN_OLED_IO)
#define DRONESHOW_FIRMWARE_HAS_TARGET_PINS 1
#else
#define DRONESHOW_FIRMWARE_HAS_TARGET_PINS 0
#endif

#if DRONESHOW_FIRMWARE_HAS_TARGET_PINS
static const TargetConfig targets[] {
    { Target::ELRS,   "elrs",   "/APM/UPDATE/elrs.bin",   "/APM/UPDATE/ELRS.BIN",   ELRS_SERIAL_INDEX, HAL_GPIO_PIN_ELRS_EN,  HAL_GPIO_PIN_ELRS_IO,  true,  true  },
    { Target::SCREEN, "screen", "/APM/UPDATE/screen.bin", "/APM/UPDATE/SCREEN.BIN", 2, HAL_GPIO_PIN_OLED_EN,  HAL_GPIO_PIN_OLED_IO,  false, false },
};
#endif

class Programmer {
public:
    bool start(Target target, bool skip_verify, uint8_t requester_sysid, uint8_t requester_compid);
    bool busy() const { return _busy; }

    void thread();

    AP_HAL::UARTDriver *loader_uart() const { return _uart; }
    const TargetConfig *loader_target() const { return _cfg; }
    void enter_program_mode();
    void enter_run_mode();

private:
    const TargetConfig *find_target(Target target) const;
    const char *firmware_path(const TargetConfig &cfg, struct stat &st) const;
    bool run();
    bool flash_from_file(uint32_t file_size);
    bool verify_file(uint32_t file_size);
    bool verify_screen_checksum(uint32_t file_size);
    bool finish_flash();
    void finish_target(bool ok);
    uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len) const;
    void set_en_level(bool high);
    void set_io_level(bool high);
    void report(MAV_SEVERITY severity, const char *fmt, ...) FMT_PRINTF(3, 4);
    void send_ack(MAV_RESULT result, uint8_t progress);
    uint8_t status_mask() const;
    void progress(const char *stage, uint32_t done, uint32_t total, uint8_t &next_pct);

    volatile bool _busy;
    Target _target;
    bool _skip_verify;
    bool _program_mode_entered = false;
    uint8_t _requester_sysid;
    uint8_t _requester_compid;
    const TargetConfig *_cfg;
    const char *_firmware_path;
    AP_HAL::UARTDriver *_uart;
    uint32_t _original_baud;
    bool _port_locked;
};

static Programmer programmer;
static uint32_t lease_at, install_at, completed_at;
static bool lease_active, install_pending, screen_programming, completed_ok;
static uint8_t lease_sysid, lease_compid;
static bool startup_pending, core_install_failed;
static volatile int8_t install_outcome;

static firmware_update::CoreDownloadLink download_link;
static uint32_t set_download_baud(uint32_t rate){
 auto* uart=hal.serial(2);if(!uart)return 0;
 const uint32_t previous=uart->get_baud_rate();uart->begin(rate);return previous;
}
static bool send_download_link(uint8_t op,uint32_t nonce){
 for(uint8_t i=0;i<gcs().num_gcs();++i){
  auto* link=gcs().chan(i);if(!link||link->get_uart()!=hal.serial(2))continue;
  const auto chan=link->get_chan();if(!HAVE_PAYLOAD_SPACE(chan,COMMAND_LONG))return false;
  mavlink_msg_command_long_send(chan,mavlink_system.sysid,firmware_update::Component,
   MAV_CMD_USER_1,0,op,nonce,0,0,0,0,0);return true;
 }
 return false;
}

static int32_t version_param(const char* name) {
 enum ap_var_type type;AP_Param* p=AP_Param::find(name,&type);
 if(!p)return 0;
 if(type==AP_PARAM_INT32)return ((AP_Int32*)p)->get();
 if(type==AP_PARAM_INT8)return ((AP_Int8*)p)->get();
 return 0;
}
static void save_version(const char* name,int32_t value) {
 enum ap_var_type type;AP_Param* p=AP_Param::find(name,&type);if(!p)return;
 if(type==AP_PARAM_INT32)((AP_Int32*)p)->set_and_save(value);
 else if(type==AP_PARAM_INT8)((AP_Int8*)p)->set_and_save(value);
}
static bool read_manifest(const char* path,firmware_update::Manifest& m,bool screen) {
 int fd=AP::FS().open(path,O_RDONLY);if(fd<0)return false;
 bool ok=AP::FS().read(fd,&m,sizeof(m))==sizeof(m);AP::FS().close(fd);
 return ok&&firmware_update::valid(m,screen);
}
static bool manifest_matches(const char* path,const firmware_update::Manifest& m) {
 struct stat st{};if(AP::FS().stat(path,&st)!=0 || uint32_t(st.st_size)!=m.size)return false;
 int fd=AP::FS().open(path,O_RDONLY);if(fd<0)return false;
 uint8_t buffer[512];uint32_t crc=0,count=0;int n;
 while((n=AP::FS().read(fd,buffer,sizeof(buffer)))>0){crc=firmware_update::crc32(crc,buffer,n);count+=n;}
 AP::FS().close(fd);return n==0&&count==m.size&&crc==m.crc;
}
static bool send_screen_command(uint8_t op) {
 for(uint8_t i=0;i<gcs().num_gcs();++i){
  GCS_MAVLINK* link=gcs().chan(i);
  if(!link || link->get_uart()!=hal.serial(2))continue;
  auto chan=link->get_chan();if(!HAVE_PAYLOAD_SPACE(chan,COMMAND_LONG))return false;
  mavlink_msg_command_long_send(chan,mavlink_system.sysid,firmware_update::Component,
   MAV_CMD_USER_1,0,op,version_param("SHOW_CORE_VER"),version_param("SHOW_SCR_VER"),
   version_param("SHOW_SCR_TYPE"),lease_active?1:0,install_pending?1:0,
   (busy()||install_pending||lease_active||startup_pending)?0:install_outcome);
  return true;
 }
 return false;
}
bool update_pending(){return download_link.phase!=firmware_update::CoreDownloadLink::Normal||busy()||startup_pending||install_pending||(lease_active && AP_HAL::millis()-lease_at<5000);}
MAV_RESULT update_command(const mavlink_command_int_t& packet,const mavlink_message_t& msg){
 using namespace firmware_update;
 if(AP::motors()->armed())return MAV_RESULT_DENIED;
 if(packet.param1==Check || packet.param1==InstallLatest){
  if(update_pending())return MAV_RESULT_TEMPORARILY_REJECTED;
  if(packet.param1==InstallLatest)install_outcome=0;
  return send_screen_command(uint8_t(packet.param1))?MAV_RESULT_ACCEPTED:MAV_RESULT_FAILED;
 }
 if(packet.param1==QueryVersions)return send_screen_command(Versions)?MAV_RESULT_ACCEPTED:MAV_RESULT_FAILED;
 // Staging/reboot commands must originate from this drone's screen component.
 if(msg.sysid!=mavlink_system.sysid || msg.compid!=Component)return MAV_RESULT_DENIED;
 if(packet.param1==FastRequest||packet.param1==FastProbe){
  const float nonce=packet.param2;
  if(!isfinite(nonce)||nonce<=0||nonce>MaxVersion||nonce!=uint32_t(nonce))return MAV_RESULT_DENIED;
  const bool permitted=hal.serial(2)&&lease_active&&AP_HAL::millis()-lease_at<5000&&!busy()&&!install_pending;
  return download_link.receive(uint8_t(packet.param1),uint32_t(nonce),AP_HAL::millis(),permitted,send_download_link)?MAV_RESULT_ACCEPTED:MAV_RESULT_TEMPORARILY_REJECTED;
 }
 if(packet.param1==Lease){
  if(busy()||install_pending)return MAV_RESULT_TEMPORARILY_REJECTED;
  lease_sysid=msg.sysid;lease_compid=msg.compid;lease_at=AP_HAL::millis();lease_active=true;
  send_screen_command(Versions);return MAV_RESULT_ACCEPTED;
 }
 if(packet.param1==Release){lease_active=false;return MAV_RESULT_ACCEPTED;}
 if(packet.param1==Install){
  if(!lease_active||AP_HAL::millis()-lease_at>=5000||msg.sysid!=lease_sysid||msg.compid!=lease_compid)return MAV_RESULT_DENIED;
  struct stat st{};Manifest m;
  bool screen=read_manifest(ScreenMeta,m,true)&&AP::FS().stat(ScreenPath,&st)==0&&uint32_t(st.st_size)==m.size;
  bool core=read_manifest(CoreMeta,m,false)&&AP::FS().stat(CorePath,&st)==0&&uint32_t(st.st_size)==m.size;
  if(!screen&&!core)return MAV_RESULT_FAILED;
  install_at=AP_HAL::millis();install_pending=true;send_screen_command(Versions);return MAV_RESULT_ACCEPTED;
 }
 return MAV_RESULT_UNSUPPORTED;
}
void service_updates(){
 download_link.tick(AP_HAL::millis(),lease_active&&AP_HAL::millis()-lease_at<5000&&!busy()&&!install_pending&&!AP::motors()->armed(),set_download_baud);
 static bool startup_checked=false, startup_scanned=false;
 if(!startup_scanned){
  struct stat pending{};
  startup_pending=AP::FS().stat(firmware_update::ScreenPath,&pending)==0&&pending.st_size>0;
  startup_scanned=true;
 }
 if(lease_active && AP_HAL::millis()-lease_at>=5000)lease_active=false;
 if(install_pending && AP_HAL::millis()-install_at>=500){
  if(!AP::motors()->armed())hal.scheduler->reboot(false);
  install_pending=false;
 }
 if(startup_checked||AP_HAL::millis()<3000||AP::motors()->armed()||busy()||install_pending||lease_active)return;
 startup_checked=true;
 firmware_update::Manifest m;
 if(read_manifest("/APM/UPDATE/core.installed",m,false)){
  save_version("SHOW_CORE_VER",m.version);AP::FS().unlink("/APM/UPDATE/core.installed");install_outcome=1;
 }
 struct stat st{};
 core_install_failed=AP::FS().stat(firmware_update::CoreMeta,&st)==0 ||
  AP::FS().stat(firmware_update::CorePath,&st)==0 ||
  AP::FS().stat("/APM/UPDATE/ardupilot-verify.abin",&st)==0 ||
  AP::FS().stat("/APM/UPDATE/ardupilot-flash.abin",&st)==0;
 if(core_install_failed)install_outcome=-1;
 if(AP::FS().stat(firmware_update::ScreenPath,&st)==0 && st.st_size>0){
  if(!start(Target::SCREEN,false,0,0))install_outcome=-1;
 }
 startup_pending=false;
}
bool update_led(uint8_t& red,uint8_t& green,uint8_t& blue){
 if(screen_programming||startup_pending||install_pending||
    (lease_active&&AP_HAL::millis()-lease_at<5000)){
  uint32_t phase=AP_HAL::millis()%4000;
  uint8_t intensity=2+((phase<2000?phase:4000-phase)*158/2000);
  red=green=0;blue=intensity;return true;
 }
 uint32_t age=AP_HAL::millis()-completed_at;
 if(completed_ok && age<800){red=blue=0;green=(age<200||(age>=400&&age<600))?255:0;return true;}
 return false;
}


bool start(Target target, bool skip_verify, uint8_t requester_sysid, uint8_t requester_compid)
{
    return programmer.start(target, skip_verify, requester_sysid, requester_compid);
}

bool busy()
{
    return programmer.busy();
}

bool Programmer::start(Target target, bool skip_verify, uint8_t requester_sysid, uint8_t requester_compid)
{
#if DRONESHOW_FIRMWARE_HAS_TARGET_PINS
    if (_busy || download_link.phase != firmware_update::CoreDownloadLink::Normal) {
        return false;
    }

    if (find_target(target) == nullptr) {
        return false;
    }

    _program_mode_entered = false;
    _target = target;
    _skip_verify = skip_verify;
    _requester_sysid = requester_sysid;
    _requester_compid = requester_compid;
    _busy = true;
    screen_programming = target == Target::SCREEN;
    if(screen_programming)install_outcome=0;
    completed_ok = false;

    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&Programmer::thread, void),
                                      "dsfw", 8192, AP_HAL::Scheduler::PRIORITY_IO, 0)) {
        _busy = false;
        screen_programming = false;
        return false;
    }
    return true;
#else
    return false;
#endif
}

void Programmer::thread()
{
    const bool ok = run();
    send_ack(ok ? MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED, ok ? 100 : 0);
    report(ok ? MAV_SEVERITY_NOTICE : MAV_SEVERITY_ERROR,
           "FWPROG: %s %s", _cfg != nullptr ? _cfg->name : "target", ok ? "success" : "failed");
    if (ok && _target == Target::SCREEN && _firmware_path != nullptr) {
        firmware_update::Manifest m;
        if(read_manifest(firmware_update::ScreenMeta,m,true)) {
            save_version("SHOW_SCR_VER",m.version);save_version("SHOW_SCR_TYPE",m.variant);
        }
        if(AP::FS().unlink(_firmware_path)!=0)report(MAV_SEVERITY_ERROR,"FWPROG: delete failed");
        else AP::FS().unlink(firmware_update::ScreenMeta);
    }
    finish_target(ok);
    if(_target==Target::SCREEN)install_outcome=(ok&&!core_install_failed)?1:-1;
    screen_programming=false;completed_ok=ok && _target==Target::SCREEN;completed_at=AP_HAL::millis();
    if(_uart!=nullptr && _port_locked) {
        _uart->begin_locked(_original_baud,2048,2048,UART_KEY);
        _uart->lock_port(0,0);_port_locked=false;
    }
    _uart = nullptr;
    _cfg = nullptr;
    _firmware_path = nullptr;
    _busy = false;
}

const TargetConfig *Programmer::find_target(Target target) const
{
#if DRONESHOW_FIRMWARE_HAS_TARGET_PINS
    for (const auto &cfg : targets) {
        if (cfg.target == target) {
            return &cfg;
        }
    }
#endif
    return nullptr;
}

const char *Programmer::firmware_path(const TargetConfig &cfg, struct stat &st) const
{
    if (AP::FS().stat(cfg.path, &st) == 0 && st.st_size > 0) {
        return cfg.path;
    }
    if (AP::FS().stat(cfg.alternate_path, &st) == 0 && st.st_size > 0) {
        return cfg.alternate_path;
    }
    return nullptr;
}

bool Programmer::run()
{
    struct stat st {};

    _cfg = find_target(_target);
    if (_cfg == nullptr) {
        report(MAV_SEVERITY_ERROR, "FWPROG: invalid target");
        return false;
    }

    _firmware_path = firmware_path(*_cfg, st);
    if (_firmware_path == nullptr) {
        report(MAV_SEVERITY_ERROR, "FWPROG: missing %s", _cfg->path);
        return false;
    }

    if(_target==Target::SCREEN) {
        firmware_update::Manifest m;
        struct stat meta_stat{};
        if(AP::FS().stat(firmware_update::ScreenMeta,&meta_stat)==0 &&
           (!read_manifest(firmware_update::ScreenMeta,m,true)||!manifest_matches(_firmware_path,m))) {
            report(MAV_SEVERITY_ERROR,"FWPROG: screen integrity failure");return false;
        }
        if(st.st_size<256 || st.st_size>4*1024*1024) return false;
    }
    _uart = hal.serial(_cfg->serial_index);
    if (_uart == nullptr) {
        report(MAV_SEVERITY_ERROR, "FWPROG: serial%u unavailable", unsigned(_cfg->serial_index));
        return false;
    }

    report(MAV_SEVERITY_NOTICE, "FWPROG: %s start %ld bytes", _cfg->name, long(st.st_size));
    send_ack(MAV_RESULT_IN_PROGRESS, 1);

    _original_baud=_uart->get_baud_rate();
    if(!_uart->lock_port(UART_KEY,UART_KEY))return false;
    _port_locked=true;
    _uart->begin_locked(115200,2048,2048,UART_KEY);
    _uart->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
    { uint8_t discarded; while(_uart->read_locked(&discarded,1,UART_KEY)==1) {} }
    esp_stub_set_running(false);

    if (!flash_from_file(uint32_t(st.st_size))) {
        return false;
    }

    if (!_skip_verify && !verify_file(uint32_t(st.st_size))) {
        return false;
    }

    return finish_flash();
}

/* ESP32-S3 register layout verified against ESP-IDF soc/gpio_reg.h,
 * io_mux_reg.h and reg_base.h. Used for both screen (v1) and screenv2 programming commands.
 * ROM register writes work while the application is stopped for flashing.
 * This cannot protect the interval before ROM sync or prove rail voltage. */
static esp_loader_error_t screen_gpio_low(uint32_t pin)
{
  const uint32_t gpio_base = 0x60004000U;
  const uint32_t iomux = 0x60009004U + pin * 4U;
  const uint32_t bit = 1UL << (pin % 32U);
  const uint32_t out_clear = gpio_base + ((pin < 32U) ? 0x0CU : 0x18U);
  const uint32_t enable_set = gpio_base + ((pin < 32U) ? 0x24U : 0x30U);
  uint32_t mux;
  esp_loader_error_t err;

  /* Load LOW before enabling output. Matrix signal 256 = GPIO_OUT,
   * OEN_SEL bit 10 = GPIO_ENABLE, both inversion bits clear. */
  err = esp_loader_write_register(out_clear, bit);
  if (err != ESP_LOADER_SUCCESS) return err;
  err = esp_loader_write_register(gpio_base + 0x554U + pin * 4U, 0x500U);
  if (err != ESP_LOADER_SUCCESS) return err;
  err = esp_loader_read_register(iomux, &mux);
  if (err != ESP_LOADER_SUCCESS) return err;
  /* GPIO function 1, input enabled for readback, pulldown, no pullup.
   * Clear sleep-select so the active GPIO configuration takes effect. */
  mux = (mux & ~((7U << 12) | (1U << 8) | (1U << 1))) |
        (1U << 12) | (1U << 9) | (1U << 7);
  err = esp_loader_write_register(iomux, mux);
  if (err != ESP_LOADER_SUCCESS) return err;
  return esp_loader_write_register(enable_set, bit);
}

static esp_loader_error_t screen_power_off(void)
{
  uint32_t value;
  esp_loader_error_t err;
  if (esp_loader_get_target() != ESP32S3_CHIP)
    return ESP_LOADER_ERROR_UNSUPPORTED_CHIP;

  /* Assert panel reset, stop SWIRE, then turn off the active-high supply. */
  const uint32_t pins[] = {7U, 9U, 40U};
  for (uint32_t i = 0U; i < 3U; ++i)
  {
    err = screen_gpio_low(pins[i]);
    if (err != ESP_LOADER_SUCCESS) return err;
  }
  hal.scheduler->delay(120U);
  err = esp_loader_read_register(0x60004040U, &value); /* GPIO_IN1 */
  if (err != ESP_LOADER_SUCCESS) return err;
  if ((value & (1U << 8)) != 0U) return ESP_LOADER_ERROR_FAIL;
  return ESP_LOADER_SUCCESS;
}

bool Programmer::flash_from_file(uint32_t file_size)
{
    esp_loader_connect_args_t connect_args = ESP_LOADER_CONNECT_DEFAULT();
    connect_args.sync_timeout = 2000;
    connect_args.trials = 10;

    esp_loader_error_t err = esp_loader_connect(&connect_args);
    if (err != ESP_LOADER_SUCCESS) {
        report(MAV_SEVERITY_ERROR, "FWPROG: %s connect failed %d", _cfg->name, int(err));
        return false;
    }

    uint32_t capacity = 0;
    if (_target == Target::SCREEN) {
        err = screen_power_off();
        if (err != ESP_LOADER_SUCCESS) {
            report(MAV_SEVERITY_ERROR, "FWPROG: panel power off failed %d", int(err));
            return false;
        }
        report(MAV_SEVERITY_INFO, "FWPROG: GPIO40 LOW; panel power disabled");
        for (unsigned attempt = 0; attempt < 3; ++attempt) {
            err = esp_loader_flash_detect_size(&capacity);
            if (err == ESP_LOADER_SUCCESS) break;
            hal.scheduler->delay(50);
        }
        if (err != ESP_LOADER_SUCCESS) {
            if (esp_loader_get_target() != ESP32S3_CHIP) {
                report(MAV_SEVERITY_ERROR,"FWPROG: flash capacity unknown %d",int(err));return false;
            }
            // Screen PCB: confirmed W25Q128JVPIQ, not the library's 2 MiB default.
            capacity = 16U * 1024U * 1024U;
            err = esp_loader_set_flash_size(capacity);
            report(MAV_SEVERITY_WARNING,"FWPROG: using board flash 16MiB");
            if (err != ESP_LOADER_SUCCESS) return false;
        }
        report(MAV_SEVERITY_INFO,"FWPROG: flash %lu image %lu",(unsigned long)capacity,(unsigned long)file_size);
        if (file_size > capacity || capacity-file_size < ((4U-(file_size&3U))&3U)) {
            report(MAV_SEVERITY_ERROR,"FWPROG: image exceeds flash");return false;
        }
    }

    if (_target == Target::SCREEN) {
        const uint32_t rates[] = {460800U, 230400U};
        uint32_t selected = 115200;
        for (const uint32_t rate : rates) {
            err = esp_loader_change_transmission_rate_verified(rate);
            if (err == ESP_LOADER_SUCCESS) { selected = rate; break; }
            report(MAV_SEVERITY_WARNING, "FWPROG: fast link failed; reconnecting");
            err = loader_port_change_transmission_rate(115200);
            if (err == ESP_LOADER_SUCCESS) err = esp_loader_connect(&connect_args);
            if (err != ESP_LOADER_SUCCESS) return false;
            // ROM reset also clears GPIO configuration. Disable the panel again
            // before capacity setup, baud changes, or any flash operation.
            err = screen_power_off();
            if (err != ESP_LOADER_SUCCESS) {
                report(MAV_SEVERITY_ERROR, "FWPROG: panel power off failed %d", int(err));
                return false;
            }
            // Reconnection clears the cache; restore this session's validated capacity.
            err = esp_loader_set_flash_size(capacity);
            if (err != ESP_LOADER_SUCCESS) return false;
        }
        report(MAV_SEVERITY_INFO, "FWPROG: verified screen baud %lu", (unsigned long)selected);
    } else {
        err = esp_loader_change_transmission_rate(PROGRAM_BAUD);
        if (err == ESP_LOADER_SUCCESS) {
            err = loader_port_change_transmission_rate(PROGRAM_BAUD);
        }
        if (err != ESP_LOADER_SUCCESS) {
            report(MAV_SEVERITY_ERROR, "FWPROG: %s baud failed %d", _cfg->name, int(err));
            return false;
        }
    }

    const uint32_t aligned_size = (file_size + 3U) & ~3U;
    err = esp_loader_flash_start(0, aligned_size, CHUNK_SIZE);
    if (err != ESP_LOADER_SUCCESS) {
        report(MAV_SEVERITY_ERROR, "FWPROG: %s flash start failed %d", _cfg->name, int(err));
        return false;
    }

    int fd = AP::FS().open(_firmware_path, O_RDONLY);
    if (fd < 0) {
        report(MAV_SEVERITY_ERROR, "FWPROG: open failed %s", _firmware_path);
        return false;
    }

    uint32_t remaining = file_size;
    uint32_t written = 0;
    uint8_t next_pct = 10;

    while (remaining > 0) {
        const uint32_t to_read = MIN(remaining, uint32_t(sizeof(file_chunk)));
        uint32_t to_write = to_read;
        const int32_t got = AP::FS().read(fd, file_chunk, to_read);
        if (got != int32_t(to_read)) {
            AP::FS().close(fd);
            report(MAV_SEVERITY_ERROR, "FWPROG: read failed at %lu", (unsigned long)written);
            return false;
        }
        if (remaining == to_read && (to_write & 3U) != 0) {
            const uint32_t pad = 4U - (to_write & 3U);
            memset(&file_chunk[to_write], 0xFF, pad);
            to_write += pad;
        }
        err = esp_loader_flash_write(file_chunk, to_write);
        if (err != ESP_LOADER_SUCCESS) {
            AP::FS().close(fd);
            report(MAV_SEVERITY_ERROR, "FWPROG: write failed %d", int(err));
            return false;
        }

        written += to_read;
        remaining -= to_read;
        progress("write", written, file_size, next_pct);
    }

    AP::FS().close(fd);

    return true;
}

bool Programmer::verify_screen_checksum(uint32_t file_size)
{
    // Hash the SD image independently, then ask ROM to hash actual flash.
    // Compare exactly the file bytes; transport padding is not part of the image.
    int fd = AP::FS().open(_firmware_path, O_RDONLY);
    if (fd < 0) {
        report(MAV_SEVERITY_ERROR, "FWPROG: checksum file open failed");
        return false;
    }
    MD5Context context;
    MD5Init(&context);
    uint32_t remaining = file_size;
    while (remaining > 0) {
        const uint32_t count = MIN(remaining, uint32_t(sizeof(file_chunk)));
        if (AP::FS().read(fd, file_chunk, count) != int32_t(count)) {
            AP::FS().close(fd);
            report(MAV_SEVERITY_ERROR, "FWPROG: checksum file read failed");
            return false;
        }
        MD5Update(&context, file_chunk, count);
        remaining -= count;
    }
    uint8_t extra;
    const int32_t tail = AP::FS().read(fd, &extra, 1);
    const int close_result = AP::FS().close(fd);
    if (tail != 0 || close_result != 0) {
        report(MAV_SEVERITY_ERROR, "FWPROG: checksum file changed or SD error");
        return false;
    }
    uint8_t digest[16], hex[33] = {};
    MD5Final(digest, &context);
    static const char digits[] = "0123456789abcdef";
    for (unsigned i = 0; i < sizeof(digest); ++i) {
        hex[2*i] = digits[digest[i] >> 4];
        hex[2*i+1] = digits[digest[i] & 15];
    }
    report(MAV_SEVERITY_INFO, "FWPROG: verifying screen flash checksum");
    const esp_loader_error_t err = esp_loader_flash_verify_known_md5(0, file_size, hex);
    if (err != ESP_LOADER_SUCCESS) {
        // Timeout, malformed response and mismatch all fail closed. Do not boot
        // the image or delete its recovery files unless verification succeeded.
        report(MAV_SEVERITY_ERROR, "FWPROG: screen checksum failed %d", int(err));
        return false;
    }
    report(MAV_SEVERITY_NOTICE, "FWPROG: screen flash checksum verified");
    return true;
}

bool Programmer::verify_file(uint32_t file_size)
{
    if (_target == Target::SCREEN) return verify_screen_checksum(file_size);
    int fd = AP::FS().open(_firmware_path, O_RDONLY);
    if (fd < 0) {
        report(MAV_SEVERITY_ERROR, "FWPROG: verify open failed");
        return false;
    }

    uint32_t file_crc = 0xFFFFFFFFU;
    uint32_t flash_crc = 0xFFFFFFFFU;
    uint32_t addr = 0;
    uint32_t remaining = file_size;
    uint32_t done = 0;
    uint8_t next_pct = 10;

    while (remaining > 0) {
        const uint32_t to_read = MIN(remaining, uint32_t(sizeof(file_chunk)));
        const int32_t got = AP::FS().read(fd, file_chunk, to_read);
        if (got != int32_t(to_read)) {
            AP::FS().close(fd);
            report(MAV_SEVERITY_ERROR, "FWPROG: verify file read failed");
            return false;
        }
        file_crc = crc32_update(file_crc, file_chunk, to_read);

        const esp_loader_error_t err = esp_loader_flash_read(flash_chunk, addr, to_read);
        if (err != ESP_LOADER_SUCCESS) {
            AP::FS().close(fd);
            report(MAV_SEVERITY_ERROR, "FWPROG: verify read failed %d", int(err));
            return false;
        }
        flash_crc = crc32_update(flash_crc, flash_chunk, to_read);

        addr += to_read;
        done += to_read;
        remaining -= to_read;
        progress("verify", done, file_size, next_pct);
    }

    AP::FS().close(fd);
    file_crc ^= 0xFFFFFFFFU;
    flash_crc ^= 0xFFFFFFFFU;
    if (file_crc != flash_crc) {
        report(MAV_SEVERITY_ERROR, "FWPROG: verify mismatch %08lx/%08lx",
               (unsigned long)file_crc, (unsigned long)flash_crc);
        return false;
    }
    report(MAV_SEVERITY_NOTICE, "FWPROG: verify ok %08lx", (unsigned long)file_crc);
    return true;
}

bool Programmer::finish_flash()
{
    esp_loader_error_t err = esp_loader_flash_finish(false);
    if (err == ESP_LOADER_ERROR_INVALID_RESPONSE) {
        report(MAV_SEVERITY_INFO, "FWPROG: finish ack missing, continuing");
        err = ESP_LOADER_SUCCESS;
    }
    if (err != ESP_LOADER_SUCCESS) {
        report(MAV_SEVERITY_ERROR, "FWPROG: finish failed %d", int(err));
        return false;
    }
    return true;
}

uint32_t Programmer::crc32_update(uint32_t crc, const uint8_t *data, uint32_t len) const
{
    while (len-- > 0) {
        crc ^= *data++;
        for (uint8_t i = 0; i < 8; i++) {
            if ((crc & 1U) != 0) {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

void Programmer::set_en_level(bool high)
{
#if DRONESHOW_FIRMWARE_HAS_TARGET_PINS
    palWriteLine(_cfg->en_line, high == _cfg->en_active_high ? PAL_HIGH : PAL_LOW);
#endif
}

void Programmer::set_io_level(bool high)
{
#if DRONESHOW_FIRMWARE_HAS_TARGET_PINS
    palWriteLine(_cfg->io_line, high == _cfg->io_active_high ? PAL_HIGH : PAL_LOW);
#endif
}

void Programmer::enter_program_mode()
{
    _program_mode_entered = true;
    const uint32_t en_hold_ms = (_cfg != nullptr && _cfg->target == Target::SCREEN) ? 3000 : 1000;
    set_io_level(false);
    hal.scheduler->delay(10);
    set_en_level(false);
    hal.scheduler->delay(en_hold_ms);
    set_en_level(true);
    hal.scheduler->delay(100);
    if (_uart != nullptr) {
        { uint8_t discarded; while(_uart->read_locked(&discarded,1,UART_KEY)==1) {} }
    }
}

void Programmer::finish_target(bool ok)
{
    if (_cfg == nullptr || !_program_mode_entered) return;
    if (_target == Target::SCREEN && !ok) {
        // Match STM32Flash: never boot an incomplete image or re-enable the panel.
        set_en_level(false);
        report(MAV_SEVERITY_ERROR, "FWPROG: screen held in reset after failure");
        return;
    }
    enter_run_mode();
}

void Programmer::enter_run_mode()
{
    set_io_level(true);
    hal.scheduler->delay(10);
    set_en_level(false);
    hal.scheduler->delay(1000);
    set_en_level(true);
    hal.scheduler->delay(100);
}

uint8_t Programmer::status_mask() const
{
    uint8_t mask = gcs().statustext_send_channel_mask();
    if (_uart == nullptr) {
        return mask;
    }
    for (uint8_t i = 0; i < gcs().num_gcs(); i++) {
        GCS_MAVLINK *link = gcs().chan(i);
        if (link != nullptr && link->get_uart() == _uart) {
            mask &= ~(1U << i);
        }
    }
    return mask;
}

void Programmer::report(MAV_SEVERITY severity, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    gcs().send_textv(severity, fmt, args, status_mask());
    va_end(args);
}

void Programmer::send_ack(MAV_RESULT result, uint8_t progress_pct)
{
    const uint8_t mask = status_mask();
    for (uint8_t i = 0; i < gcs().num_gcs(); i++) {
        if ((mask & (1U << i)) == 0) {
            continue;
        }
        GCS_MAVLINK *link = gcs().chan(i);
        if (link == nullptr) {
            continue;
        }
        const mavlink_channel_t chan = link->get_chan();
        if (HAVE_PAYLOAD_SPACE(chan, COMMAND_ACK)) {
            mavlink_msg_command_ack_send(chan, PROGRAM_COMMAND, result, progress_pct, 0,
                                         _requester_sysid, _requester_compid);
        }
    }
}

void Programmer::progress(const char *stage, uint32_t done, uint32_t total, uint8_t &next_pct)
{
    if (total == 0) {
        return;
    }
    const uint8_t pct = MIN((done * 100U) / total, 100U);
    while (next_pct <= 100 && pct >= next_pct) {
        report(MAV_SEVERITY_INFO, "FWPROG: %s %s %u%%", _cfg->name, stage, unsigned(next_pct));
        send_ack(MAV_RESULT_IN_PROGRESS, next_pct);
        next_pct += 10;
    }
}

} // namespace DroneShowFirmware

extern "C" {

esp_loader_error_t loader_port_write(const uint8_t *data, uint16_t size, uint32_t timeout)
{
    AP_HAL::UARTDriver *uart = DroneShowFirmware::programmer.loader_uart();
    if (uart == nullptr || data == nullptr || size == 0) {
        return ESP_LOADER_ERROR_FAIL;
    }
    const uint32_t start = AP_HAL::millis();
    uint16_t sent = 0;
    while (sent < size) {
        const size_t n = uart->write_locked(&data[sent], size - sent, DroneShowFirmware::UART_KEY);
        sent += n;
        if (sent >= size) {
            return ESP_LOADER_SUCCESS;
        }
        if (AP_HAL::millis() - start >= timeout) {
            return ESP_LOADER_ERROR_TIMEOUT;
        }
        hal.scheduler->delay(1);
    }
    return ESP_LOADER_SUCCESS;
}

esp_loader_error_t loader_port_read(uint8_t *data, uint16_t size, uint32_t timeout)
{
    AP_HAL::UARTDriver *uart = DroneShowFirmware::programmer.loader_uart();
    if (uart == nullptr || data == nullptr || size == 0) {
        return ESP_LOADER_ERROR_FAIL;
    }
    const uint32_t start = AP_HAL::millis();
    uint16_t got = 0;
    while (got < size) {
        uint8_t b;
        if (uart->read_locked(&b,1,DroneShowFirmware::UART_KEY)==1) {
            data[got++] = b;
            continue;
        }
        if (AP_HAL::millis() - start >= timeout) {
            return ESP_LOADER_ERROR_TIMEOUT;
        }
        hal.scheduler->delay(1);
    }
    return ESP_LOADER_SUCCESS;
}

esp_loader_error_t loader_port_change_transmission_rate(uint32_t transmission_rate)
{
    AP_HAL::UARTDriver *uart = DroneShowFirmware::programmer.loader_uart();
    if (uart == nullptr) {
        return ESP_LOADER_ERROR_FAIL;
    }
    uart->begin_locked(transmission_rate, 2048, 2048, DroneShowFirmware::UART_KEY);
    hal.scheduler->delay(20);
    { uint8_t discarded; while(uart->read_locked(&discarded,1,DroneShowFirmware::UART_KEY)==1) {} }
    return ESP_LOADER_SUCCESS;
}

void loader_port_enter_bootloader(void)
{
    DroneShowFirmware::programmer.enter_program_mode();
}

void loader_port_reset_target(void)
{
    DroneShowFirmware::programmer.enter_run_mode();
}

void loader_port_delay_ms(uint32_t ms)
{
    hal.scheduler->delay(ms);
}

static uint32_t timer_end_ms;

void loader_port_start_timer(uint32_t ms)
{
    timer_end_ms = AP_HAL::millis() + ms;
}

uint32_t loader_port_remaining_time(void)
{
    const uint32_t now = AP_HAL::millis();
    return now >= timer_end_ms ? 0 : timer_end_ms - now;
}

void loader_port_debug_print(const char *str)
{
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "FWPROG: %s", str);
}

}
