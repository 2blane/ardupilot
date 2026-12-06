#include "AC_DroneShowManager.h"
#include <AP_AHRS/AP_AHRS.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_ESC_Telem/AP_ESC_Telem.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>

void AC_DroneShowManager::_update_health()
{
    const uint32_t now=AP_HAL::millis();
    float vibe=0, error=0; uint32_t mask=0; bool vibe_ok=false, esc_ok=false;
    const auto &ins=AP::ins();
    for(uint8_t i=0;i<MIN(ins.get_accel_count(),INS_VIBRATION_CHECK_INSTANCES);++i){
        if(ins.use_accel(i) && ins.get_accel_health(i)){
            const Vector3f v=ins.get_vibration_levels(i);
            if(!v.is_nan() && !v.is_inf()) {vibe=MAX(vibe,MAX(v.x,MAX(v.y,v.z)));vibe_ok=true;}
        }
    }
#if HAL_WITH_ESC_TELEM
    const auto *esc=AP_ESC_Telem::get_singleton();
    if(esc)esc_ok=esc->get_max_error_rate(error,mask);
#endif
    _vibe_warning.update(vibe,vibe_ok,_params.vibration_warning_threshold,now);
    _esc_warning.update(error,esc_ok,_params.esc_warning_threshold,now);
    if(_health_updated_ms && now-_health_updated_ms<1000)return;
    _health_updated_ms=now;
    Vector3f wind; float speed=NAN, direction=NAN;
    const bool wind_ok=AP::ahrs().wind_estimate(wind) && !wind.is_nan() && !wind.is_inf();
    if(wind_ok){speed=wind.xy().length();direction=wrap_360(degrees(atan2f(-wind.y,-wind.x)));}
    const uint8_t flags=(vibe_ok?1:0)|(wind_ok?2:0)|(esc_ok?4:0)|(_vibe_warning.active?8:0)|(_esc_warning.active?16:0);
    memset(_health_packet,0,sizeof(_health_packet));_health_packet[0]=1;_health_packet[1]=flags;
    auto put=[&](uint8_t offset,float v){const uint16_t n=uint16_t(constrain_float(v*100,0,65535));_health_packet[offset]=n;_health_packet[offset+1]=n>>8;};
    put(2,vibe_ok?vibe:0);put(4,wind_ok?speed:0);put(6,wind_ok?direction:0);put(8,esc_ok?error:0);
    for(uint8_t i=0;i<4;++i)_health_packet[10+i]=mask>>(8*i);
    _health_packet[15]=0xA5; // Nonzero trailer survives MAVLink2 zero truncation.
#if HAL_LOGGING_ENABLED
    // Included in normal SD flight logs; unavailable sources are NaN plus validity flags.
    AP::logger().Write("SHLT","TimeUS,Vibe,Wind,Dir,EscErr,EscMask,Flags","QffffIB",
        AP_HAL::micros64(),double(vibe_ok?vibe:NAN),double(speed),double(direction),
        double(esc_ok?error:NAN),mask,flags);
#endif
}

void AC_DroneShowManager::_send_health(mavlink_channel_t chan) const
{
    const uint32_t now=AP_HAL::millis();
    if(unsigned(chan)>=MAVLINK_COMM_NUM_BUFFERS || !_health_updated_ms ||
        (_health_sent_ms[chan] && now-_health_sent_ms[chan]<1000) || !HAVE_PAYLOAD_SPACE(chan,DATA16))return;
    mavlink_msg_data16_send(chan,0x5d,16,_health_packet);
    _health_sent_ms[chan]=now;
}
