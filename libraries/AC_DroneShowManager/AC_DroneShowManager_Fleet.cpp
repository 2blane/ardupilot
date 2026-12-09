#include "AC_DroneShowManager.h"
#include "StarboundFleet.h"
#include "ElrsFirmwareVersion.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Motors/AP_Motors.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Compass/AP_Compass.h>
extern const AP_HAL::HAL& hal;

bool AC_DroneShowManager::handle_fleet_envelope(const mavlink_message_t& msg, mavlink_message_t& inner)
{
    if (msg.msgid != MAVLINK_MSG_ID_DATA96) return false;
    mavlink_data96_t packet{};
    mavlink_msg_data96_decode(&msg,&packet);
    if(packet.type != StarboundFleet::EnvelopeType) return false;
    inner.msgid=0;
    if(!StarboundFleet::valid(packet.data,packet.len))return true;
    uint8_t uid[18]{};uint8_t size=sizeof(uid);
    if(!hal.util->get_system_id_unformatted(uid,size) || StarboundFleet::zero(uid,sizeof(uid)))return true;
    const uint16_t id=uint16_t(_params.fleet_id.get());
    const auto *p=packet.data;
    if(!StarboundFleet::matches(p,uid,id))return true;
    if(p[1]==StarboundFleet::Assign){
        if(AP::motors()->armed())return true;
        const uint16_t assigned=StarboundFleet::read16(p+2);
        // A controller restart must not silently reassign a previously provisioned drone.
        if(_params.fleet_id.get()!=0 && id!=assigned)return true;
        if(id!=assigned){_params.fleet_id.set_and_save(assigned);_fleet_elrs_id=0;}
        return true;
    }
    // Preserve original sender and component targeting. Only the system target
    // changes: the fleet address selected this physical drone already.
    inner.sysid=msg.sysid;inner.compid=msg.compid;
    inner.msgid=p[22];inner.len=p[23];
    memcpy(_MAV_PAYLOAD_NON_CONST(&inner),p+24,inner.len);
    uint8_t *payload=reinterpret_cast<uint8_t*>(_MAV_PAYLOAD_NON_CONST(&inner));
    if(inner.msgid==MAVLINK_MSG_ID_COMMAND_LONG || inner.msgid==MAVLINK_MSG_ID_COMMAND_INT){
        if(payload[31]!=0 && payload[31]!=MAV_COMP_ID_AUTOPILOT1){inner.msgid=0;return true;}
        payload[30]=mavlink_system.sysid;
    }else if(inner.msgid==MAVLINK_MSG_ID_LED_CONTROL){
        if(payload[1]!=0 && payload[1]!=MAV_COMP_ID_AUTOPILOT1){inner.msgid=0;return true;}
        payload[0]=mavlink_system.sysid;
    }
    return true;
}

void AC_DroneShowManager::handle_fleet_ack(const mavlink_message_t& msg)
{
    // The caller only admits this handler from the receiver's physical UART.
    if(msg.compid!=240 || msg.sysid!=mavlink_system.sysid)return;
    if(msg.msgid==MAVLINK_MSG_ID_DATA32){
        mavlink_data32_t packet{};mavlink_msg_data32_decode(&msg,&packet);
        if(packet.type==ElrsFirmwareVersion::Type && ElrsFirmwareVersion::valid(packet.data,packet.len)){
            memcpy(_elrs_firmware,packet.data,sizeof(_elrs_firmware));_elrs_firmware_at=AP_HAL::millis();
        }
        return;
    }
    if(msg.msgid!=MAVLINK_MSG_ID_DATA16)return;
    mavlink_data16_t packet{};mavlink_msg_data16_decode(&msg,&packet);
    if(packet.type!=StarboundFleet::AckType || packet.len!=4 || packet.data[0]!=1 || packet.data[3]!=0xa5)return;
    _fleet_elrs_id=StarboundFleet::read16(packet.data+1);
    _fleet_elrs_ack_ms=AP_HAL::millis();
}

void AC_DroneShowManager::_send_fleet(mavlink_channel_t chan) const
{
    const uint32_t now=AP_HAL::millis();
    if(unsigned(chan)>=MAVLINK_COMM_NUM_BUFFERS || (_fleet_sent_ms[chan] && now-_fleet_sent_ms[chan]<1000) || !HAVE_PAYLOAD_SPACE(chan,DATA32))return;
    uint8_t p[32]{};uint8_t size=18;
    if(!hal.util->get_system_id_unformatted(p+2,size))return;
    p[0]=1;const uint16_t id=uint16_t(_params.fleet_id.get());
    p[1]=(id?1:0) | ((id && _fleet_elrs_id==id && _fleet_elrs_ack_ms && now-_fleet_elrs_ack_ms<5000)?2:0);
    StarboundFleet::put16(p+20,id);p[22]=mavlink_system.sysid;p[31]=0xa5;
    // Extension v1: complete RTCM messages received in the last five seconds.
    // Physical UART matching avoids assuming MAVLink channel numbering.
    p[23]=1;
    StarboundFleet::put16(p+24,0xffff);
    StarboundFleet::put16(p+26,0xffff);
    for (uint8_t i=0;i<gcs().num_gcs();i++) {
        auto *link=gcs().chan(i);
        if (!link) continue;
        const int16_t count=link->rtcm_message_counter().get_count();
        if (hal.serial(2) && link->get_uart()==hal.serial(2))
            StarboundFleet::put16(p+24,uint16_t(count));
        if (hal.serial(4) && link->get_uart()==hal.serial(4))
            StarboundFleet::put16(p+26,uint16_t(count));
    }
    // Startup readiness is independent of passing every arming check.
    // A missing GPS fix or a genuine calibration fault must remain visible later.
    p[28]=1;
    p[29]=(gcs().vehicle_initialised() && AP::ahrs().initialised() &&
           !AP::ins().calibrating() && !AP::compass().is_calibrating())?1:0;
    p[30]=uint8_t(MIN(now/1000U,255U));
    mavlink_msg_data32_send(chan,StarboundFleet::StatusType,32,p);
    _fleet_sent_ms[chan]=now;
    if(_elrs_firmware[0]==1 && (!_elrs_firmware_sent_ms[chan] || now-_elrs_firmware_sent_ms[chan]>=5000) && HAVE_PAYLOAD_SPACE(chan,DATA32)){
        uint8_t inventory[32];memcpy(inventory,_elrs_firmware,sizeof(inventory));
        inventory[1]=uint32_t(now-_elrs_firmware_at)<15000?1:0;
        mavlink_msg_data32_send(chan,ElrsFirmwareVersion::Type,32,inventory);
        _elrs_firmware_sent_ms[chan]=now;
    }
}
