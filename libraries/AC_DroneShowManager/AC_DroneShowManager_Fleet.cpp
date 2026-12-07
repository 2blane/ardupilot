#include "AC_DroneShowManager.h"
#include "StarboundFleet.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Motors/AP_Motors.h>
#include <GCS_MAVLink/GCS.h>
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
    if(msg.msgid!=MAVLINK_MSG_ID_DATA16 || msg.compid!=240)return;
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
    mavlink_msg_data32_send(chan,StarboundFleet::StatusType,32,p);
    _fleet_sent_ms[chan]=now;
}
