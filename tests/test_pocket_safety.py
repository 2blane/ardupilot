from pathlib import Path
import subprocess,tempfile
ap=Path(__file__).resolve().parents[1]
rx=ap.parent/'ExpressLRS'
def body(s,signature):
 a=s.index(signature);a=s.index('{',a);level=1;b=a+1
 while level:
  level+=(s[b]=='{')-(s[b]=='}');b+=1
 return s[a:b]
s=(ap/'ArduCopter/RC_Channel.cpp').read_text()
mode=body(s,'void RC_Channel_Copter::mode_switch_changed(')
aux=body(s,'void RC_Channel_Copter::do_aux_function_change_mode(')
code=r'''
#include <cassert>
#include <cstdint>
#define AP_STARBOUND_POCKET_ENABLED 1
#define BIT_IS_SET(x,b) ((x)&(1U<<(b)))
struct Mode {enum class Number{LAND,STABILIZE,LOITER};};
enum class ModeReason{RC_COMMAND};
struct RC_Channel {enum class AUX_FUNC{LAND,SIMPLE_MODE,SUPERSIMPLE_MODE};enum class AuxSwitchPos{LOW,MIDDLE,HIGH};AuxSwitchPos pos=AuxSwitchPos::LOW;AuxSwitchPos get_aux_switch_pos()const{return pos;}};
using AUX_FUNC=RC_Channel::AUX_FUNC;using AuxSwitchPos=RC_Channel::AuxSwitchPos;
struct RC_Channel_Copter {void mode_switch_changed(int);void do_aux_function_change_mode(Mode::Number,AuxSwitchPos);};
struct Copter{enum class SimpleMode{SUPERSIMPLE,SIMPLE,NONE};struct P{int value=1;int get(){return value;}}flight_modes[6];int num_flight_modes=6;struct G{int super_simple=0,simple_modes=0;}g;struct Flight {Mode::Number mode=Mode::Number::STABILIZE;Mode::Number mode_number(){return mode;}}flight;Flight*flightmode=&flight;bool set_mode(Mode::Number m,ModeReason){flight.mode=m;return true;}void set_simple_mode(SimpleMode){}}copter;
struct RC {RC_Channel land;int sb=0;RC_Channel_Copter channel;RC_Channel*find_channel_for_option(AUX_FUNC f){return f==AUX_FUNC::LAND?&land:nullptr;}void reset_mode_switch(){channel.mode_switch_changed(sb);}}radio;
RC& rc(){return radio;}
void RC_Channel_Copter::mode_switch_changed(int new_pos)
'''+mode+r'''
void RC_Channel_Copter::do_aux_function_change_mode(Mode::Number mode,AuxSwitchPos ch_flag)
'''+aux+r'''
int main(){
 copter.flight_modes[0].value=int(Mode::Number::STABILIZE);
 copter.flight_modes[5].value=int(Mode::Number::LOITER);
 radio.land.pos=AuxSwitchPos::HIGH;
 radio.channel.do_aux_function_change_mode(Mode::Number::LAND,AuxSwitchPos::HIGH);
 assert(copter.flight.mode==Mode::Number::LAND);
 radio.sb=5;radio.channel.mode_switch_changed(5);assert(copter.flight.mode==Mode::Number::LAND);
 radio.land.pos=AuxSwitchPos::LOW;
 radio.channel.do_aux_function_change_mode(Mode::Number::LAND,AuxSwitchPos::LOW);
 assert(copter.flight.mode==Mode::Number::LOITER);
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.cpp').write_text(code)
 subprocess.run(['clang++','-std=c++11','-fsanitize=address,undefined',str(p/'t.cpp'),'-o',str(p/'test')],check=True);subprocess.run([str(p/'test')],check=True)
# Check the actual shutdown authorization order, including forced arm path.
s=(ap/'libraries/GCS_MAVLink/GCS_Common.cpp').read_text();shutdown=body(s,'MAV_RESULT GCS_MAVLINK::handle_preflight_reboot(')
a=shutdown.index('if (is_equal(packet.param1, 126.0f))');shutdown=body(shutdown[a:],'if (')
assert shutdown.index('AP::arming().is_armed()') < shutdown.index('commit_remote_power_shutdown()') < shutdown.index('send_message(')
assert all(x in shutdown for x in ['get_soft_armed()', 'flags.armed', 'flags.flying','MAV_RESULT_DENIED'])
arm=body((ap/'libraries/AP_Arming/AP_Arming.cpp').read_text(),'bool AP_Arming::arm(')
assert arm.index('remote_power_shutdown_pending()') < arm.index('do_arming_checks')
# Actual receiver guard and heartbeat invalidation, with timer wrap.
s=(rx/'src/src/remote_power.cpp').read_text()
code='''#include <cassert>
#include <cstdint>
static uint32_t now;uint32_t millis(){return now;}
bool heartbeatKnown=false,heartbeatArmed=true,requested=false;uint32_t heartbeatAt=0;
bool safeToSleep()'''+body(s,'bool safeToSleep()')+'''\nvoid remotePowerObserveHeartbeat(bool armed,uint32_t now)'''+body(s,'void remotePowerObserveHeartbeat(')+'''
int main(){assert(!safeToSleep());now=100;remotePowerObserveHeartbeat(false,now);assert(safeToSleep());requested=true;remotePowerObserveHeartbeat(true,now);assert(!safeToSleep()&&!requested);remotePowerObserveHeartbeat(false,now);now+=2000;assert(!safeToSleep());now=0xffffff00;remotePowerObserveHeartbeat(false,now);now+=1000;assert(safeToSleep());now+=1000;assert(!safeToSleep());}
'''
assert 'if (!safeToSleep()) return false;' in body(s,'bool remotePowerRequestOff(')
assert body(s,'void remotePowerUpdate()').index('!safeToSleep()') < body(s,'void remotePowerUpdate()').index('writeRecord(record)')
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.cpp').write_text(code)
 subprocess.run(['clang++','-std=c++11','-fsanitize=address,undefined',str(p/'t.cpp'),'-o',str(p/'test')],check=True);subprocess.run([str(p/'test')],check=True)
print('Production safety checks passed: SA Land override/SB restore; armed/flying shutdown rejection; forced-arm interlock; receiver unknown/armed/stale rejection and timer wrap.')
