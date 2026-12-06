"""Host regression tests exercise production backport code under sanitizers."""
from pathlib import Path
import subprocess, tempfile
r = Path(__file__).resolve().parents[1]
def function(path, signature):
    s=(r/path).read_text(); start=s.index(signature); b=s.index('{',start); depth=1; end=b+1
    while depth:
        depth += (s[end]=='{')-(s[end]=='}'); end+=1
    return s[start:end]
common=r"""
#include <cassert>
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <functional>
static uint32_t now=100;
namespace AP_HAL {uint32_t millis(){return now;}}
"""
timing=r"""
#include "libraries/AC_DroneShowManager/DroneShow_Timing.h"
void timing_test(){
 using namespace DroneShowTiming;
 uint64_t last=0; const uint64_t t=1700000000000000ULL,week=604800000000ULL;
 assert(monotonic_gps_usec(t,last)==t);
 assert(monotonic_gps_usec(t-week+100000,last)==t);
 assert(monotonic_gps_usec(0,last)==t);
 assert(monotonic_gps_usec(t+500000,last)==t+500000);
 assert(monotonic_gps_usec(t+500000,last)==t+500000);
 assert(nearest_start_week(2400,100000,99000)==2400); // resend just after start
 assert(nearest_start_week(2400,100000,100000)==2400);
 assert(nearest_start_week(2400,100000,101000)==2400);
 assert(nearest_start_week(2400,604799000,1000)==2401);
 assert(nearest_start_week(2400,1000,604799000)==2399);
 assert(nearest_start_week(0,1000,604799000)==0);
 assert(nearest_start_week(UINT16_MAX,604799000,1000)==UINT16_MAX);
}
"""
fence=(r/'libraries/AC_BubbleFence/AC_BubbleFence.h').read_text().replace('#include <AP_Common/Location.h>','').replace('private:','public:')
fence_impl=(r/'libraries/AC_BubbleFence/AC_BubbleFence.cpp').read_text().replace('#include "AC_BubbleFence.h"','')
code=common+timing+r"""
using AP_Int8=int8_t;using AP_Float=float;
struct Vector3f {float x,y,z;};
"""+fence+fence_impl+r"""
void fence_test(){
 AC_BubbleFence f;f._params.enabled=0;f._params.distance_xy=1;f._params.distance_z=1;
 f._params.timeout=0.1;f._params.action=4;f.init();Vector3f d{10,0,10};
 for(int i=0;i<10;i++){now+=1000;assert(f.notify_distance_from_desired_position(d)==AC_BubbleFence::FenceAction::NONE);}
 assert(!f.is_breached());f._params.enabled=1;
 assert(f.notify_distance_from_desired_position(d)==AC_BubbleFence::FenceAction::NONE);
 now+=101;assert(f.notify_distance_from_desired_position(d)==AC_BubbleFence::FenceAction::LAND);
 f._params.enabled=0;now+=1001;assert(f.notify_distance_from_desired_position(d)==AC_BubbleFence::FenceAction::NONE);assert(!f.is_breached());
 f._params.enabled=1;d={0,0,10};assert(f.notify_distance_from_desired_position(d)==AC_BubbleFence::FenceAction::NONE);
 now+=101;assert(f.notify_distance_from_desired_position(d)==AC_BubbleFence::FenceAction::LAND);
 d={0,0,0};assert(f.notify_distance_from_desired_position(d)==AC_BubbleFence::FenceAction::NONE);assert(!f.is_breached());
}
struct Sem { bool busy=false;bool take_nonblocking(){if(busy)return false;busy=true;return true;}void give(){busy=false;}};
struct Queue {unsigned size=0;unsigned available(){return size;}};
static Sem save_sem; static Queue save_queue;
struct Scheduler {unsigned delays=0;std::function<void()> tick;void expect_delay_ms(unsigned){} void delay(unsigned){++delays;if(tick)tick();}};
static Scheduler scheduler;struct {Scheduler *scheduler;}hal{&scheduler};
struct AP_Param {static void flush();};
"""+function('libraries/AP_Param/AP_Param.cpp','void AP_Param::flush(void)')+r"""
void flush_test(){
 AP_Param::flush();assert(scheduler.delays==0);
 // Empty queue with a save already popped must still wait for that save.
 save_sem.busy=true;scheduler.tick=[](){if(scheduler.delays==3)save_sem.give();};
 AP_Param::flush();assert(scheduler.delays==3);
 scheduler.delays=0;save_queue.size=1;scheduler.tick=[](){if(scheduler.delays==2)save_queue.size=0;};
 AP_Param::flush();assert(scheduler.delays==2);
 scheduler.delays=0;save_sem.busy=true;scheduler.tick=nullptr;AP_Param::flush();assert(scheduler.delays==200);save_sem.give();
}
struct GCS_MAVLINK {uint8_t last_txbuf=100;uint32_t last_txbuf_ms=0;bool last_txbuf_is_greater(uint8_t)const;};
"""+function('libraries/GCS_MAVLink/GCS_Common.cpp','bool GCS_MAVLINK::last_txbuf_is_greater')+r"""
void flow_test(){
 GCS_MAVLINK radio,screen;now=100;radio.last_txbuf=0;radio.last_txbuf_ms=now;
 assert(!radio.last_txbuf_is_greater(33));assert(screen.last_txbuf_is_greater(33));
 radio.last_txbuf=33;assert(!radio.last_txbuf_is_greater(33));radio.last_txbuf=34;assert(radio.last_txbuf_is_greater(33));
 radio.last_txbuf=0;now=5101;assert(radio.last_txbuf_is_greater(33));
 radio.last_txbuf_ms=UINT32_MAX-100;now=100;assert(!radio.last_txbuf_is_greater(33));
 now=5000;assert(radio.last_txbuf_is_greater(33));
}
int main(){timing_test();fence_test();flush_test();flow_test();puts("GPS rollback/week selection, bubble fence, in-flight parameter flush, per-link FTP flow control passed");}
"""
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.cpp').write_text(code)
 subprocess.run(['clang++','-std=c++17','-fsanitize=address,undefined','-I',str(r),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
# Verify storage initialization selects its load sector before replaying records.
s=(r/'libraries/AP_FlashStorage/AP_FlashStorage.cpp').read_text()
assert s.index('current_sector = first_sector;') < s.index('// load data from any current sectors')
s=(r/'libraries/AP_Param/AP_Param.cpp').read_text()
handler=function('libraries/AP_Param/AP_Param.cpp','void AP_Param::save_io_handler(void)')
assert handler.index('WITH_SEMAPHORE(save_sem)') < handler.index('save_queue.pop(p)') < handler.index('save_sync(')
ftp=(r/'libraries/GCS_MAVLink/GCS_FTP.cpp').read_text()
assert 'gcs().chan(reply.chan)' in ftp and 'HAVE_PAYLOAD_SPACE(reply.chan,' in ftp
assert 'const int close_result = AP::FS().close(ftp.fd)' in ftp
push=function('libraries/GCS_MAVLink/GCS_FTP.cpp','void GCS_MAVLINK::ftp_push_replies')
assert push.index('ftp.last_send_ms = AP_HAL::millis()') < push.index('while (!send_ftp_reply') < push.index('send_banner()')
assert 'now = _get_gps_timestamp_usec();' in (r/'libraries/AC_DroneShowManager/AC_DroneShowManager.cpp').read_text()
assert 'return _get_gps_timestamp_usec() / 1000;' in (r/'libraries/AC_DroneShowManager/AC_DroneShowManager_Lights.cpp').read_text()
print('Production wiring, flash-sector selection and custom FTP close-error protection passed')
