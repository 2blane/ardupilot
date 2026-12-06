"""Run production SD calibration storage against power-loss and I/O fault injection."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
header=r'''
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <string>
#include <vector>
#include <map>
#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <cassert>
#include <cstdio>
#include <cstdarg>
#define AP_CALIBRATION_BACKUP_ENABLED 1
constexpr int ROTATION_MAX=44;
#define WITH_SEMAPHORE(x) ((void)0)
struct HAL_Semaphore {};
struct MockUtil {
 int snprintf(char* s,size_t n,const char* fmt,...){va_list a;va_start(a,fmt);int r=vsnprintf(s,n,fmt,a);va_end(a);return r;}
 bool armed=false, uid_ok=true;uint8_t uid[12]={1,2,3};
 bool get_soft_armed(){return armed;}
 bool get_system_id_unformatted(uint8_t *p,uint8_t &len){memcpy(p,uid,12);len=12;return uid_ok;}
};
namespace AP_HAL {struct HAL {MockUtil *util;};}
static MockUtil util;
const AP_HAL::HAL hal_instance{&util};
const AP_HAL::HAL &hal=hal_instance;
enum ap_var_type {AP_PARAM_INT8};
struct AP_Param { static AP_Param* find(const char*,ap_var_type*);};
struct AP_Int8:AP_Param{int8_t value=0;int8_t get(){return value;}};
static AP_Int8 board_orientation;
AP_Param* AP_Param::find(const char*,ap_var_type* t){*t=AP_PARAM_INT8;return &board_orientation;}
static uint32_t crc32_small(uint32_t crc,const uint8_t* data,uint32_t n){crc=~crc;while(n--){crc^=*data++;for(int b=0;b<8;b++)crc=(crc>>1)^((crc&1)?0xEDB88320:0);}return ~crc;}
struct FileSystem {
 std::map<std::string,std::vector<uint8_t>> files;
 struct Handle{std::string path;size_t pos;};std::map<int,Handle> handles;int next=3;
 int ops=0,failAt=-1,writes=0,writeBudget=-1;bool readError=false;
 bool fail(){return ops++==failAt;}
 int open(const char* path,int flags){if(fail()){errno=EIO;return -1;}
  if(flags&O_CREAT)files[path];
  if(!files.count(path)){errno=ENOENT;return -1;}
  if(flags&O_TRUNC)files[path].clear();int fd=next++;handles[fd]={path,0};return fd;}
 int read(int fd,void* p,size_t n){if(fail()||readError){errno=EIO;return -1;}auto &h=handles.at(fd);auto &v=files.at(h.path);n=std::min(n,v.size()-h.pos);memcpy(p,v.data()+h.pos,n);h.pos+=n;return n;}
 int write(int fd,const void* p,size_t n){if(fail())return -1;if(writeBudget==0)return 0;if(writeBudget>0)n=std::min(n,size_t(writeBudget));auto &h=handles.at(fd);auto &v=files.at(h.path);v.insert(v.end(),(const uint8_t*)p,(const uint8_t*)p+n);h.pos+=n;if(writeBudget>0)writeBudget-=n;++writes;return n;}
 int fsync(int){return fail()?-1:0;}
 int close(int fd){bool bad=fail();handles.erase(fd);return bad?-1:0;}
 int mkdir(const char*){return fail()?-1:0;}
 void reset(){ops=0;failAt=-1;writeBudget=-1;readError=false;handles.clear();}
}fs;
namespace AP {static FileSystem& FS(){return fs;}}
'''
main=r'''
#include <cstdio>
#include <limits>
#include "libraries/AP_CalibrationBackup/AP_CalibrationBackup.cpp"
using namespace AP_CalibrationBackup;
int main(){
 Payload a{},b{},out{};a.value[0]=0.12;a.value[3]=a.value[4]=a.value[5]=1;a.value[6]=25;b=a;b.value[0]=0.25;
 constexpr uint32_t id=0x123456;
 assert(!load(Kind::Accel,id,out));assert(save(Kind::Accel,id,a));assert(load(Kind::Accel,id,out)&&!memcmp(&out,&a,sizeof(a)));
 int writes=fs.writes;assert(save(Kind::Accel,id,a)&&fs.writes==writes);
 auto original=fs.files;
 // Every possible byte boundary in a torn second record preserves the old one.
 for(int bytes=0;bytes<104;++bytes){fs.files=original;fs.reset();fs.writeBudget=bytes;assert(!save(Kind::Accel,id,b));fs.reset();assert(load(Kind::Accel,id,out));assert(!memcmp(&out,&a,sizeof(a)));}
 fs.files=original;fs.reset();assert(save(Kind::Accel,id,b));int operations=fs.ops;
 // Inject failures into each open/read/write/sync/close. A complete new record
 // may survive failed sync/close, but a partial/invalid record may never load.
 for(int op=0;op<operations;++op){fs.files=original;fs.reset();fs.failAt=op;save(Kind::Accel,id,b);fs.reset();assert(load(Kind::Accel,id,out));assert(!memcmp(&out,&a,sizeof(a))||!memcmp(&out,&b,sizeof(b)));}
 fs.files=original;fs.reset();assert(save(Kind::Accel,id,b));assert(load(Kind::Accel,id,out)&&out.value[0]==b.value[0]);
 char path[64];filename(path,sizeof(path),Kind::Accel,id,1);auto validSecond=fs.files[path];
 for(size_t i=0;i<validSecond.size();++i){fs.files[path]=validSecond;fs.files[path][i]^=1;assert(load(Kind::Accel,id,out)&&out.value[0]==a.value[0]);}
 fs.files[path]=validSecond;fs.files[path].push_back(0);assert(load(Kind::Accel,id,out)&&out.value[0]==a.value[0]);
 fs.files[path]=validSecond;
 util.uid[0]++;assert(!load(Kind::Accel,id,out));util.uid[0]--;
 board_orientation.value=2;assert(!load(Kind::Accel,id,out));board_orientation.value=0;
 assert(!load(Kind::Accel,id+1,out)&&!load(Kind::Compass,id,out));
 util.armed=true;assert(!load(Kind::Accel,id,out)&&!save(Kind::Accel,id,b));util.armed=false;
 util.uid_ok=false;assert(!load(Kind::Accel,id,out));util.uid_ok=true;
 fs.readError=true;assert(!load(Kind::Accel,id,out)&&!save(Kind::Accel,id,a));fs.reset();
 Payload bad=a;bad.value[0]=std::numeric_limits<float>::quiet_NaN();assert(!save(Kind::Accel,id,bad));
 bad=a;bad.value[3]=0;assert(!save(Kind::Accel,id,bad));
 Payload mag{};mag.value[0]=100;mag.value[3]=mag.value[4]=mag.value[5]=1;mag.value[9]=1;
 assert(save(Kind::Compass,id,mag)&&load(Kind::Compass,id,out));
 bad=mag;bad.value[10]=100;assert(!save(Kind::Compass,id,bad));
 puts("Production calibration SD store: 104 torn-write boundaries, per-operation I/O faults, CRC corruption, identities, schema bounds and armed guards passed");
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)
 for name in ['AP_HAL/AP_HAL_Boards.h','AP_HAL/AP_HAL.h','AP_Filesystem/AP_Filesystem.h','AP_Param/AP_Param.h','AP_Math/crc.h','AP_Math/rotations.h']:
  f=p/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text('#include "mocks.h"\n')
 (p/'mocks.h').write_text(header);(p/'test.cpp').write_text(main)
 subprocess.run(['clang++','-std=c++17','-fsanitize=address,undefined','-I',str(p),'-I',str(root),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)

def function(path,name):
 s=(root/path).read_text();a=s.index(name);b=s.index('{',a)+1;depth=1
 while depth:depth+=(s[b]=='{')-(s[b]=='}');b+=1
 return s[a:b]
hooks=r'''
#define HAL_INS_TEMPERATURE_CAL_ENABLE 1
#define AP_AHRS_ENABLED 1
#define AP_COMPASS_DIAGONALS_ENABLED 1
#define GCS_SEND_TEXT(...) ((void)0)
constexpr int COMPASS_MAX_INSTANCES=3;
struct Vector3f {float v[3]={};Vector3f(){}Vector3f(float x,float y,float z):v{x,y,z}{}bool is_zero()const{return v[0]==0&&v[1]==0&&v[2]==0;}float& operator[](int i){return v[i];}float operator[](int i)const{return v[i];}};
template<class T>struct Param{T value{};int saves=0;const T& get()const{return value;}void set(T v){value=v;}void save(bool=false){++saves;}void set_and_save(T v){set(v);save();}};
struct AHRS {Vector3f trim;const Vector3f& get_trim(){return trim;}void set_trim(Vector3f t){trim=t;}}ahrs_instance;
namespace AP{static AHRS& ahrs(){return ahrs_instance;}}
class AP_InertialSensor {public:
 Param<int32_t> ids[3];Param<Vector3f> offsets[3],scales[3];Param<float> temperatures[3];
 bool _accel_id_ok[3]={},_new_trim=false,_accel_cal_requires_reboot=false;Vector3f _trim_rad;
 Param<int32_t>& _accel_id(int i){return ids[i];}Param<Vector3f>& _accel_offset(int i){return offsets[i];}Param<Vector3f>& _accel_scale(int i){return scales[i];}Param<float>& caltemp_accel(int i){return temperatures[i];}
 void sd_accel_calibration(uint8_t,bool);
};
class Compass {public:
 bool _cal_requires_reboot=false;
 using StateIndex=int;using Priority=int;
 struct State {bool registered=true,calibrated=false;int32_t detected_dev_id=0,expected_dev_id=0;Param<int32_t> dev_id;Param<int8_t> external,orientation;Param<Vector3f> offset,diagonals,offdiagonals;Param<float> scale_factor;} _state[3];
 StateIndex _get_state_id(Priority p){return p;}
 bool configured(int i){return _state[i].calibrated;}
 void sd_compass_calibration(uint8_t,bool);
};
'''+function('libraries/AP_InertialSensor/AP_InertialSensor.cpp','void AP_InertialSensor::sd_accel_calibration(')+function('libraries/AP_Compass/AP_Compass.cpp','void Compass::sd_compass_calibration(')+r'''
int main(){
 AP_InertialSensor ins;ins.ids[0].value=123;ins._accel_id_ok[0]=true;
 ins.offsets[0].value={0.1,0.2,0.3};ins.scales[0].value={1.01,0.99,1.02};ins.temperatures[0].value=25;ins._new_trim=true;ins._trim_rad={0.01,0.02,0};
 ins.sd_accel_calibration(0,false);assert(fs.files.size()==1);
 AP_InertialSensor reboot;reboot.ids[0].value=123;reboot.sd_accel_calibration(0,true);
 assert(reboot._accel_id_ok[0]&&reboot.offsets[0].value[0]==0.1f&&reboot.scales[0].value[1]==0.99f);
 assert(!reboot._accel_cal_requires_reboot);
 assert(reboot.ids[0].saves==1&&ahrs_instance.trim[1]==0.02f&&reboot.temperatures[0].value==25);
 reboot.offsets[0].value[0]=0.7;reboot.sd_accel_calibration(0,true);assert(reboot.offsets[0].value[0]==0.7f); // preserve valid parameters
 AP_InertialSensor failed;failed.ids[0].value=123;int writes=fs.writes;failed.sd_accel_calibration(0,false);assert(fs.writes==writes);
 failed.ids[0].value=999;failed.sd_accel_calibration(0,true);assert(!failed._accel_id_ok[0]);
 Compass mag;auto &m=mag._state[0];m.detected_dev_id=456;m.dev_id.value=456;m.offset.value={100,200,300};m.diagonals.value={1,1,1};m.offdiagonals.value={0.01,0.02,0.03};m.scale_factor.value=1.1;m.orientation.value=2;
 // Successful calibration must back up immediately, even before queued parameter writes make configured() true.
 mag.sd_compass_calibration(0,false);
 Compass after;auto &r=after._state[1];r.detected_dev_id=456;after.sd_compass_calibration(1,true);
 assert(r.offset.value[0]==100&&r.diagonals.value[0]==1&&r.offdiagonals.value[2]==0.03f&&r.orientation.value==2&&r.dev_id.value==456&&r.dev_id.saves==1);
 assert(!after._cal_requires_reboot);
 r.calibrated=true;r.offset.value[0]=50;after.sd_compass_calibration(1,true);assert(r.offset.value[0]==50);
 Compass changed;changed._state[0].detected_dev_id=456;changed._state[0].external.value=1;changed.sd_compass_calibration(0,true);assert(changed._state[0].offset.value.is_zero());
 changed._state[0].external.value=0;changed._state[0].detected_dev_id=987;changed.sd_compass_calibration(0,true);assert(changed._state[0].offset.value.is_zero());
 // Restore must not erase a legitimate manual-calibration reboot request.
 AP_InertialSensor manual;manual.ids[0].value=123;manual._accel_cal_requires_reboot=true;manual.sd_accel_calibration(0,true);assert(manual._accel_cal_requires_reboot);
 Compass manualMag;manualMag._state[0].detected_dev_id=456;manualMag._cal_requires_reboot=true;manualMag.sd_compass_calibration(0,true);assert(manualMag._cal_requires_reboot);
 puts("Production sensor hooks: independent restore, slot reorder, trim, forced IDs, existing valid calibration, failed calibration and installation mismatch passed");
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)
 for name in ['AP_HAL/AP_HAL_Boards.h','AP_HAL/AP_HAL.h','AP_Filesystem/AP_Filesystem.h','AP_Param/AP_Param.h','AP_Math/crc.h','AP_Math/rotations.h']:
  f=p/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text('#include "mocks.h"\n')
 (p/'mocks.h').write_text(header)
 (p/'test.cpp').write_text('#include <cstdio>\n#include "libraries/AP_CalibrationBackup/AP_CalibrationBackup.cpp"\n'+hooks)
 subprocess.run(['clang++','-std=c++17','-fsanitize=address,undefined','-I',str(p),'-I',str(root),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)

# Startup ordering is part of the contract: corrections are live before normal
# sampling/estimator startup, and the manual-calibration path remains separate.
compass=function('libraries/AP_Compass/AP_Compass.cpp','void Compass::init()')
# Select the enabled feature branch; the original branch is retained for other boards.
boot=compass[compass.index('sd_compass_calibration(i, true)'):]
assert boot.index('init_done = true') < boot.index('read();') < boot.index('hal.scheduler->delay(100)') < boot.rindex('read();')
assert compass.index('sd_compass_calibration(i, true)') < compass.index('init_done = true')
accel=function('libraries/AP_InertialSensor/AP_InertialSensor.cpp','bool AP_InertialSensor::register_accel(')
assert accel.index('sd_accel_calibration(_accel_count, true)') < accel.index('instance = _accel_count++')
backend=function('libraries/AP_InertialSensor/AP_InertialSensor_Invensensev3.cpp','void AP_InertialSensor_Invensensev3::start()')
assert backend.index('register_accel(') < backend.index('register_periodic_callback(')
startup=function('ArduCopter/system.cpp','void Copter::startup_INS_ground()')
assert startup.index('ins.init(') < startup.index('ahrs.reset()')
for path,name,flag in [
 ('libraries/AP_InertialSensor/AP_InertialSensor.cpp','void AP_InertialSensor::sd_accel_calibration(', '_accel_cal_requires_reboot'),
 ('libraries/AP_Compass/AP_Compass.cpp','void Compass::sd_compass_calibration(', '_cal_requires_reboot')]:
 assert flag not in function(path,name)
print('Same-boot ordering and preservation of manual-calibration reboot flags passed')
