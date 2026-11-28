#!/usr/bin/env python3
"""Test production Bosch/TOKMAS selection and drivers using fake I2C devices.

Run with Python 3 and a host C++ compiler. Both production driver sources are
compiled unchanged against the fake HAL; this is not a hardware simulation.
"""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

COMMON = r'''
#pragma once
#include <algorithm>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#define AP_BARO_BMP388_ENABLED 1
#define AP_BARO_TOKMAS_BMP388_ENABLED 1
#define PACKED __attribute__((packed))
#define WITH_SEMAPHORE(s) FakeLock lock_##__LINE__(s)
#define FUNCTOR_BIND_MEMBER(method, ...) [this](){ (this->*method)(); }
#define AP_USEC_PER_MSEC 1000
struct FakeLock { explicit FakeLock(void*) {} };
inline float sq(float v) { return v*v; }
extern uint32_t now_ms;
namespace AP_HAL {
inline uint32_t millis() { return now_ms; }
template<class T> using OwnPtr = std::unique_ptr<T>;
struct Scheduler { void delay(uint32_t ms) { now_ms += ms; } };
struct HAL { Scheduler *scheduler; };
class Device {
public:
    enum BusType { BUS_TYPE_I2C=1, BUS_TYPE_SPI=2 }; enum Speed { SPEED_HIGH };
    virtual ~Device() = default;
    BusType bus_type() const { return BUS_TYPE_I2C; }
    uint32_t get_bus_id() const { return 123; }
    uint8_t device_type=0;
    void set_device_type(uint8_t t) { device_type=t; }
    void set_read_flag(uint8_t) {}
    void *get_semaphore() { return nullptr; }
    bool set_speed(Speed) { return true; }
    bool setup_checked_registers(uint8_t, uint8_t=10) { return true; }
    bool check_next_register() { return true; }
    virtual bool transfer(const uint8_t*, uint32_t, uint8_t*, uint32_t) { return false; }
    virtual bool read_registers(uint8_t, uint8_t*, uint32_t)=0;
    virtual bool write_register(uint8_t, uint8_t, bool=false)=0;
    std::function<void()> callback;
    void *register_periodic_callback(uint32_t, std::function<void()> f) { callback=f; return this; }
};
class I2CDevice : public Device {
public:
    bool split=false;
    virtual void set_split_transfers(bool value) { split=value; }
};
}
class AP_Baro {
public:
    std::string error;
    unsigned registered=0, copied=0;
    float pressure=0, temperature=0;
    void _set_init_error(const char *fmt, ...) {
        char buf[128]; va_list ap; va_start(ap,fmt); vsnprintf(buf,sizeof(buf),fmt,ap); va_end(ap); error=buf;
    }
    uint8_t register_sensor() { return registered++; }
};
class AP_Baro_Backend {
public:
    explicit AP_Baro_Backend(AP_Baro &f):_frontend(f) {}
    virtual ~AP_Baro_Backend()=default;
    virtual void update()=0;
    // Match ArduPilot's zero-initializing allocation for production backends.
    static void *operator new(size_t n) noexcept { return calloc(1,n); }
    static void operator delete(void *p) noexcept { free(p); }
    enum { DEVTYPE_BARO_TOKMAS_BMP388=0x16, DEVTYPE_BARO_BMP388=4, DEVTYPE_BARO_BMP390=0x14 };
protected:
    AP_Baro &_frontend;
    void *_sem=nullptr;
    bool pressure_ok(float p) { return std::isfinite(p); }
    void set_bus_id(uint8_t, uint32_t) {}
    void _copy_to_frontend(uint8_t,float p,float t) { _frontend.copied++; _frontend.pressure=p; _frontend.temperature=t; }
};
'''

HARNESS = r'''
#include "common.h"
#include "AP_Baro_BMP388.h"
uint32_t now_ms=0;
AP_HAL::Scheduler scheduler;
const AP_HAL::HAL test_hal { &scheduler };
extern const AP_HAL::HAL &hal;
const AP_HAL::HAL &hal=test_hal;
unsigned total_writes=0, premature_writes=0, bosch_power_writes=0;
std::string scenario;
struct FakeDevice : AP_HAL::I2CDevice {
    uint8_t regs[256] {};
    unsigned t_reads=0, b_reads=0;
    uint32_t reset_ms=0;
    bool tokmas() const { return scenario.find("tokmas")==0 || scenario=="stop_required"; }
    bool read_registers(uint8_t reg,uint8_t *out,uint32_t n) override {
        if(scenario=="no_response" || (scenario=="stop_required" && !split)) return false;
        if(reg==0x0D && n==1) {
            t_reads++;
            if(scenario=="unstable") { *out=(t_reads&1)?0x11:0x12; return true; }
            if(scenario=="bosch_time_alias") { *out=t_reads<=2?0x11:0x12; return true; }
            *out=tokmas()?0x11:0;
            return true;
        }
        if(reg==0 && n==1) {
            b_reads++;
            *out=tokmas()?(scenario=="tokmas_pressure_alias"?0x50:0):scenario=="unknown"?0x42:scenario=="bmp390"?0x60:0x50;
            return true;
        }
        if(tokmas()) {
            if(reg==0x08 && n==1) {
                *out=regs[reg];
                if(now_ms-reset_ms>=40) *out|=0xC0;
                if(regs[reg]==7 && scenario!="tokmas_no_samples") *out|=0x30;
                return true;
            }
            if(reg>=0x10 && reg<=0x24) {
                const uint8_t c[21]={0x03,0x20,0x0A,0x18,0x6A,0x00,0x03,0xE8,
                    0x00,0x04,0xFF,0xFB,0x00,0x14,0x00,0x06,0xFF,0xFD,0xFF,0x90,0x02};
                if(scenario=="tokmas_byte_calibration" && n>1) return false;
                for(unsigned i=0;i<n;i++) out[i]=scenario=="tokmas_bad_calibration"?0:c[reg-0x10+i];
                return true;
            }
            if(reg==0 && n==6) {
                const uint8_t data[6]={0x3C,0,0,0xFC,0,0}; memcpy(out,data,6); return true;
            }
        } else {
            if(reg==0x31 && n==5) {
                const uint8_t c[5]={0,0,0xFF,0xFF,0}; memcpy(out,c,5); return true;
            }
            if(reg==0x36 && n==16) {
                memset(out,0,n); out[1]=0x40; out[3]=0x40; out[6]=0xD4; out[7]=0x30; return true;
            }
            if(reg==0x03 && n==7) {
                const uint8_t data[7]={0x60,3,2,1,0,0,5}; memcpy(out,data,7); return true;
            }
        }
        memcpy(out,regs+reg,n); return true;
    }
    bool write_register(uint8_t reg,uint8_t value,bool=false) override {
        total_writes++;
        if(t_reads<3 || b_reads<3) premature_writes++;
        if(reg==0x1B) bosch_power_writes++;
        if(reg==0x0C) { reset_ms=now_ms; regs[0x08]=0; }
        else regs[reg]=(scenario=="tokmas_bad_config" && reg==0x06)?0:value;
        return true;
    }
};
void require(bool ok,const char *message) { if(!ok) { fprintf(stderr,"FAILED: %s\n",message); abort(); } }
int main(int argc,char **argv) {
    require(argc==2,"args"); scenario=argv[1];
    AP_Baro baro;
    auto *dev=new FakeDevice;
    const bool is_tokmas=dev->tokmas();
    std::unique_ptr<AP_Baro_Backend> driver(AP_Baro_BMP388::probe_any(baro,AP_HAL::OwnPtr<AP_HAL::Device>(dev)));
    const bool fail=scenario=="no_response" || scenario=="unknown" || scenario=="unstable" ||
        scenario=="tokmas_bad_calibration" || scenario=="tokmas_bad_config" || scenario=="tokmas_no_samples";
    require(bool(driver)!=fail,"probe result");
    require(premature_writes==0,"no configuration before stable identification");
    if(fail) {
        require(baro.registered==0,"failed sensor is not registered");
        if(scenario.find("tokmas_")==0) require(bosch_power_writes==0,"identified TOKMAS failure never falls back to Bosch configuration");
        else require(total_writes==0,"unknown/nonresponding sensor receives no configuration writes");
    } else {
        require(baro.registered==1,"exactly one backend registered");
        const uint8_t expected_type=is_tokmas?0x16:scenario=="bmp390"?0x14:4;
        require(dev->device_type==expected_type,"correct chip-specific driver/device ID");
        if(is_tokmas) require(bosch_power_writes==0,"Bosch register map not applied to TOKMAS");
        dev->callback(); driver->update();
        require(baro.copied==1,"published measurement");
        require(std::fabs(baro.pressure-(is_tokmas?100503.6875f:100000.0f))<0.1f,"correct pressure compensation");
        require(std::fabs(baro.temperature-20.0f)<0.01f,"correct temperature compensation");
        if(scenario=="stop_required") require(dev->split,"working read transport retained");
    }
    require(now_ms<1500,"bounded production startup");
    printf("PASS %s\n",scenario.c_str());
}
'''


class VariantTests(unittest.TestCase):
    def test_production_drivers(self):
        source = Path(__file__).resolve().parents[1]
        compiler = os.environ.get("CXX") or shutil.which("clang++") or shutil.which("g++")
        self.assertIsNotNone(compiler, "A host C++ compiler is required")
        with tempfile.TemporaryDirectory(prefix="bmp388-variants-") as temp:
            work = Path(temp)
            (work / "common.h").write_text(COMMON)
            for name in ("AP_Baro_BMP388.cpp", "AP_Baro_BMP388.h", "AP_Baro_TokmasBMP388.cpp", "AP_Baro_TokmasBMP388.h", "AP_Baro_TokmasBMP388_Conversion.h"):
                shutil.copyfile(source / name, work / name)
            for name in ("AP_Baro_Backend.h", "AP_HAL/Device.h", "AP_HAL/I2CDevice.h", "AP_HAL/utility/OwnPtr.h", "AP_HAL/AP_HAL.h", "AP_Math/AP_Math.h"):
                target = work / name
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_text('#include "common.h"\n')
            (work / "harness.cpp").write_text(HARNESS)
            executable = work / "variant_test"
            subprocess.run([compiler, "-std=c++14", "-Wall", "-Wextra", "-Werror", "-Wno-vla", "-I" + str(work),
                            str(work / "harness.cpp"), str(work / "AP_Baro_BMP388.cpp"),
                            str(work / "AP_Baro_TokmasBMP388.cpp"), "-o", str(executable)], check=True)
            for scenario in ("tokmas", "bmp388", "bmp390", "tokmas_pressure_alias", "bosch_time_alias", "unstable", "unknown", "no_response",
                             "tokmas_bad_calibration", "tokmas_bad_config", "tokmas_no_samples", "tokmas_byte_calibration", "stop_required"):
                with self.subTest(scenario=scenario):
                    subprocess.run([str(executable), scenario], check=True)


if __name__ == "__main__":
    unittest.main()
