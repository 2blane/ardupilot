#pragma once
#include <stdint.h>
#include <stddef.h>
namespace firmware_update {
constexpr uint16_t Command = 31010; // MAV_CMD_USER_1
constexpr uint8_t Component = 191;
constexpr uint8_t Check = 10, Versions = 11, QueryVersions = 12;
constexpr uint8_t Lease = 13, Release = 14, Install = 15;
constexpr uint8_t InstallLatest = 16; // Public: fetch and reinstall both latest images.
constexpr uint32_t Magic = 0x53554631; // SUF1
constexpr uint32_t MaxVersion = 16777215; // Exact in MAVLink float parameters
constexpr const char* ScreenPath = "/APM/UPDATE/screen.bin";
constexpr const char* ScreenMeta = "/APM/UPDATE/screen.meta";
constexpr const char* CorePath = "/APM/UPDATE/ardupilot.abin";
constexpr const char* CoreMeta = "/APM/UPDATE/core.meta";
struct Manifest {
 uint32_t magic = Magic, format = 1, version = 0, variant = 2;
 uint32_t size = 0, crc = 0;
};
static_assert(sizeof(Manifest)==24,"Firmware manifest layout");
inline uint32_t crc32(uint32_t crc, const uint8_t* p, size_t n) {
 crc=~crc;
 while(n--){crc^=*p++;for(unsigned i=0;i<8;++i)crc=(crc>>1)^(0xedb88320U & (0U-(crc&1)));}
 return ~crc;
}
inline bool valid(const Manifest& m, bool screen) {
 return m.magic==Magic && m.format==1 && m.version>0 && m.version<=MaxVersion &&
   m.size>=256 && m.size<=(screen?4U*1024*1024:2U*1024*1024) &&
   (screen?(m.variant==1 || m.variant==2):m.variant==0);
}
}
