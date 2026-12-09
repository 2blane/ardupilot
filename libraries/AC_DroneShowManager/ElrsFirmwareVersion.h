#pragma once
#include <stdint.h>
#include <stddef.h>
namespace ElrsFirmwareVersion {
constexpr uint8_t Type=0x66;
constexpr uint32_t Build=2026120701U;
inline void encode(uint8_t *p,const char *version,const char *commit){
 for(size_t i=0;i<32;++i)p[i]=0;
 p[0]=1;p[1]=1;p[31]=0xa5;
 for(size_t i=0;i<4;++i)p[2+i]=uint8_t(Build>>(8*i));
 for(size_t i=0;i<8 && commit[i];++i)p[6+i]=commit[i];
 size_t i=0;for(;i<16 && version[i];++i)p[14+i]=version[i];
 if(i==16 && version[i])p[29]='~';
}
inline bool valid(const uint8_t*p,size_t n){return n==32&&p[0]==1&&(p[1]&~1)==0&&p[31]==0xa5&&(p[2]|p[3]|p[4]|p[5]);}
}
