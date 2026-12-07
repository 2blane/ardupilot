#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
// DATA96 type 0x60 carries explicit fleet addressing; DATA32 type 0x61
// announces the immutable STM32 UID and its persistent Designer assignment.
namespace StarboundFleet {
constexpr uint8_t EnvelopeType=0x60, StatusType=0x61, AckType=0x62;
constexpr uint8_t Version=1, Assign=1, Individual=2, Broadcast=3;
constexpr size_t UidSize=18, HeaderSize=24;
inline uint16_t read16(const uint8_t *p) { return uint16_t(p[0]) | uint16_t(p[1])<<8; }
inline void put16(uint8_t *p,uint16_t v) { p[0]=v;p[1]=v>>8; }
inline bool zero(const uint8_t *p,size_t n) { for(size_t i=0;i<n;++i)if(p[i])return false;return true; }
inline bool valid(const uint8_t *p,size_t n) {
    if(n<HeaderSize || n>96 || p[0]!=Version || p[23]>64 || n!=HeaderSize+p[23])return false;
    const uint16_t id=read16(p+2);
    if(p[1]==Assign)return id && !zero(p+4,UidSize) && p[22]==0 && p[23]==0;
    if(p[1]!=Individual && p[1]!=Broadcast)return false;
    if(p[1]==Individual && (!id || zero(p+4,UidSize)))return false;
    if(p[1]==Broadcast && (id || !zero(p+4,UidSize)))return false;
    return (p[22]==76 && p[23]==33) || (p[22]==75 && p[23]==35) || (p[22]==186 && p[23]==29);
}
inline bool matches(const uint8_t *p,const uint8_t *uid,uint16_t id) {
    return p[1]==Broadcast || (memcmp(p+4,uid,UidSize)==0 && (p[1]==Assign || read16(p+2)==id));
}
inline bool status(const uint8_t *p,size_t n) {
    return n==32 && p[0]==Version && p[31]==0xa5 && !zero(p+2,UidSize);
}
}
