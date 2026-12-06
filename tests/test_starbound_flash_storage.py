"""Exercise the real STM32H7 flash-storage implementation across sector-1 reboots."""
from pathlib import Path
import subprocess,tempfile
r=Path(__file__).resolve().parents[1]
mock=r"""
#pragma once
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cassert>
#include <functional>
#include <algorithm>
#define STM32H7 1
#define HAL_STORAGE_SIZE 32768
#define FUNCTOR_TYPEDEF(name, ret, ...) using name=std::function<ret(__VA_ARGS__)>
#define WARN_IF_UNUSED
#define MIN(a,b) ((a)<(b)?(a):(b))
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
#define INTERNAL_ERROR(x) assert(false)
"""
test=r"""
#include "AP_HAL/AP_HAL.h"
#include "flash.h"
#include "flash.cpp"
static uint8_t flash[2][131072],memory[HAL_STORAGE_SIZE];
static bool write_flash(uint8_t s,uint32_t off,const uint8_t*data,uint16_t len){
 assert(s<2&&off+len<=sizeof(flash[0]));assert(off%32==0&&len%32==0);
 for(unsigned block=0;block<len;block+=32){
  if(!memcmp(flash[s]+off+block,data+block,32))continue; // HAL skips unchanged flash words.
  for(unsigned i=block;i<block+32;i++){assert(flash[s][off+i]==255);flash[s][off+i]=data[i];}
 }return true;
}
static bool read_flash(uint8_t s,uint32_t off,uint8_t*data,uint16_t len){assert(s<2&&off+len<=sizeof(flash[0]));memcpy(data,flash[s]+off,len);return true;}
static bool erase_flash(uint8_t s){memset(flash[s],255,sizeof(flash[s]));return true;}
static bool erase_ok(){return true;}
static AP_FlashStorage store(memory,sizeof(flash[0]),write_flash,read_flash,erase_flash,erase_ok);
int main(){
 memset(flash,255,sizeof(flash));assert(store.init());
 memory[0]=42;memory[200]=19;assert(store.write(0,1));assert(store.write(200,1));
 // Same valid on-disk states with the only IN_USE sector at index 1.
 for(unsigned i=0;i<sizeof(flash[0]);i++)std::swap(flash[0][i],flash[1][i]);
 assert(store.init());assert(memory[0]==42&&memory[200]==19);assert(store.current_sector==1);
 memory[0]=73;assert(store.write(0,1));assert(store.init());assert(memory[0]==73&&memory[200]==19);
 for(int n=0;n<6;n++){
  assert(store.switch_full_sector());assert(store.init());
  memory[200]=30+n;assert(store.write(200,1));assert(store.init());
  assert(memory[0]==73&&memory[200]==30+n);
 }
 puts("Production H7 storage: sector-1 startup, subsequent writes, six sector switches and reboot persistence passed");
}
"""
with tempfile.TemporaryDirectory() as d:
 p=Path(d)
 for name in ['AP_HAL/AP_HAL.h','AP_InternalError/AP_InternalError.h','AP_Math/AP_Math.h']:
  f=p/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text(mock)
 (p/'flash.h').write_text((r/'libraries/AP_FlashStorage/AP_FlashStorage.h').read_text().replace('private:','public:'))
 (p/'flash.cpp').write_text((r/'libraries/AP_FlashStorage/AP_FlashStorage.cpp').read_text().replace('#include <AP_FlashStorage/AP_FlashStorage.h>','#include "flash.h"'))
 (p/'test.cpp').write_text(test)
 subprocess.run(['clang++','-std=c++17','-fsanitize=address,undefined','-I',str(p),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
