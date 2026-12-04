#pragma once
#include <stdint.h>
namespace firmware_update {
// Volatile link negotiation only; never changes saved UART settings.
constexpr uint8_t FastRequest=17, FastReady=18, FastProbe=19, FastConfirm=20;
constexpr uint32_t DownloadBaud=460800;
using LinkSend=bool(*)(uint8_t,uint32_t);
using LinkBaud=uint32_t(*)(uint32_t); // set rate, return previous actual rate
struct CoreDownloadLink {
 enum Phase {Normal,Pending,Fast}; Phase phase=Normal;
 uint32_t token=0, at=0, heard=0, normal=0;
 void restore(LinkBaud baud){if(phase==Fast)baud(normal);phase=Normal;token=0;}
 bool receive(uint8_t op,uint32_t nonce,uint32_t now,bool allowed,LinkSend send){
  if(!allowed||!nonce)return false;
  if(op==FastRequest&&phase==Normal){
   if(!send(FastReady,nonce))return false;
   token=nonce;at=now;phase=Pending;return true;
  }
  if(op==FastProbe&&phase==Fast&&nonce==token){heard=now;send(FastConfirm,token);return true;}
  return false;
 }
 void tick(uint32_t now,bool allowed,LinkBaud baud){
  if(!allowed){restore(baud);return;}
  if(phase==Pending&&uint32_t(now-at)>=250){normal=baud(DownloadBaud);heard=now;phase=Fast;}
  if(phase==Fast&&uint32_t(now-heard)>=2500)restore(baud);
 }
};
struct ScreenDownloadLink {
 enum Phase {Normal,Requesting,Pending,Probing,Fast,Settling};Phase phase=Normal;
 uint32_t token=0,at=0,heard=0,sent=0,normal=0;unsigned confirmations=0;
 bool failed=false;
 bool ready()const{return phase==Fast;}
 bool restored()const{return phase==Normal;}
 void start(uint32_t nonce,uint32_t now,LinkSend send){
  if(phase!=Normal)return;
  token=nonce;at=now;confirmations=0;failed=false;phase=Requesting;
  if(!send(FastRequest,token)){failed=true;phase=Normal;}
 }
 void stop(uint32_t now,LinkBaud baud){
  if(phase==Normal||phase==Settling)return;
  if(phase==Probing||phase==Fast)baud(normal);
  phase=Settling;at=now;token=0;
 }
 void receive(uint8_t op,uint32_t nonce,uint32_t now){
  if(!nonce||nonce!=token)return;
  if(op==FastReady&&phase==Requesting){phase=Pending;at=now;}
  if(op==FastConfirm&&(phase==Probing||phase==Fast)){
   heard=now;if(++confirmations>=3)phase=Fast;
  }
 }
 void tick(uint32_t now,bool wanted,LinkSend send,LinkBaud baud){
  if(!wanted)stop(now,baud);
  if(phase==Requesting&&uint32_t(now-at)>=2000){failed=true;stop(now,baud);}
  if(phase==Pending&&uint32_t(now-at)>=500){normal=baud(DownloadBaud);heard=now;sent=now-250;phase=Probing;}
  if(phase==Probing||phase==Fast){
   if(uint32_t(now-heard)>=2000){failed=true;stop(now,baud);}
   else if(uint32_t(now-sent)>=250){sent=now;send(FastProbe,token);}
  }
  // Core's independent watchdog restores normal within 2.5 s of the last probe.
  if(phase==Settling&&uint32_t(now-at)>=3500)phase=Normal;
 }
};
}
