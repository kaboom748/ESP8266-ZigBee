// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <string.h>
// CSA 05-3474-23, 2.4.3.3.5, 3.4.10, 3.6.1.13 and Annex E.
// Inputs are already NWK-authenticated. This profile supports a centralized
// network with a coordinator at 0000 as its only network manager.
namespace zigchange {
constexpr uint32_t broadcastMs=9000;
inline uint16_t shortAt(const uint8_t *p){return p[0]|(uint16_t(p[1])<<8);}
inline uint8_t singleChannel(const uint8_t *p){
  const uint32_t mask=shortAt(p)|(uint32_t(shortAt(p+2))<<16);
  for(uint8_t ch=11;ch<=26;++ch)if(mask==(uint32_t(1)<<ch))return ch;
  return 0;
}
struct Change {
  uint32_t start;
  uint16_t pan;
  uint8_t channel,id;
  bool due(uint32_t now)const{return channel&&now-start>=broadcastMs;}
  bool schedule(uint8_t ch,uint16_t network,uint8_t seq,uint8_t previous,uint32_t now){
    const uint8_t delta=seq-previous;
    if(!ch||network==0xffff||!delta||delta>=128)return false;
    if(channel)return id==seq&&channel==ch&&pan==network;
    start=now;channel=ch;pan=network;id=seq;return true;
  }
  bool channelRequest(const uint8_t* p,unsigned n,uint16_t src,uint16_t network,
                      uint8_t previous,uint32_t now){
    // APS normal data, ZDO endpoints and profile, transaction ID,
    // page-zero channel mask, ScanDuration=0xfe, update ID.
    return !src&&n==15&&!(p[0]&0xb3)&&!p[1]&&shortAt(p+2)==0x38&&
       !shortAt(p+4)&&!p[6]&&p[13]==0xfe&&
       schedule(singleChannel(p+9),network,p[14],previous,now);
  }
  bool panRequest(const uint8_t* b,unsigned len,uint16_t src,uint16_t dst,
                  const uint8_t* ext,uint8_t ch,uint8_t previous,uint32_t now){
    return !src&&dst==0xffff&&len==13&&b[0]==10&&b[1]==1&&
      !memcmp(b+2,ext,8)&&schedule(ch,shortAt(b+11),b[10],previous,now);
  }
};
inline bool leaveSelf(const uint8_t *p,unsigned n,uint16_t src,bool broadcast,const uint8_t *self){
  if(src||broadcast||n!=18||(p[0]&0xbf)||p[1]||shortAt(p+2)!=0x34||
     shortAt(p+4)||p[6])return false;
  // Fig. 2-35 reserves bits 0..5. They are not part of the destination
  // or the Rejoin flag. Some stacks leave those bits nonzero.
  const uint8_t zero[8]={};
  return !memcmp(p+9,self,8)||!memcmp(p+9,zero,8);
}
}
