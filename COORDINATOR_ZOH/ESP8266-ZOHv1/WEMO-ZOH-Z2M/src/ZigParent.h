// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <string.h>

// Parse only radio-validated legacy beacon PSDUs (including two FCS bytes).
// A permit bit from a different source must never open the selected parent.
namespace zigparent {
// ZBOSS can set APS ACK format (0x10) on a relayed command. Accept both
// encodings. Authenticate the original header, including both ACK bits.
inline bool secureCommand(uint8_t control){return (control&0xaf)==0x21;}
inline uint16_t shortAt(const uint8_t* p){return uint16_t(p[0])|(uint16_t(p[1])<<8);}
inline bool ieee(const uint8_t* p){
  uint8_t any=0,all=255;
  for(unsigned i=0;i<8;++i){any|=p[i];all&=p[i];}
  return any&&all!=255;
}
struct Discovery {
  unsigned beacons,network,matches;
  bool mismatch,open,capacity,routerCapacity;
  uint8_t updateId,depth;
  void observe(const uint8_t* d,unsigned n,uint16_t pan,const uint8_t ext[8],uint16_t via){
    // No destination, 16-bit source, 2003 or 2006, no MAC security.
    if(!d||n<28||n>127||(d[0]&~0x10)||(d[1]&0xef)!=0x80||
       shortAt(d+3)==0xffff||shortAt(d+5)>=0xfff8)return;
    const unsigned gts=d[9]&7;
    unsigned pos=10+(gts?1+3*gts:0);
    if(pos>=n-2)return;
    const unsigned pending=d[pos++];
    pos+=(pending&7)*2+((pending>>4)&7)*8;
    if(pos+15>n-2||d[pos]||(d[pos+1]!=0x21&&d[pos+1]!=0x22)||
       (d[pos+2]&3)||!ieee(d+pos+3))return;
    ++beacons;
    if(shortAt(d+3)!=pan||memcmp(d+pos+3,ext,8))return;
    ++network;
    if(shortAt(d+5)!=via)return;
    if(bool(d[8]&64)!=(via==0)){mismatch=true;return;}
    ++matches;
    open=(d[8]&128)!=0;
    capacity=(d[pos+2]&128)!=0;
    routerCapacity=(d[pos+2]&4)!=0;
    updateId=d[pos+14];
    depth=(d[pos+2]>>3)&15u;
  }
  const char* result(unsigned requests,bool router=false) const {
    if(matches)return !open?"closed":!(router?routerCapacity:capacity)?"full":"open";
    if(mismatch)return "parent_mismatch";
    if(network)return "parent_missing";
    if(!requests)return "channel_busy";
    return beacons?"other_network":"beacon_timeout";
  }
};
// The source route is part of authenticated header data.
inline unsigned skipRoute(const uint8_t* n,unsigned len,unsigned at){
  if(at+2>len)return 0;
  const unsigned count=n[at],index=n[at+1];
  if(!count||index>=count||at+2+count*2>len)return 0;
  return at+2+count*2;
}
}
