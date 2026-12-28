// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>

namespace ziglink {
struct Pending {
  uint16_t address;
  uint8_t eui[8];
};
namespace mac {
// FRC2 advances at APB/256. One stock tick is 3.2 us, one boosted tick
// 1.6 us. Retain the sub-millisecond residue across windows and wrap
// both clocks independently. Called only at the stock CPU frequency.
struct SessionClock {
  uint32_t last,ms,fraction;
  uint32_t advance(uint32_t ticks,uint32_t fast=0){
    const uint32_t elapsed=ticks-last;
    last=ticks;
    const uint64_t units=uint64_t(elapsed)*2-(fast<=elapsed?fast:0)+fraction;
    ms+=uint32_t(units/625u);
    fraction=uint32_t(units%625u);
    return ms;
  }
};
// Inlined into the IRAM window. The queue must live in DRAM and remain
// unchanged until transact returns. Only a valid Data Request may set FP.
enum class Reply : uint8_t { Ignore, Receive, Ack, PendingAck };
// The TX acknowledgement proves only the outgoing MAC exchange. Decode
// incoming data independently, but only when both inbox slots are available.
inline __attribute__((always_inline)) bool canReceiveData(bool transmitting,bool room,bool saved,uint8_t fcf){
  if(transmitting&&!room)return false;
  return (!transmitting&&!saved)||(fcf&7)==1;
}
inline __attribute__((always_inline)) unsigned followWindow(unsigned used,bool indirect){
  return used+(indirect?18000u:7000u);
}
constexpr unsigned maxPending=64;
inline __attribute__((always_inline)) unsigned le(const uint8_t* p){
  return p[0]|unsigned(p[1])<<8;
}
inline __attribute__((always_inline)) bool same(const uint8_t* a,const uint8_t* b){
  for(unsigned k=0;k<8;++k)if(a[k]!=b[k])return false;
  return true;
}
// The caller has checked FCS. Never use the beacon TX shortcut for
// traffic which needs a response, a follow-up window or a different PHY.
inline bool localBeacon(const uint8_t* d,unsigned n){
  return n==28&&d&&!d[0]&&d[1]==0x80&&d[7]==255&&(d[8]&127)==15&&
         !d[9]&&!d[10]&&!d[11]&&d[12]==0x22;
}
template<typename Peer>
inline __attribute__((always_inline)) bool beaconRequest(const Peer& peer,const uint8_t* d,unsigned n){
  return n==10&&d[0]==3&&(d[1]&0xef)==8&&d[7]==7&&le(d+5)==0xffff&&
         peer.pan!=0xffff&&peer.address<0xfff8&&(le(d+3)==0xffff||le(d+3)==peer.pan);
}
template<typename Peer>
inline __attribute__((always_inline)) Reply examine(const Peer& peer,const uint8_t* d,
    unsigned n,const Pending* queue,unsigned count){
  if(n<10||n>127||(d[1]&0x23)||peer.pan==0xffff||peer.address>=0xfff8)return Reply::Ignore;
  const unsigned kind=d[0]&0x8f;
  // 2003/2006 Beacon Request, broadcast destination, no source, no ACK.
  if(beaconRequest(peer,d,n))return Reply::Receive;
  if((kind!=1&&kind!=3)||le(d+3)!=peer.pan)return Reply::Ignore;
  const unsigned dest=d[1]&12,source=d[1]>>6;
  const bool broadcast=dest==8&&le(d+5)==0xffff;
  if(broadcast&&(kind!=1||(d[0]&32)))return Reply::Ignore;
  unsigned at=5;
  if(dest==8&&(broadcast||le(d+5)==peer.address))at+=2;
  else if(dest==12&&n>=15&&same(d+5,peer.eui))at+=8;
  else return Reply::Ignore;
  unsigned sourcePan=peer.pan;
  if(!(d[0]&64)){
    if(at+2>n-2)return Reply::Ignore;
    sourcePan=le(d+at);at+=2;
  }
  const uint8_t* src=d+at;
  if(source==2){
    if(at+2>n-2||le(src)>=0xfff8||le(src)==peer.address)return Reply::Ignore;
    at+=2;
  }else if(source==3){
    if(at+8>n-2||same(src,peer.eui))return Reply::Ignore;
    at+=8;
  }else return Reply::Ignore;
  if(kind==1){
    // Even a minimal NWK frame needs the fixed eight-octet header.
    if(sourcePan!=peer.pan||at+10>n)return Reply::Ignore;
    return (d[0]&32)?Reply::Ack:Reply::Receive;
  }
  if(!(d[0]&32)||at>=n-2)return Reply::Ignore;
  // Unassociated devices use an extended source and PAN 0xffff.
  if(sourcePan!=peer.pan&&(source!=3||sourcePan!=0xffff))return Reply::Ignore;
  if(d[at]==1&&source==3&&sourcePan==0xffff&&at+4==n)return Reply::Ack;
  if(d[at]!=4||at+3!=n)return Reply::Ignore;
  if(queue&&count<=maxPending){
    for(unsigned k=0;k<count;++k)
      if(source==2?queue[k].address==le(src):same(queue[k].eui,src))return Reply::PendingAck;
  }
  return Reply::Ack;
}

// The queue is frozen during TX. Its first entry for the receiving child
// is consumed only after transact() returns. Use the frozen one-child
// view for identity only, and report FP according to the remaining queue.
template<typename Exchange>
inline __attribute__((always_inline)) Reply routerReply(const Exchange& x,const uint8_t* d,unsigned n){
  if(n<5)return Reply::Ignore;
  const bool pollOnly=!canReceiveData(x.pairs!=0,x.receiveAfter,x.frame.length!=0,d[0]);
  if(pollOnly&&((d[0]&7)!=3||!x.pairs||!x.ack||!x.repoll||!x.receiveAfter))
    return Reply::Ignore;
  const auto reply=examine(x.peer,d,n,pollOnly?x.repoll:x.queue,pollOnly?1:x.queued);
  if(!pollOnly)return reply;
  if(reply!=Reply::PendingAck)return Reply::Ignore;
  return x.repollMore?Reply::PendingAck:Reply::Ack;
}

// Common prefix ends with the low nibble of the FCF. Rewrite the FP
// nibble, both following zeros, sequence number and FCS on every ACK,
// so a queued child cannot contaminate a later empty response.
template<typename State>
inline __attribute__((always_inline)) void renderAck(const State& s,uint32_t* packed,
                                                       unsigned seq,bool pending){
  const unsigned type=pending?0x12u:2u;
  unsigned crc=s.table[type];
  crc=(crc>>8)^s.table[crc&255u];
  crc=(crc>>8)^s.table[(crc^seq)&255u];
  unsigned bits=seq|(crc<<8),prev=s.lastBit[2];
  uint32_t* dest=packed+208;
  for(unsigned k=0;k<9;++k){
    unsigned j=k==0?(type>>4):k<3?0:(bits&15u);
    if(k>=3)bits>>=4;
    const uint32_t* src=s.wave[prev][j];
    for(unsigned i=0;i<16;++i)*dest++=src[i];
    prev=s.lastBit[j];
  }
}
// Reuse the calibrated Preamble/SFD and symbol table prepared for the
// immediate ACK path. Only suitable for a nominal carrier (no NCO trim).
// Unlike renderAck this runs at the stock clock before CCA.
template<typename State>
inline unsigned modulate(const State& s,const uint32_t* prefix,const uint8_t* psdu,
    unsigned n,uint32_t* out,unsigned maxWords){
  if(n<5||n>127||(6+n)*32>maxWords)return 0;
  for(unsigned k=0;k<160;++k)*out++=prefix[k];
  unsigned prev=s.lastBit[0xa]; // last SFD symbol in 0xa7
  for(unsigned k=0;k<=n;++k){
    unsigned byte=k?psdu[k-1]:n;
    for(unsigned half=0;half<2;++half,byte>>=4){
      const unsigned symbol=byte&15u;
      const auto* src=s.wave[prev][symbol];
      for(unsigned i=0;i<16;++i)*out++=src[i];
      prev=s.lastBit[symbol];
    }
  }
  return (6+n)*64;
}
}
}
