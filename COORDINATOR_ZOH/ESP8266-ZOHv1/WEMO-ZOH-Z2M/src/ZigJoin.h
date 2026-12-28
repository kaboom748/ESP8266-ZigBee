// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "ZigParent.h"

// Pure checks for centralized commissioning. Called after the
// real-time radio window and before authenticating the commissioning frame.
namespace zigjoin {
constexpr uint32_t securityMs=10000; // Zigbee R23, table 4-35
struct Progress {
  unsigned direct,via,rejected,overflow,requests,verifies;
  unsigned tc,acks,announcements;
  // Preserve the serial values. Late is only for a routed child after two
  // unanswered Request transactions. An explicit resume never recurses.
  enum Retry : uint8_t { None, Request, Verify, Manual, Late } retry;
  bool reassociated,verifyRetried;
};
// The relay and coordinator have separate authenticated receive counters.
// A frame arriving from 0000 during a routed join must be from the TC,
// with source 0000 and exactly the IEEE identity from the initial transport.
inline bool centerPath(bool enabled,uint16_t via,uint16_t hop,uint16_t source,
                       const uint8_t* sender,const uint8_t* center){
  return enabled&&via&&!hop&&!source&&zigparent::ieee(center)&&!memcmp(sender,center,8);
}
struct DirectCounter {
  uint32_t value;
  bool seen;
  bool fresh(uint32_t v)const{return v!=0xffffffffu&&(!seen||v>value);}
  void accepted(uint32_t v){value=v;seen=true;}
};
// Hold captured MAC frames in arrival order, including frames received
// while replying to an interview, issuing APS ACKs or retrying a TX.
template<class Frame> struct Inbox {
  Frame queue[8];
  unsigned head,size;
  bool push(const Frame& f){
    if(!f.length)return true;
    if(size>=8)return false;
    queue[(head+size++)%8]=f;
    return true;
  }
  bool take(Frame& dst){
    if(!size){dst.length=0;return false;}
    dst=queue[head];head=(head+1)%8;--size;
    return true;
  }
};
// R23 table 2-23. The ACK timer restarts after each transmission. The
// independent security deadline never moves on retries or unrelated data.
constexpr unsigned ackMs=1600, maxAttempts=4;
inline bool retryDue(unsigned attempts,uint32_t elapsed){
  return attempts&&attempts<maxAttempts&&elapsed>=ackMs&&elapsed<securityMs;
}
// The same APS transaction is carried by a new NWK transmission on each
// retry. A MAC acknowledgement from the parent is not a TC acknowledgement.
struct TrustTx {
  uint8_t data[28];
  unsigned length;
  bool acknowledged;
  bool prepare(const uint8_t* aps,unsigned n){
    if(!aps||(n!=21&&n!=28))return false;
    memcpy(data,aps,n);length=n;acknowledged=false;
    return true;
  }
  bool acknowledge(const uint8_t* aps,unsigned n){
    if(!length||!aps||n!=2||aps[0]!=0x12||aps[1]!=data[1])return false;
    acknowledged=true;
    return true;
  }
  bool due(unsigned attempts,uint32_t elapsed)const{
    return length&&!acknowledged&&retryDue(attempts,elapsed);
  }
};
struct Window {
  uint32_t start;
  uint32_t left(uint32_t now) const {
    const uint32_t elapsed=now-start;
    return elapsed>=securityMs?0:securityMs-elapsed;
  }
  unsigned pause(uint32_t now,bool traffic) const {
    const uint32_t remaining=left(now);
    const unsigned gap=traffic?25:80;
    return remaining<gap?remaining:gap;
  }
};

enum class Result { Candidate, Secured, Format, Mismatch, AuthFail };
struct Stats {
  uint16_t data,repeat,secured,format,authfail,mismatch;
  bool reject(Result r){
    switch(r){
      case Result::Secured:++secured;break;
      case Result::Format:++format;break;
      case Result::AuthFail:++authfail;break;
      case Result::Mismatch:++mismatch;break;
      default:break;
    }
    return false;
  }
  const char* failure() const {
    // Prioritize a candidate that reached authentication over unrelated
    // traffic. No inferred reason when nothing reached the data path.
    if(authfail)return "transport_auth";
    if(mismatch)return "transport_mismatch";
    if(format)return "transport_format";
    if(secured)return "transport_secured";
    return "transport_timeout";
  }
};

// Retain only the last addressed PSDU within one bounded join. Count exact
// consecutive duplicates, including MAC sequence. Never skip validation.
struct Recent {
  uint8_t length,bytes[127];
  void observe(Stats& stats,const uint8_t* frame,unsigned size){
    if(!frame||!size||size>sizeof bytes)return;
    ++stats.data;
    if(size==length&&!memcmp(frame,bytes,size))++stats.repeat;
    else {length=size;memcpy(bytes,frame,size);}
  }
  ~Recent(){
    volatile uint8_t* p=bytes;
    for(unsigned i=0;i<sizeof bytes;++i)p[i]=0;
  }
};

// NWK payload starts after all optional, authenticated address/route fields.
// The MAC layer has already checked the chosen parent, PAN and destination.
struct Header {
  uint16_t from;
  unsigned at;
  const uint8_t* origin;
  Result parse(const uint8_t* n,unsigned len,uint16_t address,uint16_t via,const uint8_t eui[8],
               bool peerData=false){
    at=8;origin=nullptr;
    if(!n||len<at||(n[0]&62)!=8||(n[1]&~0x1e))return Result::Format;
    from=zigparent::shortAt(n+4);
    if(zigparent::shortAt(n+2)!=address)return Result::Mismatch;
    // During commissioning the only possible sources are the TC and the parent.
    // A joined end device may receive a unicast read via its authenticated parent.
    if(from&&from!=via&&(!peerData||(n[0]&1)||from>=0xfff8||from==address))
      return Result::Mismatch;
    if(n[1]&8){
      if(at+8>len)return Result::Format;
      if(memcmp(n+at,eui,8))return Result::Mismatch;
      at+=8;
    }
    if(n[1]&16){
      if(at+8>len)return Result::Format;
      origin=n+at;at+=8;
    }
    if(n[1]&4){
      at=zigparent::skipRoute(n,len,at);
      if(!at)return Result::Format;
    }
    return Result::Candidate;
  }
  Result commissioning(const uint8_t* n,unsigned len,uint16_t address,uint16_t via,const uint8_t eui[8]){
    const auto result=parse(n,len,address,via,eui);
    if(result!=Result::Candidate)return result;
    if(n[1]&2)return len>=at+18?Result::Secured:Result::Format;
    if((n[0]&1)||len-at!=54||!zigparent::secureCommand(n[at])||n[at+2]!=0x30)
      return Result::Format;
    // Only the protected APS envelope matched. The caller MUST verify its
    // MIC, command, recipient, parent and trust center before installation.
    return Result::Candidate;
  }
};
}
