// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "ZigParent.h"

// Pure checks for a centralized, polling end device. Called after the
// real-time radio window and before authenticating the commissioning frame.
namespace zigjoin {
constexpr uint32_t securityMs=10000; // Zigbee R23, table 4-35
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
  Result parse(const uint8_t* n,unsigned len,uint16_t address,uint16_t via,const uint8_t eui[8]){
    at=8;origin=nullptr;
    if(!n||len<at||(n[0]&62)!=8||(n[1]&~0x1e))return Result::Format;
    from=zigparent::shortAt(n+4);
    if(zigparent::shortAt(n+2)!=address||(from&&from!=via))return Result::Mismatch;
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
