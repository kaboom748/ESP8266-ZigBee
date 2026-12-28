// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <string.h>
#include "RouterMac.h"

namespace zigchild {
constexpr unsigned capacity=32, slots=16;
enum Phase : uint8_t { Free, Associated, AwaitingKey, Denied, Delivered, Active };
inline uint32_t timeoutMs(unsigned code){
  if(!code)return 10000;
  return code>14?0:(120000u<<(code-1));
}
struct Child {
  uint32_t seen,tcAt;
  uint16_t addr;
  uint8_t eui[8],cap;
  Phase phase:3;
  bool tcValid:1, refusing:1, answered:1, tcJoin:1, tcSent:1;
  uint8_t timeoutCode,tcSeq;
  // AwaitingKey uses tcSeq and tcAt for its Update Device transaction.
  // Only after that phase may the child use a reverse hop.
  uint16_t tcHop;
  uint16_t& updateAttempts(){return tcHop;}
  bool sleepy() const{return !(cap&8);}
  // Router candidates share the temporary MAC transaction only. They are
  // never Active children and must never enter the end-device journal.
  bool routerCandidate() const{return (cap&2)!=0;}
  bool matches(const uint8_t* id) const{return phase!=Free&&!memcmp(eui,id,8);}
  uint32_t life() const{return phase==Active?timeoutMs(timeoutCode):10000u;}
  void stopJoinRetry(){tcJoin=tcSent=false;}
  void rememberReturn(uint16_t hop,uint32_t now,bool commissioning=false){
    tcHop=hop;tcAt=now;tcValid=true;
    tcJoin=commissioning;tcSent=false;
  }
  // Also age idle children during prepare so a clock rollover cannot
  // make a long-expired return path valid again.
  bool hasDirectReturn(uint32_t now){
    if(tcValid&&now-tcAt>=9000u){tcValid=false;stopJoinRetry();}
    return tcValid;
  }
};
static_assert(sizeof(Child)<=24,"Child table exceeds its RAM budget");
struct Frame {
  uint32_t since;
  uint16_t addr;
  uint8_t length,data[127]; // full PSDU, incl. space for FCS
  uint8_t order; // was alignment padding; disambiguate arrivals in the same ms
  bool model:1,descriptor:1,delivery:1;
  bool before(const Frame& other,uint32_t now) const{
    if(since!=other.since)return now-since>now-other.since;
    // At most four consecutive sequence values can coexist for one child.
    return uint8_t(order-other.order)>127;
  }
};
struct Pool {
  Child children[capacity];
  Frame frames[slots];
  ziglink::Pending pending[slots];
  Child* find(uint16_t addr){
    for(auto& c:children)if(c.phase&&c.addr==addr)return &c;
    return nullptr;
  }
  Child* find(const uint8_t* eui){
    for(auto& c:children)if(c.matches(eui))return &c;
    return nullptr;
  }
  unsigned count() const{
    unsigned n=0;for(auto& c:children)n+=c.phase!=Free;return n;
  }
  unsigned queued(uint16_t addr=0xffff) const{
    unsigned n=0;
    for(auto& f:frames)n+=f.length&&(addr==0xffff||f.addr==addr);
    return n;
  }
  Child* add(uint16_t addr,const uint8_t* id,uint8_t cap,uint32_t now){
    return cap&2?nullptr:reserve(addr,id,cap,now);
  }
 private:
  Child* reserve(uint16_t addr,const uint8_t* id,uint8_t cap,uint32_t now){
    if(!addr||addr>=0xfff8||!id||find(id)||find(addr))return nullptr;
    for(auto& c:children)if(!c.phase){
      c={};c.addr=addr;c.cap=cap;c.seen=now;c.timeoutCode=2;
      memcpy(c.eui,id,8);c.phase=Associated;return &c;
    }
    return nullptr;
  }
 public:
  Child* pendingRouter(uint16_t addr,const uint8_t* id,uint8_t cap,uint32_t now){
    // FFD, receiver on when idle, requesting a short address. At most one
    // provisional FFD consumes a slot while waiting for the trust center.
    if((cap&0x8a)!=0x8a)return nullptr;
    for(const auto& c:children)if(c.phase&&c.routerCandidate())return nullptr;
    return reserve(addr,id,cap,now);
  }
  void remove(Child& c){
    for(auto& f:frames)if(f.length&&f.addr==c.addr)f={};
    c={};
  }
  void clearDirectReturns(){
    // Network changes invalidate both reverse routes and outstanding
    // association replies from the previous channel or PAN.
    for(auto& c:children){
      c.tcValid=c.refusing=c.answered=false;c.stopJoinRetry();
      if(c.phase==AwaitingKey)c.updateAttempts()=0;
    }
  }
  bool push(const Child& c,const uint8_t* d,unsigned len,uint32_t now,bool model=false,
            bool descriptor=false,bool delivery=false){
    if(!c.phase||!d||len<5||len>127)return false;
    Frame *space=nullptr,*last=nullptr;
    unsigned count=0;
    for(auto& f:frames){
      if(!f.length){if(!space)space=&f;continue;}
      if(f.addr!=c.addr)continue;
      if(++count>=4)return false;
      if(!last||last->before(f,now))last=&f;
    }
    if(!space)return false;
    space->since=now;space->addr=c.addr;space->length=len;space->model=model;
    space->descriptor=descriptor;space->delivery=delivery;
    space->order=last?uint8_t(last->order+1):0;
    memcpy(space->data,d,len);return true;
  }
  Frame* first(uint16_t addr,uint32_t now){
    Frame* best=nullptr;
    for(auto& f:frames)if(f.length&&f.addr==addr&&(!best||f.before(*best,now)))best=&f;
    return best;
  }
  unsigned prepare(uint32_t now,unsigned& expired,uint32_t* expiredModels=nullptr){
    if(expiredModels)for(const auto& f:frames)
      if(f.length&&f.model&&now-f.since>=7680)++*expiredModels;
    for(auto& c:children)if(c.phase){
      c.hasDirectReturn(now);
      if(now-c.seen>=c.life()){expired+=queued(c.addr);remove(c);}
    }
    unsigned n=0;
    for(auto& f:frames)if(f.length){
      Child* c=find(f.addr);
      if(!c||now-f.since>=7680){f={};++expired;continue;}
      unsigned k=0;while(k<n&&pending[k].address!=c->addr)++k;
      if(k==n){pending[n].address=c->addr;memcpy(pending[n++].eui,c->eui,8);}
    }
    return n;
  }
};
}
