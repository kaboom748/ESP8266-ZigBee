// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <string.h>

// Bounded Zigbee PRO routing state. See Zigbee 05-3474-23, sections 3.4.1,
// 3.4.2, 3.4.8 and 3.6.4. Only pass authenticated, replay-checked frames.
// Children, MAC retry policy, NWK radius, encryption and frame counters belong
// to the caller. All times are uint32_t milliseconds, including across wrap.
namespace zigmesh {
constexpr uint16_t unknown=0xffff, allRouters=0xfffc;
constexpr uint32_t discoveryMs=10000, duplicateMs=9000, neighborMs=90000, routeMs=180000;

struct Neighbor {
  uint32_t seen,confirmed;
  uint16_t addr;
  uint8_t in:3,blocked:1,out:3; // costs 1..7, 0 if unused/unconfirmed
  uint8_t markSlot; // 1-based authenticated sender index, cleared on slot reuse
};
struct Route {
  uint32_t seen;
  uint16_t dst,via;
  uint8_t cost,many; // cost=0 if unused. many: 0 normal, 1 cached, 2 no cache.
  bool record;
};
struct Action {
  enum Kind : uint8_t {
    Drop,    // malformed, duplicate, unsupported or no usable path
    Relay,   // rebroadcast the original RREQ with the updated cost in place
    Reply,   // build a fresh unicast NWK command from bytes[0..len)
    Handled  // consumed locally
  } kind;
  uint16_t next,dst; // MAC next hop and NWK destination
  uint8_t bytes[24],len;
};

struct Mesh {
  Neighbor neighbors[16];
  Route routes[32];
  struct Search {
    uint32_t seen;
    uint16_t src,dst,via;
    uint8_t id,cost,residual,origin[8];
    bool used;
  } searches[16];
  struct Recent {uint32_t seen; uint16_t src; uint8_t seq; bool used;} recent[32];
  uint16_t self;
  uint8_t sequence;

  void reset(uint16_t address){
    memset(this,0,sizeof *this);
    self=address;
  }
  void failed(uint16_t hop){
    for(auto& n:neighbors)if(n.in&&n.addr==hop)n={};
    invalidate(hop);
  }
  void age(uint32_t now){
    for(auto& n:neighbors)if(n.in){
      if(now-n.seen>=neighborMs)failed(n.addr);
      else if(n.out&&now-n.confirmed>=neighborMs)lostReverse(n);
    }
    for(auto& r:routes)if(r.cost&&now-r.seen>=routeMs)r={};
    for(auto& s:searches)if(s.used&&now-s.seen>=discoveryMs)s={};
    for(auto& d:recent)if(d.used&&now-d.seen>=duplicateMs)d={};
  }
  // Call hear for a router neighbor, never for an attached end device. A
  // nominal cost is used on this PHY until calibrated link metrics exist.
  void hear(uint16_t hop,uint32_t now,uint8_t cost=3){
    if(!other(hop)||cost<1||cost>7)return;
    Neighbor* n=neighbor(hop);
    if(n&&now-n->seen>=neighborMs){failed(hop);n=nullptr;}
    if(!n){
      n=neighbors;
      for(auto& slot:neighbors){
        if(!slot.in){n=&slot;break;}
        if(now-slot.seen>now-n->seen)n=&slot;
      }
      if(n->in)failed(n->addr);
      *n={};n->addr=hop;
    }
    n->in=cost;n->seen=now;
    if(n->out&&now-n->confirmed>=neighborMs)lostReverse(*n);
  }
  // Optional confirmation after a successful bidirectional router exchange.
  void confirm(uint16_t hop,uint32_t now,uint8_t cost=3){
    if(!other(hop)||cost<1||cost>7)return;
    auto n=neighbor(hop);
    if(!n||now-n->seen>=neighborMs){hear(hop,now,cost);n=neighbor(hop);}
    if(n){n->seen=n->confirmed=now;n->out=cost;n->blocked=0;}
  }
  // Use only for ordinary NWK traffic. Route requests have a separate
  // originator + request-id cache to permit a less costly path to win.
  bool duplicate(uint16_t src,uint8_t seq,uint32_t now){
    if(!other(src))return true;
    Recent* victim=recent;
    for(auto& d:recent){
      if(d.used&&d.src==src&&d.seq==seq&&now-d.seen<duplicateMs)return true;
      if(!d.used||(victim->used&&now-d.seen>now-victim->seen))victim=&d;
    }
    *victim={now,src,seq,true};
    return false;
  }
  // A route is usable only while its MAC next hop is fresh. A passive hint
  // must not displace a lower-cost route or an active concentrator path.
  void learn(uint16_t dst,uint16_t hop,uint8_t cost,uint32_t now){
    if(!other(dst)||!other(hop)||!cost||cost==255)return;
    if(!usable(neighbor(hop),now))return;
    auto r=route(dst);
    if(r&&now-r->seen<routeMs){
      if(r->many){if(r->via==hop)r->seen=now;return;}
      if(r->via!=hop&&cost>=r->cost)return;
    }
    install(dst,hop,cost,now,0);
  }
  uint16_t next(uint16_t dst,uint32_t now){
    if(!other(dst))return unknown;
    auto direct=neighbor(dst);
    if(direct&&now-direct->seen<neighborMs&&direct->out&&
       now-direct->confirmed<neighborMs)return dst;
    auto r=route(dst);
    if(r&&now-r->seen<routeMs){
      auto via=neighbor(r->via);
      if(usable(via,now))return r->via;
    }
    return unknown;
  }
  bool needsRecord(uint16_t dst){
    auto r=route(dst);
    return r&&r->record;
  }
  void sourceRouted(uint16_t src){
    auto r=route(src);
    if(r&&r->many==1)r->record=false;
  }
  // Route field begins at count and index. Do not change the authenticated
  // header until bounds and relay identity have been checked. Index zero
  // means send directly to the final destination (never decrement to 255).
  static uint16_t sourceRoute(uint8_t* p,unsigned available,uint16_t here,uint16_t dst){
    if(!p||available<2||!p[0]||p[1]>=p[0]||2u+2u*p[0]>available||
       dst>=0xfff8||here>=0xfff8||here==dst)return unknown;
    const unsigned i=p[1];
    for(unsigned j=0;j<p[0];++j){
      const auto relay=read(p+2+2*j);
      if(relay>=0xfff8||relay==dst||(relay==here)!=(i==j))return unknown;
      for(unsigned k=0;k<j;++k)if(read(p+2+2*k)==relay)return unknown;
    }
    if(!i)return dst;
    p[1]=i-1;
    return read(p+2*i);
  }
  // Generate an all-router (0xfffc), radius-one link status. The complete
  // sorted list fits in 50 bytes. Never advertise a truncated full list.
  unsigned linkStatus(uint8_t* out,unsigned capacity,uint32_t now){
    if(!out||capacity<2)return 0;
    age(now);
    unsigned count=0;
    for(auto& n:neighbors)if(n.in)++count;
    if(capacity<2+count*3)return 0;
    out[0]=8;out[1]=0x60|count;
    unsigned end=2;
    for(auto& n:neighbors)if(n.in){
      unsigned at=end;
      while(at>2&&read(out+at-3)>n.addr){
        memcpy(out+at,out+at-3,3);at-=3;
      }
      write(out+at,n.addr);out[at+2]=n.in|(n.out<<4);
      end+=3;
    }
    return end;
  }
  // The caller emits to NWK 0xfffc with its own source IEEE. Repeat the
  // same bytes on retry. A second active discovery for dst is suppressed.
  unsigned request(uint16_t dst,uint8_t* out,unsigned capacity,uint32_t now,
                   const uint8_t* destEui=nullptr){
    const unsigned len=destEui?14:6;
    if(!out||capacity<len||!other(dst))return 0;
    age(now);
    for(auto& s:searches)if(s.used&&s.src==self&&s.dst==dst&&!s.residual)return 0;
    auto s=freeSearch();
    if(!s)return 0;
    do{++sequence;}while(search(self,sequence));
    *s={};s->used=true;s->src=self;s->dst=dst;s->via=self;s->seen=now;s->id=sequence;
    if(destEui)memcpy(s->origin,destEui,8);
    out[0]=1;out[1]=destEui?0x20:0;out[2]=sequence;write(out+3,dst);out[5]=0;
    if(destEui)memcpy(out+6,destEui,8);
    return len;
  }
  // payload starts with the NWK command ID. For RREQ, targetChild is true
  // only for a local, attached child matching payload[3:5]. originEui is
  // the original NWK source IEEE, targetEui is our own or that child's IEEE.
  // For RREP the two optional pointers are not needed. Relay changes only
  // the request's path cost. Reply includes both generated and relayed RREPs.
  Action command(uint16_t src,uint16_t hop,uint16_t dst,uint8_t* payload,unsigned len,
                 uint32_t now,bool targetChild=false,const uint8_t* originEui=nullptr,
                 const uint8_t* targetEui=nullptr){
    Action a{};
    if(!payload||!len||len>127||!other(src)||!other(hop))return a;
    age(now);
    if(payload[0]==8){
      if(src==hop&&dst==allRouters&&status(hop,payload,len,now))a.kind=Action::Handled;
    }else if(payload[0]==1&&dst==allRouters){
      onRequest(a,src,hop,payload,len,now,targetChild,originEui,targetEui);
    }else if(payload[0]==2&&dst==self){
      onReply(a,hop,payload,len,now);
    }
    return a;
  }

 private:
  void invalidate(uint16_t hop){
    for(auto& r:routes)if(r.cost&&r.via==hop)r={};
    for(auto& s:searches)if(s.used&&s.via==hop)s={};
  }
  void lostReverse(Neighbor& n){
    // 05-3474-23 3.6.4.4.2. Keep hearing the neighbor so its next
    // status can restore the link, but stop forwarding through it.
    if(!n.blocked)invalidate(n.addr);
    n.out=0;n.blocked=1;
  }
  static bool usable(const Neighbor* n,uint32_t now){
    return n&&!n->blocked&&now-n->seen<neighborMs&&(!n->out||now-n->confirmed<neighborMs);
  }
  static uint16_t read(const uint8_t* p){return uint16_t(p[0])|(uint16_t(p[1])<<8);}
  static void write(uint8_t* p,uint16_t x){p[0]=x;p[1]=x>>8;}
  bool other(uint16_t addr)const{return addr<0xfff8&&addr!=self;}
  Neighbor* neighbor(uint16_t hop){
    for(auto& n:neighbors)if(n.in&&n.addr==hop)return &n;
    return nullptr;
  }
  Route* route(uint16_t dst){
    for(auto& r:routes)if(r.cost&&r.dst==dst)return &r;
    return nullptr;
  }
  Search* search(uint16_t src,uint8_t id){
    for(auto& s:searches)if(s.used&&s.src==src&&s.id==id)return &s;
    return nullptr;
  }
  Search* freeSearch(){
    for(auto& s:searches)if(!s.used)return &s;
    return nullptr;
  }
  unsigned linkCost(uint16_t hop){
    auto n=neighbor(hop);
    return !n||!n->out?0:n->in>n->out?n->in:n->out;
  }
  void install(uint16_t dst,uint16_t via,uint8_t cost,uint32_t now,uint8_t many){
    auto r=route(dst);
    if(!r){
      r=routes;
      for(auto& slot:routes){
        if(!slot.cost||now-slot.seen>=routeMs){r=&slot;break;}
        if((r->many!=0)==(slot.many!=0)){
          if(now-slot.seen>now-r->seen)r=&slot;
        }else if(!slot.many)r=&slot;
      }
    }else if(!many&&r->many&&now-r->seen<routeMs){
      // Maintain the concentrator flag across ad-hoc route updates.
      r->via=via;r->cost=cost;r->seen=now;
      return;
    }
    *r={now,dst,via,cost,many,many!=0};
  }
  bool status(uint16_t hop,const uint8_t* p,unsigned len,uint32_t now){
    if(len<2||(p[1]&128))return false;
    const unsigned count=p[1]&31;
    if(len!=2+count*3)return false;
    uint8_t cost=0;
    for(unsigned i=0;i<count;++i){
      auto x=p+2+3*i;
      if(read(x)>=0xfff8||(x[2]&0x88)||!(x[2]&7)||(i&&read(x)<=read(x-3)))return false;
      if(read(x)==self)cost=x[2]&7;
    }
    auto n=neighbor(hop);
    if(!n){hear(hop,now);n=neighbor(hop);}
    n->seen=now;
    // The sorted fragment speaks only for addresses inside its range.
    if(cost){n->out=cost;n->confirmed=now;n->blocked=0;}
    else if(!count||(p[1]&0x60)==0x60||(read(p+2)<=self&&self<=read(p+len-3)))lostReverse(*n);
    return true;
  }
  void onRequest(Action& a,uint16_t src,uint16_t hop,uint8_t* p,unsigned len,uint32_t now,
                 bool child,const uint8_t* origin,const uint8_t* target){
    if(len<6||(p[1]&~0x38)||len!=((p[1]&32)?14u:6u))return;
    const unsigned many=(p[1]>>3)&3;
    const auto dst=read(p+3);
    if(many==3||(!many&&(dst>=0xfff8||dst==src)))return;
    const bool local=!many&&(dst==self||child);
    if(local&&target&&(p[1]&32)&&memcmp(target,p+6,8))return;
    const unsigned cost=linkCost(hop);
    const unsigned total=cost+p[5];
    if(!cost||total>=255)return;
    auto s=search(src,p[2]);
    if(s){
      if(s->dst!=dst||s->cost<=total||(origin&&memcmp(s->origin,origin,8)))return;
    }else{
      s=freeSearch();if(!s)return;
      *s={};s->used=true;s->src=src;s->dst=dst;s->id=p[2];s->seen=now;
      if(origin)memcpy(s->origin,origin,8);
    }
    s->via=hop;s->cost=total;
    if(many||local)install(src,hop,total,now,many);
    if(!local){
      a.kind=Action::Relay;a.next=unknown;a.dst=allRouters;p[5]=total;
      return;
    }
    a.kind=Action::Reply;a.next=a.dst=hop;
    auto q=a.bytes;
    q[0]=2;q[1]=0;q[2]=p[2];write(q+3,src);write(q+5,dst);q[7]=cost;a.len=8;
    if(origin){q[1]|=16;memcpy(q+a.len,origin,8);a.len+=8;}
    if(target){q[1]|=32;memcpy(q+a.len,target,8);a.len+=8;}
  }
  void onReply(Action& a,uint16_t hop,const uint8_t* p,unsigned len,uint32_t now){
    if(len<8||(p[1]&~0x30)||len!=8u+((p[1]&16)?8:0)+((p[1]&32)?8:0))return;
    const auto src=read(p+3),dst=read(p+5);
    auto s=search(src,p[2]);
    if(!s||s->dst!=dst||s->via==hop||!other(dst)||!p[7]||p[7]==255||
       !usable(neighbor(hop),now)||(s->residual&&p[7]>=s->residual))return;
    // A local discovery retains the optional target IEEE. A transit
    // discovery retains the route request originator IEEE instead.
    const uint8_t zero[8]={};
    if(memcmp(s->origin,zero,8)){
      if(src==self){if((p[1]&32)&&memcmp(s->origin,p+len-8,8))return;}
      else if((p[1]&16)&&memcmp(s->origin,p+8,8))return;
    }
    unsigned cost=0;
    if(src!=self){
      cost=linkCost(s->via);
      if(!cost||cost+p[7]>=255)return;
    }
    s->residual=p[7];install(dst,hop,p[7],now,0);
    if(src==self){a.kind=Action::Handled;return;}
    install(src,s->via,s->cost,now,0);
    a.kind=Action::Reply;a.next=a.dst=s->via;a.len=len;
    memcpy(a.bytes,p,len);a.bytes[7]+=cost;
  }
};
static_assert(sizeof(Mesh)<=1300,"Review ESP8266 mesh RAM budget");
}
