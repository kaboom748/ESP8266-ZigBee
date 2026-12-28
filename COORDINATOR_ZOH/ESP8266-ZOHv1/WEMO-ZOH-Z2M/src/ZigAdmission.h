// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Private to ZigRouter. Trace one MAC admission without recording packets.
struct AdmissionTrace {
  struct Query {uint32_t at;uint8_t tsn;bool valid;};
  Query queries[4];
  unsigned head;
  bool closed;
  void remember(uint8_t tsn,uint32_t now){
    for(auto& q:queries)if(q.valid&&q.tsn==tsn){q.at=now;return;}
    queries[head++%4]={now,tsn,true};
  }
  bool match(uint8_t tsn,uint32_t now){
    for(auto& q:queries)if(q.valid&&q.tsn==tsn&&now-q.at<30000u)return true;
    return false;
  }
} admissionTrace;
bool observing(const Child* c){
  return c&&!admissionTrace.closed&&st.admit.addr==c->addr&&c->matches(st.admit.eui);
}
// A TC can retry an APS command after the first ACK was lost. Keep the
// exact accepted body (the inner Tunnel stays opaque) for one retry window.
// Never extend the deadline or repeat a command's effects on the child.
struct AdmissionAcks {
  struct Entry {
    uint32_t since,counter;
    uint16_t addr;
    uint8_t control,seq,body[63];
    bool live(uint32_t now)const{
      if(!addr||now-since>=zigjoin::ackMs*zigjoin::maxAttempts)return false;
      const auto c=rt->pool.find(addr);
      // An authenticated FFD has already left the provisional table. A
      // repeated Tunnel may still need an ACK, never another key delivery.
      if(!c&&body[0]==0x0e){
        for(const auto& peer:rt->mesh.neighbors)
          if(peer.in&&peer.addr==addr&&now-peer.seen<zigmesh::neighborMs&&
             peer.markSlot&&peer.markSlot<=48&&
             !memcmp(rt->rx[peer.markSlot-1].eui,body+1,8))return true;
        return false;
      }
      if(!c||!c->matches(body+1)||now-c->seen>=c->life())return false;
      return body[0]==7?c->phase==zigchild::Denied:c->phase>=zigchild::Delivered;
    }
  } entries[2];
  unsigned next;
  void prune(uint32_t now,bool move){
    for(auto& e:entries)if(e.addr&&(move||!e.live(now)))e={};
  }
  bool retry(const uint8_t* p,unsigned n,uint8_t control,uint8_t seq,uint32_t counter,uint32_t now){
    for(auto& e:entries)if(e.control==control&&e.seq==seq&&e.live(now)&&!memcmp(e.body,p,n)){
      if((control&32)&&counter<=e.counter)return false;
      e.counter=counter;return true;
    }
    return false;
  }
  void remember(const uint8_t* p,unsigned n,uint8_t control,uint8_t seq,uint32_t counter,uint32_t now){
    const auto c=rt->pool.find(p+1);
    if(!c||n>sizeof entries[0].body)return;
    auto& e=entries[next++%2];e={};
    e.since=now;e.counter=counter;e.addr=c->addr;e.control=control;e.seq=seq;
    memcpy(e.body,p,n);
  }
} admissionAcks;
// A coordinator request can overtake its TC tunnel. Hold one strictly
// validated Node_Desc_req outside the immediate ACK queue.
struct EarlyDescriptor {
  uint32_t since;
  uint16_t addr;
  uint8_t eui[8],header[87],size,body[11];
  bool forChild(const Child& c)const{return size&&addr==c.addr&&c.matches(eui);}
  bool hold(const Child& c,const uint8_t* n,unsigned h,const uint8_t* p,uint32_t now){
    if(size||h>sizeof header)return false;
    addr=c.addr;memcpy(eui,c.eui,8);since=now;size=h;
    memcpy(header,n,h);memcpy(body,p,sizeof body);return true;
  }
} earlyDescriptor;
void endAdmission(const char* stage){
  st.admit.stage=stage;admissionTrace.closed=true;
}
void pruneAdmission(uint32_t now,bool move=false){
  admissionAcks.prune(now,move);
  auto& a=st.admit;
  auto c=rt->pool.find(a.addr);
  if(earlyDescriptor.size){
    auto owner=rt->pool.find(earlyDescriptor.addr);
    if(move||!owner||!earlyDescriptor.forChild(*owner)||owner->phase!=zigchild::AwaitingKey||
       now-owner->seen>=owner->life()||now-earlyDescriptor.since>=7680u){
      if(observing(owner))++a.lost;
      ++st.dropped;earlyDescriptor={};
    }
  }
  if(!a.addr||admissionTrace.closed)return;
  if(!observing(c)){endAdmission("removed");return;}
  const bool expire=now-c->seen>=c->life();
  for(const auto& f:rt->pool.frames)if(f.length&&f.addr==c->addr&&
     (expire||now-f.since>=7680u||(move&&le(f.data+3)!=st.pan)))++a.lost;
  for(auto& q:admissionTrace.queries)if(move||now-q.at>=30000u)q.valid=false;
  if(expire)endAdmission("expired");
}
bool descriptorHeader(const uint8_t* p,unsigned len){
  return len>=9&&!(p[0]&~0x40)&&!p[1]&&!le(p+4)&&!p[6];
}
bool descriptorRequest(const uint8_t* p,unsigned len,uint16_t dst){
  return len==11&&descriptorHeader(p,len)&&le(p+2)==2&&le(p+9)==dst;
}
bool descriptorResponse(const uint8_t* p,unsigned len,uint16_t src){
  return len==25&&descriptorHeader(p,len)&&le(p+2)==0x8002&&!p[9]&&le(p+10)==src;
}
