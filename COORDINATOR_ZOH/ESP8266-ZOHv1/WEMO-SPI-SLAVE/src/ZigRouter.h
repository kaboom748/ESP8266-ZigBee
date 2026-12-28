// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Private implementation included inside ZigDevice's anonymous namespace.
// No application-specific objects are retained when the PHY releases the bank.
using zigchild::Child;
struct Watermark {
  uint8_t eui[8];
  uint32_t value,limit;
  uint8_t quality[3],samples;
  void sample(uint8_t q){
    if(!q)return;
    quality[2]=quality[1];quality[1]=quality[0];quality[0]=q;
    if(samples<3)++samples;
  }
  uint8_t lqi()const{
    if(samples<2)return quality[0];
    unsigned a=quality[0],b=quality[1],c=quality[2];
    if(samples==2)return (a+b+1)/2;
    const auto low=a<b?a:b,high=a>b?a:b;
    return c<low?low:c>high?high:c;
  }
};
// A page sequence sees stable row indices even if mesh routes age out
// between requests. Store only compact descriptors, never whole PSDUs.
template<unsigned N> struct MapView {
  uint32_t at;
  uint16_t reader;
  uint8_t count;
  bool valid;
  uint8_t rows[N][5];
  bool refresh(uint16_t src,unsigned start,uint32_t now){
    if(start&&valid&&reader==src&&now-at<15000u)return false;
    valid=true;reader=src;at=now;count=0;return true;
  }
};
struct Router {
  zigmesh::Mesh mesh;
  zigchild::Pool pool;
  Watermark rx[48];
  MapView<48> lqiView;
  MapView<32> routeView;
  Radio154::CapturedFrame inbox[4];
  unsigned head,size;
  uint32_t opened,duration,linkTime,beaconTime;
  // Keep recent grants across closes. An APS retry can use a fresh NWK
  // sequence even after a later request has superseded the original grant.
  struct Grant {uint32_t at;uint8_t aps,tsn,seconds;bool broadcast;};
  // Leave the shared radio bank free for JoinSession at startup.
  static Grant grants[8];
  uint8_t grantNext;
  bool permitBroadcast;
  uint8_t beaconSeq;
  uint16_t orphans[8];
  // Only live for the short interval while a second association request
  // is being answered. Pool removal clears the corresponding flags.
  uint16_t refusedAt[zigchild::capacity];
  uint8_t orphanNext;
  zigchange::Change change;
  uint32_t topoAt,topoWait,topoLive,topoPending,topoSent,topoAskedAt;
  uint8_t topoSeq;
  bool topoMulti;
  struct Read {uint32_t since;uint16_t child;uint8_t seq,endpoint;};
  Read reads[8];
  uint8_t readHead;
  uint32_t lastNetwork,lostAfter,probeTime,lastInput;
  uint8_t scanStep,bestCh,bestId;
  bool compactTried;
  bool healthy;
  uint32_t left(uint32_t now)const{return now-opened<duration?duration-(now-opened):0;}
  void permit(uint32_t now,uint8_t aps,uint8_t tsn,uint8_t seconds,bool broadcast){
    // R23 2.4.3.3.7.2. A new request supersedes the old one. A reused
    // ZDO sequence alone does not identify a duplicate. Always honor close.
    if(!seconds){duration=0;return;}
    if(seconds==255)seconds=254;
    for(const auto& g:grants)
      if(g.seconds==seconds&&g.aps==aps&&g.tsn==tsn&&g.broadcast==broadcast&&
         now-g.at<30000u)return;
    grants[grantNext++%8]={now,aps,tsn,seconds,broadcast};
    opened=now;duration=uint32_t(seconds)*1000u;permitBroadcast=broadcast;
  }
};
Router::Grant Router::grants[8];
static_assert(sizeof(Router)<=ziglink::routerBytes,"Router state overlaps CCA");
Router* rt;
#include "ZigAdmission.h"
void reloadMark(const uint8_t*,uint32_t);
uint32_t tick(){return ziglink::sessionMillis();}
void routerStats(){
  st.generation=store.generation;st.updateId=store.updateId;
  st.moveTo=rt?rt->change.channel:0;
  st.verifying=rt&&link.broadcastOnly?rt->bestCh:0;
  st.capacity=store.router?zigchild::capacity:0;
  st.children=st.queued=st.routes=st.neighbors=st.permit=0;
  if(!rt)return;
  st.children=rt->pool.count();st.queued=rt->pool.queued();
  for(auto& n:rt->mesh.neighbors)if(n.in)++st.neighbors;
  for(auto& r:rt->mesh.routes)if(r.cost)++st.routes;
  st.permit=(rt->left(tick())+999)/1000;
}
void restoreChild(const uint8_t* eui,uint16_t addr,uint8_t cap,uint8_t code){
  if(auto old=rt->pool.find(eui))rt->pool.remove(*old);
  if(!addr)return;
  auto c=rt->pool.add(addr,eui,cap,tick());
  if(!c||addr==st.address||addr==st.parent){rt->healthy=false;return;}
  c->timeoutCode=code;c->phase=zigchild::Active;
}
bool keepChild(const Child& c,bool active){
  if(store.child(c.eui,active?c.addr:0,c.cap,c.timeoutCode))return true;
  st.reason="storage";rt->healthy=false;return false;
}
void topologyStart(uint32_t);
bool activate(){
  void* mem=ziglink::routerSpace();
  if(!mem||!store.trusted||!store.router)return false;
  rt=new(mem) Router{};
  memset(rt->grants,0,sizeof rt->grants);
  rt->mesh.reset(st.address);
  const uint32_t now=tick();
  rt->mesh.confirm(st.parent,now);
  if(st.parent)rt->mesh.learn(0,st.parent,6,now);
  rt->linkTime=now-13000;rt->beaconTime=now-100;
  rt->beaconSeq=os_random();rt->healthy=true;
  rt->rx[0].value=rt->rx[0].limit=store.seen&&!store.received?1:store.received;
  memcpy(rt->rx[0].eui,link.peer.parent,8);
  if(!store.watermarks(reloadMark,restoreChild)||!rt->healthy){rt->~Router();rt=nullptr;return fail("storage");}
  topologyStart(now);
  rt->lastInput=rt->lastNetwork=rt->probeTime=now;rt->lostAfter=38000;
  link.broadcastOnly=link.beaconPending=false;
  st.beaconHeard=st.beaconSent=st.beaconBusy=st.beaconHeld=st.beaconDeferred=0;
  st.pathRequests=st.pathReplies=st.pathTsn=0;st.pathChild=0xffff;st.flow={};
  st.admit={};admissionTrace={};earlyDescriptor={};admissionAcks={};
  link.router=true;link.queue=rt->pool.pending;link.queued=0;
  running=true;st.reason="authorized";st.stage="secure";
  return true;
}
bool releaseRouter(){
  running=false;
  admissionAcks={};
  if(rt&&rt->healthy&&(rt->scanStep||link.broadcastOnly))st.reason="authorized";
  const bool restoreChannel=link.broadcastOnly;
  link.router=link.broadcastOnly=link.beaconPending=false;link.queue=nullptr;link.queued=0;
  if(rt){rt->~Router();rt=nullptr;}
  return ziglink::endSession()&&(!restoreChannel||Radio154::setChannel(st.channel));
}
void saveIncoming(const Radio154::CapturedFrame& frame,bool acked){
  // The only MAC command accepted during TX is a follow-up poll. Never
  // offer data in response to a poll for which we missed the ACK deadline.
  if(!frame.length||((frame.data[0]&7)==3&&(!acked||!link.pendingSent)))return;
  rt->inbox[(rt->head+rt->size++)%4]=frame;
  st.replies+=acked;
}
bool rawTx(uint8_t* p,unsigned length,bool indirect=false,bool model=false,uint16_t polled=0xffff){
  if(!rt->healthy||length>127||length<5)return false;
  put(p+length-2,Radio154::fcs(p,length-2));
  const bool ack=p[0]&32;
  for(unsigned i=0;i<(ack?3u:1u);++i){
    link.receiveAfter=ack&&rt->size<=2;
    link.indirect=indirect&&link.receiveAfter;
    link.repoll=nullptr;link.repollMore=false;
    // Association responses use an extended destination. The queue
    // identifies the same recipient by either short or extended address.
    if(link.receiveAfter&&polled<0xfff8)
      for(unsigned j=0;j<link.queued;++j)
        if(link.queue[j].address==polled){
          link.repoll=link.queue+j;
          link.repollMore=(p[0]&16)!=0;
          break;
        }
    if(i&&model)++st.flow.retries;
    const bool transmitted=ziglink::transact(link,p,length,link.indirect?24:link.receiveAfter?12:2);
    link.indirect=link.repollMore=false;link.repoll=nullptr;
    if(!transmitted){rt->healthy=false;st.reason="radio";return false;}
    if(link.receiveAfter&&link.frame.length){
      saveIncoming(link.frame,link.ackSent);
      saveIncoming(link.follow,link.followAck);
    }
    st.sent+=!link.busy;st.busy+=link.busy;st.acks+=link.ack;
    if(!link.busy&&(!ack||link.ack))return true;
    yield();
  }
  return false;
}
// NWK forwarding preserves the origin, sequence and APS envelope. Each hop
// authenticates the revised header with its own fresh outgoing frame counter.
bool emit(uint16_t hop,const uint8_t* nwk,unsigned h,const uint8_t* body,unsigned len,bool model=false,
          bool descriptor=false){
  if(h<8||!len||h+len>98||hop==st.address||(hop>=0xfff8&&hop!=0xffff))return false;
  if(!store.reserve()){st.reason="storage";rt->healthy=false;return false;}
  uint8_t buf[127]={uint8_t(hop==0xffff?0x41:0x61),0x88,++macSeq};
  put(buf+3,st.pan);put(buf+5,hop);put(buf+7,st.address);
  auto n=buf+9;memcpy(n,nwk,h);n[1]|=2;
  auto aux=n+h;aux[0]=0x28;memcpy(aux+1,&store.next,4);++store.next;
  memcpy(aux+5,st.eui,8);aux[13]=store.id.keyId;memcpy(aux+14,body,len);
  if(!zigsec::seal(store.id.key,n,h,len))return false;
  auto c=rt->pool.find(hop);
  if(c&&c->sleepy()){
    const bool queued=rt->pool.push(*c,buf,h+len+29,tick(),model,descriptor);
    if(model){if(queued)++st.flow.queued;else ++st.flow.overflow;}
    return queued;
  }
  const bool ok=rawTx(buf,h+len+29);
  if(!c&&hop!=0xffff){
    for(auto addr:rt->orphans)if(addr==hop&&addr)return ok;
    if(ok)rt->mesh.confirm(hop,tick());
    else rt->mesh.failed(hop);
  }
  return ok;
}
void flushDescriptor(Child& c){
  auto& q=earlyDescriptor;
  if(!q.forChild(c))return;
  if(tick()-q.since<7680u&&emit(c.addr,q.header,q.size,q.body,sizeof q.body,false,true)){
    if(observing(&c))++st.admit.queued;
    ++st.forwarded;
  }else{
    if(observing(&c))++st.admit.lost;
    ++st.dropped;
  }
  q={};
}
bool directAps(const uint8_t* a,unsigned len,uint16_t dest,uint16_t hop){
  uint8_t n[8]={0x48,2,0,0,0,0,30,++nwkSeq};
  put(n+2,dest);put(n+4,st.address);
  return emit(hop,n,sizeof n,a,len);
}
bool commandTo(uint16_t dest,uint16_t hop,const uint8_t* b,unsigned len,uint8_t radius=30){
  uint8_t n[16]={9,0x12,0,0,0,0,radius,++nwkSeq};
  put(n+2,dest);put(n+4,st.address);memcpy(n+8,st.eui,8);
  return emit(hop,n,sizeof n,b,len);
}
void linkStatus(uint32_t now){
  rt->linkTime=now;uint8_t body[50];
  unsigned len=rt->mesh.linkStatus(body,sizeof body,now);
  if(len&&!commandTo(0xfffc,0xffff,body,len,1))++st.dropped;
}

// A router needs a mesh entry, an authenticated sender slot and a bounded
// transaction for the association response. Once authenticated it is a
// regular router neighbor, not a polled child.
bool routerRoom(uint32_t now){
  for(const auto& c:rt->pool.children)
    if(c.phase&&c.routerCandidate())return false;
  bool space=false;
  for(const auto& n:rt->mesh.neighbors)
    if(!n.in||now-n.seen>=zigmesh::neighborMs){space=true;break;}
  if(space)for(const auto& w:rt->rx)if(!zigparent::ieee(w.eui))return true;
  return false;
}
void answerBeacon(uint32_t now){
  constexpr uint32_t sentGap=40,busyGap=8;
  ++st.beaconHeard;
  if(now-rt->beaconTime<sentGap){++st.beaconHeld;return;}
  rt->beaconTime=now;
  bool room=rt->pool.count()<zigchild::capacity&&rt->pool.queued()<zigchild::slots&&store.remaining()>4;
  // R23 table 3-79 specifies zero for the deprecated device depth.
  uint8_t b[28]={0,0x80,++rt->beaconSeq,0,0,0,0,255,0x0f,0,0,0,0x22,0};
  put(b+3,st.pan);put(b+5,st.address);memcpy(b+14,st.ext,8);
  if(room)b[13]|=128;
  if(room&&routerRoom(now))b[13]|=4;
  if(room&&rt->left(now))b[8]|=128;
  b[22]=b[23]=b[24]=255;
  b[25]=store.updateId;
  if(rawTx(b,sizeof b))++st.beaconSent;
  else{
    ++st.dropped;
    // Five busy CCA checks sent nothing. Allow a fresh request sooner,
    // still rate-limited from the start of this attempt, even across wrap.
    if(rt->healthy&&link.busy){
      ++st.beaconBusy;
      rt->beaconTime=now-(sentGap-busyGap);
    }
  }
}
uint16_t upstream(){
  const uint16_t via=rt->mesh.next(0,tick());
  return via==0xffff?st.parent:via;
}
bool sendUpdate(Child& c,uint8_t status,uint8_t sequence){
  if(!store.reserve())return false;
  // APS Update Device authenticated under this router's TC link key.
  uint8_t a[31]={0x61,sequence,0x20};
  memcpy(a+3,&store.next,4);++store.next;memcpy(a+7,st.eui,8);
  a[15]=6;memcpy(a+16,c.eui,8);put(a+24,c.addr);a[26]=status;
  if(!zigsec::seal(store.tc,a,2,12))return false;
  return directAps(a,sizeof a,0,upstream());
}
bool updateDevice(Child& c,uint8_t status){
  return sendUpdate(c,status,++apsSeq);
}
// Update Device requests an APS acknowledgement. A MAC ACK at the
// next router alone cannot end that transaction (R23 2.2.8.4.4).
void admissionUpdate(Child& c){
  ++c.updateAttempts();
  const bool ok=sendUpdate(c,1,c.tcSeq);
  c.tcAt=tick();
  if(!ok)++st.dropped;
  if(observing(&c)){
    ++st.admit.tries;st.admit.update+=ok;st.admit.lost+=!ok;
  }
}
bool retryUpdate(uint32_t now){
  for(auto& c:rt->pool.children)
    if(c.phase==zigchild::AwaitingKey&&now-c.seen<c.life()&&
       zigjoin::retryDue(c.updateAttempts(),now-c.tcAt)){
      admissionUpdate(c);
      return true; // one transaction per service call
    }
  return false;
}
bool observingWait(){
  auto c=rt->pool.find(st.admit.addr);
  return observing(c)&&c->phase==zigchild::AwaitingKey;
}
#include "ZigRejoin.h"
#include "ZigTopology.h"
#include "ZigMap.h"
// An extended poll following a rejected MAC association is asking for
// its association response. It must not extend an older child's lifetime
// or dequeue its indirect data. Keep the established short path available.
bool refusingAssociation(Child& c,uint32_t now){
  if(!c.refusing)return false;
  // Examined every service window, well within one 16-bit clock cycle.
  if(c.phase!=zigchild::Active||uint16_t(now-rt->refusedAt[&c-rt->pool.children])>=3500u){
    c.refusing=c.answered=false;
    return false;
  }
  return true;
}
void prepareAssociation(uint32_t now){
  for(auto& c:rt->pool.children){
    if(!refusingAssociation(c,now))continue;
    // This is a view of frame-pending addresses for one radio window.
    // It is rebuilt from the untouched data queue on the next iteration.
    unsigned k=0;
    while(k<link.queued&&link.queue[k].address!=c.addr)++k;
    if(k<link.queued){
      if(c.answered)memcpy(rt->pool.pending[k].eui,st.eui,8);
    }else if(!c.answered&&link.queued<zigchild::slots){
      auto& entry=rt->pool.pending[link.queued++];
      entry.address=0xffff; // never matches a valid short source
      memcpy(entry.eui,c.eui,8);
    }
  }
}
void associateChild(const uint8_t* eui,uint8_t cap,uint32_t now){
  const bool router=(cap&2)!=0;
  if(!rt->left(now)||!zigparent::ieee(eui)||(router&&(cap&0x8a)!=0x8a)||store.remaining()<5||
      !memcmp(eui,st.eui,8)||!memcmp(eui,store.route.center,8)||!memcmp(eui,link.peer.parent,8))return;
  auto& pool=rt->pool;
  Child* c=pool.find(eui);
  const bool retry=c!=nullptr;
  if(retry){
    // A MAC association by itself must never evict an authorized child.
    if(c->phase==zigchild::Active){
      c->refusing=true;c->answered=false;
      rt->refusedAt[c-pool.children]=uint16_t(now);
      return;
    }
    // The indirect reply expires before the Associated slot. Restore just
    // that reply on a matching request, within the original 10 s lease.
    if(c->phase!=zigchild::Associated||c->cap!=cap||now-c->seen>=c->life())return;
    if(observing(c))++st.admit.assoc;
    if(auto f=pool.first(c->addr,now)){
      // Expiry can fall inside the RX window after pool.prepare().
      if(now-f->since>=7680&&f->length==27&&(f->data[0]&7)==3&&f->data[21]==2)
        f->since=now;
      return;
    }
  }else{
    if(router&&!routerRoom(now))return;
    // An unauthenticated association must not displace an existing neighbor.
    for(const auto& peer:rt->mesh.neighbors)
      if(peer.in&&now-peer.seen<zigmesh::neighborMs&&peer.markSlot&&peer.markSlot<=48&&
         !memcmp(eui,rt->rx[peer.markSlot-1].eui,8))return;
    for(unsigned i=0;i<16&&!c;++i){
      const uint16_t addr=os_random()%0xfff7+1;
      if(addr!=st.address&&addr!=st.parent&&rt->mesh.next(addr,now)==0xffff){
        bool occupied=false;
        for(const auto& peer:rt->mesh.neighbors)
          if(peer.in&&peer.addr==addr&&now-peer.seen<zigmesh::neighborMs){occupied=true;break;}
        if(!occupied)c=router?pool.pendingRouter(addr,eui,cap,now):pool.add(addr,eui,cap,now);
      }
    }
    if(!c){++st.dropped;return;}
    admissionAcks.prune(now,false);
    admissionTrace={};st.admit={};st.admit.addr=c->addr;
    st.admit.broadcast=rt->permitBroadcast;
    memcpy(st.admit.eui,eui,8);st.admit.stage="associated";st.admit.assoc=1;
  }
  uint8_t a[27]={0x63,0xcc,++macSeq};
  put(a+3,st.pan);memcpy(a+5,eui,8);memcpy(a+13,st.eui,8);a[21]=2;put(a+22,c->addr);
  if(!pool.push(*c,a,sizeof a,now)){
    if(observing(c)){++st.admit.lost;if(!retry)endAdmission("removed");}
    if(!retry)pool.remove(*c);
    ++st.dropped;
  }
}
void macCommand(const uint8_t* d,unsigned len,uint32_t now,bool pending){
  if(len==10&&d[7]==7){answerBeacon(now);return;}
  unsigned h=header(d);
  if(h+3>len)return;
  bool ext=(d[1]>>6)==3;
  if(d[h]==1&&ext&&h+4==len){associateChild(d+h-8,d[h+1],now);return;}
  if(d[h]!=4||h+3!=len)return;
  Child* c=ext?rt->pool.find(d+h-8):rt->pool.find(le(d+h-2));
  if(!c){if(!ext)orphanPoll(le(d+h-2),pending);return;}
  if(ext&&refusingAssociation(*c,now)){
    if(!pending||c->answered)return;
    uint8_t deny[27]={0x63,0xcc,++macSeq};
    put(deny+3,st.pan);memcpy(deny+5,c->eui,8);memcpy(deny+13,st.eui,8);
    deny[21]=2;put(deny+22,0xffff);deny[24]=2; // PAN access denied
    c->answered=rawTx(deny,sizeof deny);
    return;
  }
  if(c->phase==zigchild::Active){c->seen=now;topologyLive(*c);}
  else if(now-c->seen>=c->life())return;
  const bool track=observing(c);
  auto& a=st.admit;
  if(track){++a.polls;a.pending+=pending;}
  ++st.polls;
  if(!pending)return;
  auto f=rt->pool.first(c->addr,now);
  if(!f||now-f->since>=7680u)return;
  ++st.pending;
  // The poll ACK describes the first packet. The indirect MAC data
  // frame itself must indicate whether this same child can poll again.
  // rawTx recomputes the FCS. The NWK envelope remains unchanged.
  if(rt->pool.queued(c->addr)>1)f->data[0]|=16;
  else f->data[0]&=~16;
  if(f->model)++st.flow.offered;
  if(track&&f->delivery)++a.keySent;
  // Handle a rapid second poll after key transport. rawTx limits a
  // pending ACK to this child after the first frame's ACK.
  if(!rawTx(f->data,f->length,c->phase>=zigchild::Delivered,f->model,c->addr))return;
  if(track&&f->delivery){++a.keyAck;if(!a.secure)a.stage="delivered";}
  if(track&&f->descriptor)++a.delivered;
  if(f->model)++st.flow.delivered;
  noteRejoinDelivery(*c,*f);
  bool assoc=(f->data[0]&7)==3;
  *f={};
  if(assoc){
    c->phase=zigchild::AwaitingKey;c->seen=now;
    if(track){++a.resp;a.stage="waiting";}
    c->tcSeq=++apsSeq;c->updateAttempts()=0;
    admissionUpdate(*c);
  }
}
// Forward only the opaque APS-protected Transport Key for the pending child.
// The parent must never substitute its own network key.
bool tunnel(const uint8_t* body,unsigned length,uint16_t hop,bool secured){
  if(length!=63||body[0]!=0x0e)return false;
  Child* c=rt->pool.find(body+1);
  if(!c||c->phase!=zigchild::AwaitingKey||tick()-c->seen>=c->life())return false;
  const auto inner=body+9;
  if(!zigparent::secureCommand(inner[0])||inner[2]!=0x30||memcmp(inner+7,store.route.center,8))return false;
  uint8_t d[73]={0x61,0x88,++macSeq};
  put(d+3,st.pan);put(d+5,c->addr);put(d+7,st.address);
  d[9]=8;put(d+11,c->addr);put(d+13,st.address);d[15]=1;d[16]=++nwkSeq;
  memcpy(d+17,inner,54);
  const bool track=observing(c);
  auto& a=st.admit;
  if(track){++a.tunnel;a.keySent+=!c->sleepy();}
  if(!(c->sleepy()?rt->pool.push(*c,d,sizeof d,tick(),false,false,true):rawTx(d,sizeof d))){
    if(track)++a.lost;
    return false;
  }
  if(track){a.keyAck+=!c->sleepy();a.stage=c->sleepy()?"queued":"delivered";}
  c->phase=zigchild::Delivered;c->seen=tick();
  flushDescriptor(*c);
  // The initial Tunnel is addressed to this router, not the sleepy
  // child. It can be our only reverse path before the first Request Key.
  // The hop was authenticated at NWK. A different relay from the selected
  // parent also needs an authenticated outer TC command.
  const bool knownHop=!hop||hop==st.parent;
  if(knownHop||secured)c->rememberReturn(hop,c->seen,knownHop&&c->sleepy());
  return true;
}
void localData(uint8_t* p,unsigned n,uint16_t src,uint16_t hop,bool broadcast,uint16_t dst=0xffff){
  if(n<2)return;
  requestFrom=src;requestHop=hop;
  if(!src&&!broadcast&&dst==st.address&&n==2&&p[0]==0x12){
    for(auto& c:rt->pool.children)
      if(c.phase==zigchild::AwaitingKey&&c.updateAttempts()&&c.tcSeq==p[1]&&tick()-c.seen<c.life()){
        c.updateAttempts()=0;
        if(observing(&c))++st.admit.tcAck;
        break;
      }
    return;
  }
  if(n>=8&&!(p[0]&3)&&!le(p+4)&&(le(p+2)==0x38||le(p+2)==0x34)){
    st.mgmtCluster=le(p+2);st.mgmtControl=p[0];st.mgmtLength=n;st.mgmtResult=1;st.mgmtId=0;
    if(n==18&&st.mgmtCluster==0x34&&!(p[0]&0xb3)){
      if(src||broadcast)st.mgmtResult=4;
      else if(p[1]||p[6])st.mgmtResult=5;
      else if(memcmp(p+9,st.eui,8))st.mgmtResult=6;
      else if(p[17]&0x3f)st.mgmtResult=7;
    }
  }
  if((p[0]&3)==1){
    if(src||broadcast||n<3)return;
    const unsigned control=p[0],seq=p[1];
    uint32_t counter=0;
    if(control&32){
      if(n<20||p[2]!=0x20||memcmp(p+7,store.route.center,8)||
         !zigsec::open(store.tc,p,2,n-19)){
        if(observingWait())++st.admit.tcDrop;
        return;
      }
      counter=le32(p+3);p+=15;n-=19;
    }else {p+=2;n-=2;}
    // Only retry the ACK after NWK replay checks and any required APS
    // authentication. A plain Remove Device never enters this path.
    const bool retryable=dst==st.address&&((control==0x61&&n==9&&p[0]==7)||
      ((control==0x41||control==0x61)&&n==63&&p[0]==0x0e));
    auto acknowledge=[&](bool first){
      if(!(control&64))return;
      if(first&&retryable)admissionAcks.remember(p,n,control,seq,counter,tick());
      uint8_t ack[]={0x12,uint8_t(seq)};directAps(ack,2,0,hop);
    };
    if(retryable&&admissionAcks.retry(p,n,control,seq,counter,tick())){
      acknowledge(false);return;
    }
    // R23 4.4.11.3. Count only a command naming this provisional
    // joiner. Preserve every established child, including on retries.
    if(dst==st.address&&n==9&&p[0]==7&&(control&~0x60u)==1){
      auto c=rt->pool.find(p+1);
      if(!c||c->phase!=zigchild::AwaitingKey||tick()-c->seen>=c->life())return;
      if(!(control&32)){
        if(observing(c))++st.admit.removeNwk;
        return;
      }
      if(observing(c))++st.admit.removeAps;
      // An authenticated TC refusal ends this transaction without
      // extending the provisional lease or promoting the child.
      c->updateAttempts()=0;
      c->phase=zigchild::Denied;
      if(earlyDescriptor.forChild(*c)){
        earlyDescriptor={};++st.dropped;
        if(observing(c))++st.admit.lost;
      }
      if(observing(c))endAdmission("denied");
      acknowledge(true);
      return;
    }
    if(n&&p[0]==0x0e){
      if(!tunnel(p,n,hop,control&32)){
        if(n>=9&&observingWait()&&!memcmp(p+1,st.admit.eui,8))++st.admit.tunnelReject;
        ++st.dropped;return;
      }
      acknowledge(true);
    }
    return;
  }
  if(n>=8&&!le(p+4)&&(le(p+2)==0x31||le(p+2)==0x32)){
    if(!broadcast&&dst==st.address)mapRequest(p,n,src,hop);
    return;
  }
  if((p[0]&0xb3)||n<9)return;
  if(topologyData(p,n,src,hop,broadcast,dst))return;
  if(!src&&!le(p+4)&&!p[1]&&!p[6]&&le(p+2)==0x38){
    if(n==15&&p[13]==0xfe)st.mgmtId=p[14];
    if(!rt->change.channelRequest(p,n,src,st.pan,store.updateId,tick())){++st.dropped;st.mgmtResult=2;}
    else st.mgmtResult=3;
    return;
  }
  if(zigchange::leaveSelf(p,n,src,broadcast,st.eui)){
    st.mgmtResult=3;
    if(p[0]&64){
      uint8_t ack[]={2,0,0x34,0,0,0,0,p[7]};
      directAps(ack,sizeof ack,0,hop);
    }
    // R23 2.4.3.3.5.2. Send the transaction response before announcing
    // departure. Give the peer a bounded interval to process it before
    // the Leave notification can remove its pending ZDO transaction.
    uint8_t rsp[]={0x40,0,0x34,0x80,0,0,0,++apsSeq,p[8],0};
    bool delivered=directAps(rsp,sizeof rsp,0,hop);
    if(!delivered&&rt->healthy){
      delay(35);delivered=directAps(rsp,sizeof rsp,0,hop);
    }
    if(!rt->healthy)return;
    if(!delivered){++st.dropped;st.mgmtResult=8;}
    else delay(160);
    // For a request explicitly naming this router, the self-removal
    // procedure sets both RemoveChildren and Rejoin to FALSE.
    const bool rejoin=memcmp(p+9,st.eui,8)&&(p[17]&128);
    uint8_t notice[]={4,uint8_t(rejoin?0x20:0)};
    commandTo(0xfffd,0xffff,notice,2,1);
    st.reason=rejoin?"rejoin_required":"parent_leave";rt->healthy=false;
    return;
  }
  if(!src&&le(p+2)==0x36&&!le(p+4)&&!p[1]&&!p[6]&&n>=11){
    rt->permit(tick(),p[7],p[8],p[9],broadcast);
    if(!broadcast){
      if(p[0]&64){
        uint8_t ack[]={2,0,0x36,0,0,0,0,p[7]};
        directAps(ack,sizeof ack,0,hop);
      }
      uint8_t rsp[10]={0x40,0,0x36,0x80,0,0,0,++apsSeq,p[8],0};
      directAps(rsp,sizeof rsp,0,hop);
    }
    return;
  }
  if(!broadcast)interview(p,n);
}

// Counters are tracked by the transmitting IEEE address, including across
// ZSTOP and reset. A sudden reset may discard the end of a reserved block.
Watermark* watermark(const uint8_t* eui){
  for(auto& w:rt->rx)if(!memcmp(w.eui,eui,8))return &w;
  for(auto& w:rt->rx)if(!zigparent::ieee(w.eui)){memcpy(w.eui,eui,8);return &w;}
  return nullptr;
}
void reloadMark(const uint8_t* eui,uint32_t last){
  if(auto w=watermark(eui))w->value=w->limit=last;
  else rt->healthy=false;
}
bool checkCounter(const uint8_t* eui,uint32_t count,bool child){
  if(!zigparent::ieee(eui)||!memcmp(eui,st.eui,8)||count==0xffffffffu)return false;
  auto w=watermark(eui);
  if(!w||(w->limit&&count<=w->value))return false;
  if(!w->limit||count>w->limit){
    const uint32_t skip=child?1:3;
    uint32_t last=count>0xffffffffu-skip?0xffffffffu:count+skip;
    if(!store.mark(eui,last)){rt->healthy=false;st.reason="storage";return false;}
    w->limit=last;
  }
  w->value=count;
  return true;
}
#include "ZigRecovery.h"
void discover(uint16_t dst,uint32_t now){
  uint8_t req[14];unsigned size=rt->mesh.request(dst,req,sizeof req,now);
  if(size)commandTo(0xfffc,0xffff,req,size);
}
// Match bounded, overlapping Basic.ModelIdentifier reads. An older retry
// can arrive after the next request. Queueing alone never proves delivery.
enum class Model { Other,Read,Response };
Model classifyModel(const uint8_t* p,unsigned len,uint16_t src,uint16_t dst){
  if(len<13||(p[0]&~0x40)||le(p+2)||le(p+4)!=0x0104||!p[1]||!p[6]||
     (p[8]&~0x18)||le(p+11)!=5)return Model::Other;
  if(!src&&len==13&&!(p[8]&8)&&!p[10])return Model::Read;
  if(!dst&&src&&(p[8]&8)&&p[10]==1&&len>=16&&
     !p[13]&&p[14]==0x42&&p[15]&&len==16u+p[15])return Model::Response;
  return Model::Other;
}
void tracePath(const uint8_t* p,unsigned len,uint16_t src,uint16_t dst,uint32_t now){
  const auto kind=classifyModel(p,len,src,dst);
  if(kind==Model::Read){
    ++st.pathRequests;
    for(auto& q:rt->reads)if(q.child==dst&&q.seq==p[9]&&q.endpoint==p[1]){
      q.since=now;return;
    }
    rt->reads[rt->readHead++%8]={now,dst,p[9],p[1]};
  }else if(kind==Model::Response){
    for(auto& q:rt->reads)if(q.child==src&&q.seq==p[9]&&q.endpoint==p[6]&&now-q.since<30000){
      ++st.pathReplies;st.pathChild=src;st.pathTsn=p[9];q={};return;
    }
  }
}
bool routeFrame(uint8_t* d,unsigned length,uint32_t now,unsigned quality=0){
  if(length<11||(d[1]>>6)!=2)return false;
  const unsigned mac=header(d);
  if(length<mac+29)return false;
  auto n=d+mac;
  const unsigned size=length-mac-2;
  const uint16_t hop=le(n-2),src=le(n+4),dst=le(n+2);
  const bool broadcast=dst>=0xfff8,cmd=n[0]&1;
  if(hop>=0xfff8||src>=0xfff8||src==st.address||(n[0]&62)!=8||
     (n[1]&~0x3e)||!(n[1]&2)||!n[6])return false;
  if(le(d+5)==0xffff&&!broadcast)return false;
  unsigned h=8;
  if(n[1]&8){
    if(h+8>size||(dst==st.address&&memcmp(n+h,st.eui,8)))return false;
    h+=8;
  }
  const uint8_t* origin=nullptr;
  if(n[1]&16){if(h+8>size)return false;origin=n+h;h+=8;}
  uint8_t* route=nullptr;
  if(n[1]&4){
    if(broadcast)return false;
    route=n+h;h=zigparent::skipRoute(n,size,h);if(!h)return false;
  }
  if(h+18>=size)return false;
  auto aux=n+h;
  auto from=rt->pool.find(hop);
  auto& diag=st.admit;
  const bool traced=observing(from);
  const auto refused=[&](){
    if(traced)++diag.reject;
    else if(!src&&dst==st.address&&observingWait())++diag.tcDrop;
    return false;
  };
  // Zigbee 3.3.1.1.8. End Device Initiator is covered by the received
  // MIC. It is legal only for a direct child, and is cleared on relay.
  const bool mayRejoin=cmd&&src==hop&&dst==st.address&&origin&&!route&&n[6]==1&&size==h+20;
  if((n[1]&0x20)&&(!from||from->routerCandidate())&&!mayRejoin)return false;
  if(aux[0]!=0x28||aux[13]!=store.id.keyId||
     (from&&(!from->matches(aux+5)||from->phase<zigchild::Delivered||src!=hop))||
     (hop==st.parent&&memcmp(aux+5,store.id.parent,8))||
     (!hop&&memcmp(aux+5,store.route.center,8))||
     (origin&&src==hop&&memcmp(origin,aux+5,8))||
     (from&&from->phase!=zigchild::Active&&now-from->seen>=from->life()))return refused();
  unsigned len=size-h-18;
  if(!zigsec::open(store.id.key,n,h,len))return refused();
  auto body=aux+14;
  if(link.broadcastOnly){
    const bool verified=cmd&&!from&&n[6]==1&&le(d+3)==st.pan&&le(d+5)==0xffff&&
                        verifyRecovery(src,hop,dst,aux,len,now);
    if(verified)pruneAdmission(now,true);
    return verified;
  }
  if(cmd&&body[0]==6)return mayRejoin&&secureChildRejoin(src,origin,body[1],le32(aux+1),now);
  if((n[1]&0x20)&&!from)return false;
  const auto model=cmd||broadcast?Model::Other:classifyModel(body,len,src,dst);
  if(!checkCounter(aux+5,le32(aux+1),from&&!from->routerCandidate())){
    if(model!=Model::Other&&rt->healthy){
      for(const auto& w:rt->rx)if(w.limit&&!memcmp(w.eui,aux+5,8)&&le32(aux+1)<=w.value)
        {++st.flow.stale;break;}
    }
    return refused();
  }
  // The first fresh, NWK-authenticated direct transmission after Transport
  // Key proves possession. No association, MAC ACK or poll can do this.
  // Preserve the replay watermark. The mesh now handles forwarding,
  // management leave, route discovery and LQI as for any router neighbor.
  if(from&&from->routerCandidate()){
    if(traced){++diag.secure;endAdmission("active");}
    rt->pool.remove(*from);
    from=nullptr;
    rt->mesh.confirm(hop,now);
  }
  if(from){
    n[1]&=~0x20;
    if(from->phase!=zigchild::Active){
      if(!keepChild(*from,true))return false;
      // A verified uplink retires only this child's obsolete transport
      // if it received the frame and the router missed its MAC ACK.
      for(auto& f:rt->pool.frames)if(f.length&&f.addr==from->addr&&f.delivery)f={};
    }
    if(traced){++diag.secure;diag.stage="active";}
    from->phase=zigchild::Active;from->seen=now;topologyLive(*from);
  }
  else {rt->mesh.hear(hop,now);heardNetwork(now);}
  // Use the authenticated immediate sender, not the original NWK source
  // of a forwarded payload. Never learn identities from a MAC-only poll.
  recordMapSender(hop,aux+5,from!=nullptr,quality);
  auto child=rt->pool.find(dst);
  // A TC command or APS ACK ends the retry opportunity. ZDO interview
  // data can arrive during admission without answering Request Key.
  const bool apsCommand=!cmd&&len>=3&&(body[0]&3)==1;
  const bool apsAck=!cmd&&len>=2&&(body[0]&3)==2;
  if(!src&&child&&(apsCommand||apsAck))child->stopJoinRetry();
  if(!(cmd&&body[0]==1)&&rt->mesh.duplicate(src,n[7],now)){++st.duplicates;return true;}
  const bool askDesc=!cmd&&!src&&child&&descriptorRequest(body,len,dst);
  const bool traceReq=askDesc&&observing(child);
  const bool traceRsp=!cmd&&!dst&&traced&&descriptorResponse(body,len,src)&&admissionTrace.match(body[8],now);
  if(traceReq)++diag.req;
  if(traceRsp)++diag.rsp;
  if(from&&model==Model::Response)++st.flow.replies;
  if(!from){
    if(src!=hop)rt->mesh.learn(src,hop,6,now);
    if(route)rt->mesh.sourceRouted(src);
  }
  if(cmd){
    if(body[0]==1||body[0]==2||body[0]==8){
      if(from)return false;
      auto target=body[0]==1&&len>=6?rt->pool.find(le(body+3)):nullptr;
      if(target&&target->phase!=zigchild::Active)target=nullptr;
      auto a=rt->mesh.command(src,hop,dst,body,len,now,target!=nullptr,origin,target?target->eui:st.eui);
      if(a.kind==zigmesh::Action::Reply)return commandTo(a.dst,a.next,a.bytes,a.len);
      if(a.kind!=zigmesh::Action::Relay)return a.kind==zigmesh::Action::Handled;
    }else if(body[0]==0x0b&&from&&dst==st.address&&len==3){
      const auto timeout=zigchild::timeoutMs(body[1]);
      if(timeout&&!body[2]&&from->timeoutCode!=body[1]){
        from->timeoutCode=body[1];
        if(!keepChild(*from,true))return false;
      }
      uint8_t b[]={0x0c,uint8_t(!timeout?1:body[2]?2:0),3};
      return childCommand(*from,b,sizeof b);
    }else if(body[0]==10){
      if(!origin||memcmp(origin,store.route.center,8)||(n[1]&8)||
         !rt->change.panRequest(body,len,src,dst,st.ext,st.channel,store.updateId,now))return false;
    }else if(body[0]==4&&len==2){
      if(from&&!(body[1]&64)){
        if(!(body[1]&32))updateDevice(*from,2);
        if(!keepChild(*from,false))return false;
        if(traced){diag.lost+=rt->pool.queued(from->addr);endAdmission("removed");}
        st.dropped+=rt->pool.queued(from->addr);rt->pool.remove(*from);return true;
      }
      if(!src&&dst==st.address&&(body[1]&64)){
        st.reason=(body[1]&32)?"rejoin_required":"parent_leave";rt->healthy=false;return true;
      }
      if(!(body[1]&64)&&src==hop)rt->mesh.failed(hop);
    }else if(body[0]==5&&dst!=st.address){
      if(len<2||len!=2+2u*body[1]||h+len+2>98)return false;
      put(body+len,st.address);++body[1];len+=2;
    }
  }else if(dst==st.address||broadcast)localData(body,len,src,hop,broadcast,dst);
  if(dst==st.address||(broadcast&&n[6]<=1))return true;
  // Count only new NWK-authenticated APS commands, never APS ACKs,
  // tunneled transport, announcements, interview data or MAC retries.
  const bool up=apsCommand&&from&&!dst,down=apsCommand&&!src&&child;
  if(n[6]<=1||!rt->healthy){
    if(up||down)++st.childMiss;
    if(traceReq||traceRsp)++diag.lost;
    return false;
  }
  --n[6];
  uint16_t next=0xffff;
  if(route)next=zigmesh::Mesh::sourceRoute(route,size-(route-n),st.address,dst);
  else if(!broadcast)next=child?dst:rt->mesh.next(dst,now);
  bool returning=false;
  // A missed MAC ACK can invalidate a coordinator route during admission.
  // Try this child's recent reverse hop once, only in the absence of a
  // normal route. Never override source routing or relay through a child.
  if(!route&&!cmd&&!dst&&from&&next==0xffff&&from->hasDirectReturn(now)){
    const uint16_t back=from->tcHop;from->tcValid=false;from->stopJoinRetry();
    if(back<0xfff8&&back!=st.address&&back!=hop&&!rt->pool.find(back)){
      next=back;returning=true;
    }
  }
  if(!broadcast&&next==0xffff){
    if(traceReq||traceRsp)++diag.lost;
    if(up||down)++st.childMiss;
    if(!route&&(n[0]&0xc0)==0x40)discover(dst,now);
    return false;
  }
  // A next-hop MAC ACK does not prove that the TC got the request. Only
  // consider the protected commissioning envelope this endpoint sends.
  // Do not inspect its ciphertext or generate a retransmission here.
  const bool admission=up&&!route&&!returning&&next!=hop&&from->tcJoin&&
      from->hasDirectReturn(now)&&len==21&&body[0]==0x61&&body[2]==0x20&&
      from->matches(body+7);
  if(admission&&from->tcSent&&body[1]==from->tcSeq){
    const uint16_t back=from->tcHop;
    from->stopJoinRetry(); // one matching retry, including a failed TX
    if(back!=next&&(!back||back==st.parent)&&back!=st.address&&back!=hop&&
       !rt->pool.find(back))next=back;
  }
  const bool toChild=askDesc&&next==dst&&next!=hop;
  if(toChild&&child->sleepy()&&child->phase==zigchild::AwaitingKey&&
     now-child->seen<child->life()&&earlyDescriptor.hold(*child,n,h,body,now)){
    if(traceReq)admissionTrace.remember(body[8],now);
    return true;
  }
  if(next==hop||(child&&child->phase<zigchild::Delivered)||
     !emit(next,n,h,body,len,model==Model::Read&&child&&next==dst,toChild)){
    if(traceReq||traceRsp)++diag.lost;
    if(up||down)++st.childMiss;
    return false;
  }
  if(traceReq&&toChild){
    admissionTrace.remember(body[8],now);
    if(child->sleepy())++diag.queued;else ++diag.delivered;
  }
  if(traceRsp)++diag.relayed;
  if(admission&&from->tcJoin&&!from->tcSent){
    if(next==from->tcHop)from->stopJoinRetry();
    else {from->tcSeq=body[1];from->tcSent=true;}
  }
  if(up)++st.childUp;
  if(down&&next==dst)++st.childDown;
  // An APS ACK may use the one shot just before Verify Key. After a
  // successful MAC exchange, restore the original parent's passive route
  // as at startup. A failed transmission never installs a route.
  if(returning&&next&&next==st.parent)rt->mesh.learn(0,next,6,tick());
  // Keep the original tunnel hop and expiry throughout the one-shot retry.
  if(!cmd&&!src&&child&&!child->tcJoin&&next==dst&&(!hop||(down&&hop==st.parent)))
    child->rememberReturn(hop,now);
  if(from&&model==Model::Response)++st.flow.relayed;
  if(!cmd&&!broadcast&&((child&&next==dst&&!src)||(from&&!dst)))
    tracePath(body,len,src,dst,now);
  ++st.forwarded;return true;
}
bool rotationDue(uint32_t now){
  const unsigned free=store.remaining();
  if(free>40||rt->compactTried)return false;
  // Prefer an idle interval after the child has polled and answered.
  // Keep enough space for simultaneous child expirations, security
  // reservations, a pending move and the final local forget record.
  if(free<=16||free<=rt->pool.count()+6)return true;
  return !rt->size&&!rt->pool.queued()&&!link.broadcastOnly&&!rt->change.channel&&
         now-rt->lastInput>=320;
}
void serviceWindow(){
  uint32_t now=tick();
  if(rotationDue(now)){
    // At most one unsuccessful attempt per activation. A layout with
    // no second empty sector must retain the original fail-closed limit.
    rt->compactTried=!store.compact();
    if(!store.valid){st.reason="storage";rt->healthy=false;return;}
    now=tick();
  }
  const bool moving=rt->change.due(now);
  if(moving||link.broadcastOnly||rt->scanStep||now-link.beaconAt>=40)link.beaconPending=false;
  if(moving){
    const auto change=rt->change;
    if(!store.updateChannel(change.channel,change.id,change.pan)){
      st.reason="storage";rt->healthy=false;return;
    }
    st.pan=link.peer.pan=change.pan;st.channel=change.channel;
    resetMap();
    if(!ziglink::retuneSession(change.channel)){
      st.reason="radio";rt->healthy=false;return;
    }
    // Discard queued PSDUs bound to the old PAN. Invalidate reception
    // from the old channel and close admission on any network move.
    pruneAdmission(now,true);
    for(auto& f:rt->pool.frames)if(f.length&&le(f.data+3)!=st.pan){f={};++st.dropped;}
    rt->head=rt->size=rt->duration=0;rt->change={};
    memset(rt->orphans,0,sizeof rt->orphans);rt->orphanNext=0;
    st.sent=st.acks=st.busy=0;now=tick();
    rt->linkTime=now-14000;
    memset(rt->reads,0,sizeof rt->reads);rt->pool.clearDirectReturns();topologyStart(now);heardNetwork(now);
  }
  rt->mesh.age(now);
  if(!rt->left(now))rt->duration=0;
  for(auto& c:rt->pool.children)
    if(c.phase==zigchild::Active&&now-c.seen>=c.life()&&!keepChild(c,false))return;
  if(!moving)pruneAdmission(now);
  link.queued=rt->pool.prepare(now,st.dropped,&st.flow.expired);
  prepareAssociation(now);
  prepareOrphans();
  // saveIncoming records a MAC command only after ACK with FP=1.
  // Drain through the promised poll in FIFO order. Parent announcements
  // and link status can wait until this bounded inbox has been served.
  bool promised=false;
  for(unsigned i=0;i<rt->size;++i)
    if((rt->inbox[(rt->head+i)%4].data[0]&7)==3){promised=true;break;}
  if(!promised&&!link.broadcastOnly&&topologyTick(now))return;
  if(recoveryStep(now)){link.beaconPending=false;return;}
  if(!rt->size&&!link.broadcastOnly&&!rt->scanStep&&retryUpdate(now))return;
  if(!promised&&!link.broadcastOnly&&now-rt->linkTime>=15000){linkStatus(now);return;}
  if(rt->size){
    link.frame=rt->inbox[rt->head];rt->head=(rt->head+1)%4;--rt->size;
    // saveIncoming records only commands that received an ACK with FP.
    // The listen-only follow slot accepts data frames exclusively.
    link.pendingSent=(link.frame.data[0]&7)==3;
  }else{
    // Child traffic and network maintenance have priority over discovery.
    if(link.beaconPending){
      link.beaconPending=false;
      ++st.beaconDeferred;
      answerBeacon(now);
      return;
    }
    link.receiveAfter=true;
    // Amortize clock setup only on an idle, stable network.
    const unsigned listenMs=link.broadcastOnly||rt->scanStep||rt->change.channel||rt->pool.queued()?90:140;
    if(!ziglink::transact(link,nullptr,0,listenMs)){rt->healthy=false;st.reason="radio";return;}
    ++st.windows;st.bad+=link.bad;st.replies+=link.ackSent;
    if(link.follow.length){
      rt->inbox[(rt->head+rt->size++)%4]=link.follow;
      st.replies+=link.followAck;
    }
    if(!link.frame.length)return;
  }
  ++st.rx;rt->lastInput=now=tick();
  // TX reuses the shared exchange. Preserve this input for ACK plus response.
  Radio154::CapturedFrame frame=link.frame;
  if((frame.data[0]&7)==3){if(!link.broadcastOnly)macCommand(frame.data,frame.length,now,link.pendingSent);}
  else if(!routeFrame(frame.data,frame.length,now,frame.linkQuality))++st.dropped;
}
