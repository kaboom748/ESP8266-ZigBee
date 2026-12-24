// SPDX-License-Identifier: GPL-3.0-or-later
// Commissioning, endpoint and interview adapted from esp32s3-zigbee-sdr
// (c) 2026 Danilo Campos. See LICENSE-daniloc.txt for the original MIT grant.
#include "ZigDevice.h"
#include "ZigLink.h"
#include "ZigParent.h"
#if !defined(RADIO154_HOST_JOIN_TEST) || defined(ARDUINO) || defined(ESP8266)
#include "ZigSecurity.h"
#endif
#include "ZigStore.h"
#include "ZigMesh.h"
#include "ZigChildren.h"
#include "ZigChanges.h"
#include <new>
#if !defined(RADIO154_HOST_JOIN_TEST) || defined(ARDUINO) || defined(ESP8266)
extern "C" {
#include <user_interface.h>
}
#endif
namespace ZigDevice {
namespace {
Status st;
zigstore::Journal store;
ziglink::Exchange link;
uint8_t macSeq,nwkSeq,apsSeq;
uint8_t zclSeq;
zigsensor::Readings values{2250,4800};
uint32_t reports;
zigauto::Schedule schedule;
zigparent::Discovery discovery;
enum class Commission {Idle,Requested,Verifying,Accepted};
Commission phase;
struct JoinSession {
  zigjoin::Inbox<Radio154::CapturedFrame> inbox;
  zigjoin::DirectCounter center;
};
JoinSession* joining;
zigjoin::TrustTx trustTx;
void captureJoin(const Radio154::CapturedFrame& frame,bool acked){
  if(!frame.length)return;
  ++st.rx;st.replies+=acked;
  // The duplicate was acknowledged at MAC level. It carries no NWK data.
  if(link.peer.repeatAssociation(frame.data,frame.length))return;
  if(!joining->inbox.push(frame))++st.join.overflow;
}
void collectJoin(){
  captureJoin(link.frame,link.ackSent);
  captureJoin(link.follow,link.followAck);
  link.frame.length=link.follow.length=0;
}
const uint8_t legacy[]="ZigBeeAlliance09";
uint8_t capability(){return store.router?0x8e:0x84;} // FFD, mains, Rx-on for router
bool running;
bool directAps(const uint8_t* a,unsigned n,uint16_t dest,uint16_t hop);
uint16_t requestFrom,requestHop;
bool routerActive(){return store.router&&running;}
bool endpointActive(){
  return !store.router&&store.config.enabled&&store.valid&&st.saved&&store.trusted&&
         phase==Commission::Accepted&&!strcmp(st.stage,"secure")&&Radio154::boostAvailable();
}
bool makeRoom(unsigned required){
  if(!store.valid)return false;
  if(store.remaining()>=required)return true;
  return store.compact()&&store.remaining()>=required;
}
uint16_t le(const uint8_t* p){return p[0]|uint16_t(p[1])<<8;}
uint32_t le32(const uint8_t* p){return le(p)|(uint32_t(le(p+2))<<16);}
void put(uint8_t* d,uint16_t v){d[0]=v;d[1]=v>>8;}
bool fail(const char* why){st.reason=why;st.stage="error";return false;}
void reset(){
  phase=Commission::Idle;
  uint8_t eui[8];memcpy(eui,st.eui,8);
  st={};st.stage="empty";st.reason="none";st.address=0xffff;
  memcpy(st.eui,eui,8);link={};memcpy(link.peer.eui,eui,8);
  macSeq=os_random();apsSeq=os_random();nwkSeq=os_random();
}
void restore(){
  auto& id=store.id;
  phase=store.trusted?Commission::Accepted:Commission::Idle;
  st.stage=store.trusted?"secure":"associated";st.saved=true;st.reason="none";
  link.peer.pan=st.pan=id.pan;link.peer.address=st.address=id.address;
  link.peer.via=st.parent=store.route.via;
  // Old journals do not retain beacon depth. Preserve the known minimum
  // when restoring an association without a new discovery.
  if(!st.depth)st.depth=st.parent?2:1;
  memcpy(st.ext,id.ext,8);memcpy(link.peer.parent,id.parent,8);
  link.peer.known=true;st.channel=id.ch;
  schedule.arm(millis(),store.config.reportSec);
}
void beacon(const Radio154::CapturedFrame& f,void*){
  discovery.observe(f.data,f.length,st.pan,st.ext,st.parent);
}
bool exchange(uint8_t* p,unsigned n,unsigned ms){
  put(p+n,Radio154::fcs(p,n));
  if(!ziglink::transact(link,p,n+2,ms))return fail("radio");
  st.busy+=link.busy;st.sent+=!link.busy;st.acks+=link.ack;st.pending+=link.pending;
  st.bad+=link.bad;
  if(joining)collectJoin();
  else {st.rx+=link.frame.length!=0;st.replies+=link.ackSent;}
  return true;
}
unsigned header(const uint8_t* d){
  return 5+((d[1]&12)==12?8:2)+((d[0]&64)?0:2)+((d[1]>>6)==3?8:2);
}
bool associate(){
  uint8_t a[21]={0x23,0xc8,++macSeq,0,0,0,0,255,255};
  put(a+3,st.pan);put(a+5,st.parent);memcpy(a+9,st.eui,8);a[17]=1;a[18]=capability();
  for(unsigned i=0;i<3;++i){
    if(!exchange(a,19,72))return false;
    if(link.ack||link.frame.length)break;
  }
  uint8_t q[18]={0x63,0xc8};
  put(q+3,st.pan);put(q+5,st.parent);memcpy(q+7,st.eui,8);q[15]=4;
  for(unsigned i=0;!link.frame.length&&i<12;++i){
    delay(i?45:375);q[2]=++macSeq;++st.polls;
    if(!exchange(q,16,40))return false;
  }
  auto d=link.frame.data;
  if(!link.frame.length)return fail("association_timeout");
  unsigned h=header(d);
  if(link.frame.length!=h+6||d[h]!=2||d[h+3])return fail("association_denied");
  const unsigned addr=le(d+h+1);
  if(!addr||addr==st.parent||addr>=0xfff8)return fail("bad_address");
  st.address=link.peer.address=addr;
  if((d[1]>>6)==3){
    if(!zigparent::ieee(d+h-8)||!memcmp(d+h-8,st.eui,8))return fail("parent_mismatch");
    memcpy(link.peer.parent,d+h-8,8);
    link.peer.known=true;
    link.peer.associationSeq=d[2];
    link.peer.waitingTransport=link.frame.length==27&&d[1]==0xcc;
  }
  st.stage="associated";
  return true;
}
bool request(unsigned waitMs=32){
  uint8_t q[12]={0x63,0x88,++macSeq};
  put(q+3,st.pan);put(q+5,st.parent);put(q+7,st.address);q[9]=4;++st.polls;
  return exchange(q,10,waitMs);
}
bool send(const uint8_t* a,unsigned len,bool broadcast=false,bool networkCommand=false,bool directRetry=false,
          uint16_t replyTo=0){
  if(routerActive()&&!networkCommand&&!broadcast)return directAps(a,len,requestFrom,requestHop);
  if(!st.saved||len<2||len>(networkCommand?74u:90u))return false;
  if(!store.reserve())return fail("storage");
  uint8_t frame[127]={0x61,0x88,++macSeq};
  if(broadcast&&store.router)frame[0]=0x41;
  put(frame+3,st.pan);put(frame+5,broadcast&&store.router?0xffff:directRetry?0:st.parent);put(frame+7,st.address);
  auto n=frame+9;
  // The end-device timeout request is local to the chosen parent.
  // Return interview traffic to its NWK origin. Reports and TC traffic still go to 0000.
  const unsigned h=networkCommand?24:8;
  n[0]=networkCommand?0x09:0x48;n[1]=networkCommand?0x1a:2;
  put(n+2,networkCommand?st.parent:broadcast?0xfffd:replyTo);
  put(n+4,st.address);n[6]=networkCommand?1:30;n[7]=++nwkSeq;
  if(networkCommand){memcpy(n+8,link.peer.parent,8);memcpy(n+16,st.eui,8);}
  auto aux=n+h;
  aux[0]=0x28;memcpy(aux+1,&store.next,4);++store.next;
  memcpy(aux+5,st.eui,8);aux[13]=store.id.keyId;
  memcpy(aux+14,a,len);
  if(!zigsec::seal(store.id.key,n,h,len))return fail("seal");
  for(unsigned i=0;i<3;++i){
    if(!exchange(frame,len+h+27,store.router?18:6))return false;
    if(link.ack||(store.router&&broadcast&&!link.busy))return true;
    delay(8+os_random()%20);
  }
  st.reason="no_ack";return false;
}
void announce(){
  ++st.join.announcements;
  uint8_t a[20]={8,0,0x13,0,0,0,0,++apsSeq};
  a[8]=apsSeq;put(a+9,st.address);memcpy(a+11,st.eui,8);a[19]=capability();
  send(a,sizeof a,true);
}
void interview(const uint8_t* a,unsigned n,uint16_t replyTo=0){
  if(n<9||(a[0]&0xbf))return;
  const auto cluster=le(a+2),profile=le(a+4);
  uint8_t rsp[90]={0,a[6],a[2],a[3],a[4],a[5],a[1],++apsSeq};
  if(!replyTo&&(a[0]&64)){
    rsp[0]=2;rsp[7]=a[7];
    send(rsp,8);rsp[0]=0;rsp[7]=apsSeq;
  }
  auto p=rsp+8;
  if(!profile&&!a[1]&&n>=11&&le(a+9)==st.address){
    rsp[0]=0x40; // R23 2.4.2.8.4: request an APS ACK for a unicast ZDO response.
    rsp[3]|=128;*p++=a[8];*p++=0;
    if(cluster==1){memcpy(p,st.eui,8);p+=8;}
    put(p,st.address);p+=2;
    switch(cluster){
    case 1:break;
    case 2:{
      const uint8_t node[]={uint8_t(store.router?1:2),0x40,capability(),0xff,0xff,82,82,0,0,0,82,0,0};
      memcpy(p,node,sizeof node);p+=sizeof node;break;
    }
    case 3:*p++=0x11;*p++=0xc1;break;
    case 4:{
      if(n<12||a[11]!=1)return;
      if(store.router){
        const uint8_t desc[]={10,1,4,1,8,0,0,1,0,0,0}; // HA range extender, Basic
        memcpy(p,desc,sizeof desc);p+=sizeof desc;
      }else{
        memcpy(p,zigsensor::descriptor,sizeof zigsensor::descriptor);
        p+=sizeof zigsensor::descriptor;
      }
      break;
    }
    case 5:*p++=1;*p++=1;break;
    default:return;
    }
  }else if(profile==0x0104&&a[1]==zigsensor::endpoint){
    if(store.router&&cluster)return;
    const unsigned size=zigsensor::read(cluster,a+8,n-8,values,p,sizeof rsp-8,store.router);
    if(!size)return;
    ++st.reads;p+=size;
  }else return;
  // For a peer, acknowledge only a recognised read, never an APS command.
  if(replyTo&&(a[0]&64)){
    const uint8_t ack[]={2,a[6],a[2],a[3],a[4],a[5],a[1],a[7]};
    send(ack,sizeof ack,false,false,false,replyTo);
  }
  send(rsp,p-rsp,false,false,false,replyTo);
}
bool transport(){
  // The radio has validated a MAC data frame addressed to this child.
  auto& f=link.frame;
  auto& stats=st.transport;
  const unsigned h=header(f.data);
  if(h+10>f.length)return stats.reject(zigjoin::Result::Format);
  const auto mac=(f.data[1]>>6)==3?f.data+h-8:nullptr;
  zigjoin::Header nwk{};
  auto n=f.data+h;
  const auto result=nwk.commissioning(n,f.length-h-2,st.address,st.parent,st.eui);
  if(result!=zigjoin::Result::Candidate)return stats.reject(result);
  const auto origin=nwk.origin;
  const auto from=nwk.from;
  auto a=n+nwk.at;
  if(!zigsec::open(legacy,a,2,35))return stats.reject(zigjoin::Result::AuthFail);
  auto c=a+15;
  const uint8_t* center=c+27;
  const uint8_t* hop=link.peer.known?link.peer.parent:mac?mac:
                     !st.parent?center:from==st.parent?origin:nullptr;
  const bool valid=c[0]==5&&c[1]==1&&!memcmp(c+19,st.eui,8)&&
    zigparent::ieee(center)&&!memcmp(center,a+7,8)&&memcmp(center,st.eui,8)&&
    hop&&zigparent::ieee(hop)&&memcmp(hop,st.eui,8)&&
    ((memcmp(hop,center,8)!=0)==(st.parent!=0))&&
    (!mac||!memcmp(mac,hop,8))&&(!origin||!memcmp(origin,from?hop:center,8));
  if(valid){
    auto& id=store.id;
    id.ch=st.channel;id.pan=st.pan;id.address=st.address;id.keyId=c[18];
    store.route={};store.route.via=st.parent;memcpy(store.route.center,center,8);
    memcpy(id.ext,st.ext,8);memcpy(id.parent,hop,8);
    memcpy(id.eui,st.eui,8);memcpy(id.key,c+2,16);
  }
  zigsec::detail::wipe(c,35);
  if(!valid)return stats.reject(zigjoin::Result::Mismatch);
  if(!store.install())return fail("storage");
  link.peer.waitingTransport=false;
  restore();
  link.peer.allowCenter=store.router&&joining&&st.parent;
  announce();
  return true;
}
// Centralized Zigbee R21 trust center link key update. These APS frames
// also travel inside a secured NWK unicast. Never send a key over serial.
bool sendTrust(const uint8_t* a,unsigned length){
  if(!trustTx.prepare(a,length))return fail("aps_format");
  if(phase==Commission::Requested)++st.join.requests;
  else ++st.join.verifies;
  return send(a,length);
}
bool requestTrust(bool retry=false,bool directRetry=false){
  // R23 2.2.8.4.4: retain the APS transaction ID, but secure each
  // retransmission with a fresh frame counter as well as a new NWK one.
  uint8_t a[21]={0x61,retry?trustTx.data[1]:++apsSeq,0x20};
  if(!store.reserve())return fail("storage");
  memcpy(a+3,&store.next,4);++store.next;
  memcpy(a+7,st.eui,8);a[15]=8;a[16]=4;
  if(!zigsec::seal(legacy,a,2,2))return fail("aps_seal");
  if(retry)return send(a,sizeof a,false,false,directRetry);
  phase=Commission::Requested;st.reason="key_requested";
  return sendTrust(a,sizeof a);
}
bool verifyTrust(){
  uint8_t verify[28]={0x41,++apsSeq,15,4};
  memcpy(verify+4,st.eui,8);
  zigsec::derive(store.tc,3,verify+12);
  phase=Commission::Verifying;st.reason="key_verifying";
  const bool sent=sendTrust(verify,sizeof verify);
  zigsec::detail::wipe(verify,sizeof verify);
  return sent;
}
void trustReply(uint8_t* a,unsigned size){
  if(size<20||!zigparent::secureCommand(a[0])||memcmp(a+7,store.route.center,8))return;
  const bool update=phase==Commission::Requested;
  if(!update&&phase!=Commission::Verifying)return;
  if(update?(a[2]!=0x30&&a[2]!=0x38):a[2]!=0x20){st.reason="aps_mode";return;}
  if(!zigsec::open(update?legacy:store.tc,a,2,size-19)){st.reason="aps_mic";return;}
  auto c=a+15;
  if(a[0]&64){
    uint8_t ack[2]={0x12,a[1]};send(ack,2);
  }
  if(update&&size==53&&c[0]==5&&c[1]==4&&
     !memcmp(c+18,st.eui,8)&&!memcmp(c+26,store.route.center,8)){
    memcpy(store.tc,c+2,16);
    verifyTrust();
  }else if(!update&&size==30&&c[0]==16&&!c[1]&&c[2]==4&&!memcmp(c+3,st.eui,8)){
    // Persist both senders before committing authorization. A cut here
    // leaves an incomplete membership, never a router with reset counters.
    if(joining&&joining->center.seen&&!store.stageCenter(joining->center.value)){fail("storage");return;}
    if(!store.append(zigstore::trustTag,store.limit,store.received,store.seen)){fail("storage");return;}
    restore();st.reason="authorized";
  }else st.reason="aps_format";
}

// A request for rejoin invalidates the current path. Preserve membership
// for inspection, but do not keep sending samples on the obsolete path.
bool pauseForRejoin(){
  auto cfg=store.config;
  cfg.enabled=false;

  if(!store.configure(cfg))
    return fail("storage");

  st.stage="error";
  st.reason="rejoin_required";

  return true;
}


// Called only for an authenticated, fresh NWK unicast to this endpoint.
// Acknowledge the ZDO transaction before leaving the parent's child table.
bool endpointLeave(const uint8_t* a,unsigned size,uint16_t from){
  if(store.router||!store.trusted||phase!=Commission::Accepted||
     !zigchange::leaveSelf(a,size,from,false,st.eui))return false;
  const bool rejoin=memcmp(a+9,st.eui,8)&&(a[17]&128);
  if(a[0]&64){
    const uint8_t ack[]={2,0,0x34,0,0,0,0,a[7]};
    send(ack,sizeof ack);
  }
  if(!store.valid)return true;
  const uint8_t response[]={0x40,0,0x34,0x80,0,0,0,++apsSeq,a[8],0};
  if(send(response,sizeof response))delay(160);
  if(!store.valid)return true;
  if(rejoin){pauseForRejoin();return true;}
  const uint8_t notice[]={4,0};
  send(notice,sizeof notice,false,true);
  if(!store.valid||!store.forget()){fail("storage");return true;}
  reset();st.reason="parent_leave";
  return true;
}
bool downlink(){
  auto& f=link.frame;
  if(!st.saved||!f.length)return false;
  const unsigned h=header(f.data);
  if(h+10>f.length)return false;
  auto n=f.data+h;
  const unsigned len=f.length-h-2;
  zigjoin::Header nwk{};
  const bool peerData=!store.router&&!joining&&store.trusted&&phase==Commission::Accepted;
  if(nwk.parse(n,len,st.address,st.parent,st.eui,peerData)!=zigjoin::Result::Candidate)return false;
  const auto from=nwk.from;
  const auto at=nwk.at;
  const auto origin=nwk.origin;
  const bool peer=from&&!(n[0]&1);
  if(peer&&(!peerData||from==st.address||from>=0xfff8))return false;
  if(origin){
    if(!from||from==st.parent){
      if(memcmp(origin,from?link.peer.parent:store.route.center,8))return false;
    }else if(!zigparent::ieee(origin)||!memcmp(origin,st.eui,8)||
             !memcmp(origin,link.peer.parent,8)||!memcmp(origin,store.route.center,8))return false;
  }
  auto aux=n+at;
  if(!(n[1]&2)||len<=at+18||aux[0]!=0x28||aux[13]!=store.id.keyId)return false;
  const unsigned hop=(f.data[1]>>6)==2?le(n-2):st.parent;
  const bool direct=hop!=st.parent;
  if(direct){
    if(!joining||!zigjoin::centerPath(link.peer.allowCenter,st.parent,hop,from,aux+5,store.route.center))return false;
  }else if(memcmp(aux+5,link.peer.parent,8))return false;
  const unsigned size=len-at-18;
  const uint32_t counter=le32(aux+1);
  if(direct?!joining->center.fresh(counter):(counter==0xffffffffu||(store.seen&&counter<=store.received)))return false;
  if(!zigsec::open(store.id.key,n,at,size))return false;
  if(direct){joining->center.accepted(counter);++st.join.direct;}
  else {
    if(!store.accept(counter))return fail("storage");
    if(joining||phase==Commission::Requested||phase==Commission::Verifying)++st.join.via;
  }
  if(n[0]&1){
    auto cmd=aux+14;
    if(size==2&&cmd[0]==4&&(cmd[1]&64)){
      if(from!=st.parent)return false;
      if(cmd[1]&32){pauseForRejoin();return true;}
      if(!store.forget())return fail("storage");
      reset();return fail("parent_leave");
    }
    // A delayed end-device timeout response only describes child aging.
    // It must not suppress a TC retry or replace a security failure.
    if(from==st.parent&&size==3&&cmd[0]==12&&phase!=Commission::Requested&&
       phase!=Commission::Verifying)st.reason=cmd[1]?"timeout_denied":"timeout_accepted";
    return true;
  }
  uint8_t aps[127];memcpy(aps,aux+14,size); // send() reuses link.frame
  if(joining&&!from)++st.join.tc;
  if(peer){
    // Never dispatch peer data to key exchange, leave or management handlers.
    interview(aps,size,from);
  }else if(trustTx.acknowledge(aps,size)){
    ++st.join.acks;
  }else{
    if((aps[0]&3)==1)trustReply(aps,size);
    else if(!endpointLeave(aps,size,from))interview(aps,size);
  }
  zigsec::detail::wipe(aps,size);
  return true;
}
// Router internals share the selected network, radio session and counter journal.
#include "ZigRouter.h"
static_assert(sizeof(Router)+sizeof(JoinSession)<=ziglink::routerBytes,"Join inbox overlaps router state");
bool listenJoin(){
  if(!ziglink::transact(link,nullptr,0,38))return fail("radio");
  st.bad+=link.bad;collectJoin();
  return true;
}
}
bool selectRouter(bool router){
  if(running||st.saved||!makeRoom(16)||!store.select(router))return false;
  reset();return true;
}
bool startRouter(){
  if(running)return true;
  if(!store.router||!store.trusted||!st.saved||!store.valid)return false;
  // A full journal cannot even append a pause marker. Check before
  // both automatic boot and manual start, before opening the radio.
  if(!makeRoom(8)){st.reason="storage";return false;}
  if(!Radio154::boostAvailable()||!Radio154::ready()||!Radio154::setChannel(st.channel)||
     !ziglink::startSession()){st.reason="radio";return false;}
  if(!store.pause(false)||!activate()){releaseRouter();st.reason="storage";return false;}
  return true;
}
bool stopRouter(){
  if(!store.router)return false;
  if(!running)return !store.trusted||store.paused||(makeRoom(2)&&store.pause(true));
  bool ok=makeRoom(2)&&store.pause(true);
  // A clean pause can safely retire unused receive counter reservations.
  for(auto& w:rt->rx)if(ok&&w.limit&&w.value<w.limit&&w.value&&store.remaining()>4)
    ok=store.mark(w.eui,w.value);
  return releaseRouter()&&ok;
}
bool needsService(){
  return running||(endpointActive()&&schedule.due(millis(),store.config.pollMs)!=zigauto::Work::None);
}
void service(){
  if(!running){
    if(!endpointActive())return;
    const auto work=schedule.due(millis(),store.config.pollMs);
    if(work==zigauto::Work::None)return;
    if(work==zigauto::Work::Poll){
      poll();
      schedule.polled(millis());
    }else{
      const bool sent=reportReadings();
      schedule.reported(millis(),store.config.reportSec,sent);
    }
    // A temporary failure to open a radio window is recoverable. Never
    // resurrect credentials after a leave, a journal or a clock failure.
    if(st.saved&&store.valid&&store.trusted&&phase==Commission::Accepted&&
       !strcmp(st.reason,"radio")&&Radio154::ready())st.stage="secure";
    return;
  }
  serviceWindow();
  if(!rt->healthy){
    bool leave=!strcmp(st.reason,"parent_leave");
    releaseRouter();
    if(leave){if(forget())st.reason="parent_leave";}
    else if(store.valid)store.pause(true);
  }
}
void table(void (*visit)(const Row&)){
  if(!running||!visit)return;
  const uint32_t now=tick();
  for(auto& c:rt->pool.children)if(c.phase){
    Row row{};row.type=Row::Child;row.address=c.addr;row.age=(now-c.seen)/1000;
    row.active=c.phase==zigchild::Active;
    const uint32_t elapsed=now-c.seen;
    row.left=elapsed>=c.life()?0:(c.life()-elapsed+999)/1000;
    row.queued=rt->pool.queued(c.addr);row.sleepy=c.sleepy();memcpy(row.eui,c.eui,8);visit(row);
  }
  for(auto& n:rt->mesh.neighbors)if(n.in){
    Row row{};row.type=Row::Neighbor;row.address=n.addr;row.cost=n.in;row.age=(now-n.seen)/1000;visit(row);
  }
  for(auto& r:rt->mesh.routes)if(r.cost){
    Row row{};row.type=Row::Route;row.address=r.dst;row.via=r.via;row.cost=r.cost;row.age=(now-r.seen)/1000;visit(row);
  }
}
void begin(){
  uint8_t m[6]={};
  if(!wifi_get_macaddr(STATION_IF,m)){reset();fail("identity");return;}
  uint8_t id[8]={m[5],m[4],m[3],0xfe,0xff,m[2],m[1],m[0]};
  memcpy(st.eui,id,8);reset();
  if(!store.load(id)){fail("storage");return;}
  const auto& cfg=store.config;
  if(!values.set(cfg.temp,cfg.rh,cfg.mv)){fail("storage");return;}
  if(!Radio154::setGain(cfg.gain)){fail("radio");return;}
  if(store.paired()){
    restore();
    if(!Radio154::setChannel(st.channel)){fail("radio");return;}
    if(store.router&&store.trusted&&!store.paused)startRouter();
  }
}
const Status& status(){
  st.router=store.router;st.running=running;
  st.automatic=store.config.enabled;st.epActive=endpointActive();
  st.pollMs=store.config.pollMs;st.reportSec=store.config.reportSec;
  routerStats();
  st.available=store.remaining();st.readings=values;st.reports=reports;return st;
}
bool configureEndpoint(bool enable,unsigned gap,unsigned period){
  if(store.router||running||!zigauto::valid(gap,period))return false;
  auto cfg=store.config;
  const bool changed=cfg.enabled!=enable||cfg.pollMs!=gap||cfg.reportSec!=period;
  cfg.enabled=enable;cfg.pollMs=uint16_t(gap);cfg.reportSec=uint16_t(period);
  if(!store.configure(cfg))return false;
  if(changed)schedule.arm(millis(),cfg.reportSec);
  return true;
}
bool setGain(unsigned gain){
  if(running||endpointActive()||gain>7)return false;
  const unsigned before=Radio154::gain();
  if(!Radio154::setGain(gain))return false;
  auto cfg=store.config;cfg.gain=uint8_t(gain);
  if(store.configure(cfg))return true;
  Radio154::setGain(before);return false;
}
bool setReadings(int temperatureCentiC,int humidityCentiPercent){
  return setReadings(temperatureCentiC,humidityCentiPercent,values.mv);
}
bool setReadings(int temperatureCentiC,int humidityCentiPercent,int millivolts){
  if(store.router)return false;
  auto proposed=values;
  if(!proposed.set(temperatureCentiC,humidityCentiPercent,millivolts))return false;
  auto cfg=store.config;cfg.temp=proposed.temp;cfg.rh=proposed.rh;cfg.mv=proposed.mv;
  if(!store.configure(cfg))return false;
  values=proposed;
  if(!strcmp(st.stage,"empty")||!strcmp(st.stage,"secure"))st.reason="sensor_set";
  return true;
}
bool reportReadings(){
  if(store.router)return false;
  if(!st.saved||!store.trusted||phase!=Commission::Accepted||strcmp(st.stage,"secure"))return false;
  if(!makeRoom(8))return fail("storage");
  if(!Radio154::boostAvailable())return fail("clock_lab");
  if(!Radio154::ready()||!Radio154::setChannel(st.channel))return fail("radio");
  const uint16_t clusters[]={zigsensor::temperature,zigsensor::humidity};
  for(auto cluster:clusters){
    uint8_t frame[zigsensor::reportLength];
    if(!zigsensor::report(cluster,values,++apsSeq,++zclSeq,frame)||!send(frame,sizeof frame)){
      if(!strcmp(st.stage,"secure"))st.reason="report_failed";
      return false;
    }
  }
  uint8_t battery[zigsensor::lumiReportLength];
  zigsensor::lumiReport(values,++apsSeq,++zclSeq,battery);
  if(!send(battery,sizeof battery)){
    if(!strcmp(st.stage,"secure"))st.reason="report_failed";
    return false;
  }
  ++reports;st.reason="report_sent";return true;
}
bool forget(){
  if(running||endpointActive())return false;
  if(!store.forget())return fail("storage");
  reset();return true;
}
bool cancelJoin(uint16_t address){
  if(store.router||running||!store.valid||!st.saved||store.trusted||!store.paired()||
     phase==Commission::Accepted||strcmp(st.stage,"associated")||!address||address>=0xfff8||
     address!=st.address||address!=store.id.address)return false;
  if(!Radio154::boostAvailable()||!Radio154::ready()||!makeRoom(4)||
     !Radio154::setChannel(st.channel))return false;
  // NWK Leave for this endpoint only. A MAC ACK cannot confirm removal by the
  // parent or trust center, so keep the local record until explicitly forgotten.
  const uint8_t notice[]={4,0};
  if(!send(notice,sizeof notice,false,true))return false;
  st.reason="leave_acked";
  return true;
}
bool check(unsigned channel,uint16_t pan,const uint8_t ext[8],uint16_t parent){
  if(st.saved||store.paired()){st.reason="forget_first";return false;}
  if(!Radio154::boostAvailable())return fail("clock_lab");
  if(!ext||!zigparent::ieee(ext)||pan==0xffff||parent>=0xfff8||channel<11||channel>26)return fail("target");
  reset();st.stage="search";st.channel=channel;st.pan=link.peer.pan=pan;
  st.parent=link.peer.via=parent;
  link.peer.address=0xffff;memcpy(st.ext,ext,8);discovery={};
  Radio154::setChannel(channel);
  for(unsigned i=0;i<6&&!discovery.matches;++i){
    ++st.scans;
    if(!(i&1)){
      uint8_t req[10]={3,8,++macSeq,255,255,255,255,7};
      put(req+8,Radio154::fcs(req,8));
      if(!ziglink::transact(link,req,10,260,beacon))return fail("radio");
      if(!link.busy)++st.requests;
    }else{
      Radio154::CaptureStats stats;
      if(!Radio154::captureFrames(Radio154::CaptureMode::ActiveScan,280,stats,beacon))return fail("radio");
      st.requests+=stats.requests;
    }
    st.beacons=discovery.beacons;st.matches=discovery.matches;
    if(!discovery.matches)delay(12+os_random()%44);
  }
  const auto why=discovery.result(st.requests,store.router);
  if(strcmp(why,"open"))return fail(why);
  st.depth=parent?(discovery.depth?discovery.depth+1:2):1;
  st.reason=why;
  return true;
}
namespace {
// Keep the PHY calibrated between polls during commissioning. The
// endpoint only polls its chosen parent. Both roles drain addressed
// frames captured in transmit windows before initiating another poll.
struct Guard {
  bool open=false;
  bool close(){
    zigsec::detail::wipe((uint8_t*)&trustTx,sizeof trustTx);
    if(!store.trusted)zigsec::detail::wipe(store.tc,sizeof store.tc);
    link.sleepyJoin=false;
    link.peer.allowCenter=false;
    link.peer.waitingTransport=false;
    if(joining){
      joining->~JoinSession();
      zigsec::detail::wipe((uint8_t*)joining,sizeof(JoinSession));joining=nullptr;
    }
    if(!open||running)return true;
    open=false;
    return ziglink::endSession();
  }
  ~Guard(){close();}
};
bool startExchange(Guard& guard){
  if(!ziglink::startSession())return fail("radio");
  guard.open=true;
  link.sleepyJoin=!store.router;
  return true;
}
bool startInbox(){
  // Reserve the tail of the shared radio bank, even during TX and retries.
  auto mem=static_cast<uint8_t*>(ziglink::routerSpace());
  if(!mem)return fail("radio");
  joining=new(mem+ziglink::routerBytes-sizeof(JoinSession)) JoinSession{};
  return true;
}
bool waitTrust(bool verifyOnly){
  // Retransmissions within a transaction keep its APS sequence. A recovery
  // transaction is separately timed, with its own sequence and retry budget.
  const unsigned requestBase=st.join.requests,verifyBase=st.join.verifies;
  const unsigned announcementBase=st.join.announcements,tcBase=st.join.tc;
  bool unexpectedMode=false;
  // Give the parent time to finish forwarding the announcement. A sleepy
  // child will retrieve the return traffic on its next poll.
  if(!store.router&&st.parent&&!verifyOnly&&!joining->inbox.size)delay(70+os_random()%51);
  if(verifyOnly)verifyTrust();
  else requestTrust();
  if(!st.saved||!store.valid||!strcmp(st.stage,"error"))return false;
  zigjoin::Window confirmation{tick()};
  uint32_t lastAttempt=confirmation.start;
  while(phase!=Commission::Accepted&&confirmation.left(tick())){
    const auto previous=phase;
    if(st.join.overflow)return fail("join_overflow");
    auto& total=phase==Commission::Requested?st.join.requests:st.join.verifies;
    unsigned attempts=total-(phase==Commission::Requested?requestBase:verifyBase);
    const bool retry=!joining->inbox.size&&trustTx.due(attempts,tick()-lastAttempt);
    if(retry){
      // A routed child's interview can start before authorization. An
      // unrelated ZDO read is neither the requested update nor its APS ACK.
      const bool routedChild=!store.router&&st.parent;
      if(attempts==1&&phase==Commission::Requested&&(routedChild||st.join.tc==tcBase)&&
         st.join.announcements==announcementBase){
        announce();
        if(!store.valid||!strcmp(st.stage,"error"))return false;
        if(joining->inbox.size)continue;
        if(!store.router&&st.parent)delay(70+os_random()%51);
      }
      if(!confirmation.left(tick()))break;
      const bool directRetry=store.router&&attempts==1&&st.parent;
      ++total;++attempts;
      const bool sent=phase==Commission::Requested?requestTrust(true,directRetry):
          send(trustTx.data,trustTx.length,false,false,directRetry);
      if(!sent&&(!store.valid||!strcmp(st.stage,"error")))return false;
      lastAttempt=tick();
    }
    if(!joining->inbox.size&&!retry&&!(store.router?listenJoin():request(64)))return false;
    if(!confirmation.left(tick()))break;
    joining->inbox.take(link.frame);
    const bool traffic=link.pending||link.frame.length;
    if(link.frame.length&&!downlink())++st.join.rejected;
    if(!st.saved||!store.valid||!strcmp(st.stage,"error"))return false;
    if(!strcmp(st.reason,"rejoin_required")||!strcmp(st.reason,"aps_format")||
       !strcmp(st.reason,"aps_mic"))return false;
    // A late copy of Transport Key can precede Confirm Key. Do not accept
    // it as confirmation or terminate a pending verification prematurely.
    if(!strcmp(st.reason,"aps_mode"))unexpectedMode=true;
    // Only a validated trust-center update can start the final window.
    if(phase==Commission::Verifying&&previous==Commission::Requested)confirmation.start=lastAttempt=tick();
    if(store.router)yield();
    else if(phase!=Commission::Accepted&&!joining->inbox.size){
      const auto now=tick();
      auto gap=confirmation.pause(now,traffic);
      const auto elapsed=now-lastAttempt;
      if(!trustTx.acknowledged&&attempts<zigjoin::maxAttempts&&elapsed<zigjoin::ackMs&&
         gap>zigjoin::ackMs-elapsed)gap=zigjoin::ackMs-elapsed;
      if(gap)delay(gap);
    }
  }
  if(phase!=Commission::Accepted){
    if(unexpectedMode){st.reason="aps_mode";return false;}
    if(!strcmp(st.reason,"key_requested")||!strcmp(st.reason,"key_verifying")||!strcmp(st.reason,"no_ack"))
      st.reason=phase==Commission::Requested?"request_timeout":"verify_timeout";
    return false;
  }
  return true;
}
bool reopenRequest(Guard& guard,bool late){
  // The transport has already been committed. Match manual resume without
  // resetting the APS/NWK counters or granting another retry budget.
  const bool closed=guard.close();
  // After two full unanswered transactions, give the mesh a quiet interval
  // before the last attempt. The parent's child timeout is much longer.
  delay(late?6000+os_random()%1001:600+os_random()%401);
  link.frame.length=link.follow.length=0;
  restore();
  if(!closed||!Radio154::ready()||!Radio154::setChannel(st.channel)||
     !startExchange(guard)||!startInbox()){
    st.stage="associated";st.reason="radio";return false;
  }
  announce();
  return store.valid&&strcmp(st.stage,"error");
}
bool silentTimeout(bool verify){
  return !running&&st.saved&&store.valid&&store.paired()&&!store.trusted&&
    !strcmp(st.stage,"associated")&&!st.join.overflow&&!st.join.rejected&&
    !st.transport.authfail&&!st.transport.mismatch&&joining&&!joining->inbox.size&&
    store.remaining()>=8&&Radio154::ready()&&
    phase==(verify?Commission::Verifying:Commission::Requested)&&
    !strcmp(st.reason,verify?"verify_timeout":"request_timeout");
}
bool retryVerify(){
  // An authenticated update starts a new stage. On a routed child, the
  // retries spent obtaining it must not consume the confirmation retry.
  if(!silentTimeout(true)||st.join.verifyRetried)return false;
  if(st.join.retry==zigjoin::Progress::None)st.join.retry=zigjoin::Progress::Verify;
  else {
    if(store.router||!st.parent||(st.join.retry!=zigjoin::Progress::Request&&
       st.join.retry!=zigjoin::Progress::Late))return false;
    st.join.verifyRetried=true;
  }
  // Keep the transient material in this session. Never restart Request.
  delay(600+os_random()%401);
  return waitTrust(true);
}
bool authorize(Guard& guard){
  if(waitTrust(false))return true;
  if(st.join.retry!=zigjoin::Progress::None)return false;
  if(phase==Commission::Verifying)return retryVerify();
  if(!silentTimeout(false))return false;
  st.join.retry=zigjoin::Progress::Request;
  if(store.router){
    // An awake router can hear both its parent and the trust center.
    // Keep the same inbox and both replay counters through one retry.
    delay(600+os_random()%401);
    announce();
    if(!store.valid||!strcmp(st.stage,"error"))return false;
    return waitTrust(false);
  }
  if(!reopenRequest(guard,false))return false;
  if(waitTrust(false))return true;
  if(phase==Commission::Verifying)return retryVerify();
  // A next-hop MAC ACK is not an APS ACK from the trust center. Permit
  // exactly one delayed recovery of the existing routed association.
  if(!st.parent||st.join.acks||st.join.verifies||st.join.requests!=2*zigjoin::maxAttempts||
     !silentTimeout(false))return false;
  st.join.retry=zigjoin::Progress::Late;
  if(!reopenRequest(guard,true))return false;
  return waitTrust(false)||retryVerify();
}
} // namespace

bool canResumeJoin(uint16_t address){
  return !store.router&&!running&&!joining&&store.valid&&st.saved&&!store.trusted&&
      store.paired()&&phase!=Commission::Accepted&&!strcmp(st.stage,"associated")&&
      strcmp(st.reason,"leave_acked")&&strcmp(st.reason,"rejoin_required")&&
      address&&address<0xfff8&&address==st.address&&address==store.id.address&&
      st.parent==store.route.via&&st.pan==store.id.pan&&st.channel==store.id.ch&&
      !memcmp(st.ext,store.id.ext,8)&&!memcmp(store.id.eui,st.eui,8);
}
bool resumeJoin(uint16_t address){
  if(!canResumeJoin(address))return false;
  st.join={};st.join.retry=zigjoin::Progress::Manual;
  if(!Radio154::boostAvailable())return fail("clock_lab");
  if(!makeRoom(24))return fail("storage");
  if(!Radio154::ready()||!Radio154::setChannel(st.channel))return fail("radio");
  // A reboot never triggers an implicit transmission for an old partial.
  // Reuse the journal (including TX and RX counters), not stale RAM frames.
  link.frame.length=link.follow.length=0;
  restore();
  Guard guard;
  if(!startExchange(guard)||!startInbox())return false;
  announce();
  if(!store.valid||!strcmp(st.stage,"error"))return false;
  return authorize(guard);
}
namespace {
bool receiveTransport(Guard& guard,const uint8_t* expectedParent=nullptr){
  st.reason="none";
  if(!startExchange(guard)||!associate())return false;
  if(expectedParent&&(!link.peer.known||memcmp(expectedParent,link.peer.parent,8)))
    return fail("parent_mismatch");
  if(!startInbox())return false;
  captureJoin(link.follow,link.followAck);
  link.frame.length=link.follow.length=0;
  {
    const zigjoin::Window window{tick()};
    zigjoin::Recent recent{};
    while(!st.saved&&window.left(tick())){
      if(!joining->inbox.size&&!(store.router?listenJoin():request(64)))return false;
      if(!window.left(tick()))break;
      joining->inbox.take(link.frame);
      if(link.frame.length){
        recent.observe(st.transport,link.frame.data,link.frame.length);
        if(transport())break;
        if(!store.valid)return fail("storage");
      }
      if(store.router)yield();
      else delay(window.pause(tick(),link.pending||link.frame.length));
    }
  }
  if(!st.saved)return fail(st.transport.failure());
  return true;
}
bool repeatSilentTransport(Guard& guard){
  // Only the routed child that received no transport data at all may
  // recheck the same parent. A late frame in the inbox forbids a retry.
  if(store.router||!st.parent||st.saved||!store.valid||store.paired()||
     strcmp(st.reason,"transport_timeout")||st.transport.data||st.join.overflow||
     !joining||joining->inbox.size||link.frame.length||link.follow.length||
     !Radio154::ready())return false;
  if(!guard.close())return fail("radio");
  // The Wemos parent's AwaitingKey lease is ten seconds. A beacon still
  // cannot replace an association response or the trust center's decision.
  delay(1100+os_random()%401);
  const Status first=st;
  const auto peer=link.peer;
  const bool open=check(first.channel,first.pan,first.ext,first.parent);
  // Discovery describes the last check. Keep cumulative link telemetry.
  st.sent+=first.sent;st.acks+=first.acks;st.pending+=first.pending;
  st.polls+=first.polls;st.rx+=first.rx;st.bad+=first.bad;
  st.busy+=first.busy;st.replies+=first.replies;
  if(!open)return false;
  st.join.reassociated=true;
  return receiveTransport(guard,peer.known?peer.parent:nullptr);
}
} // namespace
bool join(unsigned channel,uint16_t pan,const uint8_t ext[8],uint16_t parent){
  if(st.saved||store.paired()){st.reason="forget_first";return false;}
  if(!makeRoom(24))return fail("storage");
  if(!check(channel,pan,ext,parent)){
    // A newly added router can still be processing Permit Joining. Never
    // switch parents or send an association without a fresh open beacon.
    if(strcmp(st.reason,"closed")&&strcmp(st.reason,"full")&&
       strcmp(st.reason,"parent_missing")&&strcmp(st.reason,"beacon_timeout"))return false;
    delay(330+os_random()%171);
    if(!check(channel,pan,ext,parent))return false;
  }
  Guard guard;
  if(!receiveTransport(guard)&&!repeatSilentTransport(guard))return false;
  if(!Radio154::ready())return fail("radio");
  if(!store.router){
    // Negotiate an eight-minute child timeout and check the parent's response.
    const uint8_t timeout[]={0x0b,3,0};
    if(st.parent&&!joining->inbox.size)delay(40+os_random()%21);
    send(timeout,sizeof timeout,false,true);
    if(st.parent&&!joining->inbox.size)delay(60+os_random()%41);
    if(!joining->inbox.size&&!request(64))return false;
    if(joining->inbox.take(link.frame))downlink();
    if(!st.saved||!store.valid||!strcmp(st.stage,"error"))return false;
  }
  if(!authorize(guard))return false;
  if(store.router&&discovery.updateId&&!store.updateChannel(st.channel,discovery.updateId))return fail("storage");
  if(!store.router)return true;
  if(!activate())return false;
  while(rt->size<4&&joining->inbox.take(rt->inbox[rt->size]))++rt->size;
  st.join.overflow+=joining->inbox.size;
  return true;
}
bool poll(){
  if(store.router)return false;

  // Do not poll an obsolete association
  if(!strcmp(st.reason,"rejoin_required"))
    return false;
  if(store.router)return false;
  if(!st.saved)return fail("not_joined");
  if(!store.trusted){st.reason="incomplete";return false;}
  if(!Radio154::boostAvailable()){st.reason="clock_lab";return false;}
  if(!makeRoom(8))return fail("storage");
  if(!Radio154::setChannel(st.channel))return fail("radio");
  st.reason="none";st.stage="secure";
  for(unsigned i=0;i<4;++i){
    if(!request())return false;
    const bool more=link.pending||link.frame.length;
    if(link.frame.length&&!downlink()&&store.valid&&st.saved)st.reason="ignored";
    if(!st.saved||!strcmp(st.reason,"rejoin_required"))return false;
    if(!store.valid||!Radio154::ready())return false;
    if(!more&&link.ack)return true;
  }
  if(!link.ack&&!link.frame.length)st.reason="no_ack";
  return true;
}
}
