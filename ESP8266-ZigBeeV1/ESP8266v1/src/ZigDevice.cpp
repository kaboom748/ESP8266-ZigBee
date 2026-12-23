// SPDX-License-Identifier: GPL-3.0-or-later
// Commissioning, endpoint and interview adapted from esp32s3-zigbee-sdr
// (c) 2026 Danilo Campos. See LICENSE-daniloc.txt for the original MIT grant.
#include "ZigDevice.h"
#include "ZigLink.h"
#include "ZigParent.h"
#include "ZigSecurity.h"
#include "ZigStore.h"
extern "C" {
#include <user_interface.h>
}
namespace ZigDevice {
namespace {
Status st;
zigstore::Journal store;
ziglink::Exchange link;
uint8_t macSeq,nwkSeq,apsSeq;
uint8_t zclSeq;
zigsensor::Readings values{2250,4800};
uint32_t reports;
zigparent::Discovery discovery;
enum class Commission {Idle,Requested,Verifying,Accepted};
Commission phase;
const uint8_t legacy[]="ZigBeeAlliance09";
constexpr uint8_t capability=0x84; // allocated address, powered, polls parent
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
  memcpy(st.ext,id.ext,8);memcpy(link.peer.parent,id.parent,8);
  link.peer.known=true;st.channel=id.ch;
}
void beacon(const Radio154::CapturedFrame& f,void*){
  discovery.observe(f.data,f.length,st.pan,st.ext,st.parent);
}
bool exchange(uint8_t* p,unsigned n,unsigned ms){
  put(p+n,Radio154::fcs(p,n));
  if(!ziglink::transact(link,p,n+2,ms))return fail("radio");
  st.busy+=link.busy;st.sent+=!link.busy;st.acks+=link.ack;st.pending+=link.pending;
  st.rx+=link.frame.length!=0;st.replies+=link.ackSent;st.bad+=link.bad;
  return true;
}
unsigned header(const uint8_t* d){
  return 5+((d[1]&12)==12?8:2)+((d[0]&64)?0:2)+((d[1]>>6)==3?8:2);
}
bool associate(){
  uint8_t a[21]={0x23,0xc8,++macSeq,0,0,0,0,255,255};
  put(a+3,st.pan);put(a+5,st.parent);memcpy(a+9,st.eui,8);a[17]=1;a[18]=capability;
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
  }
  st.stage="associated";
  return true;
}
bool request(){
  uint8_t q[12]={0x63,0x88,++macSeq};
  put(q+3,st.pan);put(q+5,st.parent);put(q+7,st.address);q[9]=4;++st.polls;
  return exchange(q,10,32);
}
bool send(const uint8_t* a,unsigned len,bool broadcast=false,bool networkCommand=false){
  if(!st.saved||len<2||len>(networkCommand?74u:90u))return false;
  if(!store.reserve())return fail("storage");
  uint8_t frame[127]={0x61,0x88,++macSeq};
  put(frame+3,st.pan);put(frame+5,st.parent);put(frame+7,st.address);
  auto n=frame+9;
  // The end-device timeout request is local to the chosen parent.
  // Our ZDO, ZCL and trust center exchanges go to NWK 0000 via that parent.
  const unsigned h=networkCommand?24:8;
  n[0]=networkCommand?0x09:0x48;n[1]=networkCommand?0x1a:2;
  put(n+2,networkCommand?st.parent:broadcast?0xfffd:0);
  put(n+4,st.address);n[6]=networkCommand?1:30;n[7]=++nwkSeq;
  if(networkCommand){memcpy(n+8,link.peer.parent,8);memcpy(n+16,st.eui,8);}
  auto aux=n+h;
  aux[0]=0x28;memcpy(aux+1,&store.next,4);++store.next;
  memcpy(aux+5,st.eui,8);aux[13]=store.id.keyId;
  memcpy(aux+14,a,len);
  if(!zigsec::seal(store.id.key,n,h,len))return fail("seal");
  for(unsigned i=0;i<3;++i){
    if(!exchange(frame,len+h+27,6))return false;
    if(link.ack)return true;
    delay(8+os_random()%20);
  }
  st.reason="no_ack";return false;
}
void announce(){
  uint8_t a[20]={8,0,0x13,0,0,0,0,++apsSeq};
  a[8]=apsSeq;put(a+9,st.address);memcpy(a+11,st.eui,8);a[19]=capability;
  send(a,sizeof a,true);
}
void interview(const uint8_t* a,unsigned n){
  if(n<9||(a[0]&0xbf))return;
  const auto cluster=le(a+2),profile=le(a+4);
  uint8_t rsp[90]={0,a[6],a[2],a[3],a[4],a[5],a[1],++apsSeq};
  if(a[0]&64){
    rsp[0]=2;rsp[7]=a[7];
    send(rsp,8);rsp[0]=0;rsp[7]=apsSeq;
  }
  auto p=rsp+8;
  if(!profile&&!a[1]&&n>=11&&le(a+9)==st.address){
    rsp[3]|=128;*p++=a[8];*p++=0;
    if(cluster==1){memcpy(p,st.eui,8);p+=8;}
    put(p,st.address);p+=2;
    switch(cluster){
    case 1:break;
    case 2:{
      const uint8_t node[]={2,0x40,capability,0xff,0xff,82,82,0,0,0,82,0,0};
      memcpy(p,node,sizeof node);p+=sizeof node;break;
    }
    case 3:*p++=0x11;*p++=0xc1;break;
    case 4:{
      if(n<12||a[11]!=1)return;
      memcpy(p,zigsensor::descriptor,sizeof zigsensor::descriptor);
      p+=sizeof zigsensor::descriptor;break;
    }
    case 5:*p++=1;*p++=1;break;
    default:return;
    }
  }else if(profile==0x0104&&a[1]==zigsensor::endpoint){
    const unsigned size=zigsensor::read(cluster,a+8,n-8,values,p,sizeof rsp-8);
    if(!size)return;
    ++st.reads;p+=size;
  }else return;
  send(rsp,p-rsp);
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
  restore();announce();
  return true;
}
// Centralized Zigbee R21 trust center link key update. These APS frames
// also travel inside a secured NWK unicast. Never send a key over serial.
bool requestTrust(){
  uint8_t a[21]={0x61,++apsSeq,0x20};
  if(!store.reserve())return fail("storage");
  memcpy(a+3,&store.next,4);++store.next;
  memcpy(a+7,st.eui,8);a[15]=8;a[16]=4;
  if(!zigsec::seal(legacy,a,2,2))return fail("aps_seal");
  phase=Commission::Requested;st.reason="key_requested";
  return send(a,sizeof a);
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
    uint8_t verify[28]={0x41,++apsSeq,15,4};
    memcpy(verify+4,st.eui,8);
    zigsec::derive(store.tc,3,verify+12);
    phase=Commission::Verifying;st.reason="key_verifying";
    send(verify,sizeof verify);
    zigsec::detail::wipe(verify,sizeof verify);
  }else if(!update&&size==30&&c[0]==16&&!c[1]&&c[2]==4&&!memcmp(c+3,st.eui,8)){
    if(!store.append(zigstore::trustTag,store.limit,store.received,store.seen)){fail("storage");return;}
    restore();st.reason="authorized";
  }else st.reason="aps_format";
}
bool downlink(){
  auto& f=link.frame;
  if(!st.saved||!f.length)return false;
  const unsigned h=header(f.data);
  if(h+10>f.length)return false;
  auto n=f.data+h;
  const unsigned len=f.length-h-2;
  zigjoin::Header nwk{};
  if(nwk.parse(n,len,st.address,st.parent,st.eui)!=zigjoin::Result::Candidate)return false;
  const auto from=nwk.from;
  const auto at=nwk.at;
  const auto origin=nwk.origin;
  if((from&&!(n[0]&1))||(origin&&memcmp(origin,from?link.peer.parent:store.route.center,8)))return false;
  auto aux=n+at;
  if(!(n[1]&2)||len<=at+18||aux[0]!=0x28||aux[13]!=store.id.keyId||
     memcmp(aux+5,link.peer.parent,8))return false;
  const unsigned size=len-at-18;
  const uint32_t counter=le32(aux+1);
  if(counter==0xffffffffu||(store.seen&&counter<=store.received)||!zigsec::open(store.id.key,n,at,size))return false;
  if(!store.accept(counter))return fail("storage");
  if(n[0]&1){
    auto cmd=aux+14;
    if(size==2&&cmd[0]==4&&(cmd[1]&64)){
      if(!store.forget())return fail("storage");
      reset();return fail("parent_leave");
    }
    if(from==st.parent&&size==3&&cmd[0]==12)st.reason=cmd[1]?"timeout_denied":"timeout_accepted";
    return true;
  }
  uint8_t aps[127];memcpy(aps,aux+14,size); // send() reuses link.frame
  if((aps[0]&3)==1)trustReply(aps,size);
  else interview(aps,size);
  zigsec::detail::wipe(aps,size);
  return true;
}
}
void begin(){
  uint8_t m[6]={};
  if(!wifi_get_macaddr(STATION_IF,m)){reset();fail("identity");return;}
  uint8_t id[8]={m[5],m[4],m[3],0xfe,0xff,m[2],m[1],m[0]};
  memcpy(st.eui,id,8);reset();
  if(!store.load(id)){fail("storage");return;}
  if(store.paired())restore();
}
const Status& status(){
  st.available=store.remaining();st.readings=values;st.reports=reports;return st;
}
bool setReadings(int temperatureCentiC,int humidityCentiPercent){
  return setReadings(temperatureCentiC,humidityCentiPercent,values.mv);
}
bool setReadings(int temperatureCentiC,int humidityCentiPercent,int millivolts){
  if(!values.set(temperatureCentiC,humidityCentiPercent,millivolts))return false;
  if(!strcmp(st.stage,"empty")||!strcmp(st.stage,"secure"))st.reason="sensor_set";
  return true;
}
bool reportReadings(){
  if(!st.saved||!store.trusted||phase!=Commission::Accepted||strcmp(st.stage,"secure"))return false;
  if(!store.valid||store.remaining()<2)return fail("storage");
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
  if(!store.forget())return fail("storage");
  reset();return true;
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
  const auto why=discovery.result(st.requests);
  if(strcmp(why,"open"))return fail(why);
  st.reason=why;
  return true;
}
bool join(unsigned channel,uint16_t pan,const uint8_t ext[8],uint16_t parent){
  if(st.saved||store.paired()){st.reason="forget_first";return false;}
  if(!store.valid||store.remaining()<16)return fail("storage");
  if(!check(channel,pan,ext,parent))return false;
  st.reason="none";
  if(!associate())return false;
  {
    const zigjoin::Window window{millis()};
    zigjoin::Recent recent{};
    while(!st.saved&&window.left(millis())){
      if(!request())return false;
      if(link.frame.length){
        recent.observe(st.transport,link.frame.data,link.frame.length);
        if(transport())break;
        if(!store.valid)return fail("storage");
      }
      delay(window.pause(millis(),link.pending||link.frame.length));
    }
  }
  if(!st.saved)return fail(st.transport.failure());
  if(!Radio154::ready())return fail("radio");
  // Negotiate a four-minute child timeout and check the parent's response.
  const uint8_t timeout[]={0x0b,3,0};
  send(timeout,sizeof timeout,false,true);
  if(!request())return false;
  if(link.frame.length)downlink();
  if(!st.saved||!store.valid)return false;
  if(!requestTrust()&&phase!=Commission::Requested)return false;
  zigjoin::Window confirmation{millis()};
  while(phase!=Commission::Accepted&&confirmation.left(millis())){
    const auto previous=phase;
    if(!request())return false;
    const bool traffic=link.pending||link.frame.length;
    if(link.frame.length)downlink();
    if(!st.saved||!store.valid)return false;
    // Only a validated trust-center update can start the final window.
    if(phase==Commission::Verifying&&previous==Commission::Requested)confirmation.start=millis();
    if(phase!=Commission::Accepted)delay(confirmation.pause(millis(),traffic));
  }
  if(phase!=Commission::Accepted)return false;
  return true;
}
bool poll(){
  if(!st.saved)return fail("not_joined");
  if(!store.trusted){st.reason="incomplete";return false;}
  if(!Radio154::boostAvailable()){st.reason="clock_lab";return false;}
  if(!store.valid||store.remaining()<2)return fail("storage");
  Radio154::setChannel(st.channel);st.reason="none";st.stage="secure";
  for(unsigned i=0;i<4;++i){
    if(!request())return false;
    const bool more=link.pending||link.frame.length;
    if(link.frame.length&&!downlink()&&store.valid&&st.saved)st.reason="ignored";
    if(!st.saved)return false;
    if(!store.valid||!Radio154::ready())return false;
    if(!more&&link.ack)return true;
  }
  if(!link.ack&&!link.frame.length)st.reason="no_ack";
  return true;
}
}
