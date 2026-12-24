// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Arduino.h>
#include "Radio154.h"
#include "ZigParent.h"
#include "ZigSensor.h"
extern "C" uint32_t _EEPROM_start;
extern "C" uint32_t _FS_end;
extern "C" uint32_t _FS_start;

// Single-owner append-only journal. Only an explicit compact() can rotate
// sectors. Reserve the last entry for a local forget marker.
// A journal without role markers is always a legacy end device.
namespace zigstore {
struct Identity {
  uint16_t pan, address;
  uint8_t ch,keyId,ext[8],parent[8],eui[8],key[16],reserved[2];
};
// Direct records keep the 0.2.5 layout. Routed pairs add a single unit
// with a distinct tag so an interrupted append cannot change the path.
struct Route {
  uint16_t via;
  uint8_t center[8],padding[4];
  uint16_t crc;
};
static_assert(sizeof(Route)==16,"route layout");
struct Entry {
  uint32_t tag,limit,received;
  uint16_t used,crc;
};
static_assert(sizeof(Entry)==16&&sizeof(Identity)==48,"journal layout");
constexpr unsigned pairTag=0x3150425a,updateTag=0x3155425a,forgetTag=0x3146425a;
constexpr unsigned trustTag=0x3154425a;
constexpr unsigned routedTag=0x3252425a;
constexpr unsigned capacity=4096;
constexpr unsigned routerTag=0x3352425a,endTag=0x3345425a;
constexpr unsigned stopTag=0x3353425a,startTag=0x3341425a;
constexpr unsigned channelTag=0x3443425a;
// A routed join may receive authenticated replies directly from the
// coordinator. Its receive counter is independent of the parent's.
constexpr unsigned centerTag=0x3544425a;
// A legacy trust block had no payload CRC. In new records the two tags
// encode "seen", freeing the 16-bit used field for the payload checksum.
constexpr unsigned trustNewTag=0x3454425a,trustSeenTag=0x3456425a;
constexpr unsigned firstGap=0x3fa000,secondGap=0xff000;
// On the checked 4M2M layout a Radio154 image is at most 0xff000
// bytes. The core stages such an image down from 0x200000, starting
// at or above 0x101000. The intervening sector is a fallback only.
constexpr unsigned spareGap=0x100000;
inline bool journalAddress(uint32_t address){
  return address==firstGap||address==secondGap||address==spareGap;
}
constexpr unsigned copyTag=0x43504a5a,commitTag=0xffffff00u;
struct Sector {
  uint32_t base,epoch,origin;
  uint16_t extent;
  bool empty,owned,prepared,damaged;
};
// Every older 32-bit tag starts with 0x425a. The peer form uses its own
// 16-bit prefix so an IEEE address and counter fit in a single flash unit.
// Keep unaligned counters byte-addressed on LX106. The record itself must
// be word-aligned for the flash API. All integers in flash are little-endian.
constexpr uint16_t peerTag=0x575a,childTag=0x435a;
// One complete settings snapshot occupies one journal unit. A versioned
// tag keeps incoming counter and child records independent of preferences.
constexpr uint16_t configTag=0x695a;
struct Config {
  int16_t temp=2250;
  uint16_t rh=4800,mv=zigsensor::defaultMv,pollMs=1000,reportSec=60;
  uint8_t gain=3;
  bool enabled=false;
  bool valid() const {
    zigsensor::Readings check;
    return check.set(temp,rh,mv)&&pollMs>=500&&pollMs<=60000&&
           (!reportSec||reportSec>=10)&&gain<=7;
  }
  bool operator==(const Config& b) const {
    return temp==b.temp&&rh==b.rh&&mv==b.mv&&pollMs==b.pollMs&&
           reportSec==b.reportSec&&gain==b.gain&&enabled==b.enabled;
  }
};
// Flash is not a C++ object. Keep the on-disk enable bit unsigned until
// range and CRC checks finish, so damaged bits never produce invalid bools.
struct alignas(4) Settings {
  uint16_t tag;
  int16_t temp;
  uint16_t rh,mv,pollMs,reportSec;
  uint8_t gain,enabled;
  uint16_t crc;
};
static_assert(sizeof(Settings)==16,"settings unit");
inline bool readConfig(const Entry& e,Config& c){
  Settings s;
  memcpy(&s,&e,sizeof s);
  if(s.tag!=configTag||s.enabled>1||Radio154::fcs((const uint8_t*)&s,14)!=s.crc)return false;
  Config cfg;
  cfg.temp=s.temp;cfg.rh=s.rh;cfg.mv=s.mv;cfg.pollMs=s.pollMs;
  cfg.reportSec=s.reportSec;cfg.gain=s.gain;cfg.enabled=s.enabled!=0;
  if(!cfg.valid())return false;
  c=cfg;return true;
}
// The first byte of an append declares its length before any payload is
// programmed. Each FF -> provisional -> 5A transition clears two bits.
// One flipped bit cannot turn a blank/committed record into a pending
// record or change a pending record's length.
// Completed records are byte-for-byte compatible with 0.3.1.
constexpr uint8_t provisional=0x7b,stageTrust=0x7e,stagePair=0xdb,stageRouted=0xde;
inline bool pending(const Entry& e){return uint8_t(e.tag)==provisional;}
inline unsigned pendingSize(const Entry& e){
  const uint8_t marker=e.tag;
  return marker==stageTrust?32:marker==stagePair?64:marker==stageRouted?80:pending(e)?16:0;
}
inline bool tagPrefix(uint32_t tag,uint32_t expected){
  // Reconstruct the ordinary tag, allowing a cut after any of its bytes.
  const uint32_t full=(tag&0xffffff00u)|0x5au;
  return full==expected||full==(expected|0xff000000u)||
         full==(expected|0xffff0000u)||full==0xffffff5au;
}
struct alignas(4) PeerMark {
  uint16_t tag;
  uint8_t eui[8],value[4];
  uint16_t crc;
};
static_assert(sizeof(PeerMark)==16,"peer watermark layout");
struct Journal {
  Config config;
  Identity id;
  Route route;
  uint32_t base,alternate,limit,next,received,generation,centerFloor;
  unsigned offset,active;
  unsigned trusted;
  uint8_t tc[16],updateId,abandoned;
  bool seen,valid,router,paused,building,repairAnchor;
  bool paired() const {return active!=0;}
  unsigned remaining() const {return valid?(capacity-offset)/16:0;}
  bool read(unsigned at,void* p,unsigned len){
    return at<=capacity-len&&ESP.flashRead(base+at,static_cast<uint32_t*>(p),len);
  }
  bool write(unsigned at,const void* p,unsigned len){
    uint32_t check[16];
    return len<=sizeof check&&at<=capacity-len&&
           ESP.flashWrite(base+at,static_cast<const uint32_t*>(p),len)&&
           read(at,check,len)&&!memcmp(check,p,len);
  }
  bool stageRecord(const void* record,unsigned size){
    Entry stage;
    memcpy(&stage,record,sizeof stage);
    if(uint8_t(stage.tag)!=0x5a)return false;
    stage.tag=(stage.tag&0xffffff00u)|(size==80?stageRouted:size==64?stagePair:size==32?stageTrust:provisional);
    return write(offset,&stage,16);
  }
  bool writeUnit(const void* record){
    // Rotation already has a sector-wide commit. Never put provisional
    // data at offset zero where it might look like an unowned sector.
    if(building||!offset)return write(offset,record,16);
    // Verify the whole body before committing. The last aligned write
    // changes only the low byte. No action may use the unit until success.
    return stageRecord(record,16)&&write(offset,record,4);
  }
  bool canStageCenter() const {
    return router&&active&&!trusted&&!centerFloor&&route.via&&route.via<0xfff8;
  }
  bool possibleStage(const Entry& e,unsigned span) const {
    if(span==32)return active&&!trusted&&(tagPrefix(e.tag,trustNewTag)||tagPrefix(e.tag,trustSeenTag));
    if(span>32)return !active&&tagPrefix(e.tag,span==64?pairTag:routedTag);
    if(uint8_t(e.tag>>8)==uint8_t(configTag>>8))return true;
    if(!active)return tagPrefix(e.tag,routerTag)||tagPrefix(e.tag,endTag);
    if(tagPrefix(e.tag,updateTag)||tagPrefix(e.tag,forgetTag))return true;
    if(canStageCenter()&&tagPrefix(e.tag,centerTag))return true;
    const uint8_t kind=e.tag>>8;
    return router&&trusted&&(kind==(peerTag>>8)||kind==(childTag>>8)||
           tagPrefix(e.tag,startTag)||tagPrefix(e.tag,stopTag)||tagPrefix(e.tag,channelTag));
  }
  bool clearAbandoned(){
    // A power loss during the first settings save may leave only the
    // start of the empty end-device role marker. Repair on mutation only.
    if(repairAnchor){
      const Entry root=anchor();
      if(!write(0,&root,16))return valid=false;
      repairAnchor=false;
    }
    // Boot stays read-only. Scrub an incomplete association's payload
    // before the next append or local forget, even if no pair was saved.
    if(!abandoned)return true;
    uint32_t zero[16]={};
    if(!write(offset-abandoned,zero,abandoned))return valid=false;
    abandoned=0;return true;
  }
  bool retryForget(const Entry& partial) const {
    // Only the tombstone can occupy the reserved final slot. Retry it
    // in place iff every programmed byte is its exact staged prefix.
    Entry tomb{forgetTag,limit,0,0,0};
    tomb.crc=Radio154::fcs((const uint8_t*)&tomb,14);
    tomb.tag=(forgetTag&0xffffff00u)|provisional;
    const auto p=(const uint8_t*)&partial,t=(const uint8_t*)&tomb;
    unsigned i=0;
    while(i<16&&p[i]==t[i])++i;
    while(i<16&&p[i]==0xff)++i;
    return i==16;
  }
  bool validMark(const PeerMark& peer) const {
    if(!router||!active||!trusted||!zigparent::ieee(peer.eui)||!memcmp(peer.eui,id.eui,8))return false;
    if(peer.tag==peerTag)return true;
    if(peer.tag!=childTag||!memcmp(peer.eui,id.parent,8)||!memcmp(peer.eui,route.center,8))return false;
    const uint16_t addr=zigparent::shortAt(peer.value);
    if(!addr)return !peer.value[2]&&!peer.value[3]; // deletion
    return addr<0xfff8&&addr!=id.address&&addr!=route.via&&!(peer.value[2]&2)&&peer.value[3]<=14;
  }
  bool decodeMark(const Entry& raw,PeerMark& peer) const {
    memcpy(&peer,&raw,sizeof peer);
    return validMark(peer)&&Radio154::fcs((const uint8_t*)&peer,14)==peer.crc;
  }
  bool inspect(Sector& s);
  bool compact();
  static Entry anchor(){
    Entry e{endTag,0,0,0,0};
    e.crc=Radio154::fcs((const uint8_t*)&e,14);
    return e;
  }
  static bool interruptedAnchor(const Entry& e){
    if(e.tag!=endTag)return false;
    const Entry root=anchor();
    const auto p=(const uint8_t*)&e,r=(const uint8_t*)&root;
    unsigned n=4;
    while(n<16&&p[n]==r[n])++n;
    if(n==16)return false;
    while(n<16&&p[n]==0xff)++n;
    return n==16;
  }
  bool configure(const Config& cfg){
    if(!valid||!cfg.valid())return false;
    if(config==cfg)return true;
    if(remaining()<2&&!compact())return false;
    if(!clearAbandoned())return false;
    // Establish a default endpoint marker first. Subsequent settings writes,
    // including the first one, use the regular verified one-byte commit.
    if(!offset&&!append(endTag,limit,0,false))return false;
    Settings s{configTag,cfg.temp,cfg.rh,cfg.mv,cfg.pollMs,cfg.reportSec,
               cfg.gain,uint8_t(cfg.enabled),0};
    s.crc=Radio154::fcs((const uint8_t*)&s,14);
    if(!writeUnit(&s))return valid=false;
    offset+=sizeof s;config=cfg;return true;
  }
  bool load(const uint8_t eui[8]){
    *this={};
    // 4M/2M only. The linker leaves a sector between FS and EEPROM,
    // and one at the end of the first MiB (sketch ends below 0xff000,
    // normal OTA staging is in the second MiB).
    if(uintptr_t(&_FS_start)!=0x40400000u||uintptr_t(&_FS_end)!=0x405fa000u||
       uintptr_t(&_EEPROM_start)!=0x405fb000u||ESP.getFlashChipRealSize()<0x400000||
       ESP.getSketchSize()>0xff000)return false;
    Sector slots[3]{};
    constexpr uint32_t addresses[]={firstGap,secondGap,spareGap};
    const Sector* latest=nullptr;
    for(unsigned i=0;i<3;++i){
      base=addresses[i];
      auto& s=slots[i];
      if(!inspect(s))return false;
      if(!s.owned)continue;
      if(latest&&latest->epoch==s.epoch)return false;
      if(!latest||s.epoch>latest->epoch)latest=&s;
    }
    // Never initialize on the fallback alone. An old image might have
    // left data in both primary locations, with no proof of ownership.
    const Sector& best=latest?*latest:slots[slots[0].empty?0:1];
    if(!latest&&!best.empty)return false;
    for(const auto& s:slots){
      if(&s==&best)continue;
      if(s.damaged&&(!latest||s.epoch>=best.epoch))return false;
      if(s.owned||s.prepared){
        // Only one other recognized generation is possible in a rotation.
        // Its fingerprint is checked again immediately before any erase.
        if(!latest||alternate)return false;
        alternate=s.base;
      }
    }
    // Prefer the original pair. A nonempty, unidentified sector is
    // excluded even if most of its bytes are erased.
    for(const auto& s:slots)if(!alternate&&s.base!=best.base&&s.empty)alternate=s.base;
    // Choose a committed generation before checking its contents. Never
    // silently recover a lower counter by falling back to another image.
    base=best.base;generation=best.epoch;
    return scan(eui,best.extent);
  }
  bool scan(const uint8_t eui[8],unsigned extent){
    bool blank=false,protectedTC=false;
    uint16_t checkTC=0,pan=0xffff;
    uint8_t channel=0;
    for(unsigned at=generation?32:0;at<capacity;){
      Entry e;
      if(!read(at,&e,16))return false;
      if(e.tag==0xffffffff){
        if(e.limit!=0xffffffff||e.received!=0xffffffff||e.used!=0xffff||e.crc!=0xffff)return false;
        blank=true;at+=16;continue;
      }
      // A partially written anchor is recoverable only with an entirely
      // erased tail. Never disregard damaged state on an existing network.
      if(repairAnchor)return false;
      if(!at&&interruptedAnchor(e)){
        repairAnchor=true;offset=at=16;continue;
      }
      if(const unsigned span=pendingSize(e)){
        // A cut can leave the suffix erased, even inside the CRC. Retire
        // the whole slot. Never ignore a hole or a damaged sealed image.
        if(blank||!at||at<extent||at+span>capacity||!possibleStage(e,span))return false;
        if(span>16&&at+span==capacity)return false;
        if(at==capacity-16){
          if(!active||!retryForget(e))return false;
          break;
        }
        abandoned=span-16;
        at+=span;offset=at;continue;
      }
      abandoned=0;
      if(uint16_t(e.tag)==configTag){
        if(blank||!at||!readConfig(e,config))return false;
        at+=16;offset=at;continue;
      }
      if(uint16_t(e.tag)==peerTag||uint16_t(e.tag)==childTag){
        PeerMark peer;
        if(blank||!decodeMark(e,peer))return false;
        at+=16;offset=at;continue; // no effect on the local TX reservation
      }
      if(Radio154::fcs((uint8_t*)&e,14)!=e.crc||blank)return false;
      if(e.tag==centerTag){
        if(!canStageCenter()||e.limit!=limit||e.used||!e.received||e.received==0xffffffffu)return false;
        centerFloor=e.received;
        at+=16;offset=at;continue;
      }
      if(e.tag==channelTag){
        if(!router||!trusted||e.limit!=limit||e.used||uint8_t(e.received)<11||
           uint8_t(e.received)>26||(e.received>>16)==0xffff)return false;
        channel=e.received;updateId=e.received>>8;pan=e.received>>16;
        at+=16;offset=at;continue;
      }
      const bool guarded=e.tag==trustNewTag||e.tag==trustSeenTag;
      if(guarded){checkTC=e.used;e.used=e.tag==trustSeenTag;}
      const bool routed=e.tag==routedTag,pair=e.tag==pairTag||routed,trust=e.tag==trustTag||guarded;
      const bool mode=e.tag==routerTag||e.tag==endTag;
      const bool pause=e.tag==stopTag||e.tag==startTag;
      if((!pair&&!trust&&!mode&&!pause&&e.tag!=updateTag&&e.tag!=forgetTag)||
         e.used>1||e.limit<limit||(!pair&&!mode&&!active)||(mode&&active)||(pause&&(!router||!trusted)))return false;
      if(mode){router=e.tag==routerTag;paused=false;}
      else if(pause)paused=e.tag==stopTag;
      else if(pair){
        paused=false;
        if(active||!read(at+16,&id,48))return false;
        route={};
        if(routed){
          if(!read(at+64,&route,16)||!route.via||route.via>=0xfff8||
             !zigparent::ieee(route.center)||Radio154::fcs((uint8_t*)&route,16))return false;
        }else memcpy(route.center,id.parent,8);
        active=at+16;
      }else if(trust){
        if(trusted||!read(at+16,tc,16))return false;
        trusted=at+16;protectedTC=guarded;
      }else if(e.tag==forgetTag){
        active=trusted=centerFloor=0;paused=protectedTC=false;updateId=channel=0;
        id={};route={};memset(tc,0,16);
      }
      limit=next=e.limit;received=e.received;seen=e.used;
      at+=routed?80:pair?64:trust?32:16;offset=at;
    }
    if(offset<extent||(protectedTC&&Radio154::fcs(tc,16)!=checkTC))return false;
    if(active&&(memcmp(id.eui,eui,8)||id.ch<11||id.ch>26||
          !id.address||id.address>=0xfff8||id.pan==0xffff||
          Radio154::fcs((uint8_t*)&id,sizeof id)))return false;
    // Check only the live identity. A later forget can scrub an old one.
    if(centerFloor&&(!memcmp(route.center,id.eui,8)||!memcmp(route.center,id.parent,8)))return false;
    if(channel)setNetwork(channel,updateId,pan);
    return valid=true;
  }
  void setNetwork(uint8_t channel,uint8_t value,uint16_t pan){
    id.ch=channel;id.pan=pan;updateId=value;
    const uint16_t check=Radio154::fcs((uint8_t*)&id,46);
    memcpy(id.reserved,&check,2);
  }
  bool updateChannel(uint8_t channel,uint8_t value,uint16_t pan=0xffff){
    if(!valid||!router||!trusted||channel<11||channel>26)return false;
    if(pan==0xffff)pan=id.pan;
    if(channel==id.ch&&value==updateId&&pan==id.pan)return true;
    if(remaining()<2)return false;
    Entry e{channelTag,limit,channel|(uint32_t(value)<<8)|(uint32_t(pan)<<16),0,0};
    e.crc=Radio154::fcs((uint8_t*)&e,14);
    if(!writeUnit(&e))return valid=false;
    offset+=16;setNetwork(channel,value,pan);return true;
  }
  bool append(uint32_t tag,uint32_t end,uint32_t last,bool used){
    const bool routed=tag==routedTag,pair=tag==pairTag||routed;
    const unsigned size=routed?80:pair?64:tag==trustTag?32:16;
    if(!valid||remaining()*16<size+(tag==forgetTag?0u:16u)||!clearAbandoned())return false;
    Entry e{tag,end,last,uint16_t(used),0};
    if(tag==trustTag){e.tag=used?trustSeenTag:trustNewTag;e.used=Radio154::fcs(tc,16);}
    e.crc=Radio154::fcs((uint8_t*)&e,14);
    // A torn write must never resurrect a stale counter or a stale key.
    valid=false;
    const bool staged=offset&&!building;
    if(staged&&!stageRecord(&e,size))return false;
    if(pair&&!write(offset+16,&id,48))return false;
    if(routed&&!write(offset+64,&route,16))return false;
    if(tag==trustTag&&!write(offset+16,tc,16))return false;
    if(!write(offset,&e,staged?4:16))return false;
    if(pair)active=offset+16;
    if(tag==trustTag)trusted=offset+16;
    offset+=size;limit=end;received=last;seen=used;
    return valid=true;
  }
  bool select(bool enable){
    if(!valid||active)return false;
    if(enable==router)return true;
    if(!append(enable?routerTag:endTag,limit,0,false))return false;
    router=enable;paused=false;return true;
  }
  bool pause(bool value){
    if(!valid||!active||!trusted||!router)return false;
    if(value==paused)return true;
    if(!append(value?stopTag:startTag,limit,received,seen))return false;
    paused=value;return true;
  }
  // Stage once after confirmation, before committing trust. A power cut
  // between these writes leaves an incomplete, inactive association.
  bool stageCenter(uint32_t counter){
    if(!valid||!canStageCenter()||counter==0xffffffffu||remaining()<4||
       !zigparent::ieee(route.center)||!memcmp(route.center,id.eui,8)||
       !memcmp(route.center,id.parent,8)||!clearAbandoned())return false;
    // Router watermarks use zero for "unseen". Conservatively reserve
    // counter 1 as well when the first authenticated frame used zero.
    Entry e{centerTag,limit,counter?counter:1u,0,0};
    e.crc=Radio154::fcs((const uint8_t*)&e,14);
    if(!writeUnit(&e))return valid=false;
    offset+=sizeof e;centerFloor=e.received;return true;
  }
  // An RX reservation belongs to one authenticated transmitter. The last
  // entry for that IEEE wins, including an exact counter recorded at stop.
  // Keep one free unit for the forget tombstone, even on an exhausted router.
  bool appendMark(uint16_t tag,const uint8_t* eui,uint32_t value){
    if(!valid||remaining()<2||!eui)return false;
    PeerMark peer{};
    peer.tag=tag;memcpy(peer.eui,eui,8);memcpy(peer.value,&value,4);
    if(!validMark(peer))return false;
    peer.crc=Radio154::fcs((const uint8_t*)&peer,14);
    valid=false;
    if(!writeUnit(&peer))return false;
    offset+=sizeof peer;return valid=true;
  }
  bool mark(const uint8_t* eui,uint32_t watermark){
    return appendMark(peerTag,eui,watermark);
  }
  // A zero address deletes this IEEE from the child table only. Never
  // discard its independent replay watermark on an end-device timeout.
  bool child(const uint8_t* eui,uint16_t address,uint8_t capability,uint8_t timeoutCode){
    const uint32_t snapshot=address|(uint32_t(capability)<<16)|(uint32_t(timeoutCode)<<24);
    return appendMark(childTag,eui,address?snapshot:0);
  }
  // Replay only the active association, in append order. The callback must
  // copy the ephemeral IEEE and must not change the journal. On any error
  // discard the in-memory replay table and keep the radio stopped.
  bool watermarks(void (*acceptPeer)(const uint8_t*,uint32_t),
                  void (*acceptChild)(const uint8_t*,uint16_t,uint8_t,uint8_t)=nullptr){
    if(!valid||!router||!active||!trusted||!acceptPeer)return false;
    if(centerFloor)acceptPeer(route.center,centerFloor);
    for(unsigned at=trusted+16;at<offset;at+=16){
      Entry raw;
      if(!read(at,&raw,16))return valid=false;
      if(pending(raw))continue;
      if(uint16_t(raw.tag)==configTag){
        Config checked;
        if(!readConfig(raw,checked))return valid=false;
        continue;
      }
      if(uint16_t(raw.tag)==peerTag||uint16_t(raw.tag)==childTag){
        PeerMark peer;
        if(!decodeMark(raw,peer))return valid=false;
        if(peer.tag==peerTag){
          uint32_t value;memcpy(&value,peer.value,4);
          acceptPeer(peer.eui,value);
        }else if(acceptChild)acceptChild(peer.eui,zigparent::shortAt(peer.value),peer.value[2],peer.value[3]);
      }else if((raw.tag!=updateTag&&raw.tag!=stopTag&&raw.tag!=startTag&&raw.tag!=channelTag)||
               Radio154::fcs((const uint8_t*)&raw,14)!=raw.crc)return valid=false;
    }
    return true;
  }
  bool install(){
    if(!valid||active||limit>0xffffdfffu)return false;
    const uint16_t check=Radio154::fcs((uint8_t*)&id,46);
    memcpy(id.reserved,&check,2);
    route.crc=Radio154::fcs((uint8_t*)&route,14);
    next=limit?limit:1;paused=false;
    return append(route.via?routedTag:pairTag,limit+4096,0,false);
  }
  bool reserve(){
    return valid&&active&&(next<limit||(limit<=0xffffdfffu&&
           append(updateTag,limit+4096,received,seen)));
  }
  bool accept(uint32_t c){
    if(!valid||!active||c==0xffffffffu||(seen&&c<=received))return false;
    // If restoring, combine the inbound watermark and outbound reservation.
    if(next==limit&&limit>0xffffdfffu)return false;
    return append(updateTag,limit+(next==limit?4096:0),c,true);
  }
  bool forget(){
    if(!valid||!clearAbandoned())return false;
    if(!active){id={};route={};memset(tc,0,16);return true;}
    if(!append(forgetTag,limit,0,false))return false;
    id={};
    const unsigned old=active;
    active=centerFloor=0;paused=false;updateId=0;
    // The tombstone takes precedence, even if power fails during scrubbing.
    if(!write(old,&id,48))valid=false;
    route={};
    memset(tc,0,16);
    if(trusted&&!write(trusted,tc,16))valid=false;
    trusted=0;
    return valid;
  }
};
}

#include "ZigRotate.h"
