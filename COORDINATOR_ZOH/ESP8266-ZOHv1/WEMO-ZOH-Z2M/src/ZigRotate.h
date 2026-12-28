// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Included by ZigStore.h. Rotation is explicit. Boot never erases.
namespace zigstore {
namespace rotation {
inline bool erased(const uint8_t* p,unsigned n){
  for(unsigned i=0;i<n;++i)if(p[i]!=0xff)return false;
  return true;
}
inline bool validSeal(const Entry& e,uint32_t tag){
  // The shortest committed image is an unpaired role marker after the seals.
  return e.tag==tag&&e.limit&&e.limit!=0xffffffffu&&e.used>=48&&
    e.used<capacity&&!(e.used&15)&&Radio154::fcs((const uint8_t*)&e,14)==e.crc;
}
inline Entry seal(uint32_t tag,uint32_t epoch,uint32_t origin,uint16_t extent){
  Entry e{tag,epoch,origin,extent,0};
  e.crc=Radio154::fcs((const uint8_t*)&e,14);
  return e;
}
inline bool damagedFirst(Entry e,uint32_t expected){
  const uint32_t bits=e.tag^expected;
  if(!bits||(bits&(bits-1)))return false;
  e.tag=expected;
  return Radio154::fcs((const uint8_t*)&e,14)==e.crc;
}
// Local comparison only, never used for authorization or key storage.
inline bool fingerprint(Journal& j,uint32_t& sum){
  uint32_t words[16];sum=2166136261u;
  for(unsigned i=0;i<capacity;i+=sizeof words){
    if(!j.read(i,words,sizeof words))return false;
    for(auto word:words)sum=(sum^word)*16777619u;
  }
  return true;
}
inline bool eraseOwned(Journal& j){
  if(!journalAddress(j.base)||!ESP.flashEraseSector(j.base/capacity))return false;
  Sector s{};return j.inspect(s)&&s.empty;
}
struct Saved {uint8_t eui[8];uint32_t value;};
struct Latest {
  Saved peers[48],children[32];
  unsigned npeer,nchild;
  bool collect(Journal& j){
    npeer=nchild=0;
    // A pre-trust coordinator watermark becomes an ordinary peer record
    // on rotation. A later peer record for the same IEEE replaces it.
    if(j.centerFloor){
      memcpy(peers[0].eui,j.route.center,8);
      peers[0].value=j.centerFloor;npeer=1;
    }
    for(unsigned pos=j.trusted+16;pos<j.offset;pos+=16){
      Entry raw;
      if(!j.read(pos,&raw,16))return false;
      if(uint16_t(raw.tag)!=peerTag&&uint16_t(raw.tag)!=childTag)continue;
      PeerMark m;
      if(!j.decodeMark(raw,m))return false;
      const bool child=m.tag==childTag;
      auto& n=child?nchild:npeer;
      auto dst=child?children:peers;
      unsigned i=0;while(i<n&&memcmp(dst[i].eui,m.eui,8))++i;
      uint32_t value;memcpy(&value,m.value,4);
      if(child&&!value){if(i<n){--n;dst[i]=dst[n];}continue;}
      if(i==n){
        if(n==(child?32u:48u))return false;
        memcpy(dst[n++].eui,m.eui,8);
      }
      // Preserve the final reservation. A clean stop may retire an
      // unused part of the last block by recording an exact counter.
      dst[i].value=value;
    }
    return true;
  }
  bool save(Journal& target) const {
    for(unsigned i=0;i<npeer;++i)
      if(!target.mark(peers[i].eui,peers[i].value))return false;
    for(unsigned i=0;i<nchild;++i)
      if(!target.appendMark(childTag,children[i].eui,children[i].value))return false;
    return true;
  }
  bool check(Journal& target) const {
    unsigned i=0,k=0;
    for(unsigned at=target.trusted+16;at<target.offset;at+=16){
      Entry raw;
      if(!target.read(at,&raw,16))return false;
      if(uint16_t(raw.tag)!=peerTag&&uint16_t(raw.tag)!=childTag)continue;
      PeerMark m;
      if(!target.decodeMark(raw,m))return false;
      const bool child=m.tag==childTag;
      if(child?k>=nchild:i>=npeer)return false;
      const Saved& s=child?children[k++]:peers[i++];
      if(memcmp(s.eui,m.eui,8)||memcmp(&s.value,m.value,4))return false;
    }
    return i==npeer&&k==nchild;
  }
};
inline bool sameState(const Journal& a,const Journal& b){
  return b.valid&&a.paired()==b.paired()&&bool(a.trusted)==bool(b.trusted)&&
    a.router==b.router&&a.config==b.config&&a.limit==b.limit&&a.received==b.received&&
    a.seen==b.seen&&a.paused==b.paused&&a.updateId==b.updateId&&
    !memcmp(&a.id,&b.id,sizeof a.id)&&!memcmp(a.tc,b.tc,16)&&
    a.route.via==b.route.via&&!memcmp(a.route.center,b.route.center,8);
}
}
inline bool Journal::inspect(Sector& s){
  using namespace rotation;
  s={};s.base=base;
  Entry entries[2];
  if(!read(0,entries,sizeof entries))return false;
  const auto& h=entries[0];const auto& t=entries[1];
  // No legacy unsealed records were ever created at the spare address.
  if(base!=spareGap&&(h.tag==pairTag||h.tag==routedTag||h.tag==routerTag||h.tag==endTag)){
    s.owned=true;return true;
  }
  // The first 0.3.1 lab build programmed its entire second seal at once.
  const bool copy=validSeal(h,copyTag);
  const bool commit=validSeal(t,commitTag)||validSeal(t,0x4b4f4a5au);
  if(copy||commit){
    const auto& ref=copy?h:t;
    s.epoch=ref.limit;s.origin=ref.received;s.extent=ref.used;
    s.owned=copy&&commit&&h.limit==t.limit&&h.received==t.received&&h.used==t.used;
    s.prepared=copy&&t.tag==0xffffffffu;
    s.damaged=!s.owned&&!s.prepared;
    return true;
  }
  if(base!=spareGap&&(damagedFirst(h,pairTag)||damagedFirst(h,routedTag)||damagedFirst(h,routerTag)||damagedFirst(h,endTag))){
    s.damaged=true;return true;
  }
  if(!erased((const uint8_t*)entries,sizeof entries))return true;
  for(unsigned at=32;at<capacity;at+=32){
    if(!read(at,entries,32))return false;
    if(!erased((const uint8_t*)entries,32))return true;
  }
  s.empty=true;return true;
}
inline bool Journal::compact(){
  using namespace rotation;
  if(!valid||!offset||repairAnchor||(active&&!trusted)||generation>=0xfffffffeu||
     !journalAddress(base))return false;
  // Validate the old journal against the live association before writing.
  Journal check{},target{};
  if(!check.load(id.eui)||!sameState(*this,check)||check.base!=base||
     generation!=check.generation||check.offset!=offset||centerFloor!=check.centerFloor)return valid=false;
  Latest map;
  map.npeer=map.nchild=0;
  if(router&&trusted&&!map.collect(check))return false;
  uint32_t origin=0;
  if(!fingerprint(check,origin))return false;
  // Use the freshly inspected layout, not the initial boot snapshot.
  if(!journalAddress(check.alternate)||check.alternate==base)return false;
  target.base=check.alternate;
  Sector alt{};
  if(!target.inspect(alt))return false;
  if(!alt.empty){
    // Only recover a recognized transaction. An unknown partial header or
    // unrelated data in the second sector must never be erased.
    Sector here{};
    if(!inspect(here))return false;
    uint32_t other=0;
    const bool stale=alt.owned&&generation&&alt.epoch==generation-1&&
      fingerprint(target,other)&&other==here.origin;
    const bool unfinished=alt.prepared&&alt.epoch==generation+1&&alt.origin==origin;
    if((!stale&&!unfinished)||!eraseOwned(target))return false;
  }
  const unsigned extent=32+16+(config==Config{}?0:16)+(active?(route.via?80:64)+32:0)+
    (paused?16:0)+(updateId?16:0)+16*(map.nchild+map.npeer);
  const auto begin=seal(copyTag,generation+1,origin,extent);
  const auto done=seal(commitTag,generation+1,origin,extent);
  // Any I/O error from this point requires a fresh load before appending.
  valid=false;
  target.offset=32;target.generation=generation+1;target.valid=true;target.router=router;
  target.building=true;
  if(!target.write(0,&begin,16)||!target.append(router?routerTag:endTag,limit,0,false)||
     !target.configure(config))return false;
  if(active){
    target.id=id;target.route=route;memcpy(target.tc,tc,16);
    if(!target.append(route.via?routedTag:pairTag,limit,received,seen)||
       !target.append(trustTag,limit,received,seen))return false;
    if(router&&(!target.updateChannel(id.ch,updateId,id.pan)||!target.pause(paused)||
               !map.save(target)))return false;
  }
  if(target.offset!=extent)return false;
  check={};check.base=target.base;check.generation=target.generation;
  if(!check.scan(id.eui,extent)||!sameState(*this,check)||
     (router&&trusted&&!map.check(check)))return false;
  // Program the body of the second seal before its tag. The final aligned
  // write changes only one byte, leaving no byte-prefix ambiguity. A torn
  // bit pattern within this byte is treated as damage, never as a commit.
  if(!target.write(20,&done.limit,12)||!target.write(16,&done.tag,4)||
     !check.load(id.eui)||check.base!=target.base||
     check.generation!=target.generation||!sameState(*this,check)||
     (router&&trusted&&!map.check(check)))return false;
  uint32_t now=0;
  if(!fingerprint(*this,now)||now!=origin)return false;
  const bool cleaned=eraseOwned(*this);
  check.next=next;
  *this=check;
  return cleaned;
}
}
