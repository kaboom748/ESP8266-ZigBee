// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Arduino.h>
#include "Radio154.h"
#include "ZigParent.h"
extern "C" uint32_t _EEPROM_start;
extern "C" uint32_t _FS_end;
extern "C" uint32_t _FS_start;

// Single-owner append-only journal. No erase, no rollover and no writes to
// an unrecognised sector. Reserve the last entry for a local forget marker.
// Only issued ZJOIN, ZPOLL and ZLEAVE commands can cause a flash write.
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
struct Journal {
  Identity id;
  Route route;
  uint32_t base,limit,next,received;
  unsigned offset,active;
  unsigned trusted;
  uint8_t tc[16];
  bool seen,valid;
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
  bool load(const uint8_t eui[8]){
    *this={};
    // 4M/2M only. The linker leaves a sector between FS and EEPROM,
    // and one at the end of the first MiB (sketch ends below 0xff000,
    // normal OTA staging is in the second MiB). Never erase either.
    if(uintptr_t(&_FS_start)!=0x40400000u||uintptr_t(&_FS_end)!=0x405fa000u||
       uintptr_t(&_EEPROM_start)!=0x405fb000u||ESP.getFlashChipRealSize()<0x400000||
       ESP.getSketchSize()>0xff000)return false;
    const uint32_t gaps[]={0x3fa000,0xff000};
    uint32_t owned=0,freeGap=0;
    for(uint32_t gap:gaps){
      base=gap;
      for(unsigned at=0;at<capacity;at+=64){
        uint32_t block[16];
        if(!read(at,block,64))return false;
        if(!at&&(block[0]==pairTag||block[0]==routedTag)){
          if(owned)return false;
          owned=gap;break;
        }
        bool blank=true;
        for(auto v:block)if(v!=0xffffffffu)blank=false;
        if(!blank)break;
        if(at+64==capacity&&!freeGap)freeGap=gap;
      }
    }
    base=owned?owned:freeGap;
    if(!base)return false;
    bool blank=false;
    for(unsigned at=0;at<capacity;){
      Entry e;
      if(!read(at,&e,16))return false;
      if(e.tag==0xffffffff){
        if(e.limit!=0xffffffff||e.received!=0xffffffff||e.used!=0xffff||e.crc!=0xffff)return false;
        blank=true;at+=16;continue;
      }
      const bool routed=e.tag==routedTag,pair=e.tag==pairTag||routed,trust=e.tag==trustTag;
      if(blank||(!pair&&!trust&&e.tag!=updateTag&&e.tag!=forgetTag)||
         e.used>1||e.limit<limit||(!pair&&!active)||
         Radio154::fcs((uint8_t*)&e,14)!=e.crc)return false;
      if(pair){
        if(active||!read(at+16,&id,48))return false;
        route={};
        if(routed){
          if(!read(at+64,&route,16)||!route.via||route.via>=0xfff8||
             !zigparent::ieee(route.center)||Radio154::fcs((uint8_t*)&route,16))return false;
        }else memcpy(route.center,id.parent,8);
        active=at+16;
      }else if(trust){
        if(trusted||!read(at+16,tc,16))return false;
        trusted=at+16;
      }else if(e.tag==forgetTag){active=trusted=0;id={};route={};memset(tc,0,16);}
      limit=next=e.limit;received=e.received;seen=e.used;
      at+=routed?80:pair?64:trust?32:16;offset=at;
    }
    if(active&&(memcmp(id.eui,eui,8)||id.ch<11||id.ch>26||
          !id.address||id.address>=0xfff8||id.pan==0xffff||
          Radio154::fcs((uint8_t*)&id,sizeof id)))return false;
    return valid=true;
  }
  bool append(uint32_t tag,uint32_t end,uint32_t last,bool used){
    const bool routed=tag==routedTag,pair=tag==pairTag||routed;
    const unsigned size=routed?80:pair?64:tag==trustTag?32:16;
    if(!valid||remaining()*16<size+(tag==forgetTag?0u:16u))return false;
    Entry e{tag,end,last,uint16_t(used),0};
    e.crc=Radio154::fcs((uint8_t*)&e,14);
    // A torn write must never resurrect a stale counter or a stale key.
    valid=false;
    if(pair&&!write(offset+16,&id,48))return false;
    if(routed&&!write(offset+64,&route,16))return false;
    if(tag==trustTag&&!write(offset+16,tc,16))return false;
    if(!write(offset,&e,16))return false;
    if(pair)active=offset+16;
    if(tag==trustTag)trusted=offset+16;
    offset+=size;limit=end;received=last;seen=used;
    return valid=true;
  }
  bool install(){
    if(!valid||active||limit>0xffffdfffu)return false;
    const uint16_t check=Radio154::fcs((uint8_t*)&id,46);
    memcpy(id.reserved,&check,2);
    route.crc=Radio154::fcs((uint8_t*)&route,14);
    next=limit?limit:1;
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
    if(!valid)return false;
    if(!active){id={};route={};memset(tc,0,16);return true;}
    if(!append(forgetTag,limit,0,false))return false;
    id={};
    const unsigned old=active;
    active=0;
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
