// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <EEPROM.h>
#include "Spinel.h"
#include "DiagWire.h"
namespace wb { namespace cable { static unsigned test(char*,unsigned); } }
namespace zoh {
static Meter meter;
static unsigned listenRemainderUs;
static unsigned lastLqi;
struct Request {
  bool active,attempted,sent,acked,pending,cca,busy;
  bool waiting,finished,failed;
  uint8_t budget,limit,nb,tries;
  uint32_t due,seed;
  uint8_t tid,len,frame[127];
  uint32_t pairs,end,reset;
};
static Request job;
static uint8_t input[600];
static unsigned used;
static bool connected,saved,responded;
static unsigned profile=1,fine=2,coherent=1,configEpoch;
struct Settings {
  uint32_t magic;
  uint8_t ch,gain,path,demod;
  uint16_t crc;
};
static bool validConfig(unsigned ch,unsigned g,unsigned p,unsigned m){
  return ch>=11 && ch<=26 && g<=5 && (p==1||p==2) && m<=1;
}
static void restore(){
  EEPROM.begin(32);
  Settings s{};
  EEPROM.get(0,s);
  if(s.magic==0x31484f5a && validConfig(s.ch,s.gain,s.path,s.demod) &&
     s.crc==Radio154::fcs(reinterpret_cast<const uint8_t*>(&s),8)){
    channel=s.ch;fine=s.gain;profile=s.path;coherent=s.demod;saved=true;
  }
}
static bool saveConfig(){
  Settings s{0x31484f5a,channel,uint8_t(fine),uint8_t(profile),uint8_t(coherent),0};
  s.crc=Radio154::fcs(reinterpret_cast<const uint8_t*>(&s),8);
  EEPROM.put(0,s);
  return EEPROM.commit();
}
static const char* yes(bool x){return x?"true":"false";}
void output(const uint8_t* d,unsigned n){
  Serial.write(d,n);
  responded=true;
}
bool enqueue(uint8_t tid,const uint8_t* d,unsigned n,bool cca){
  if(!connected||job.active||n<5||n>127||!phyEnabled||!streamEnabled||
     (txChannel && txChannel!=channel)||
     (rxChannelAfterTxDone && rxChannelAfterTxDone!=channel))return false;
  job={};job.reset=resetCount;job.tid=tid;job.len=n;job.cca=cca;
  job.budget=maxRetries;job.limit=maxBackoffs;
  job.seed=ESP.random()|1u;
  memcpy(job.frame,d,n);job.active=true;
  return true;
}
// Maintenance only. The master listens at a fixed gain on its own radio.
// Relative power is not an RSSI and must not be sent as a Spinel ED result.
static unsigned surveyError(char* dst,unsigned cap,const char* reason){
  const int n=snprintf(dst,cap,
    "{\"name\":\"Dual154 ZOH\",\"version\":1,\"survey\":1,\"ok\":false,\"reason\":\"%s\"}",reason);
  return n>0 && unsigned(n)<cap ? unsigned(n):0;
}
static unsigned surveyReport(char* dst,unsigned cap){
  if(connected || job.active || phyEnabled || streamEnabled)
    return surveyError(dst,cap,"active");
  if(!Radio154::ready())return surveyError(dst,cap,"scan");
  const unsigned before=Radio154::channel(),oldGain=Radio154::gain();
  Radio154::Energy levels[16];
  unsigned suggested=0;
  // The survey primitive interleaves 12 visits per channel without modifying
  // its selected channel. Restore the hardware settings even on early error.
  const bool measured=Radio154::setGain(fine) && Radio154::survey(levels,suggested);
  if(Radio154::gain()!=oldGain)Radio154::setGain(oldGain);
  if(Radio154::channel()!=before)Radio154::setChannel(before);
  if(Radio154::gain()!=oldGain || Radio154::channel()!=before || !Radio154::ready())
    return surveyError(dst,cap,"restore");
  if(!measured || suggested<11 || suggested>26 || !levels[0].blocks)
    return surveyError(dst,cap,"scan");
  for(const auto& e:levels){
    if(e.blocks!=levels[0].blocks || e.busy>e.blocks || e.mean>e.peak)
      return surveyError(dst,cap,"scan");
  }
  // Reuse the vendor reply buffer. Each column is ordered from 11 to 26.
  unsigned usedBytes=0;
  auto append=[&](const char* fmt,auto... values){
    const int n=snprintf(dst+usedBytes,cap-usedBytes,fmt,values...);
    if(n<0 || unsigned(n)>=cap-usedBytes)return false;
    usedBytes+=unsigned(n);
    return true;
  };
  if(!append("{\"name\":\"Dual154 ZOH\",\"version\":1,\"survey\":1,\"ok\":true,"
             "\"channel\":%u,\"gain\":%u,\"suggested\":%u,\"blocks\":%u",
             unsigned(channel),fine,suggested,levels[0].blocks))return 0;
  for(unsigned field=0;field<3;++field){
    if(!append(",\"%s\":[",field==0?"busy":field==1?"mean":"peak"))return 0;
    for(unsigned i=0;i<16;++i){
      const auto& e=levels[i];
      if(!append(i?",%u":"%u",field==0?e.busy:field==1?e.mean:e.peak))return 0;
    }
    if(!append("]"))return 0;
  }
  return append("}")?usedBytes:0;
}
unsigned vendor(const char* cmd,char* dst,unsigned cap){
  bool ok=true;
  if(cmd && *cmd){
    unsigned ch,g,p,m;char extra;
    if(!strcmp(cmd,"SURVEY"))return surveyReport(dst,cap);
    if(!strcmp(cmd,"WIRES")){
      if(!connected && !job.active && !streamEnabled && !phyEnabled)
        return wb::cable::test(dst,cap);
      ok=false;
    }
    else if(!strcmp(cmd,"CLEAR")){meter={};listenRemainderUs=0;lastLqi=0;}
    else if(!strcmp(cmd,"MAINT")){
      ok=!job.active;
      if(ok)streamEnabled=phyEnabled=false;
    }
    else if(!strcmp(cmd,"SAVE")){
      ok=!connected && !job.active && validConfig(channel,fine,profile,coherent);
      if(ok)ok=saved=saveConfig();
    }else if(sscanf(cmd,"CONFIG %u %u %u %u %c",&ch,&g,&p,&m,&extra)==4 &&
             validConfig(ch,g,p,m) && !job.active){
      channel=ch;fine=g;profile=p;coherent=m;saved=false;++configEpoch;
    }else ok=false;
  }
  int n=snprintf(dst,cap,
    "{\"name\":\"Dual154 ZOH\",\"version\":1,\"ok\":%s,\"channel\":%u,\"pan\":%u,\"short\":%u,"
    "\"eui\":\"%02x%02x%02x%02x%02x%02x%02x%02x\",\"phy\":%s,\"stream\":%s,\"coherent\":%s,"
    "\"gain\":%u,\"path\":%u,\"txMax\":true,\"rx\":%u,\"tx\":%u,\"acks\":%u,\"txAck\":%u,"
    "\"noAck\":%u,\"busy\":%u,\"slips\":%u,\"errors\":%u,\"drops\":%u,\"windows\":%u,"
    "\"retry\":%u,\"recovered\":%u,\"dup\":%u,\"backoff\":%u,"
    "\"listenMs\":%u,\"uptimeMs\":%u,\"spi\":%s,\"heap\":%u,\"lqi\":%u,\"saved\":%s}",
    yes(ok),channel,pan,shortAddr,eui[7],eui[6],eui[5],eui[4],eui[3],eui[2],eui[1],eui[0],
    yes(phyEnabled),yes(streamEnabled),yes(coherent),fine,profile,meter.rx,meter.tx,meter.acks,
    meter.txAck,meter.noAck,meter.busy,meter.slips,meter.errors,meter.drops,meter.windows,
    meter.retry,meter.recovered,meter.dup,meter.backoff,
    meter.listenMs,millis(),yes(connected),ESP.getFreeHeap(),connected?lastLqi:0u,yes(saved));
  return n>0&&unsigned(n)<cap?unsigned(n):0;
}
}
