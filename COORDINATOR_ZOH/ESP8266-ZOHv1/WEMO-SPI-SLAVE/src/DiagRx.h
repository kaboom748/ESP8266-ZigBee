// SPDX-License-Identifier: GPL-3.0-or-later
// Included inside wb, RX only. All functions run at the normal clock,
// outside streamWindow(). No formatting, polling or UART calls in an ISR.
#pragma once
namespace monitor {
struct Local {
  uint32_t sync,phrBad,crcBad,ambiguous,peak,ms;
};
static Local counters,sample;
static ziglink::mac::SessionClock clockRx;
static zoh::Snapshot partial,last;
static uint32_t expected,part,nextPart,generation,seq,lost,bad,lastSent;
static bool ready;
static uint8_t frame[896];
static unsigned pos,size;
static const char* flag(bool value){return value?"true":"false";}

// The APB clock changes at the start of the radio window. Always fit
// the burst inside the existing pre-boost clock check (48 x 20 us).
static void pump(){
  if(!size||((U0S>>USTXC)&255u))return;
  unsigned budget=48;
  if(!pos){U0F=0x7e;--budget;}
  while(pos<size && budget>=2){
    const uint8_t b=frame[pos++];
    if(b==0x7e||b==0x7d||b==0x11||b==0x13||b==0xf8){
      U0F=0x7d;U0F=b^0x20;budget-=2;
    }else{U0F=b;--budget;}
  }
  if(pos==size && budget){U0F=0x7e;pos=size=0;}
}
static void publish(bool active,const Local& local){
  if(size){++lost;return;}
  const zoh::Meter& m=last.meter;
  const bool configured=params.rcp();
  const uint32_t address=configured?params.first:0xfffeffffu;
  const uint32_t hi=configured?params.length:0,lo=configured?params.count:0;
  frame[0]=0x80;frame[1]=6;frame[2]=0x81;frame[3]=0x78;
  const unsigned cap=sizeof(frame)-6;
  const int n=snprintf(reinterpret_cast<char*>(frame)+4,cap,
    "{\"name\":\"Dual154 ZOH\",\"version\":1,\"ok\":true,\"source\":\"rx\",\"seq\":%u,"
    "\"channel\":%u,\"pan\":%u,\"short\":%u,\"eui\":\"%08x%08x\","
    "\"phy\":%s,\"stream\":%s,\"coherent\":%s,\"gain\":%u,\"path\":%u,\"txMax\":true,"
    "\"rx\":%u,\"tx\":%u,\"acks\":%u,\"txAck\":%u,\"noAck\":%u,\"busy\":%u,"
    "\"slips\":%u,\"errors\":%u,\"drops\":%u,\"windows\":%u,\"retry\":%u,"
    "\"recovered\":%u,\"dup\":%u,\"backoff\":%u,\"listenMs\":%u,\"uptimeMs\":%u,"
    "\"spi\":%s,\"heap\":%u,\"saved\":%s,\"lqi\":%u,\"sync\":%u,\"phrBad\":%u,\"crcBad\":%u,"
    "\"ambiguous\":%u,\"peak\":%u,\"rxHeap\":%u,\"elapsedMs\":%u,\"diagLost\":%u,\"spiBad\":%u}",
    seq,configured?params.channel():16u,address&65535u,address>>16,hi,lo,
    flag(active),flag(active),flag(configured&&((params.threshold>>21)&1)),
    configured?params.gain():2u,configured&&params.frontE6()?2u:1u,
    m.rx,m.tx,m.acks,m.txAck,m.noAck,m.busy,m.slips,m.errors,m.drops,m.windows,
    m.retry,m.recovered,m.dup,m.backoff,m.listenMs,last.uptimeMs,flag(active),
    last.heap,flag(last.saved&1),active?((last.saved>>8)&255u):0u,local.sync,local.phrBad,local.crcBad,local.ambiguous,
    local.peak,ESP.getFreeHeap(),local.ms,lost,bad);
  if(n<=0||unsigned(n)>=cap){++lost;return;}
  size=4+n;
  uint16_t crc=0xffff;
  for(unsigned i=0;i<size;++i){
    crc^=frame[i];
    for(unsigned j=0;j<8;++j)crc=(crc>>1)^((crc&1)?0x8408u:0);
  }
  crc^=0xffff;
  frame[size++]=uint8_t(crc);frame[size++]=uint8_t(crc>>8);
  ++seq;lastSent=clockRx.ms;
}
static void service(bool inSession){
  if(ready){publish(true,sample);ready=false;}
  // In long idle windows a valid 16-window snapshot can span >1 s.
  // An idle slave with no master still reports at the old cadence.
  else if(!size && clockRx.ms-lastSent>=(inSession?1900u:1050u))publish(false,counters);
  pump();
}
}
static void diagBegin(){
  monitor::clockRx={T2V,uint32_t(millis()),0};
}
static void diagSession(const Parameters&){
  monitor::nextPart=0;
}
static void diagWindow(unsigned k,const Radio154::StreamResult& r,uint32_t fast,unsigned tag){
  using namespace monitor;
  clockRx.advance(T2V,fast);
  counters.ms=clockRx.ms;
  counters.sync+=r.sync;counters.phrBad+=r.phrBad;
  counters.crcBad+=r.crcBad;counters.ambiguous+=r.ambiguous;
  if(fq.peak>counters.peak)counters.peak=fq.peak;
  part=k%zoh::diagPeriod;
  if(!part)sample=counters;
  expected=zoh::diagTag(tag,part);
  service(true);
}
// D1 has risen. The master has completed its optional write. Validate
// the window tag as well as the generation so stale SPI words cannot
// complete a newer sample. Never wait or request a retransmission.
static void diagAccept(){
  using namespace monitor;
  if(part>=zoh::diagParts)return;
  uint32_t words[8];
  for(unsigned i=0;i<8;++i)words[i]=rd(0x60000140u+4*i);
  rearm();
  zoh::Slice s;
  memcpy(&s,words,sizeof s);
  if(!part){nextPart=0;generation=s.generation;}
  if(s.tag!=expected||s.crc!=Radio154::fcs(reinterpret_cast<const uint8_t*>(&s),30)){
    ++bad;nextPart=0;
  }else if(part==nextPart && generation==s.generation){
    memcpy(reinterpret_cast<uint8_t*>(&partial)+part*sizeof(s.data),s.data,sizeof(s.data));
    ++nextPart;
  }else nextPart=0;
  if(part+1==zoh::diagParts){
    if(nextPart==zoh::diagParts){last=partial;ready=true;}
    else ++lost;
    nextPart=0;
  }
}
static void diagEnd(){
  if(monitor::nextPart||monitor::ready)++monitor::lost;
  monitor::ready=false;monitor::nextPart=0;
}
static void diagIdle(){
  monitor::clockRx.advance(T2V);
  monitor::counters.ms=monitor::clockRx.ms;
  monitor::service(false);
}
