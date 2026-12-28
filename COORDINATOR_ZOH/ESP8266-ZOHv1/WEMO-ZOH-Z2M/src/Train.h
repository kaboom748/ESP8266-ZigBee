// SPDX-License-Identifier: GPL-3.0-or-later
// Inside namespace wb. Data referenced while the flash cache is unavailable.
constexpr unsigned trainUs=330000, trainReq=0x74d10000, trainReply=0x74d20000;
// At 64 ms plus handoff time the periodic polls of the bench lamp
// repeatedly landed in the same gap. Keep them away from that cadence.
constexpr unsigned rcpResponseUs=36000u,rcpQuietUs=61400u;
static_assert(rcpResponseUs>7000u && rcpResponseUs<=rcpQuietUs && rcpQuietUs<=trainUs,"RCP window budget");
// The FRC1 down-counter is 23 bits at ten ticks/us. Allow the maximum
// frame and end-of-window processing without ever crossing its wrap.
static_assert((trainUs*2u+12500u)*10u < (1u<<23),"FRC1 window overflow");
constexpr unsigned trainIdle=0x74d30000, trainEnd=0x74d40000;
constexpr unsigned fetchTag=0x93000000;
// 32 slots after the session decoder. Each slot stores length + PSDU with FCS.
constexpr unsigned slotsBase=2048,slotWords=32;
static_assert(slotsBase+32*slotWords<WORDS,"receiver bank overflow");
static unsigned readable=0;
struct Parameters {
  unsigned tag,radio,first,count,length,windows,threshold,check;
  unsigned channel()const{return radio&255;}
  unsigned gain()const{return radio>>8&7;}
  unsigned filter()const{return radio>>12&3;}
  unsigned phase()const{return radio>>14&3;}
  unsigned coarse()const{return radio>>24&7;}
  unsigned path()const{return radio>>27&1;}
  // Bit 20 selects a different RF gain only on the dedicated receiver.
  // Preserve bit 28 in radio (the limiter) and legacy paths 0 and 1.
  bool frontE6()const{return threshold&(1u<<20);}
  bool rapid(unsigned i)const{return (radio&(1u<<29)) && (i%16)!=0;}
  unsigned correction()const{return radio>>30;}
  unsigned cut()const{return threshold&255;}
  unsigned width()const{return (threshold>>8)&255;}
  bool __attribute__((always_inline)) rcp()const{return ZOH_RCP && (threshold&(1u<<22));}
  // Upper limit for an idle RCP window. The slave can hand control to
  // the host sooner for traffic needing a response (see build.ps1).
  unsigned __attribute__((always_inline)) duration()const{return rcp()?rcpQuietUs:((threshold&(1u<<18))?trainUs*2u:trainUs);}
  bool live()const{return threshold&(1u<<19);}
  int trim()const{return int((radio>>16)&255)-100;}
  unsigned checksum()const{
#if ZOH_RCP
    if(rcp())return 0x9c700000u | Radio154::fcs(reinterpret_cast<const uint8_t*>(this),28);
#endif
    return 0x12be3a77u^tag^radio^(first<<8)^(count<<16)^(length<<24)^(windows*61u)^threshold;
  }
  bool valid() const {
#if ZOH_RCP
    // A streaming RCP session reuses the lab sequence range for
    // PAN/short address and the two halves of the local EUI64.
    if(rcp())return (tag&0xffff0000u)==trainReq && check==checksum() && live() &&
      !windows && channel()>=11 && channel()<=26 && gain()<6 && path() && coarse()==2 &&
      trim()==0 && width()==16 && cut()==24 && !(threshold>>23);
#endif
    return (tag&0xffff0000u)==trainReq && check==checksum() && channel()>=11 &&
      channel()<=26 && trim()>=-100 && trim()<=100 && first<256 && count>=1 &&
      count<=32 && (!length||(length>=12&&length<=127)) && (windows>=1||live()) && windows<=100 &&
      cut()>=20 && cut()<=32 && width()>=8 && width()<=18 && coarse()<=6 &&
      !(threshold>>(21+COHERENT_TX+COHERENT_RX)) && (!frontE6()||path());
  }
};
struct Stats {
  unsigned tag,seen,active,echo,errors,listen,echoCycles;
  uint16_t quality,check;
  uint16_t checksum() const {
    return Radio154::fcs(reinterpret_cast<const uint8_t*>(this),30);
  }
};
static_assert(sizeof(Parameters)==32 && sizeof(Stats)==32 && offsetof(Stats,check)==30,"SPI message size");
static Parameters params;
#include "Live.h"
#if !MASTER
#include "Decision.h"
#else
static constexpr unsigned decisionMode=0;
#endif
static Stats stats;
static bool trainActive=false,singleActive=false;
static void initPhase(uint32_t* table){
  table[49]=(trainActive && (params.radio&(1u<<28)))?2:3;
  // 0x51 is the final seven transitions of the SFD, 0x28 one chip
  // earlier. Test only the five bits that differ. The next chip still
  // has to pass the full SFD test. No change to length or FCS checks.
  auto p=reinterpret_cast<uint8_t*>(table);
  // Two LUTs let the IRAM path combine two disjoint parts of the SFD.
  unsigned phase=trainActive?params.phase():0;
  for(unsigned i=0;i<128;i++){
    unsigned votes=__builtin_popcount((i^0x51u)&0x79u);
    p[i]=phase==0?0:phase==1?(votes>=4?6:0):votes;
  }
  for(unsigned i=0;i<64;i++){
    unsigned votes=__builtin_popcount((i^0x26u)&0x35u);
    p[128+i]=phase<2?0:phase==3?(votes?votes-1:0):votes;
  }
}
static unsigned lastEnd,lastBit,echoCount,wrong,miss;
// Both paths apply the same test-frame policy, only after the full PHY
// checks and FCS. The expected payload is never used to repair a symbol.
static unsigned IRAM_ATTR __attribute__((noinline)) trainMatch(const uint8_t* d,unsigned n){
  if(n<12 || n>127 || (params.length && n!=params.length) || (d[0]!=0x61&&d[0]!=0x41) || d[1]!=0x88 ||
      d[3]!=0xfe || d[4]!=0xca || d[7]!=0x40 || d[8]!=0x15 || d[9]!=0xa5)return 0;
  const unsigned seq=d[2], offset=(seq-params.first)&255u;
  if(offset>=params.count)return 0;
  for(unsigned k=10;k<n-2;++k)if(d[k]!=uint8_t(29*k+seq))return 0;
  if(d[5]!=0x66 || d[6]!=0x82){++wrong;return 0;}
  return 1u<<offset;
}
static void IRAM_ATTR storeFrame(const uint8_t* d,unsigned n,unsigned offset){
  volatile uint8_t* slotData=reinterpret_cast<volatile uint8_t*>(ram.packed+slotsBase+offset*slotWords);
  slotData[0]=n;
  for(unsigned k=0;k<n;++k)slotData[k+1]=d[k];
}
static void IRAM_ATTR __attribute__((noinline)) trainFrame(const uint8_t* d,unsigned n,unsigned end){
#if !MASTER
  if(liveActive){liveFrame(d,n,end);return;}
  if(n==5 && d[0]==2 && !d[1] && lastBit && ((d[2]-params.first)&255u)<32u &&
     (1u<<((d[2]-params.first)&255u))==lastBit && end-lastEnd<850*320u){
    stats.echo|=lastBit;
    stats.echoCycles+=end-lastEnd;
    ++echoCount;
    lastBit=0;
    return;
  }
  const unsigned bit=trainMatch(d,n);
  if(!bit||(stats.seen&bit))return;
  const unsigned seq=d[2];
#if TRACE_FRAME
  if(d[0]==0x41&&n==127)saveFrameTrace((seq-params.first)&255u,5);
#elif TRACE_IQ
  if(d[0]==0x41&&n==127)traceOne((seq-params.first)&255u,160,256);
#endif
  storeFrame(d,n,(seq-params.first)&255u);
  stats.seen|=bit;
  if(!(d[0]&32))return;
  rearm();
  SPI1WS=signature|((255u-seq)<<8)|seq;
  if(now()-end>=edgeUs*320u){++miss;return;}
  while(now()-end<edgeUs*320u){}
  GPOS=1u<<4;
  while(!GPIP(5) && now()-end<190u*320u){}
  if(GPIP(5))stats.active|=bit;
  else ++miss;
  GPOC=1u<<4;
  lastBit=bit;lastEnd=end;
#endif
}
