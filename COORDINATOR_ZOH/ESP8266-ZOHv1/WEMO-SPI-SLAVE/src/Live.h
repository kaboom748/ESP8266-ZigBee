// SPDX-License-Identifier: GPL-3.0-or-later
// Included in Train.h, inside wb. The master is always the SPI clock source.
// D2 advertises either the urgent ACK descriptor or one stable 32-byte block.
// GPIO16 confirms a validated block, or indicates an ACK transmission.
// No serial, SDK or flash access on the RX real-time path.
static bool liveActive;
static const uint16_t* liveTable;
// 0xd7 adds one CRC-protected quality byte after the unchanged PSDU.
// Never parse a legacy 0xd6 block as having the new layout.
constexpr unsigned liveBlock=ZOH_RCP?0xd7000000u:0xd6000000u;
constexpr unsigned liveExtra=ZOH_RCP?1:0;
static inline __attribute__((always_inline)) bool liveComplete(unsigned part,unsigned n){
  return part*32u>n+liveExtra;
}
static uint16_t IRAM_ATTR __attribute__((noinline,optimize("O2")))
liveCRC(const uint8_t* p,unsigned n){
  unsigned c=0;
  while(n--)c=(c>>8)^liveTable[(c^*p++)&255u];
  return uint16_t(c);
}
#if ZOH_RCP
// Legacy MAC 2003/2006, explicit DSN. Reject broadcast and unrelated
// destinations before the ACK edge. No SDK/flash calls in this path.
static bool IRAM_ATTR __attribute__((noinline,optimize("O2"))) rcpAck(const uint8_t* d,unsigned n){
  if(n<9||!(d[0]&32)||((d[0]&7)!=1&&(d[0]&7)!=3)||(d[1]&0x23))return false;
  const unsigned pan=d[3]|(d[4]<<8);
  if(pan==0xffff||pan!=(params.first&65535))return false;
  const unsigned dst=d[1]&12;
  if(dst==8){
    const unsigned addr=d[5]|(d[6]<<8);
    return addr<0xfff8 && addr==(params.first>>16);
  }
  if(dst!=12||n<15)return false;
  const uint8_t* eui=reinterpret_cast<const uint8_t*>(&params.count);
  for(unsigned i=0;i<8;++i)if(eui[i]!=d[5+i])return false;
  return true;
}
// A priority handoff stops the RX window. Never do this just because a
// different PAN had MAC traffic. Retain active-scan broadcast beacons.
static bool IRAM_ATTR __attribute__((noinline,optimize("O2")))
rcpPriorityCmd(const uint8_t* d,unsigned n){
  if(n<9 || (d[0]&7)!=3 || (d[1]&0x23))return false;
  if(rcpAck(d,n))return true;
  return n==10 && (d[0]&0x48)==0 && (d[1]&0xcc)==8 && d[7]==7 &&
         d[3]==255 && d[4]==255 && d[5]==255 && d[6]==255;
}
#endif
static inline __attribute__((always_inline)) bool labAck(const uint8_t* d,unsigned n){
#if ZOH_RCP
  if(params.rcp())return rcpAck(d,n);
#endif
  return n>=11&&d[0]==0x61&&(d[1]==0x88||d[1]==0x98)&&
         d[3]==0xfe&&d[4]==0xca&&d[5]==0x66&&d[6]==0x82&&
         d[7]==0x40&&d[8]==0x15;
}
#if !MASTER
struct LiveReceiver {
  unsigned in,out,part,token,peak,overflow,acks,missed,echo;
  unsigned lastTime,lastSeq;
  bool posted,expectEcho;
  uint8_t echoControl;
#if ZOH_RCP
  uint8_t quality[32];
  uint32_t tail[8];
#endif
};
static LiveReceiver fq;
static_assert(slotWords==32 && slotsBase+slotWords*32<=WORDS,"live ring layout");
static uint32_t* IRAM_ATTR liveSlot(unsigned index){
  return ram.packed+slotsBase+slotWords*(index&31);
}
#if ZOH_RCP
// Normalized coherent winner / runner-up separation over the entire PSDU.
// Differential mode has only a peak and an absolute weight on the last symbol.
// Integer long division avoids a flash-resident divide at boost frequency.
static unsigned IRAM_ATTR __attribute__((noinline,optimize("O2")))
liveQuality(unsigned peak,unsigned other,bool coherent){
  const unsigned total=coherent?peak:other;
  if(!total)return 0;
  unsigned num=coherent?(peak>other?peak-other:0):peak;
  if(num>=total)return 255;
  unsigned q=0;
  for(unsigned i=0;i<8;++i){
    const unsigned rest=total-num;
    q<<=1;
    if(num>=rest){num-=rest;++q;}else num+=num;
  }
  return q?q:1;
}
// Called only after the urgent ACK path, before the next SPI pump.
static void IRAM_ATTR saveLiveQuality(unsigned before,unsigned n,unsigned best,unsigned other,bool coherent){
  if(fq.in==before)return;
  const unsigned value=liveQuality(best,other,coherent);
  if(n==127)fq.quality[before&31u]=value;
  else reinterpret_cast<uint8_t*>(liveSlot(before))[n+1]=value;
}
#endif
// The transmitter holds GPIO16 until D2 is released. On CRC failure it
// does not confirm and rereads the exact same slot. No waiting for a
// complete frame on either CPU. On a new RX, retire only the previous part.
static void IRAM_ATTR __attribute__((noinline,optimize("O2"))) liveRetire(){
  if(!fq.posted||!GPIP(5))return;
  GPOC=1u<<4;
  fq.posted=false;
  if(liveComplete(++fq.part,*liveSlot(fq.out)&127u)){
    fq.part=0;
    ++fq.out;
  }
  ++fq.token;
  const unsigned at=now();
  while(GPIP(5)&&now()-at<6*320u){}
}
static void IRAM_ATTR __attribute__((noinline,optimize("O2"))) livePumpRX(){
  liveRetire();
  if(fq.posted||fq.in==fq.out||GPIP(5))return;
  const uint32_t* p=liveSlot(fq.out)+fq.part*8;
#if ZOH_RCP
  // Only a 127-byte PSDU fills its entire slot. Keep the fifth block
  // separate so it never spills into the following frame or IQ tables.
  if(fq.part==4){fq.tail[0]=fq.quality[fq.out&31u];p=fq.tail;}
#endif
  unsigned crc=liveCRC(reinterpret_cast<const uint8_t*>(p),32);
  rearm();
  for(unsigned i=0;i<8;++i)wr(0x60000160u+4*i,p[i]);
  SPI1WS=liveBlock|((fq.token&255u)<<16)|crc;
  fq.posted=true;
  GPOS=1u<<4;
}
// Count accepted PSDUs, never key the queue by the sender's DSN.
// Data content is opaque. Only the isolated unicast fixture qualifies
// for an immediate ACK. Other networks and broadcasts remain passive.
static void IRAM_ATTR __attribute__((noinline,optimize("O2")))
liveFrame(const uint8_t* d,unsigned n,unsigned end){
#if ZOH_RCP
  // D0 -> D1 stays high through a local data transmission. There is no
  // pending SPI transfer when the master asserts TX_ACTIVE. Do not put
  // this echo ahead of a peer ACK in the queue.
  if(params.rcp()&&!fq.posted&&GPIP(5))return;
#endif
  liveRetire();
  const bool echo=fq.expectEcho&&n==5&&d[0]==fq.echoControl&&!d[1]&&d[2]==fq.lastSeq&&
                  end-fq.lastTime<850u*320u;
  fq.expectEcho=false;
  if(fq.in-fq.out>=32){++fq.overflow;return;}
  uint32_t* slot=liveSlot(fq.in);
  volatile uint8_t* bytes=reinterpret_cast<volatile uint8_t*>(slot);
  bytes[0]=n|(echo?128u:0u);
  for(unsigned i=0;i<n;++i)bytes[i+1]=d[i];
  // Never leak the tail of a previous frame in the last SPI block.
  for(unsigned i=n+1;i<128 && (i&31u || (liveExtra && i==n+1));++i)bytes[i]=0;
  ++fq.in;
  if(fq.in-fq.out>fq.peak)fq.peak=fq.in-fq.out;
  if(echo)++fq.echo;
  if(!labAck(d,n))return;
  ++fq.acks;
  // Never overwrite a block the peer is clocking. Under normal timings
  // any outstanding block is already confirmed before the next PSDU ends.
  while(fq.posted&&now()-end<48u*320u)liveRetire();
  if(fq.posted||GPIP(5)||now()-end>=edgeUs*320u){++fq.missed;return;}
  rearm();
  unsigned descriptor=signature|((255u-d[2])<<8)|d[2];
#if ZOH_RCP
  if(params.rcp() && (d[0]&15)==3){
    // For a MAC data poll, allow an indirect reply from the host.
    const unsigned src=d[1]>>6;
    const unsigned at=5+((d[1]&12)==12?8:2)+(d[0]&64?0:2)+(src==3?8:2);
    if(src>=2 && n==at+3 && d[at]==4)descriptor|=0x00010000u;
  }
#endif
  SPI1WS=descriptor;
  while(now()-end<edgeUs*320u){}
  GPOS=1u<<4;
  while(!GPIP(5)&&now()-end<190u*320u){}
  if(GPIP(5)){
    fq.expectEcho=true;fq.lastSeq=d[2];fq.lastTime=end;
    fq.echoControl=2;
#if ZOH_RCP
    if(params.rcp() && (descriptor&0x10000u))fq.echoControl=0x12;
#endif
  }
  else ++fq.missed;
  GPOC=1u<<4;
}
// Finish a pending handshake before the clock changes. Bound a failed
// peer even if it is disconnected. Never reuse an unconfirmed record.
static bool IRAM_ATTR __attribute__((noinline)) liveSettle(){
  unsigned t=now();
  while(fq.in!=fq.out||fq.posted||GPIP(5)){
    livePumpRX();
    if(now()-t>7500u*320u){GPOC=1u<<4;return false;}
  }
  return true;
}
#endif
