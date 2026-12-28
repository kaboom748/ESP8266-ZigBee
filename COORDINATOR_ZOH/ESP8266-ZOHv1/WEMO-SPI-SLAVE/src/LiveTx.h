// SPDX-License-Identifier: GPL-3.0-or-later
// Real time TX bridge. RAM is borrowed from the idle DATA waveform bank.
// Record: D3 91, length | (local echo<<7), uint16 little endian index,
// PSDU including FCS, then the same reflected CRC over the whole record.
struct LiveSender {
  unsigned head,tail,part,token,frames,echo,retries,bad,baud,sent,peak,ready;
  unsigned budget,refill;
  unsigned extra,rescued,echo2,rescueTime,rescueSeq,slip2,preempt,second;
  unsigned calibrated,maxShift,delayed,maxShift2;
  unsigned kinds[8];
  bool held,expect2;
};
static LiveSender bridge;
constexpr unsigned wireBytes=ZOH_RCP?2048:8192,wireStart=3072;
static_assert(wireStart+wireBytes/4<=WORDS && wireStart>slotsBase+40,"serial storage");
static inline __attribute__((always_inline)) uint8_t* serialRing(){
  return reinterpret_cast<uint8_t*>(ram.packed+wireStart);
}
static inline __attribute__((always_inline)) void liveWriteByte(){
#if ZOH_RCP
  // Drain the physical UART while the SDK and its RX interrupt are paused.
  // No HDLC work at boost frequency. The SPI frame queue is separate.
  if(U0S&255u){
    const uint8_t value=U0F;
    if(zoh::used<sizeof(zoh::input))zoh::input[zoh::used++]=value;
    else ++zoh::meter.drops;
  }
  return;
#endif
  if(bridge.tail!=bridge.head && ((U0S>>USTXC)&255u)<127u){
    // USB bridge can lose a middle chunk on an uninterrupted long write.
    // Pace in the idle loop. Do not busy-wait during ACK reception.
    if(bridge.baud>115200){
      unsigned t=now();
      const unsigned interval=bridge.baud==500000?620u:520u;
      if(t-bridge.refill>=320u*interval){bridge.refill=t;bridge.budget=24;}
      if(!bridge.budget)return;
      --bridge.budget;
    }
    U0F=serialRing()[bridge.tail&(wireBytes-1)];
    ++bridge.tail;
  }
}
static void sendLiveEnd(const char* p){
  // At the restored APB speed, finish the terminal report before
  // switching the port back to the command baud rate.
  size_t len=strlen(p);
  for(size_t i=0;i<len;i+=24){
    Serial.write(reinterpret_cast<const uint8_t*>(p+i),len-i>24?24:len-i);
    Serial.flush();
    if(bridge.baud>115200)delayMicroseconds(400);
  }
}
static bool IRAM_ATTR __attribute__((noinline,optimize("O2"))) liveFlush(){
#if ZOH_RCP
  return !bridge.held && !bridge.part;
#endif
  unsigned start=now();
  while(bridge.tail!=bridge.head||((U0S>>USTXC)&255u)){
    liveWriteByte();
    if(now()-start>320u*14000u)return false;
  }
  const unsigned stop=now();
  const unsigned guard=bridge.baud==115200?32000u:(bridge.baud==500000?8000u:4000u);
  while(now()-stop<guard){}
  return !bridge.held && !bridge.part;
}
static bool IRAM_ATTR __attribute__((noinline,optimize("O2"))) liveRecord(){
  uint8_t* f=reinterpret_cast<uint8_t*>(ram.packed+slotsBase);
  const unsigned n=f[0]&127u;
  if(n<2||n>127||liveCRC(f+1,n))return false;
#if ZOH_RCP
  if(n==5 && (f[1]&0xef)==2 && !f[2] && zoh::job.waiting && !(f[0]&128) &&
      !zoh::job.acked && f[3]==zoh::job.frame[2] &&
      now()-zoh::job.end>=480u*320u && now()-zoh::job.end<1100u*320u){
    zoh::job.acked=true;
    zoh::job.pending=f[1]&16;
  }
#endif
  // After a local-only ACK, the slave has no pending echo of its own.
  // Recognize its first returned short ACK in the same window only.
  if(bridge.expect2){
    bridge.expect2=false;
    if(f[0]==5&&f[1]==2&&!f[2]&&f[3]==bridge.rescueSeq&&now()-bridge.rescueTime<900u*320u){
      f[0]|=128u;++bridge.echo2;
    }
  }
  const unsigned len=n+7;
  if(bridge.head-bridge.tail>wireBytes-len)return false;
  // Build the USB envelope separately, including the local-echo bit.
  uint8_t* p=reinterpret_cast<uint8_t*>(ram.packed+slotsBase+40);
  p[0]=0xd3;p[1]=0x91;p[2]=f[0];
  p[3]=bridge.frames;p[4]=bridge.frames>>8;
#if ZOH_RCP
  // Private in-memory RCP record, never put on the serial wire. The
  // second index byte is unused by rcpDeliver and covered by the CRC.
  p[4]=f[n+1];
#endif
  for(unsigned i=0;i<n;++i)p[i+5]=f[i+1];
  const unsigned crc=liveCRC(p,n+5);
  p[n+5]=crc;p[n+6]=crc>>8;
  for(unsigned i=0;i<len;++i)serialRing()[(bridge.head+i)&(wireBytes-1)]=p[i];
  bridge.head+=len;
  if(bridge.head-bridge.tail>bridge.peak)bridge.peak=bridge.head-bridge.tail;
  if(f[0]&128u)++bridge.echo;
  if(n>=4)++bridge.kinds[f[1]&7u];
  ++bridge.frames;
  return true;
}
static bool IRAM_ATTR __attribute__((noinline,optimize("O2"))) livePull(unsigned stamp){
  if(((stamp>>16)&255u)!=(bridge.token&255u)||bridge.part>=4+liveExtra)return false;
  uint32_t* dst=ram.packed+slotsBase+8*bridge.part;
  bool valid=false;
  for(unsigned attempt=0;attempt<3;++attempt){
    // D2 stays high until a validated read. Fall back from 10 to 5 MHz.
    if(attempt){
      ++bridge.retries;
      SPI1CLK=(31u<<12)|(15u<<6)|31u;
    }
    SPI1W0=3;
    for(unsigned k=1;k<9;++k)wr(0x60000140u+k*4,0);
    if(!shift(34))break;
    unsigned lo=SPI1W0;
    for(unsigned k=0;k<8;++k){
      unsigned hi=rd(0x60000144u+k*4);
      dst[k]=(lo>>16)|(hi<<16);
      lo=hi;
    }
    if(liveCRC(reinterpret_cast<const uint8_t*>(dst),32)==(stamp&65535u)){
      valid=true;
      break;
    }
  }
  SPI1CLK=(15u<<12)|(7u<<6)|15u;
  if(!valid||!GPIP(4))return false;
  if(liveComplete(++bridge.part,ram.packed[slotsBase]&127u)){
    if(!liveRecord())return false;
    bridge.part=0;
  }
  ++bridge.token;
  bridge.held=true;
  GP16O=1;
  return true;
}
