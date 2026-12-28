#define MASTER 0
#define DOUBLE_LAG 0
#define AMPLITUDE_TRACK 0
#define SOFT_WEIGHT 0
#define SPIKE_WEIGHT 0
#define TRACE_IQ 0
#define TRACE_FRAME 0
#define COHERENT_RX 1
#define COHERENT_TX 0
#define ZOH_RCP 1
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#if ZOH_RCP
#include "DiagWire.h"
#endif
#if MASTER && ZOH_RCP
#include "Rcp.h"
#endif
// Included in the staged copy of Radio154.cpp before Streaming154.h.
namespace wb {
constexpr unsigned edgeUs=64, windowUs=250000;
constexpr uint32_t request=0x52460000, response=0x52470000, signature=0xa1540000;
struct Record {
  unsigned tag,cpu,seqFlag,decision,edge,active,ack,sync;
};
static_assert(sizeof(Record)==32,"HSPI block");
static Record rec;
static void IRAM_ATTR rearm(){
  SPI1S=0xe0000000; SPI1S=0x60000000;
}
#include "Train.h"
// SPDX-License-Identifier: GPL-3.0-or-later
// Prepare 16 signed CCOUNT corrections at StreamState offsets 236..251.
// Called at the nominal clock. A chip spans 160 cycles in the RX window.
static void initCorrection(int8_t* lut,unsigned mode){
  // Both SFD symbols contain this four-bit pattern. Use 3 disjoint
  // groups: bits 3..6 and 10..13 of symbol 7, bits 23..26 of symbol 10.
  // 0x5 changes vs. the preceding chip, 0xa vs. the following chip.
  // If the 0x5 positions have more erasures, sample a little later.
  // Six positions of each polarity, total range +/-6.
  // 1 = up to 24 cycles, 2 = 42, 3 = reversed direction up to 30.
  const int step=mode==1?4:mode==2?7:mode==3?-5:0;
  for(unsigned mask=0;mask<16;++mask){
    const int direction=int((mask>>1)&1)+int((mask>>3)&1)
                       -int(mask&1)-int((mask>>2)&1);
    lut[mask]=int8_t(direction*step);
  }
}

static void initPins(){
#if MASTER
  pinMode(4,INPUT);
  digitalWrite(16,LOW);pinMode(16,OUTPUT);
  pinMode(5,INPUT);
#else
  digitalWrite(4,LOW);pinMode(4,OUTPUT);
  pinMode(5,INPUT);
  pinMode(15,SPECIAL);
#endif
  pinMode(12,SPECIAL);pinMode(13,SPECIAL);pinMode(14,SPECIAL);
#if MASTER
  SPI1S=0; SPI1C=0; SPI1C1=0; SPI1C2=0;
  GPMUX&=~(1u<<9);
  SPI1U=(1u<<27)|(1u<<6)|1; SPI1P&=~(1u<<29);
  SPI1CLK=0x70c7; // APB 80 MHz / 8
#else
  SPI1S=0xe0000000; SPI1U=(1u<<24)|(1u<<31)|(1u<<6);
  SPI1CLK=0; SPI1U2=7u<<28;
  SPI1S1=(31u<<27)|(255u<<16)|(7u<<4)|(7u<<10)|(1u<<25);
  SPI1P=1u<<19; SPI1C2=(2u<<23)|(1u<<16);
  SPI1CMD=1u<<18; SPI1WS=0; rearm();
#endif
}
// Called only after stream154 has validated the whole PSDU, including FCS.
// The fixture accepts exactly one short test frame. Ignore other networks.
static bool IRAM_ATTR __attribute__((noinline)) benchRx(const uint8_t* d,unsigned n,unsigned end){
#if MASTER
  return false;
#else
  if(rec.seqFlag){
    if(n==5 && d[0]==2 && !d[1] && d[2]==(rec.seqFlag&255)){
      rec.ack=end-rec.ack;
      return false; // finish on our own ACK
    }
    return true;
  }
  if(n!=12 || (d[0]!=0x61 && d[0]!=0x41) || d[1]!=0x88 ||
      d[3]!=0xfe || d[4]!=0xca || d[5]!=0x66 || d[6]!=0x82 ||
      d[7]!=0x40 || d[8]!=0x15 || d[9]!=0xa5)return true;
  rec.decision=now()-end;
  const unsigned seq=d[2];
  rec.seqFlag=0x100|seq;
  if(!(d[0]&32))return false;
  rec.seqFlag|=0x200;
  rearm();
  SPI1WS=signature|((255u-seq)<<8)|seq;
  if(now()-end>=edgeUs*320u)return false;
  while(now()-end<edgeUs*320u){}
  GPOS=1u<<4;
  rec.edge=now()-end;
  while(!GPIP(5) && now()-end<190u*320u){}
  if(GPIP(5))rec.active=now()-end;
  GPOC=1u<<4;
  rec.ack=end;
  return true;
#endif
}
}

