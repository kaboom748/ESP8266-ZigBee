// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Only for the RadioSerial test fixture, with timer1 free and no PWM.
namespace wb {
static bool IRAM_ATTR __attribute__((noinline))
probeTimer(Radio154::Timing& out,Meter& meter,Meter& after){
  const unsigned ps=xt_rsil(15);
  const unsigned mac=rd(MAC),load=T1L;
  wr(MAC,0);
  bool ok=nominal()&&quiet()&&!T1C&&!(TEIE&TEIE1);
  if(ok){
      T1C=1u<<TCTE;
      T1L=0x7fffff;
      T1I=0;
      const unsigned a=T1V;
      meter.measure();
      out.ticks=(a-T1V)&0x7fffff;
      unsigned start=now();
      asm volatile(".rept 256\nl32i a4,%0,0\n.endr"::"a"(&T1V):"a4","memory");
      out.readCycles=now()-start;
      start=now();
      asm volatile(".rept 256\nrsr.ccount a4\n.endr":::"a4","memory");
      out.ccCycles=now()-start;
      T1C=0;
      T1L=load?load:0x7fffff; T1I=0;
      after.measure();
  }
  wr(MAC,mac);
  if(!nominal()||!quiet()||rd(MAC)!=mac||T1C)safe=false;
  xt_wsr_ps(ps);
  return ok&&safe;
}

static volatile unsigned irqN,firstIrq,lastIrq,minIrq,maxIrq;
static void IRAM_ATTR onTick(){
  if(irqN>=256)return;
  const unsigned t=now();
  if(!irqN)firstIrq=t;
  else{
    const unsigned gap=t-lastIrq;
    if(gap<minIrq)minIrq=gap;
    if(gap>maxIrq)maxIrq=gap;
  }
  lastIrq=t;
  if(++irqN>=256){T1C=0;TEIE&=~TEIE1;}
}
static void timerIrq(Radio154::Timing& out){
  const unsigned load=T1L;
  irqN=maxIrq=0;minIrq=~0u;
  timer1_attachInterrupt(onTick);
  timer1_enable(TIM_DIV1,TIM_EDGE,TIM_LOOP);
  unsigned t=now();
  timer1_write(40);
  while(irqN<256&&now()-t<1600000){}
  timer1_disable();
  timer1_detachInterrupt();
  T1L=load?load:0x7fffff; T1I=0;
  out.irqCount=irqN;
  out.irqCycles=irqN?lastIrq-firstIrq:0;
  out.minGap=minIrq; out.maxGap=maxIrq;
}
}
