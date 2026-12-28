// SPDX-License-Identifier: GPL-3.0-or-later
// D1 mini PBUS and E20 primitives adapted from kaboom748/ESP8266-BluetoothLE.
// Only include in Radio154.cpp. No SDK or flash calls in a slow-clock window.
#pragma once
#include "Bus.h"
namespace wb {
constexpr unsigned slot=F_CPU/2000000, txScale=0;
static bool sdkPath=true;
static unsigned cx,cy,radius,gain=3,rxPath=0x1c6,rxCoarse=0x60;
static bool safe;
constexpr unsigned LONG_N=8960;
union Buffer {volatile uint32_t raw[LONG_N+2]; uint32_t packed[LONG_N+2];};
static Buffer ram __attribute__((section(".data"),used,aligned(4)))={{0x5258424c}};
static inline __attribute__((always_inline)) unsigned now(){
  unsigned t;asm volatile("rsr.ccount %0":"=a"(t)::"memory");return t;
}
static constexpr uint32_t pathData[2][5]={{129,63,127,127,20},{1,95,127,127,20}};
static bool IRAM_ATTR quiet(){
  return !((rd(T1)|rd(T2)|rd(T3))&GATE) && !(rd(PC)&2) && !(rd(PS)&DONE)
     && !(rd(0x3ff20e20)&0x80000000u) && !rd(0x3ff20e28);
}
static unsigned IRAM_ATTR sdm(){return ir(99,0,3)*65536u+ir(99,0,4)*256u+ir(99,0,5);}
static bool IRAM_ATTR lock(){
  uint32_t t=tick();
  while(!(ir(98,1,7)&128)){if(ioBad||tick()-t>160000)return false;}
  return !ioBad;
}
// Included inside namespace wb. Lower DRAM is owned by E20 from ARM until
// disarm. This function must stay in IRAM, and the CPU stack in upper DRAM.
constexpr uint32_t E20=0x3ff20e20,E24=E20+4,E4C=0x3ff20e4c;
constexpr uint32_t ARM=1u<<31,TR=1u<<19,FIN=1u<<18, WORDS=8192;
static unsigned IRAM_ATTR __attribute__((noinline)) sampleBlock(){
  const uint32_t cfg=(WORDS+1)|0x8000;
  uint32_t t=tick();
  wr(E20,cfg);wr(E20,cfg|ARM);
  wr(E20,cfg|ARM|TR);wr(E20,cfg|ARM);
  while(!(rd(E20)&FIN)){
    if(tick()-t>48000){wr(E20,0);return 1;}
  }
  uint32_t status=rd(E24);wr(E20,cfg);
  if((rd(E20)&ARM)||status!=(((WORDS+1)<<16)|WORDS))return 2;
  return 0;
}
static bool canCapture(){
  uint32_t onStack;
  return safe && quiet() && uint32_t(&ram)==0x3ffe8000u && uint32_t(&onStack)>=0x3fff0000u;
}
// All non-default BB clock writes are bracketed by a readback and
// restoration. No SDK/UART call while the BB clock is changed.
constexpr uint32_t QS=0x6000036c,QR=0x60000370,RTC=0x6000071c,DPR=0x3ff00014;
static inline void IRAM_ATTR barrier(){asm volatile("memw\nisync":::"memory");}
static bool IRAM_ATTR nominal(){
  return (rd(0x60000628)&0x8c)==0x88 && (rd(DPR)&1) && ir(103,4,1)==0x88&&
     ir(103,4,2)==0x91 && (ir(98,1,7)&128) && !ioBad;
}
static bool IRAM_ATTR __attribute__((noinline)) clockSet(unsigned div,unsigned n){
  // Switch the BB divider from the undoubled CPU clock, as in the
  // previously validated V16 clock transition. Leave the second divider
  // alone when it already matches. Never touch flash or UART in this gap.
  const uint32_t initial=rd(DPR);
  wr(DPR,initial&~1u);barrier();
  iw(103,4,1,div);
  if(ir(103,4,2)!=n)iw(103,4,2,n);
  barrier();
  uint32_t t=tick();while(tick()-t<1800){}
  wr(DPR,initial);barrier();
  return ir(103,4,1)==div&&ir(103,4,2)==n&&(ir(98,1,7)&128)&&!ioBad;
}
static bool IRAM_ATTR __attribute__((noinline)) restore(){
  bool ok=clockSet(0x88,0x91);
  if(!ok)ok=clockSet(0x88,0x91);
  return ok&&nominal();
}
struct Meter {
  unsigned cycles,xtal,spent,fills,dup,changes;
  void IRAM_ATTR measure(){
    constexpr unsigned n=240;
    wr(QS,n);barrier();
    uint32_t r=rd(RTC),t=tick();
    while(rd(RTC)==r)if(tick()-t>160000)return;
    r=rd(RTC);t=tick();wr(QS,n|0x80000000u);barrier();
    bool busy=false;
    while(tick()-t<1200000){
      uint32_t v=rd(QR);
      if(!(v>>31)){busy=true;continue;}
      if(!busy)continue;
      cycles=tick()-t;
      if((rd(RTC)-r)-n<=1u)xtal=v&0xfffff;
      break;
    }
    wr(QS,n);barrier();
  }
  unsigned cpu(){return xtal?unsigned(uint64_t(cycles)*26000u/xtal):0;}
};
static bool IRAM_ATTR synth(unsigned mhz,unsigned& word,int& hz,int rxKHz=0){
 unsigned base=mhz<=2412?2412:mhz>=2472?2472:2412+5*((mhz-2410)/5);
 // Optional fine tuning is limited to the silent stream experiment.
 if(rxKHz < -100 || rxKHz > 100)return false;
 const int delta=(rxKHz*1024+(rxKHz<0?-500:500))/1000;
 set_rf_freq_offset(1,base,(int(mhz)-int(base))*1024+delta);
 delayMicroseconds(55);
 if(!lock()||!quiet())return false;
 word=sdm();
 int64_t err=(int64_t(mhz)*1000000+rxKHz*1000)*262144-int64_t(word+2097152)*78000000;
 hz=int((err+(err<0?-131072:131072))/262144);
 return !ioBad&&abs(hz)<1800;
}
static inline void IRAM_ATTR hop(unsigned word){
  uint8_t tuple[4]={uint8_t(word>>16),uint8_t(word>>8),uint8_t(word),0};
  ((void (*)(uint8_t*))g_phyFuns[56])(tuple);
}
static bool IRAM_ATTR finishHop(unsigned at,unsigned expected){
  while(now()-at<3200u){}
  return lock()&&sdm()==expected&&!ioBad;
}
struct Radio {
 uint32_t mac,rx,pc,e20,e4c;
 unsigned bg[5], x,y,g,h;
 uint8_t v,w,z;
 static constexpr unsigned ids[5]={2,7,1,6,0};
 unsigned values[5];
 void IRAM_ATTR open(){
   for(int j=0;j<5;j++)values[j]=pathData[sdkPath][j];
   mac=rd(MAC);rx=rd(RX);pc=rd(PC);e20=rd(E20);e4c=rd(E4C);
   wr(MAC,0);wr(RX,rx|(1u<<27));wr(PC,pc|1);
   x=pbget(0,2);y=pbget(1,2);g=pbget(3,1);h=pbget(3,2);
   v=ir(119,0,9);w=ir(119,0,28);z=ir(124,1,21);
   for(int j=0;j<5;++j)bg[j]=pbget(ids[j],1);
   wr(E4C,0x03020100);
 }
 bool IRAM_ATTR tx(){
   iw(119,0,9,txScale);iw(119,0,28,w|64);iw(124,1,21,z|1);
   if(ioBad||!pbput(3,1,g)||!pbput(3,2,h))return false;
   for(int j=0;j<5;++j)if(!pbput(ids[j],1,values[j]))return false;
   return pbput(0,2,cx)&&pbput(1,2,cy);
 }
 bool IRAM_ATTR receive(){
   bool ok=pbput(2,1,rxPath);
   for(int j=4;j>0;--j)ok=pbput(ids[j],1,bg[j])&&ok;
   iw(119,0,9,v);iw(119,0,28,w);iw(124,1,21,z);
   return ok&&!ioBad&&pbput(0,2,x)&&pbput(1,2,y)&&pbput(3,1,rxCoarse)&&pbput(3,2,6u+(gain<<3));
 }
 bool IRAM_ATTR close(){
   wr(E20,e20&~(ARM|TR|FIN));wr(E4C,e4c);
   bool ok=pbput(2,1,bg[0]);
   for(int j=4;j>0;--j)ok=pbput(ids[j],1,bg[j])&&ok;
   ok=pbput(3,1,g)&&ok;ok=pbput(3,2,h)&&ok;
   ok=pbput(0,2,x)&&ok;ok=pbput(1,2,y)&&ok;
   iw(119,0,9,v);iw(119,0,28,w);iw(124,1,21,z);
   for(int j=0;j<5;++j)ok=ok&&pbget(ids[j],1)==bg[j];
   ok=ok&&pbget(0,2)==x&&pbget(1,2)==y&&pbget(3,1)==g&&pbget(3,2)==h&&
       ir(119,0,9)==v&&ir(119,0,28)==w&&ir(124,1,21)==z&&!ioBad;
   wr(RX,rx);wr(PC,pc&~2u);wr(MAC,mac);
   return ok&&quiet()&&rd(E4C)==e4c&&ram.raw[LONG_N]==0x16487531;
 }
};
static bool IRAM_ATTR __attribute__((noinline,optimize("O2"))) send(unsigned n,unsigned due,unsigned period=slot,unsigned* firstLate=nullptr,const uint32_t* p=ram.packed){
 const uint32_t lane=(rd(PC)&0xffff0001u)|(2u<<14);
 unsigned t=due;
 for(unsigned k=0;k<n;++k){
  unsigned s=(p[k/2]>>(16*(k&1)))&0xffffu,x=lane|((s&127u)<<5),y=lane|((s>>8)<<5)|4u,z;
  while(int32_t((z=now())-t)<0){}
  if(z-t>=period)return false;
  if(!k&&firstLate)*firstLate=z-t;
  wr(PC,x|2);wr(PC,x);wr(PC,y|2);wr(PC,y);t+=period;
 }
 while(int32_t(now()-t)<0){}
 uint32_t x=lane|(cx<<5),y=lane|(cy<<5)|4;
 wr(PC,x|2);wr(PC,x);wr(PC,y|2);wr(PC,y);
 return true;
}
namespace estbench {
constexpr uint32_t ctl=0x6000057cu, sumI=0x600005dcu, sumQ=0x600005e0u;
constexpr unsigned count=256;
struct Row {
  unsigned n,cycles,changes,nonzero,err;
  bool restored;
};
static inline __attribute__((always_inline)) bool waitLevel(bool high,uint32_t t){
  // Bound each conversion even if the peripheral stops responding.
  while(bool(rd(ctl)&DONE)!=high)if(tick()-t>4096u)return false;
  return true;
}
static Row IRAM_ATTR __attribute__((noinline)) sample(unsigned modeBit,unsigned width){
  Row r{};
  uint32_t ps=xt_rsil(15);
  const uint32_t mac=rd(MAC);
  wr(MAC,0);
  const uint32_t saved=rd(ctl)&~DONE;
  if((saved&2u)||!quiet()){
    r.err=1; // Existing operation, leave the estimator untouched.
    r.restored=true;
  }else{
    wr(ctl,saved|1u);
    const uint32_t base=(rd(ctl)&0x7ffa0001u)|1u|(modeBit<<18)|((width-1u)<<2);
    wr(ctl,base);
    if(!waitLevel(false,tick()) || (rd(ctl)&~DONE)!=base)r.err=2;
    if(!r.err){
      volatile uint32_t *dst=ram.raw;
      const uint32_t start=tick();
      for(;r.n<count;++r.n){
        const uint32_t t=tick();
        wr(ctl,base|2u);
        if(!waitLevel(true,t)){r.err=3;break;}
        const uint32_t i=rd(sumI),q=rd(sumQ);
        wr(ctl,base);
        *dst++=i;*dst++=q;
        if(!waitLevel(false,t)){r.err=4;break;}
        if(tick()-start>320000u){r.err=5;break;}
      }
      r.cycles=tick()-start;
    }
    wr(ctl,base);
    bool stopped=waitLevel(false,tick());
    wr(ctl,saved);
    r.restored=stopped && (rd(ctl)&~DONE)==saved;
  }
  wr(MAC,mac);
  r.restored=r.restored && rd(MAC)==mac && quiet();
  xt_wsr_ps(ps);
  // Exclude the variation and nonzero checks from the timing.
  for(unsigned j=0;j<r.n;++j){
    unsigned k=2*j;
    const uint32_t i=ram.raw[k],q=ram.raw[k+1];
    r.nonzero+=bool(i|q);
    if(k)r.changes+=i!=ram.raw[k-2]||q!=ram.raw[k-1];
  }
  return r;
}

// Raw APB accesses. Validate against a real ACK as well as a cycle timer.
static inline __attribute__((always_inline)) uint32_t fetch(unsigned addr){
  uint32_t x;
  asm volatile("l32i %0,%1,0":"=a"(x):"a"(addr):"memory");
  return x;
}
static inline __attribute__((always_inline)) void issue(unsigned v){
  asm volatile("s32i %0,%1,0"::"a"(v),"a"(ctl):"memory");
}

// One conversion per chip. The first APB read must be late enough for
// the integration to settle. Check the final sample time over the wire.
static unsigned IRAM_ATTR __attribute__((noinline,optimize("O2")))
integrate(uint32_t* dest,unsigned count,unsigned base){
  const uint32_t* stop=dest+count;
  const unsigned start=now()+200;
  unsigned due=start;
  do{
    while(int(now()-due)<0){}
    issue(base|2u);
    asm volatile(".rept 26\nnop\n.endr":::"memory");
    const unsigned i=fetch(sumI),q=fetch(sumQ);
    issue(base);
    *dest++=((i>>6)&65535u)|((q<<10)&0xffff0000u);
    due+=80;
  }while(dest!=stop);
  return now()-start;
}

// A periodic interferer can pass a lag-only test. Check the 32 possible
// alignments of the differential code of the repeated zero symbol as well.
static inline __attribute__((always_inline)) unsigned pop32(uint32_t a){
  a-=((a>>1)&0x55555555u);
  a=(a&0x33333333u)+((a>>2)&0x33333333u);
  return (((a+(a>>4))&0x0f0f0f0fu)*0x01010101u)>>24;
}
static bool IRAM_ATTR __attribute__((noinline,optimize("O2")))
zeroSymbol(const uint32_t* probe,int di,int dq){
  constexpr unsigned pn=0xd9c3522eu;
  unsigned pattern=pn^((pn<<1)|(pn>>31))^0xaaaaaaaau;
  unsigned bits=0,mask=0;
  int a=int16_t(probe[16])-di,b=int16_t(probe[16]>>16)-dq;
  for(unsigned k=17;k<=48;++k){
    uint32_t w=probe[k];
    int c=int16_t(w)-di,d=int16_t(w>>16)-dq;
    int cross=a*d-b*c,dot=a*c+b*d;
    bits=(bits<<1)|unsigned(cross>0);
    mask=(mask<<1)|unsigned(abs(cross)>abs(dot));
    a=c;b=d;
  }
  unsigned n=pop32(mask);
  for(unsigned i=0;i<32;++i){
    unsigned x=bits^pattern;
    if((n>=16 && pop32(x&mask)*5<=n)||pop32(x)<=5)return true;
    pattern=(pattern<<1)|(pattern>>31);
  }
  return false;
}
// Probe two complete periods of the repeated zero-symbol preamble, even
// when a packet was in the air during calibration. Removing the probe's
// local mean rejects DC. The lag product tolerates phase and oscillator error.
static bool IRAM_ATTR __attribute__((noinline,optimize("O2"))) repeats(unsigned base){
  uint32_t probe[64];
  integrate(probe,64,base);
  int di=0,dq=0;
  for(uint32_t x:probe){di+=int16_t(x);dq+=int16_t(x>>16);}
  di>>=6;dq>>=6;
  int re=0,im=0,power=0;
  for(unsigned k=0;k<32;++k){
    uint32_t x=probe[k],y=probe[k+32];
    int a=(int16_t(x)-di)>>1,b=(int16_t(x>>16)-dq)>>1;
    int c=(int16_t(y)-di)>>1,d=(int16_t(y>>16)-dq)>>1;
    re+=a*c+b*d;im+=b*c-a*d;
    power+=a*a+b*b+c*c+d*d;
  }
  re=abs(re);im=abs(im);
  int amp=re>im?re+((3*im)>>3):im+((3*re)>>3);
  return power>2200&&amp>(power>>2)+(power>>4)&&zeroSymbol(probe,di,dq);
}
constexpr unsigned integration=8;
// Uncalibrated threshold for the current gain. Report relative occupancy,
// never dBm. Subtract each 32-us block's DC on both axes.
constexpr unsigned busyPower=integration*integration*36;
static unsigned IRAM_ATTR __attribute__((optimize("O2"))) blockPower(const uint32_t* p){
  int si=0,sq=0;
  unsigned ss=0;
  for(unsigned j=0;j<64;++j){
    int i=int16_t(p[j]),q=int16_t(p[j]>>16);
    si+=i;sq+=q;
    ss+=unsigned(i*i+q*q);
  }
  int mi=si/64,mq=sq/64;
  unsigned dc=unsigned(mi*mi+mq*mq);
  return ss/64>dc?ss/64-dc:0;
}
// Store the 128-us observation above the TX waveform. No payload bytes
// are overwritten until the response capture.
static bool IRAM_ATTR sense(bool& busy){
  static_assert(WORDS+256<LONG_N && (127+6)*32<WORDS,"CCA storage overlap");
  const unsigned saved=rd(ctl)&~DONE;
  if(saved&2)return false;
  const unsigned base=(saved&0x7ffa0001u)|1u|((integration-1)<<2);
  wr(ctl,base);
  bool ok=waitLevel(false,tick())&&(rd(ctl)&~DONE)==base;
  uint32_t* p=ram.packed+WORDS;
  if(ok)ok=integrate(p,256,base)<=256*80+80;
  wr(ctl,base);
  const bool stopped=waitLevel(false,tick());
  wr(ctl,saved);
  if(!stopped||(rd(ctl)&~DONE)!=saved){safe=false;return false;}
  if(!ok)return false;
  unsigned power=0;
  for(unsigned j=0;j<256;j+=64)power+=blockPower(p+j);
  busy=power>4*busyPower;
  return true;
}
static Row IRAM_ATTR __attribute__((noinline,optimize("O2"))) fast(bool trigger,Radio154::Diagnostics* diag){
  Row r{};
  unsigned saved=rd(ctl)&~DONE;
  if(saved&2){r.err=1;r.restored=true;return r;}
  constexpr unsigned width=integration,n=LONG_N;
  const unsigned base=(saved&0x7ffa0001u)|1u|((width-1)<<2);
  wr(ctl,base);
  if(!waitLevel(false,tick())||(rd(ctl)&~DONE)!=base)r.err=2;
  bool go=!trigger;
  if(trigger&&!r.err){
    unsigned start=now(),probes=0;
    do{
      ++probes;
      if(repeats(base)){go=true;break;}
    }while(now()-start<8000u*160);
    if(diag){
      diag->listenUs+=(now()-start)/160;
      diag->probes+=probes;
      diag->rejected+=probes-unsigned(go);
      diag->edges+=go;
    }
  }
  if(go&&!r.err){
    r.cycles=integrate(ram.packed,n,base);
    if(diag)diag->closeUs=now();
    r.n=n;
    r.nonzero=r.cycles>n*80?r.cycles-n*80:0;
  }
  wr(ctl,base);
  bool stopped=waitLevel(false,tick());
  wr(ctl,saved);
  r.restored=stopped&&(rd(ctl)&~DONE)==saved;
  if(!diag)for(unsigned j=1;j<r.n;++j)r.changes+=ram.raw[j]!=ram.raw[j-1];
  return r;
}
} // namespace estbench
} // namespace wb

