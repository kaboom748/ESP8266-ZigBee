// SPDX-License-Identifier: GPL-3.0-or-later
// Clock calibration and two-window qualification adapted from kaboom748/
// ESP-AnalogRadio, CB_V16/WEMOS-STEREO-PDM18-SPIv2, platform.cpp.
// Keep all clock changes local to a bounded IRAM operation. No serial I/O,
// networking, flash calls or compiler division helpers while overclocked.
#pragma once
namespace wb {
struct Ticks {
  unsigned cpu, bus, quartz;
  bool IRAM_ATTR valid(unsigned mhz) const {
    // FRC2 at APB / 256. Cross-multiply to avoid calling a division helper.
    if(!quartz||quartz>500000||!cpu||cpu>8000000||!bus||bus>50000)return false;
    const unsigned c=cpu*260, b=bus*66560;
    return c>=(10*mhz-30)*quartz && c<=(10*mhz+30)*quartz &&
           b>=(5*mhz-16)*quartz && b<=(5*mhz+16)*quartz;
  }
  unsigned cpuKHz() const {return quartz?unsigned(uint64_t(cpu)*26000/quartz):0;}
  unsigned busKHz() const {return quartz?unsigned(uint64_t(bus)*6656000/quartz):0;}
};
static Ticks IRAM_ATTR __attribute__((noinline)) quartzWindow(unsigned periods){
  constexpr uint32_t frc=0x60000624u;
  wr(QS,periods);barrier();
  unsigned r=rd(RTC),start=now();
  while(rd(RTC)==r)if(now()-start>160000)return {};
  r=rd(RTC);
  const unsigned b=rd(frc), c=now();
  wr(QS,0x80000000u|periods);barrier();
  bool busy=false;
  Ticks t{};
  while(now()-c<8000000u){
    const unsigned v=rd(QR);
    if(!(v>>31)){busy=true;continue;}
    if(!busy)continue;
    const unsigned elapsed=now()-c, counter=rd(frc)-b;
    if(rd(RTC)-r-periods<=1u)t={elapsed,counter,v&0xfffffu};
    break;
  }
  wr(QS,periods);barrier();
  return t;
}
// Some Wemos boards stop responding when switching to the legacy half
// divider after a boost, despite passing the stock clock check. Stay on
// the stock estimator for ACK reception for the remainder of this boot.
static bool usedBoost;
struct Boost {
  static constexpr uint32_t cal=0x60000d40,mask=12;
  unsigned initial,stock;
  uint32_t fastTicks; // FRC2 elapsed at doubled APB, sampled after each PLL write
  Ticks pre,shortWin,longWin,diff,post;
  bool changed,trackUart,rapid;
  uint32_t uartDiv;
  void IRAM_ATTR calibration(unsigned bits){
    wr(cal,(rd(cal)&~mask)|bits);barrier();
  }
  bool IRAM_ATTR profile(){
    return rd(DPR)==initial&&(rd(cal)&mask)==8&&(rd(0x60000628)&0x8c)==0x88&&
       ir(103,4,1)==0xc8&&ir(103,4,2)==0x91&&quiet()&&lock()&&!ioBad;
  }
  bool IRAM_ATTR __attribute__((noinline)) enter(){
    initial=rd(DPR);stock=rd(cal)&mask;
    if(rd(MAC)||!quiet()||!nominal()||(rd(estbench::ctl)&2))return false;
    pre=quartzWindow(rapid?200:500);
    if(!pre.valid(160)||!nominal()||!quiet())return false;
    usedBoost=true;
    changed=true;
    calibration(8);
    if((rd(cal)&mask)!=8||!quiet()||!lock())return false;
    wr(DPR,initial&~1u);barrier();
    iw(103,4,1,0xc8);
      // Keep inbound Web Serial at 115200 when a Zigbee window doubles
    // the UART's APB clock. No UART driver calls or TX inside the window.
    if(trackUart){
      uartDiv=U0D;
      U0D=uartDiv*2;
    }
    fastTicks=T2V;
    unsigned t=now();while(now()-t<32000u){}
    wr(DPR,initial);barrier();
    if(!profile())return false;
    shortWin=quartzWindow(rapid?160:250);
    longWin=quartzWindow(rapid?400:1000);
    if(longWin.quartz<=shortWin.quartz||longWin.cpu<=shortWin.cpu||longWin.bus<=shortWin.bus)return false;
    diff={longWin.cpu-shortWin.cpu,longWin.bus-shortWin.bus,longWin.quartz-shortWin.quartz};
    return shortWin.valid(320)&&longWin.valid(320)&&diff.valid(320)&&profile();
  }
  bool IRAM_ATTR __attribute__((noinline)) leave(){
    if(changed){
      wr(DPR,initial&~1u);barrier();
      iw(103,4,1,0x88);
      if(uartDiv){U0D=uartDiv;uartDiv=0;}
      fastTicks=T2V-fastTicks;
      iw(103,4,2,0x91);
      calibration(stock);
      iw(103,4,1,0x88);iw(103,4,2,0x91);
      wr(DPR,initial);barrier();
      changed=false;
    }
    post=quartzWindow(rapid?200:500);
    return rd(DPR)==initial&&(rd(cal)&mask)==stock&&nominal()&&post.valid(160)&&quiet();
  }
};
static bool IRAM_ATTR __attribute__((noinline)) qualify(Boost& b){
  const unsigned ps=xt_rsil(15), mac=rd(MAC);
  wr(MAC,0);
  bool ok=b.enter();
  if(!b.leave())safe=false;
  wr(MAC,mac);
  if(rd(MAC)!=mac)safe=false;
  xt_wsr_ps(ps);
  return safe&&ok;
}
}

