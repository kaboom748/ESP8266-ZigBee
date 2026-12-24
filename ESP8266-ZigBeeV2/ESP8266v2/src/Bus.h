// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Arduino.h>
extern "C" {
#include <user_interface.h>
extern uint32_t *g_phyFuns;
extern uint8_t chip6_sleep_params[];
extern uint8_t chip6_phy_init_ctrl[];
}
extern "C" void set_rf_freq_offset(int,int,int);
namespace wb {
constexpr uint32_t RX=0x60009b08;
static inline uint32_t rd(uint32_t a) {
  __asm__ __volatile__("memw" ::: "memory");
  return *(volatile uint32_t*)a;
}
static inline void wr(uint32_t a,uint32_t x) {
  *(volatile uint32_t*)a=x;
  __asm__ __volatile__("memw" ::: "memory");
}
static uint32_t crcRom() {
  uint32_t c=0xffffffffU;
  for (uint32_t i=0;i<65536;i+=4) {
    c ^= rd(0x40000000U+i);
    for(int j=0;j<32;j++) c=(c>>1)^((c&1)?0xEDB88320U:0U);
  }
  return ~c;
}
static constexpr uint32_t DONE=0x80000000U;
static inline uint32_t tick(){uint32_t x; __asm__ __volatile__("rsr %0,ccount":"=a"(x));return x;}
static constexpr uint32_t PC=0x60000594,PS=0x600005a0,MAC=0x3ff20c18;
static constexpr uint32_t T1=0x600005b8,T2=0x600005bc,T3=0x600005c4,GATE=0x40000;
static unsigned IRAM_ATTR pbget(unsigned d,unsigned bank){
  using Fn=uint32_t (*)(uint32_t,uint32_t);
  return ((Fn)0x400074d8)(d,bank)&511;
}
static bool IRAM_ATTR pbput(unsigned d,unsigned bank,unsigned value){
  if(d>7 || bank<1 || bank>2 || value>511 || (rd(PS)&DONE))return false;
  uint32_t cmd=(rd(PC)&0xffff0001U)|(bank<<14)|(value<<5)|(d<<2);
  wr(PC,cmd|2);
  uint32_t t=tick();
  while(rd(PS)&DONE)if(tick()-t>4000){wr(PC,cmd);return false;}
  wr(PC,cmd);
  return true;
}
static volatile uint32_t ioBad;
static uint8_t IRAM_ATTR io(uint32_t h,uint32_t w){
  const uint32_t a=0x60000d00u+h*4u;
  wr(a,w);
  uint32_t t=tick();
  while(rd(a)&(1u<<25))if(tick()-t>32000){ioBad|=1u<<h;return 0;}
  return rd(a)>>16;
}
static uint8_t IRAM_ATTR ir(uint8_t b,uint8_t h,uint8_t r){return io(h,b|(r<<8));}
static void IRAM_ATTR iw(uint8_t b,uint8_t h,uint8_t r,uint8_t v){io(h,b|(r<<8)|(v<<16)|(1u<<24));}


} // namespace wb
