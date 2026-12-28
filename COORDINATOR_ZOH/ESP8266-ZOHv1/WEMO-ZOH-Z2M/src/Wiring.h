// SPDX-License-Identifier: GPL-3.0-or-later
// Included inside wb at nominal clock, outside radio sessions. Bring up
// an unpowered, late or rewired peer without needing a second host UART.
// Nothing drives high during discovery. Only enable HSPI after identification.
#pragma once
namespace cable {
constexpr unsigned probe=0x5c390000u;
#if MASTER
static const uint8_t pins[]={14,12,13,5,4,16};
#else
static const uint8_t pins[]={14,12,13,15,4,5};
#endif
constexpr unsigned ids[]={0,1,2,4,5};
static void idle(){
  for(unsigned i=0;i<6;++i){
#if MASTER
    pinMode(pins[i],INPUT);
#else
    pinMode(pins[i],i==3?INPUT:INPUT_PULLUP);
#endif
  }
}
// Use only open drain on the five non-strap pins. Restore the pull-up
// between pulses. GPIO16 is a sense input on the master throughout.
static void sink(unsigned i){
  digitalWrite(pins[i],LOW);
  pinMode(pins[i],OUTPUT_OPEN_DRAIN);
  digitalWrite(pins[i],LOW);
}
static unsigned low(){
  unsigned v=0;
  for(unsigned i=0;i<6;++i)if(!digitalRead(pins[i]))v|=1u<<i;
  return v;
}
static void until(uint32_t start,unsigned offset){
  while(uint32_t(micros()-start)<offset)delayMicroseconds(10);
}
// 4 ms low, 4 ms released, 4 ms low, then high impedance. RX can
// recognize this on any surviving signal, even with SCK/MOSI crossed.
constexpr unsigned phase=4000,begin=16000,half=2000;
#if MASTER
struct Test {
  uint8_t map[6];
  unsigned held,retries,diff,stage;
  bool attempted,spi;
};
static Test last;
static void preamble(bool pull){
  for(unsigned i:{0u,1u,2u,4u}){
    if(pull)sink(i);else pinMode(pins[i],INPUT_PULLUP);
  }
}
static bool discover(){
  last={};
  idle();
  for(unsigned i=0;i<5;++i)pinMode(pins[i],INPUT_PULLUP);
  delay(2);
  const uint32_t start=micros();
  preamble(true);until(start,phase);
  preamble(false);until(start,phase*2);
  preamble(true);until(start,phase*3);
  preamble(false);until(start,phase*3+phase/2);
  last.held=low();
  unsigned at=begin;
  for(unsigned id:ids){
    unsigned found=63;
    for(unsigned repeat=0;repeat<2;++repeat){
      until(start,at+half/2);
      const unsigned down=low();
      until(start,at+half+half/2);
      found &= down & ~low();
      at+=half*2;
    }
    for(unsigned i=0;i<6;++i)if(found&(1u<<i))last.map[i]|=1u<<id;
  }
  until(start,at+2000);
  idle();
  // GPIO15/D8 has a board pull-down. Never count a static low as proof.
  // A low on any other line prohibits enabling the push-pull SPI driver.
  if(last.held!=8 || last.map[3])return false;
  for(unsigned id:ids)if(last.map[id]!=(1u<<id))return false;
  last.attempted=true;
  initPins();
  digitalWrite(5,HIGH);pinMode(5,OUTPUT);digitalWrite(5,HIGH);
  delayMicroseconds(4000);
  // Confirm the chip select and both directions of HSPI. Reject a stale
  // status register, line echo and stuck bits using two different tokens.
  unsigned nonce=ESP.random()&65535u;
  for(unsigned j=0;j<2;++j){
    const unsigned tag=probe|(nonce^(j?65535u:0u));
    last.stage=j+1;
    for(unsigned attempt=0;;++attempt){
      if(!block(2,tag))return false;
      delayMicroseconds(3500);
      SPI1W0=4;SPI1W1=0;
      if(!shift(5))return false;
      const unsigned response=(SPI1W0>>8)|(SPI1W1<<24);
      if(response==~tag)break;
      last.diff=response^~tag;
      if(attempt==2)return false;
      ++last.retries;
      delayMicroseconds(1200);
    }
    delayMicroseconds(650);
  }
  last.map[3]=8;
  last.spi=true;
  return true;
}
static unsigned test(char* dst,unsigned cap){
  // The RX may still be in its bounded 300 ms end-of-session handshake.
  idle();delay(380);
  discover();
  idle();
  const auto& m=last.map;
  const int n=snprintf(dst,cap,
    "{\"name\":\"Dual154 ZOH\",\"version\":1,\"wire\":1,\"ok\":true,"
    "\"map\":[%u,%u,%u,%u,%u,%u],\"low\":%u,\"attempted\":%s,\"spi\":%s,"
    "\"probeRetries\":%u,\"probeStage\":%u,\"probeDiff\":%u}",
    m[0],m[1],m[2],m[3],m[4],m[5],last.held,zoh::yes(last.attempted),zoh::yes(last.spi),
    last.retries,last.stage,last.diff);
  return n>0&&unsigned(n)<cap?unsigned(n):0;
}
#else
static bool armed;
static uint32_t armedAt;
static void arm(){
  initPins();armed=true;armedAt=millis();
}
static bool listen(){
  if(armed){
    if(millis()-armedAt<50)return true;
    armed=false;idle();
  }
  static unsigned prev;
  const unsigned v=low()&~8u;
  unsigned candidates=v&~prev;
  prev=v;
  if(!candidates)return false;
  const uint32_t start=micros();
  until(start,phase/2);candidates&=low();
  if(!candidates)return false;
  until(start,phase+phase/2);candidates&=~low();
  if(!candidates)return false;
  until(start,phase*2+phase/2);candidates&=low();
  until(start,phase*3+phase/2);candidates&=~low();
  if(!candidates)return false;
  unsigned at=begin;
  for(unsigned id:ids){
    for(unsigned repeat=0;repeat<2;++repeat){
      until(start,at);sink(id);
      until(start,at+half);pinMode(pins[id],INPUT_PULLUP);
      at+=half*2;
    }
  }
  until(start,at);
  // CS remains low with the master absent. Only activate the pins if
  // the master accepted our signatures and selected this board.
  while(micros()-start<at+10000u){
    if(digitalRead(15)){arm();return true;}
  }
  return false;
}
#endif
}
