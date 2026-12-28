// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>

namespace zigauto {
enum class Work : uint8_t { None, Poll, Report };

// All delays fit in 32-bit milliseconds. Elapsed comparisons also work
// across millis() rollover. A long pause never generates a catch-up burst.
struct Schedule {
  uint32_t lastPoll, lastReport, reportDelay;
  bool first;
  void arm(uint32_t now,uint16_t reportSec){
    first=true;
    lastPoll=lastReport=now;
    reportDelay=reportSec?2000u:0u;
  }
  Work due(uint32_t now,uint16_t pollMs) const {
    if(first)return Work::Poll;
    if(reportDelay&&now-lastReport>=reportDelay)return Work::Report;
    return now-lastPoll>=pollMs?Work::Poll:Work::None;
  }
  void polled(uint32_t now){first=false;lastPoll=now;}
  void reported(uint32_t now,uint16_t reportSec,bool success){
    lastReport=now;
    // Failed attempts must not wait a full day or starve inbound traffic.
    reportDelay=1000u*(success||reportSec<30?reportSec:30u);
  }
};

// Decimal unsigned fields only. Stop at the first out-of-range digit
// before conversion to 16 bits. Never accept partial or trailing input.
inline bool decimal(const char*& s,uint16_t& out){
  if(*s<'0'||*s>'9')return false;
  uint32_t n=0;
  while(*s>='0'&&*s<='9'){
    n=n*10u+unsigned(*s++-'0');
    if(n>65535)return false;
  }
  out=uint16_t(n);return true;
}
inline bool valid(unsigned pollMs,unsigned reportSec){
  return pollMs>=500&&pollMs<=60000&&(!reportSec||(reportSec>=10&&reportSec<=65535));
}
inline bool parse(const char* p,bool& enabled,uint16_t& pollMs,uint16_t& reportSec){
  if(!p||(p[0]!='0'&&p[0]!='1')||p[1]!=' ')return false;
  const bool on=*p=='1';p+=2;
  uint16_t gap,interval;
  if(!decimal(p,gap)||*p++!=' '||!decimal(p,interval)||*p||!valid(gap,interval))return false;
  enabled=on;pollMs=gap;reportSec=interval;return true;
}
}
