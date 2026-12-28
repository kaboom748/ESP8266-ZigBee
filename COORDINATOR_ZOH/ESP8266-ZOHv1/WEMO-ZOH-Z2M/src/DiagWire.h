// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The SPI master sends one 32-byte record after the normal end-of-window
// report. The slave can simply ignore it. No change to D2 / TX_ACTIVE.
namespace zoh {
struct Meter {
  uint32_t rx,tx,acks,txAck,noAck,busy,slips,errors,drops,windows,listenMs;
  uint32_t retry,recovered,dup,backoff;
};
struct Snapshot {
  Meter meter;
  uint32_t heap,uptimeMs,saved; // bit 0: saved, bits 8..15: last accepted RX LQI
};
struct Slice {
  uint32_t tag;
  uint16_t generation;
  uint8_t data[24];
  uint16_t crc;
};
constexpr unsigned diagPeriod=16,diagParts=3;
static_assert(sizeof(Snapshot)==24*diagParts && sizeof(Slice)==32 &&
              offsetof(Slice,crc)==30,"diagnostic SPI layout");
inline unsigned diagTag(unsigned windowTag,unsigned part){
  return 0xd1a00000u|(part<<16)|(windowTag&65535u);
}
}
