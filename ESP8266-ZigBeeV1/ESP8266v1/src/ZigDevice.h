// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include "ZigJoin.h"
#include "ZigSensor.h"

// Bounded, synchronous polling endpoint. Extended identifiers in wire order.
namespace ZigDevice {
struct Status {
  const char *stage, *reason;
  uint16_t pan, address, parent;
  uint8_t channel, ext[8], eui[8];
  bool saved;
  unsigned polls, rx, reads, sent, acks, pending, replies, bad, busy, available;
  unsigned scans,requests,beacons,matches;
  zigjoin::Stats transport;
  zigsensor::Readings readings;
  uint32_t reports;
};
void begin();
const Status& status();
bool check(unsigned channel,uint16_t pan,const uint8_t extendedPan[8],uint16_t parent=0);
bool join(unsigned channel,uint16_t pan,const uint8_t extendedPan[8],uint16_t parent=0);
bool poll();
// Simulated values in hundredths. Setting values never transmits.
bool setReadings(int temperatureCentiC,int humidityCentiPercent);
bool setReadings(int temperatureCentiC,int humidityCentiPercent,int millivolts);
bool reportReadings();
bool forget();
}
