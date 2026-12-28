// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include "ZigJoin.h"
#include "ZigSensor.h"
#include "ZigAutonomy.h"

// Cooperative endpoint and router. Call service() regularly from loop().
// Extended identifiers in wire order.
namespace ZigDevice {
struct Flow {
  uint32_t queued,offered,delivered,expired,retries,replies,relayed,stale,overflow;
};
// Volatile, latest MAC admission only. Delivery counters are per-hop ACKs.
struct Admission {
  const char* stage;
  uint8_t eui[8];
  uint16_t addr;
  bool broadcast; // origin of the grant at association, not current permit state
  uint32_t assoc,resp,update,tunnel,keySent,keyAck,polls,pending;
  uint32_t secure,req,queued,delivered,rsp,relayed,lost,reject;
  uint32_t tries,tcAck,tcDrop,tunnelReject;
  uint32_t removeNwk,removeAps;
};
struct Status {
  const char *stage, *reason;
  uint16_t pan, address, parent;
  uint8_t channel, ext[8], eui[8], depth;
  bool saved;
  unsigned polls, rx, reads, sent, acks, pending, replies, bad, busy, available;
  unsigned scans,requests,beacons,matches;
  zigjoin::Stats transport;
  zigjoin::Progress join;
  zigsensor::Readings readings;
  uint32_t reports;
  bool router,running;
  bool automatic,epActive;
  uint16_t pollMs,reportSec;
  unsigned children,capacity,queued,neighbors,routes,forwarded,dropped,duplicates,windows,permit;
  unsigned generation,updateId,moveTo,mgmtCluster,mgmtControl,mgmtLength,mgmtResult,mgmtId;
  unsigned pathRequests,pathReplies,pathChild,pathTsn;
  unsigned sweeps,verifying,recovered;
  unsigned lqiReq,lqiAck,rtgReq,rtgAck;
  unsigned childUp,childDown,childMiss;
  uint32_t beaconHeard,beaconSent,beaconBusy,beaconHeld,beaconDeferred;
  Flow flow;
  Admission admit;
};
struct Row {
  enum Type { Child,Neighbor,Route } type;
  uint16_t address,via;
  uint8_t eui[8];
  unsigned age,cost,queued;
  bool sleepy,active;
  unsigned left;
};
bool selectRouter(bool router);
bool startRouter();
bool stopRouter();
bool configureEndpoint(bool enabled,unsigned pollMs,unsigned reportSec);
bool setGain(unsigned gain);
bool needsService();
void service();
void table(void (*visit)(const Row&));
void begin();
const Status& status();
bool check(unsigned channel,uint16_t pan,const uint8_t extendedPan[8],uint16_t parent=0);
bool join(unsigned channel,uint16_t pan,const uint8_t extendedPan[8],uint16_t parent=0);
// Resume a saved, provisional endpoint on its original network and parent.
// A false result can mean a refused command or an incomplete exchange.
bool canResumeJoin(uint16_t address);
bool resumeJoin(uint16_t address);
bool poll();
// Persist simulated values in hundredths. Setting values never transmits.
bool setReadings(int temperatureCentiC,int humidityCentiPercent);
bool setReadings(int temperatureCentiC,int humidityCentiPercent,int millivolts);
bool reportReadings();
bool forget();
// Notify the parent about this incomplete endpoint join. Never erase locally.
bool cancelJoin(uint16_t address);
}
