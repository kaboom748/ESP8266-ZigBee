// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "Radio154.h"
#include "RouterMac.h"
namespace ziglink {
struct Peer {
  uint16_t pan, address, via;
  uint8_t eui[8], parent[8];
  bool known,allowCenter;
  bool waitingTransport;
  uint8_t associationSeq;
  // A lost MAC ACK can make the parent repeat the successful response
  // after the child has started polling with its new short address.
  inline __attribute__((always_inline)) bool repeatAssociation(const uint8_t* d,unsigned n) const {
    if(n!=27||!waitingTransport||!known||(d[0]&0xef)!=0x63||d[1]!=0xcc||
       d[2]!=associationSeq||(d[3]|(d[4]<<8))!=pan||d[21]!=2||d[24]||
       (d[22]|(d[23]<<8))!=address||!address||address>=0xfff8)return false;
    for(unsigned i=0;i<8;++i)if(d[5+i]!=eui[i]||d[13+i]!=parent[i])return false;
    return true;
  }
};
struct Exchange {
  Peer peer;
  unsigned pairs;
  uint8_t seq;
  bool ack, pending, ackSent, busy;
  unsigned bad;
  Radio154::CapturedFrame frame;
  bool router, pendingSent, receiveAfter, broadcastOnly;
  bool indirect, sleepyJoin, repollMore;
  bool sawBeaconRequest, beaconPending;
  uint32_t beaconAt; // Stock-clock end of the most recent follow-up window.
  const Pending* repoll; // Only the recipient of the current indirect response.
  const Pending* queue;
  unsigned queued;
  // In a session an awake joiner can receive key transport immediately
  // after the association ACK, before returning control to the caller.
  Radio154::CapturedFrame follow;
  bool followAck;
  unsigned listenUs;
  uint32_t probeTicks,firstWeight,firstPeak;
};
// Compute only after the radio clock is restored. A perfect correlation
// has peak == sum of absolute chip weights. This is not calibrated RSSI.
inline unsigned quality(uint32_t weight,uint32_t peak){
  if(!weight||!peak||peak>weight)return 0;
  return unsigned((uint64_t(peak)*255u+weight/2)/weight);
}
// Set the channel before opening. Until endSession() the radio and its
// workspace are reserved for transact, with interrupts restored between
// calls. Pass nullptr,0 for a bounded listen-only window with MAC ACKs.
bool startSession();
bool retuneSession(unsigned channel);
bool probeSession(unsigned channel,const uint8_t request[10],Radio154::FrameVisitor visitor);
bool endSession();
// For timers wholly inside the session. Outside it this returns millis().
uint32_t sessionMillis();
constexpr unsigned routerBytes=7552;
void* routerSpace(); // valid only for the caller's open session
bool transact(Exchange&,const uint8_t*,unsigned,unsigned,Radio154::FrameVisitor beacons=nullptr,
              Radio154::CaptureStats* stats=nullptr,void* context=nullptr);
}
