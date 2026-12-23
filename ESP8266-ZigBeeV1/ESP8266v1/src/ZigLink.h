// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "Radio154.h"
namespace ziglink {
struct Peer {
  uint16_t pan, address, via;
  uint8_t eui[8], parent[8];
  bool known;
};
struct Exchange {
  Peer peer;
  unsigned pairs;
  uint8_t seq;
  bool ack, pending, ackSent, busy;
  unsigned bad;
  Radio154::CapturedFrame frame;
};
bool transact(Exchange&,const uint8_t*,unsigned,unsigned,Radio154::FrameVisitor beacons=nullptr);
}
