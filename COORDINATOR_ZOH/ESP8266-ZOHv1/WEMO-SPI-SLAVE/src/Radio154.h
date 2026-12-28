// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Arduino.h>

// The ESP8266 has one radio. All operations are synchronous and half-duplex.
namespace Radio154 {
constexpr unsigned Samples=8192,LongSamples=8960;
struct Clock { unsigned cpuKHz, cycles, elapsedX10, changes, restoredKHz; };
struct Estimate { unsigned n, cycles, changes, nonzero, error; bool restored; unsigned overrun; };
struct Packet { uint8_t data[127]; unsigned length; int start, score; };
// Counts are per call. Each candidate still needs a valid PSDU and FCS.
struct Diagnostics {
  unsigned probes, rejected, edges, sync, bad, late, decodeUs, listenUs;
  unsigned captureUs, closeUs, decisionUs;
};
struct Energy { unsigned blocks, busy, mean, peak; };
struct TxResult {
  Packet ack;
  unsigned attempts, busy;
  bool confirmed;
};
bool begin();
bool ready();
unsigned channel();
bool setChannel(unsigned ch);
unsigned gain();
bool setGain(unsigned g);
// Measured baseband power in raw units. Relative comparison at fixed gain.
bool survey(Energy (&levels)[16],unsigned& suggested);
// Short-addressed, PAN-compressed unicast data with an ACK request and DSN.
// Return value is the local operation status. Inspect result.confirmed for ACK.
bool sendConfirmed(const uint8_t* psdu,unsigned len,TxResult& result,unsigned retries=3);
bool clock(unsigned rate,Clock& result);
struct Timing {
  unsigned khz, restored, ticks, readCycles, ccCycles;
  unsigned pre,preBus,bus,shortK,longK,postBus;
  unsigned irqCount, irqCycles, minGap, maxGap;
};
bool timing(Timing& result, bool boost=false);
struct StreamResult {
  unsigned listenTicks,windows,calls,sync,best,ambiguous,phrBad,crcBad,maxLate,slips;
  unsigned sampleLate,decision,ready,sent,startLate,missed,cpu,bus,length;
  int dcI,dcQ,finalI,finalQ;
  uint8_t data[127];
};
bool boostAvailable();
bool halfClockAvailable();
// The filter bits apply to both streaming modes. Zero uses static DC.
// rxKHz is an optional -100..100 kHz offset for receive-only STREAM.
constexpr unsigned TrackDC=1, LimitBursts=2, DefaultFilter=TrackDC|LimitBursts;
bool stream(unsigned ms,StreamResult& result,bool respond=false,bool (*stop)()=nullptr,
            bool center=true,unsigned filter=DefaultFilter,int rxKHz=0);
// One bounded channel visit. Passive modes never transmit, including ACKs.
// Active modes send at most one beacon request after channel assessment.
// ActiveScan320 uses the 50..300 ms Zigbee discovery path (beacons only).
enum class CaptureMode { Passive, ActiveScan, Passive320, ActiveScan320 };
struct CapturedFrame {
  union {
    uint32_t endUs; // capture API: relative end time in microseconds
    uint32_t linkQuality; // internal ZigLink only, never returned by captureFrames
  };
  uint8_t length, data[127]; // includes FCS
};
struct CaptureStats {
  unsigned frames, drops, listenUs, slips, requests;
};
// Called after radio restoration. Copy the bytes if needed beyond the call.
// Do not start another radio operation from the visitor.
using FrameVisitor=void (*)(const CapturedFrame&, void*);
bool captureFrames(CaptureMode mode,unsigned ms,CaptureStats& stats,
                   FrameVisitor visitor,void* context=nullptr,
                   bool center=true,unsigned filter=DefaultFilter);
bool estimate(unsigned mode,unsigned width,Estimate& result);
bool capture(unsigned rate=20);
unsigned sampleRate(); // zero if no valid capture
const volatile uint32_t* samples(); // valid until the next operation using the bank
bool decode(Packet& packet);
// One complex sample per chip. Idle windows have zero result.n.
bool listenLong(Estimate& result);
struct ListenResult {
  unsigned windows, triggered;
  Estimate last;
  Packet packet; // length is zero when no valid frame arrived
  Diagnostics diag;
};
bool receiveFor(unsigned ms,ListenResult& result,bool (*stop)()=nullptr);
bool pingLong(const uint8_t* psdu,unsigned len,Estimate& result);
bool transmit(const uint8_t* psdu,unsigned len,bool captureReply=false,int polarity=1);
uint16_t fcs(const uint8_t* data,size_t count);
}
