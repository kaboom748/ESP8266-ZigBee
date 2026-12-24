// SPDX-License-Identifier: GPL-3.0-or-later
#include "Radio154.h"
#include "ZigLink.h"
#include "BuildSettings.h"
#include "Hardware154.h"
#include "Phy154.h"
#include "Estimate154.h"
#include "Timing154.h"
#include "ClockLab.h"
#include <new>
#include <memory>
#ifdef RADIO154_CLOCK_LAB
#include "Boost154.h"
#include "Streaming154.h"
#endif

namespace wb {
static unsigned ch=20,lastRate=0;
static_assert(LONG_N==Radio154::LongSamples&&WORDS==Radio154::Samples,"wrong E20 bank size");
static unsigned frequency(){return 2405+5*(ch-11);}

#ifdef RADIO154_CLOCK_LAB
// The SDK stays calibrated and disconnected between router windows.
// Boost, FRC1, PBUS overrides and interrupt masks are never retained.
static StreamState* session=nullptr;
static ziglink::mac::SessionClock sessionTime;
static unsigned sessionWord;
static int sessionHz;
constexpr unsigned routerOffset=6304;
static_assert(2048+(127+6)*32<=routerOffset,"router overlaps max TX waveform");
static_assert(routerOffset+ziglink::routerBytes/4==WORDS,"router overlaps CCA tail");
static_assert(1024*4+sizeof(StreamState)<=2048*4,"stream state overlaps TX");
static bool reserved(){return session!=nullptr;}
#else
static bool reserved(){return false;}
#endif

static bool prepare(){
  if(reserved())return false;
  ioBad=0;
  if(!canCapture())return false;
  lastRate=0;
  ram.raw[LONG_N]=0x16487531;
  if(wifi_fpm_get_sleep_type()!=NONE_SLEEP_T){wifi_fpm_do_wakeup();wifi_fpm_close();}
  wifi_station_set_reconnect_policy(false);
  if(!wifi_set_opmode_current(STATION_MODE))return false;
  wifi_station_disconnect();delay(30);wifi_station_disconnect();
  unsigned anchor=constrain((int(frequency())-2405)/5,1,13);
  if(!wifi_set_sleep_type(NONE_SLEEP_T)||(wifi_get_channel()!=anchor&&!wifi_set_channel(anchor)))return false;
  delay(40);
  if(wifi_get_channel()!=anchor||wifi_get_opmode()!=STATION_MODE||
     wifi_station_get_connect_status()!=STATION_IDLE||uint32_t(g_phyFuns)!=0x3fffc734u)return false;
  cx=chip6_sleep_params[10];cy=chip6_sleep_params[11];
  if(cx<16||cx>111||cy<16||cy>111)return false;
  radius=40;
  for(unsigned u:{cx,cy,127u-cx,127u-cy})if(radius>u)radius=u;
  return nominal();
}
static bool finish(bool ok){
  if(reserved())return false;
  wifi_set_opmode_current(NULL_MODE);delay(24);
  if(wifi_get_opmode()!=NULL_MODE||!quiet()||ram.raw[LONG_N]!=0x16487531||ioBad)safe=false;
  return ok&&safe;
}
static bool IRAM_ATTR __attribute__((noinline)) window(unsigned rate,unsigned pairs,
                 unsigned rxWord,Meter* clock,Meter* after,Radio154::Estimate* e,
                 unsigned mode=0,unsigned width=0,Radio154::Diagnostics* diag=nullptr,
                 bool* busy=nullptr,const uint32_t* waveform=ram.packed){
  unsigned ps=xt_rsil(15);
  Radio r;r.open();
  bool ok=!ioBad&&nominal();
  if(busy){
    ok=ok&&r.receive()&&estbench::sense(*busy);
    if(*busy){pairs=0;rate=0;}
  }
  if(pairs)ok=ok&&r.tx()&&send(pairs,now()+600,slot,nullptr,waveform);
  const unsigned end=now();
  if(ok&&rate){
    ok=r.receive();
    if(pairs){
      hop(rxWord);
      ok=ok&&finishHop(now(),rxWord);
      // Start the RX clock transition shortly before the 192 us ACK gap ends.
      while(now()-end<160u*101){}
    }
    if(ok&&e){
      auto a=width?estbench::sample(mode,width):estbench::fast(!pairs&&mode!=2,diag);
      *e={a.n,a.cycles,a.changes,width?a.nonzero:0,a.err,a.restored,width?0:a.nonzero};
      if(!a.restored)safe=false;
      ok=!a.err&&(width?a.n==estbench::count:(a.n==LONG_N||(!a.n&&!pairs)));
    }else if(ok){
      ram.raw[WORDS]=0x1ca4f167;
      if(rate==20)ok=clockSet(0x48,0x91);
      if(ok&&clock)clock->measure();
      for(unsigned k=0;ok&&k<(clock?8u:1u);++k){
        unsigned t=now();
        ok=!sampleBlock();
        if(clock)clock->spent+=now()-t;
      }
      if(rate==20&&!restore())safe=false;
      if(!(rd(E20)&ARM)&&ram.raw[WORDS]!=0x1ca4f167)safe=false;
      if(safe&&after)after->measure();
    }
  }
  if(!r.close()||!nominal())safe=false;
  xt_wsr_ps(ps);
  return ok&&safe&&!ioBad;
}
static bool snapshot(unsigned rate,Meter* m=nullptr,Meter* back=nullptr,
                     Radio154::Estimate* e=nullptr,unsigned mode=0,unsigned width=0){
  if((rate!=20&&rate!=40)||!canCapture()||(rate==20&&!Radio154::halfClockAvailable()))return false;
  unsigned word;int hz;
  bool ok=prepare()&&synth(frequency()-1,word,hz)&&window(rate,0,word,m,back,e,mode,width);
  if(!finish(ok))return false;
  if(!e)lastRate=rate;
  return true;
}
}
bool ziglink::startSession(){
#ifdef RADIO154_CLOCK_LAB
  if(wb::session||!Radio154::ready())return false;
  if(!wb::prepare()||!wb::synth(wb::frequency(),wb::sessionWord,wb::sessionHz)){
    wb::finish(false);return false;
  }
  wb::session=new(wb::ram.packed+1024) wb::StreamState;
  wb::initStream(*wb::session,true);
  wb::sessionTime={T2V,uint32_t(millis()),0};
  return true;
#else
  return false;
#endif
}
bool ziglink::retuneSession(unsigned channel){
#ifdef RADIO154_CLOCK_LAB
  if(!wb::session||channel<11||channel>26)return false;
  if(channel==wb::ch)return true;
  // Only between windows. Recalibrate on the new channel. The router
  // bank lives beyond StreamState and initStream's ACK template.
  const auto clock=wb::sessionTime;
  if(!endSession()||!Radio154::setChannel(channel)||!startSession())return false;
  wb::sessionTime=clock;wb::sessionTime.advance(T2V);
  return true;
#else
  (void)channel;
  return false;
#endif
}
// Discovery needs the batch decoder in place of the live decoder. Both
// scratch layouts and this fixed beacon request end before the router.
bool ziglink::probeSession(unsigned channel,const uint8_t request[10],Radio154::FrameVisitor visitor){
#ifdef RADIO154_CLOCK_LAB
  static_assert(4096+(6+10)*32<=wb::routerOffset,"scan overlaps router");
  if(!wb::session||!visitor||!request||channel<11||channel>26)return false;
  const unsigned original=wb::ch;
  const auto clock=wb::sessionTime;
  if(!endSession())return false;
  Exchange scan{};
  // Some coordinators defer their beacon well beyond the first 100 ms.
  const bool ok=Radio154::setChannel(channel)&&transact(scan,request,10,260,visitor);
  if(!Radio154::setChannel(original)||!startSession())return false;
  wb::sessionTime=clock;wb::sessionTime.advance(T2V,scan.probeTicks);
  return ok;
#else
  (void)channel;(void)request;(void)visitor;return false;
#endif
}
bool ziglink::endSession(){
#ifdef RADIO154_CLOCK_LAB
  if(wb::session){
    wb::session->~StreamState();
    wb::session=nullptr;
    return wb::finish(true);
  }
#endif
  return true;
}
uint32_t ziglink::sessionMillis(){
#ifdef RADIO154_CLOCK_LAB
  if(wb::session)return wb::sessionTime.advance(T2V);
#endif
  return millis();
}
void* ziglink::routerSpace(){
#ifdef RADIO154_CLOCK_LAB
  if(wb::session)return wb::ram.packed+wb::routerOffset;
#endif
  return nullptr;
}
bool ziglink::transact(Exchange& x,const uint8_t* bytes,unsigned n,unsigned ms,Radio154::FrameVisitor beacons,
                       Radio154::CaptureStats* stats,void* context){
#ifdef RADIO154_CLOCK_LAB
  const bool session=wb::reserved();
  if(!Radio154::ready()||!ms||ms>(beacons?300u:150u))return false;
  if(!bytes){if(!session||n)return false;}
  else if(n<5||n>127||Radio154::fcs(bytes,n))return false;
  if(session&&beacons)return false;
  if(x.router&&!session)return false;
  if(x.router&&x.queued){
    const uintptr_t start=uintptr_t(x.queue);
    if(x.queued>mac::maxPending||start<0x3ffe8000u||(start&1u)||
       start>0x40000000u-x.queued*sizeof(Pending))return false;
  }
  if(beacons&&(n!=10||bytes[0]!=3||bytes[1]!=8||bytes[7]!=7))return false;
  unsigned word=0;int hz=0;
  bool ok;
  if(session){
    word=wb::sessionWord;hz=wb::sessionHz;
    ok=wb::nominal()&&wb::ram.raw[wb::LONG_N]==0x16487531&&
       wifi_get_opmode()==STATION_MODE&&wifi_station_get_connect_status()==STATION_IDLE&&
       (wb::sdm()==word||wb::synth(wb::frequency(),wb::sessionWord,wb::sessionHz));
    word=wb::sessionWord;hz=wb::sessionHz;
  }else ok=wb::prepare()&&wb::synth(wb::frequency(),word,hz);
  x.seq=bytes?bytes[2]:0;x.ack=x.pending=x.ackSent=x.pendingSent=x.followAck=false;
  x.frame.length=x.follow.length=0;x.busy=bytes!=nullptr;x.bad=x.listenUs=x.pairs=0;
  static_assert(sizeof(wb::StreamState)<=4096,"link waveform overlaps state");
  static_assert(1024*4+sizeof(wb::MonitorSpace)<=4096*4,"discovery queue overlaps waveform");
  auto workspace=beacons?new(wb::ram.packed+1024) wb::MonitorSpace:nullptr;
  auto& s=session?*wb::session:workspace?workspace->state:*new(wb::ram.packed+1024) wb::StreamState;
  wb::StreamBatch* batch=workspace?&workspace->batch:nullptr;
  if(beacons){
    batch->size=batch->dropped=0;
  }
  // Beacons have no ACK or RX tail. Keep CCA and TX together at the
  // nominal clock, so a boost qualification cannot stale the CCA result.
  // The session owns the first 2048 words (ACK template and decoder).
  const bool beacon=session&&x.router&&mac::localBeacon(bytes,n);
  x.sawBeaconRequest=false;
  if(ok&&bytes){
    if(!session)wb::initStream(s,!beacons);
    // ACK template, streaming decoder and optional beacon batch precede
    // the TX waveform. CCA borrows the bank tail.
    const unsigned offset=batch?4096:2048;
    const unsigned words=(session?wb::routerOffset:8192)-offset;
    // Small synthesizer quantization errors (<=0.21 ppm) are within the
    // same untrimmed regime as our immediate ACKs. Keep full NCO trim for
    // endpoints, discovery, commissioning and larger carrier residuals.
    if(x.router&&!beacon&&hz>=-500&&hz<=500)
      x.pairs=mac::modulate(s,wb::ram.packed,bytes,n,wb::ram.packed+offset,words);
    else
      x.pairs=phy154::modulate(bytes,n,wb::ram.packed+offset,2*words,wb::cx,wb::cy,wb::radius,beacon?145:72,hz,1);
    ok=x.pairs!=0;
  }
  for(unsigned k=0;k<5&&ok&&x.busy;++k){
    delayMicroseconds((os_random()&((1u<<(k<2?3+k:5))-1))*320);
    x.busy=false;
    if(beacon)
      ok=wb::canCapture()&&wb::sdm()==word&&wb::lock()&&
         wb::window(0,x.pairs,word,nullptr,nullptr,nullptr,0,0,nullptr,&x.busy,wb::ram.packed+2048);
    else ok=wb::window(0,0,word,nullptr,nullptr,nullptr,0,0,nullptr,&x.busy);
  }
  Radio154::StreamResult result{};
  if(ok&&!x.busy&&!beacon){
    wb::Boost boost{};
    const unsigned us=x.router&&bytes&&!(bytes[0]&32)?0:ms*1000;
    // An autonomous endpoint can be in a poll or report window when the
    // console connects. Its UART sees the same doubled APB as a router.
    boost.trackUart=true;
    ok=wb::canCapture()&&wb::streamWindow(s,result,!beacons,word,boost,us,
                 true,Radio154::DefaultFilter,batch,&x,session&&!x.router&&!x.sleepyJoin);
    if(session){
      const uint32_t ended=wb::sessionTime.advance(T2V,boost.fastTicks);
      if(ok&&x.sawBeaconRequest){
        x.beaconAt=ended;
        x.beaconPending=true;
      }
    }else if(beacons)x.probeTicks=boost.fastTicks;
    const bool second=x.frame.length!=0;
    if(second)x.frame.linkQuality=quality(x.firstWeight,x.firstPeak);
    if(ok&&result.length){
      auto& dst=second?x.follow:x.frame;
      dst.linkQuality=quality(s.lastWeight,s.lastPeak);
      dst.length=result.length;
      memcpy(dst.data,s.buf+2,result.length);
      ok=Radio154::fcs(dst.data,result.length)==0;
    }
    if(second){x.followAck=result.sent;ok=ok&&!Radio154::fcs(x.frame.data,x.frame.length);}
    else x.ackSent=result.sent;
    x.bad=result.crcBad;x.listenUs=result.listenTicks/10;
  }
  if(session){
    // A join or retry loop can execute several bounded windows without
    // returning to loop(). Service the SDK after clocks and IRQs restore.
    if(ok)optimistic_yield(200000);
    return ok&&wb::safe&&!wb::ioBad;
  }
  if(!wb::finish(ok))return false;
  if(batch){
    if(stats){
      stats->requests=x.busy?0:1;
      stats->listenUs=x.listenUs;
      stats->slips=result.slips;
      stats->drops=batch->dropped;
      stats->frames=0;
    }
    for(unsigned i=0;i<batch->size;++i){
      const auto& f=batch->frames[i];
      if(f.length<28||f.length>127||Radio154::fcs(f.data,f.length)){
        if(stats)++stats->drops;
        continue;
      }
      beacons(f,context);
      if(stats)++stats->frames;
    }
  }
  return true;
#else
  return false;
#endif
}
namespace Radio154 {
bool begin(){
  if(wb::reserved())return false;
  system_set_os_print(0);
  wifi_set_opmode_current(NULL_MODE);delay(110);
  wb::safe=ESP.getCpuFreqMHz()==160&&wb::crcRom()==0x04d80e19&&
     (!strncmp(system_get_sdk_version(),"3.0.5",5)||!strcmp(system_get_sdk_version(),"2.2.2-dev(38a443e)"))&&
     wb::quiet()&&uint32_t(&wb::ram)==0x3ffe8000u;
  return ready();
}
bool ready(){return wb::canCapture();}
bool timing(Timing& result,bool boost){
  result={};
  if(!ready()||T1C||(TEIE&TEIE1))return false;
#ifndef RADIO154_CLOCK_LAB
  if(boost)return false;
#endif
  bool ok=wb::prepare();
  wb::Meter m{},back{};
#ifdef RADIO154_CLOCK_LAB
  if(boost){
    wb::Boost b{};
    if(ok)ok=wb::qualify(b);
    result.pre=b.pre.cpuKHz();result.preBus=b.pre.busKHz();
    result.khz=b.diff.cpuKHz();result.bus=b.diff.busKHz();
    result.shortK=b.shortWin.cpuKHz();result.longK=b.longWin.cpuKHz();
    result.restored=b.post.cpuKHz();result.postBus=b.post.busKHz();
    return wb::finish(ok);
  }
#endif
  if(ok)ok=wb::probeTimer(result,m,back);
  result.khz=m.cpu();result.restored=back.cpu();
  if(ok&&!boost)wb::timerIrq(result);
  return wb::finish(ok)&&result.khz&&result.restored;
}
bool halfClockAvailable(){
#ifdef RADIO154_CLOCK_LAB
  return !wb::usedBoost;
#else
  return true;
#endif
}
bool boostAvailable(){
#ifdef RADIO154_CLOCK_LAB
  return true;
#else
  return false;
#endif
}
bool stream(unsigned ms,StreamResult& result,bool respond,bool (*stop)(),bool center,unsigned filter,int rxKHz){
  result={};
#ifdef RADIO154_CLOCK_LAB
  if(wb::reserved()||!ready()||ms<50||ms>5000||filter>3||rxKHz < -100||rxKHz>100||(respond&&rxKHz))return false;
  unsigned word;int hz;
  const bool prepared=wb::prepare();
  bool ok=prepared&&wb::synth(wb::frequency(),word,hz,rxKHz);
  auto& s=*new(wb::ram.packed+1024) wb::StreamState;
  if(ok)wb::initStream(s,respond);
  unsigned remaining=ms*1000u;
  while(ok&&remaining){
    wb::Boost b{};
    ++result.windows;
    const unsigned us=remaining>350000?350000:remaining;
    ok=wb::canCapture()&&wb::streamWindow(s,result,respond,word,b,us,center,filter);
    remaining-=us;
    result.cpu=b.diff.cpuKHz();result.bus=b.diff.busKHz();
    if(ok&&result.length){
      memcpy(result.data,s.buf+2,result.length);
      ok=fcs(result.data,result.length)==0;
      break;
    }
    yield();
    if(stop&&stop())break;
  }
  s.~StreamState();
  // Restore and check nominal tuning after an RX-only offset trial.
  if(prepared&&rxKHz&&wb::safe&&!wb::synth(wb::frequency(),word,hz,0)){
    wb::safe=false;ok=false;
  }
  return wb::finish(ok);
#else
  return false;
#endif
}
unsigned channel(){return wb::ch;}
bool setChannel(unsigned ch){
  if(wb::reserved())return ch==wb::ch;
  if(ch<11||ch>26)return false;
  wb::lastRate=0;wb::ch=ch;return true;
}
unsigned gain(){return wb::gain;}
bool setGain(unsigned g){if(g>7||wb::reserved())return false;wb::gain=g;return true;}
// Serialize only the bytes we actually received. A window of short
// packets should not have to reserve 127 payload bytes per ACK.
struct CaptureQueue {
  static constexpr unsigned header=offsetof(CapturedFrame,data);
  static constexpr unsigned maxFrames=64;
  unsigned used;
  uint8_t bytes[16*sizeof(CapturedFrame)];
  void push(const CapturedFrame& f,CaptureStats& stats){
    const unsigned size=header+f.length;
    if(stats.frames>=maxFrames||size>sizeof bytes-used){++stats.drops;return;}
    memcpy(bytes+used,&f,size);
    used+=size;
    ++stats.frames;
  }
  bool deliver(unsigned count,FrameVisitor visitor,void* context)const{
    CapturedFrame frame{};
    unsigned off=0;
    for(unsigned i=0;i<count;++i){
      if(used-off<header)return false;
      memcpy(&frame,bytes+off,header);
      off+=header;
      if(frame.length<5||frame.length>127||frame.length>used-off)return false;
      memcpy(frame.data,bytes+off,frame.length);
      off+=frame.length;
      visitor(frame,context);
    }
    return off==used;
  }
};
static_assert(CaptureQueue::header==5&&sizeof(CapturedFrame)==132,"invalid record layout");

// The direct TX/RX acquisition has no preamble trigger. Search that block
// in full, but use the narrow SFD search after a triggered acquisition.
static void collectBlock(CaptureQueue& queue,CaptureStats& stats,
                         unsigned blockEndUs,bool direct){
  unsigned offset=0;
  while(offset+256<=LongSamples){
    CapturedFrame f;
    int at,score;
    unsigned len;
    unsigned search=offset?896u:direct?LongSamples:336u;
    if(!phy154::decodeEstimate(wb::ram.raw+offset,LongSamples-offset,
                                f.data,len,at,score,search))break;
    int end=int(offset)+at+int(len+6)*64;
    if(end<=int(offset)||end>int(LongSamples))break;
    // A second SFD (including an immediate ACK) may follow in this block.
    // A negative preamble start is legitimate after a trigger.
    if(len>=5&&len<=127&&!fcs(f.data,len)){
      f.length=len;
      unsigned tail=(LongSamples-unsigned(end)+1)/2;
      f.endUs=blockEndUs>tail?blockEndUs-tail:0;
      queue.push(f,stats);
    }
    offset=unsigned(end);
  }
}
static void makeRequest(uint8_t (&request)[10]){
  // Broadcast PAN and destination, no source, ACK or association request.
  static uint8_t seq=0;
  request[0]=3;request[1]=8;request[2]=seq++;
  memset(request+3,255,4);request[7]=7;
  const uint16_t crc=fcs(request,8);
  request[8]=uint8_t(crc);request[9]=uint8_t(crc>>8);
}
static bool collect160(bool scan,unsigned ms,CaptureStats& stats,CaptureQueue& queue){
  unsigned word=0,pairs=0;
  int hz=0;
  bool ok=wb::prepare()&&wb::synth(wb::frequency(),word,hz);
  if(scan&&ok){
    uint8_t request[10];
    makeRequest(request);
    pairs=phy154::modulate(request,sizeof request,wb::ram.packed,2*Samples,
                           wb::cx,wb::cy,wb::radius,145,hz,1);
    ok=pairs!=0;
  }
  const unsigned origin=wb::now();
  unsigned backoff=0;
  while(ok&&wb::now()-origin<ms*160000u){
    const bool direct=pairs!=0;
    if(direct){
      unsigned exponent=backoff<2?3+backoff:5;
      delayMicroseconds((os_random()&((1u<<exponent)-1))*320);
    }
    bool busy=false;
    Estimate e{};
    Diagnostics diag{};
    ok=wb::canCapture()&&wb::sdm()==word&&wb::lock()&&
       wb::window(40,pairs,word,nullptr,nullptr,&e,0,0,&diag,direct?&busy:nullptr);
    if(!ok)break;
    if(busy){
      if(++backoff>=5)pairs=0; // spend any remaining dwell listening
    }else{
      if(direct){stats.requests=1;pairs=0;}
      if(e.n){
        if(e.overrun>80)++stats.slips;
        else collectBlock(queue,stats,(diag.closeUs-origin)/160u,direct);
      }
    }
    yield();
  }
  stats.listenUs=(wb::now()-origin)/160u;
  return wb::finish(ok);
}
bool captureFrames(CaptureMode mode,unsigned ms,CaptureStats& stats,
                   FrameVisitor visitor,void* context,bool center,unsigned filter){
  stats={};
  if(wb::reserved()||!ready()||ms<50||ms>350||!visitor||filter>3)return false;
  if(mode==CaptureMode::Passive||mode==CaptureMode::ActiveScan){
    // The 160 MHz estimator needs the entire I/Q bank. Release the
    // temporary FIFO before returning, including on a radio error.
    std::unique_ptr<CaptureQueue> queue(new(std::nothrow) CaptureQueue);
    if(!queue)return false;
    queue->used=0;
    return collect160(mode==CaptureMode::ActiveScan,ms,stats,*queue)&&
           queue->deliver(stats.frames,visitor,context);
  }
#ifdef RADIO154_CLOCK_LAB
  if(mode==CaptureMode::ActiveScan320){
    if(ms>300)return false;
    // Keep decoding while receiving, just as in ZCHECK. A slower parent
    // may answer while collect160 is busy decoding the first I/Q block.
    ziglink::Exchange scan{};
    uint8_t request[10];
    makeRequest(request);
    return ziglink::transact(scan,request,sizeof request,ms,visitor,&stats,context);
  }
  if(mode==CaptureMode::Passive320){
    unsigned word=0;int hz;
    bool ok=wb::prepare()&&wb::synth(wb::frequency(),word,hz);
    auto* workspace=new(wb::ram.packed+1024) wb::MonitorSpace;
    auto* s=&workspace->state;
    auto* batch=&workspace->batch;
    batch->size=batch->dropped=0;
    StreamResult timing{};
    if(ok){
      wb::initStream(*s,false);
      wb::Boost b{};
      ok=wb::canCapture()&&wb::streamWindow(*s,timing,false,word,b,ms*1000u,center,filter,batch);
    }
    ok=wb::finish(ok);
    stats.listenUs=timing.listenTicks/10;
    stats.slips=timing.slips;
    stats.drops=batch->dropped;
    if(ok){
      for(unsigned i=0;i<batch->size;++i){
        const auto& f=batch->frames[i];
        if(f.length<5||f.length>127||fcs(f.data,f.length)){++stats.drops;continue;}
        visitor(f,context);++stats.frames;
      }
    }
    workspace->~MonitorSpace();
    return ok;
  }
#endif
  return false;
}
bool survey(Energy (&levels)[16],unsigned& suggested){
  if(!ready())return false;
  for(auto& e:levels)e={};
  uint64_t sums[16]={};
  suggested=0;
  bool ok=wb::prepare();
  // Interleave visits so that a single burst affects only a subset of a
  // channel's measurements. No change to the user's selected channel.
  for(unsigned round=0;round<12&&ok;++round){
    for(unsigned k=0;k<16&&ok;++k){
      unsigned idx=(k*5+round*3)%16,word;int hz;
      Energy& e=levels[idx];
      Estimate snap{};
      ok=wb::canCapture()&&wb::synth(2405+5*idx,word,hz)&&
         wb::window(40,0,word,nullptr,nullptr,&snap,2)&&snap.n==LongSamples;
      if(!ok)break;
      for(unsigned j=0;j<snap.n;j+=64){
        const unsigned power=wb::estbench::blockPower(wb::ram.packed+j);
        sums[idx]+=power;++e.blocks;
        if(power>wb::estbench::busyPower)++e.busy;
        if(power>e.peak)e.peak=power;
      }
      yield();
    }
  }
  if(!wb::finish(ok))return false;
  unsigned best=0;
  for(unsigned j=0;j<16;++j){
    Energy& e=levels[j];
    e.mean=unsigned(sums[j]/e.blocks);
    if(e.busy<levels[best].busy||(e.busy==levels[best].busy&&e.mean<levels[best].mean))best=j;
  }
  suggested=11+best;
  return true;
}
bool clock(unsigned rate, Clock& result){
  wb::Meter meter{},after{};
  if(!wb::snapshot(rate,&meter,&after)||!meter.cpu()||!after.cpu())return false;
  unsigned changes=0;
  for(unsigned i=1;i<Samples;++i)changes+=((wb::ram.raw[i]^wb::ram.raw[i-1])&0xfffff)!=0;
  const unsigned cycles=(meter.spent+4)/8;
  result={meter.cpu(),cycles,(cycles*10000u+meter.cpu()/2)/meter.cpu(),changes,after.cpu()};
  return true;
}
bool estimate(unsigned mode,unsigned width,Estimate& result){
  if(mode>1||(width!=4&&width!=8&&width!=16&&width!=32))return false;
  return wb::snapshot(40,nullptr,nullptr,&result,mode,width);
}
bool capture(unsigned rate){return wb::snapshot(rate);}
unsigned sampleRate(){return wb::lastRate;}
const volatile uint32_t* samples(){return sampleRate()?wb::ram.raw:nullptr;}
bool decode(Packet& p){
  p.length=0;
  // Both scheduled ACKs and energy-triggered frames start near the front.
  // Avoid staying deaf during a full-bank SFD search after a spurious edge.
  if(sampleRate()==2)return phy154::decodeEstimate(samples(),LongSamples,p.data,p.length,p.start,p.score,768);
  return sampleRate()&&phy154::decode(samples(),Samples,sampleRate(),1,1,p.data,p.length,p.start,p.score);
}
uint16_t fcs(const uint8_t* data,size_t count){return phy154::crc(data,count);}
bool receiveFor(unsigned ms,ListenResult& result,bool (*stop)()){
  result={};
  if(!ready()||!ms||ms>5000)return false;
  bool ok=wb::prepare();
  unsigned start=millis();
  // Keep the SDK calibrated between short acquisition windows. Each
  // window still closes the RF overrides and releases interrupts.
  unsigned rxWord=0;int hz;
  while(ok){
    Estimate e{};
    ok=wb::canCapture()&&((rxWord&&wb::sdm()==rxWord&&wb::lock())||
       wb::synth(wb::frequency(),rxWord,hz))&&
       wb::window(40,0,rxWord,nullptr,nullptr,&e,0,0,&result.diag);
    if(!ok)break;
    ++result.windows;
    if(e.n){
      ++result.triggered;
      result.last=e;
      wb::lastRate=2;
      auto& diag=result.diag;
      diag.closeUs=(wb::now()-diag.closeUs)/160;
      diag.captureUs=(e.cycles+80)/160;
      diag.late+=e.overrun>80;
      unsigned t=micros();
      // The gate has already seen part of the preamble. The SFD ends
      // before the 320th chip, with a small tolerance for sample phase.
      Packet& p=result.packet;
      bool valid=phy154::decodeEstimate(samples(),LongSamples,p.data,p.length,p.start,p.score,336);
      const unsigned elapsed=micros()-t;
      diag.decodeUs+=elapsed;
      if(result.packet.score)++diag.sync;
      if(valid){
        // Estimated time from the final on-air chip to the FCS decision.
        int tailChips=int(LongSamples)-p.start-64*int(p.length+6);
        diag.decisionUs=(tailChips>0?unsigned(tailChips+1)/2:0)+diag.closeUs+elapsed;
        break;
      }
      ++diag.bad;
    }
    yield();
    if(millis()-start>=ms||(stop&&stop()))break;
  }
  if(result.triggered){
    for(unsigned j=1;j<result.last.n;++j)
      result.last.changes+=wb::ram.raw[j]!=wb::ram.raw[j-1];
  }
  return wb::finish(ok);
}
bool listenLong(Estimate& result){
  if(!ready())return false;
  unsigned rxWord;int hz;
  bool ok=wb::prepare()&&wb::synth(wb::frequency(),rxWord,hz);
  if(!wb::finish(ok&&wb::window(40,0,rxWord,nullptr,nullptr,&result)))return false;
  if(result.n)wb::lastRate=2;
  return true;
}
bool pingLong(const uint8_t* data,unsigned len,Estimate& result){
  if(!ready()||!data||len<5||len>127||fcs(data,len))return false;
  unsigned rxWord=0;int hz=0;
  bool ok=wb::prepare()&&wb::synth(wb::frequency(),rxWord,hz);
  unsigned pairs=ok?phy154::modulate(data,len,wb::ram.packed,2*Samples,wb::cx,wb::cy,wb::radius,145,hz,1):0;
  if(!wb::finish(pairs&&wb::window(40,pairs,rxWord,nullptr,nullptr,&result)))return false;
  wb::lastRate=2;return true;
}
bool sendConfirmed(const uint8_t* data,unsigned len,TxResult& result,unsigned retries){
  result={};
  if(!ready()||!data||len<11||len>127||retries>3||data[0]!=0x61||
     (data[1]!=0x88&&data[1]!=0x98)||(data[5]==255&&data[6]==255)||fcs(data,len))return false;
  // Keep the same sequence number for retransmissions. A lost ACK can
  // mean the receiver has already delivered this frame.
  uint8_t frame[127];
  memcpy(frame,data,len);
  for(unsigned k=0;k<=retries;++k){
    unsigned rxWord=0,txWord=0;int hz=0;
    const bool useIq=!halfClockAvailable();
    Estimate iq{};
    bool ok=wb::prepare()&&(useIq||wb::synth(wb::frequency()-1,rxWord,hz))&&
            wb::synth(wb::frequency(),txWord,hz);
    unsigned pairs=ok?phy154::modulate(frame,len,wb::ram.packed,2*Samples,
        wb::cx,wb::cy,wb::radius,145,hz,1):0;
    ok=ok&&pairs;
    bool busy=true;
    for(unsigned n=0;n<5&&busy&&ok;++n){
      const unsigned exponent=n<2?3+n:5;
      const unsigned slots=os_random()&((1u<<exponent)-1);
      delayMicroseconds(slots*320);
      busy=false;
      ok=wb::window(useIq?40:20,pairs,useIq?txWord:rxWord,nullptr,nullptr,
                    useIq?&iq:nullptr,0,0,nullptr,&busy);
      result.busy+=busy;
    }
    if(!wb::finish(ok))return false;
    if(busy)break;
    ++result.attempts;
    wb::lastRate=useIq?2:20;
    auto& ack=result.ack;
    if(decode(ack)&&ack.length==5&&(ack.data[0]&0xef)==2&&!ack.data[1]&&ack.data[2]==frame[2]){
      result.confirmed=true;
      break;
    }
    ack.length=0;
  }
  return true;
}
bool transmit(const uint8_t* data,unsigned len,bool reply,int polarity){
  if(!ready()||!data||len<5||len>127||(polarity!=1&&polarity!=-1)||fcs(data,len))return false;
  unsigned rxWord=0,txWord=0;int hz=0;
  const bool useIq=reply&&!halfClockAvailable();
  Estimate iq{};
  bool ok=wb::prepare()&&(!reply||useIq||wb::synth(wb::frequency()-1,rxWord,hz))&&
          wb::synth(wb::frequency(),txWord,hz);
  unsigned pairs=ok?phy154::modulate(data,len,wb::ram.packed,2*Samples,wb::cx,wb::cy,wb::radius,145,hz,polarity):0;
  if(!wb::finish(pairs&&wb::window(useIq?40:reply?20:0,pairs,useIq?txWord:rxWord,
                 nullptr,nullptr,useIq?&iq:nullptr)))return false;
  if(reply)wb::lastRate=useIq?2:20;
  return true;
}
}
