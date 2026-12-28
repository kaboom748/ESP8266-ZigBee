// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "Radio154.h"
#include "ZigDevice.h"
namespace protocol {
namespace R=Radio154;
static int polarity=1;
static uint8_t seq=0x42;
static char input[52];
static unsigned pos;
static bool overflow;
static bool center=true;
static unsigned rxFilter=R::DefaultFilter;
static int trimKHz=0;
static void status(){
  const auto& z=ZigDevice::status();
  Serial.printf_P(PSTR("STATUS Radio154 version=0.3.20 ready=%u channel=%u gain=%u polarity=%d rate=%u heap=%u clock_lab=%u role=%s running=%u generation=%u updateId=%u moveTo=%u mgmt=%04X control=%02X size=%u result=%u moveId=%u sweeps=%u verifying=%u recovered=%u epActive=%u scan320=%u\n"),
    R::ready(),R::channel(),R::gain(),polarity,R::sampleRate(),ESP.getFreeHeap(),R::boostAvailable(),
    z.router?"ROUTER":"END",z.running,z.generation,z.updateId,z.moveTo,z.mgmtCluster,z.mgmtControl,z.mgmtLength,z.mgmtResult,z.mgmtId,z.sweeps,z.verifying,z.recovered,z.epActive,R::boostAvailable());
}
static void start(){Serial.setDebugOutput(false);R::begin();ZigDevice::begin();status();}
static void printHex(const uint8_t* bytes,unsigned n){
  for(unsigned i=0;i<n;++i)Serial.printf_P(PSTR("%02X"),bytes[i]);
}
static void report(const R::Packet& p){
  Serial.print(F("RX psdu="));printHex(p.data,p.length);
  Serial.printf_P(PSTR(" at=%d score=%d\n"),p.start,p.score);
}
static void captured(const R::CapturedFrame& frame,void*){
  char hex[255];
  static constexpr char digits[]="0123456789ABCDEF";
  for(unsigned k=0;k<frame.length;++k){
    hex[2*k]=digits[frame.data[k]>>4];hex[2*k+1]=digits[frame.data[k]&15];
  }
  hex[2*frame.length]=0;
  Serial.printf_P(PSTR("FRAME ch=%u us=%u psdu=%s\n"),R::channel(),frame.endUs,hex);
}
static bool captureVerb(const char* cmd){
  return !strcmp(cmd,"SNIFF")||!strcmp(cmd,"SNIFF320")||!strcmp(cmd,"SCAN")||!strcmp(cmd,"SCAN320");
}
static bool run(const char* cmd,int n){
  Serial.flush();
  if(!strcmp(cmd,"HELP")&&!n){
    Serial.println(F("ZSTATUS | ZCHECK or ZJOIN CH PAN4 EXT16 [PARENT4] (clock lab) | ZPOLL | ZLEAVE (local only)"));
    Serial.println(F("ZCANCEL ADDR4 (notify parent of incomplete endpoint departure, keep local state)"));
    Serial.println(F("ZRESUME ADDR4 (retry authorization of saved incomplete endpoint, same parent)"));
    Serial.println(F("ZSET TEMP100 RH100 [MV] (saved) | ZREPORT (authorized device only)"));
    Serial.println(F("ZAUTO 0|1 POLL_MS REPORT_SEC (saved, 500..60000 ms, 0 or 10..65535 s)"));
    Serial.println(F("ZROLE END|ROUTER (unpaired) | ZSTART | ZSTOP | ZTABLE | ZPATH | ZFLOW | ZADMIT"));
    Serial.println(F("TIMER"));
    if(R::boostAvailable())Serial.println(F("EXPERIMENTAL 320 MHz | BENCH320 | CENTER 0|1 | FILTER 0..3 | TRIM -100..100 kHz (STREAM) | STREAM 50..5000 | RESPOND 50..5000"));
    Serial.println(F("SURVEY | RELIABLE 1..10"));
    Serial.println(F("SNIFF 50..350 (passive) | SCAN 50..350 (active beacon request)"));
    if(R::boostAvailable())Serial.println(F("SNIFF320 50..350 (experimental passive) | SCAN320 50..300 (experimental active, beacons only)"));
    Serial.println(F("STATUS | CH 11..26 | GAIN 0..7 | EST | CLOCK | CAP 20|40 | DUMP | TX 1..10 | TXMAX 1..10 | PING 1..10 | LPING 1..10 | POL -1|1 | LISTEN 50..5000 | LONG 50..5000 | STOP"));return true;
  }
  if(!strcmp(cmd,"TRIM")&&R::boostAvailable()&&n>=-100&&n<=100){trimKHz=n;return true;}
  if(!strcmp(cmd,"FILTER")&&R::boostAvailable()&&n>=0&&n<=3){rxFilter=n;return true;}
  if(!strcmp(cmd,"CENTER")&&R::boostAvailable()&&(n==0||n==1)){center=n;return true;}
  if(!strcmp(cmd,"CH"))return R::setChannel(n);
  if(captureVerb(cmd)&&n>=50&&n<=350){
    const auto mode=!strcmp(cmd,"SCAN")?R::CaptureMode::ActiveScan:
                    !strcmp(cmd,"SCAN320")?R::CaptureMode::ActiveScan320:
                    !strcmp(cmd,"SNIFF320")?R::CaptureMode::Passive320:R::CaptureMode::Passive;
    R::CaptureStats stats{};
    if(!R::captureFrames(mode,n,stats,captured,nullptr,center,rxFilter))return false;
    Serial.printf_P(PSTR("CAPTURE mode=%s ch=%u frames=%u drops=%u listen_us=%u slips=%u requests=%u\n"),
                    cmd,R::channel(),stats.frames,stats.drops,stats.listenUs,stats.slips,stats.requests);
    return true;
  }
  if(!strcmp(cmd,"GAIN"))return ZigDevice::setGain(n);
  if(!strcmp(cmd,"POL")&&(n==1||n==-1)){polarity=n;return true;}
  if((!strcmp(cmd,"TIMER")||!strcmp(cmd,"BENCH320"))&&!n){
    R::Timing t{};
    bool ok=R::timing(t,cmd[0]=='B');
    if(cmd[0]=='B'){
      Serial.printf_P(PSTR("BOOST pre=%u bus0=%u short=%u long=%u cpu=%u bus=%u post=%u bus1=%u qualified=%u\n"),
        t.pre,t.preBus,t.shortK,t.longK,t.khz,t.bus,t.restored,t.postBus,ok);
      return ok;
    }
    Serial.printf_P(PSTR("TIMING khz=%u restored_khz=%u ticks=%u read256=%u cc256=%u irq=%u cycles=%u min=%u max=%u\n"),
      t.khz,t.restored,t.ticks,t.readCycles,t.ccCycles,t.irqCount,t.irqCycles,t.minGap,t.maxGap);
    return ok;
  }
  if(!strcmp(cmd,"CLOCK")&&!n){
    for(unsigned rate:{40u,20u}){
      if(rate==20&&!R::halfClockAvailable()){
        Serial.println(F("NOTE E20 20 MS/s disabled after boost until reset"));
        break;
      }
      R::Clock c{};
      Serial.flush();
      if(!R::clock(rate,c))return false;
      Serial.printf_P(PSTR("CLOCK mode=%u cpu_khz=%u samples=%u us_x10=%u cycles=%u changes=%u restored_khz=%u\n"),
        rate,c.cpuKHz,R::Samples,c.elapsedX10,c.cycles,c.changes,c.restoredKHz);
    }
    return true;
  }
  if((!strcmp(cmd,"STREAM")||!strcmp(cmd,"RESPOND"))&&n>=50&&n<=5000){
    R::StreamResult x{};
    bool ok=R::stream(n,x,cmd[0]=='R',[](){return Serial.available()>0;},center,rxFilter,cmd[0]=='R'?0:trimKHz);
    Serial.printf_P(PSTR("%s listen_us=%u windows=%u calls=%u sync=%u best=%u ambiguous=%u phr_bad=%u crc_bad=%u late=%u slips=%u sample_late=%u decision_cycles=%u ready_cycles=%u ack=%u start_late=%u missed=%u cpu_khz=%u bus_khz=%u center=%u dc_i=%d dc_q=%d filter=%u final_i=%d final_q=%d trim=%d\n"),
      cmd,x.listenTicks/10,x.windows,x.calls,x.sync,x.best,x.ambiguous,x.phrBad,x.crcBad,x.maxLate,x.slips,x.sampleLate,x.decision,x.ready,x.sent,x.startLate,x.missed,x.cpu,x.bus,center,x.dcI,x.dcQ,rxFilter,x.finalI,x.finalQ,cmd[0]=='R'?0:trimKHz);
    if(ok&&x.length){Serial.print(F("RX psdu="));printHex(x.data,x.length);Serial.println();}
    return ok;
  }
  if(!strcmp(cmd,"EST")&&!n){
    for(unsigned m=0;m<2;++m)for(unsigned width=4;width<=32;width*=2){
      R::Estimate r{};
      Serial.flush();
      bool ok=R::estimate(m,width,r);
      Serial.printf_P(PSTR("EST mode=%u width=%u n=%u cycles=%u pairs_s=%u changes=%u nonzero=%u err=%u restored=%u\n"),
         m,width,r.n,r.cycles,r.cycles?unsigned(uint64_t(r.n)*F_CPU/r.cycles):0,r.changes,r.nonzero,r.error,r.restored);
      if(!ok)return false;
    }
    return true;
  }
  if(!strcmp(cmd,"CAP")){
    if(!R::capture(n))return false;
    Serial.printf_P(PSTR("CAP rate=%u samples=%u if_mhz=1\n"),R::sampleRate(),R::Samples);
    R::Packet p;if(R::decode(p))report(p);
    return true;
  }
  if(!strcmp(cmd,"DUMP")&&!n){
    auto data=R::samples();
    if(!data)return false;
    unsigned count=R::sampleRate()==2?R::LongSamples:R::Samples;
    if(R::sampleRate()==2)Serial.printf_P(PSTR("DUMP n=%u rate=2 if_mhz=0 format=est16\n"),count);
    else Serial.printf_P(PSTR("DUMP n=%u rate=%u if_mhz=1\n"),R::Samples,R::sampleRate());
    for(unsigned i=0;i<count;i+=16){
      Serial.printf_P(PSTR("IQ %u "),i);
      for(unsigned k=0;k<16;++k)Serial.printf_P(PSTR("%08X"),unsigned(data[i+k]));
      Serial.println();yield();
    }
    return true;
  }
  if(!strcmp(cmd,"SURVEY")&&!n){
    R::Energy energy[16];unsigned suggested;
    if(!R::survey(energy,suggested))return false;
    for(unsigned k=0;k<16;++k){
      const auto& e=energy[k];
      Serial.printf_P(PSTR("ENERGY ch=%u blocks=%u busy=%u mean=%u peak=%u\n"),11+k,e.blocks,e.busy,e.mean,e.peak);
    }
    Serial.printf_P(PSTR("SURVEY suggested=%u\n"),suggested);
    return true;
  }
  const bool reliable=!strcmp(cmd,"RELIABLE");
  const bool lp=!strcmp(cmd,"LPING");
  const bool ack=reliable||lp||!strcmp(cmd,"PING"),full=reliable||!strcmp(cmd,"TXMAX");
  if((ack||full||!strcmp(cmd,"TX"))&&n>=1&&n<=10){
    for(int i=0;i<n;++i){
      uint8_t d[127]={uint8_t(ack?0x61:0x41),0x88,seq++,0xfe,0xca,0x40,0x15,0x66,0x82,0xa5};
      unsigned len=full?127:12;
      for(unsigned k=10;k<len-2;++k)d[k]=uint8_t(29*k+d[2]);
      uint16_t crc=R::fcs(d,len-2);d[len-2]=crc;d[len-1]=crc>>8;
      Serial.flush();
      if(reliable){
        R::TxResult res{};
        if(!R::sendConfirmed(d,len,res))return false;
        Serial.printf_P(PSTR("TX seq=%u psdu="),d[2]);printHex(d,len);
        Serial.printf_P(PSTR(" ack=%u attempts=%u busy=%u\n"),res.confirmed,res.attempts,res.busy);
        if(res.confirmed)report(res.ack);
        continue;
      }
      R::Estimate r{};
      if(!(lp?R::pingLong(d,len,r):R::transmit(d,len,ack,polarity)))return false;
      if(lp)Serial.printf_P(PSTR("FAST n=%u cycles=%u changes=%u overrun=%u\n"),r.n,r.cycles,r.changes,r.overrun);
      R::Packet p;
      bool rx=ack&&R::decode(p);
      bool match=rx&&p.length==5&&(p.data[0]&0xef)==2&&!p.data[1]&&p.data[2]==d[2];
      Serial.printf_P(PSTR("TX seq=%u psdu="),d[2]);printHex(d,len);
      Serial.printf_P(PSTR(" ack=%s\n"),ack?(match?"1":"0"):"na");
      if(rx)report(p);
    }
    return true;
  }
  if(!strcmp(cmd,"LONG")&&n>=50&&n<=5000){
    R::ListenResult result{};
    if(!R::receiveFor(n,result,[](){return Serial.available()>0;}))return false;
    const auto& e=result.last;
    if(e.n)Serial.printf_P(PSTR("FAST n=%u cycles=%u changes=%u overrun=%u\n"),e.n,e.cycles,e.changes,e.overrun);
    if(result.packet.length)report(result.packet);
    const auto& d=result.diag;
    Serial.printf_P(PSTR("DIAG probes=%u rejected=%u edges=%u sync=%u bad=%u late=%u decode_us=%u listen_us=%u capture_us=%u close_us=%u decision_us=%u\n"),
      d.probes,d.rejected,d.edges,d.sync,d.bad,d.late,d.decodeUs,d.listenUs,d.captureUs,d.closeUs,d.decisionUs);
    Serial.printf_P(PSTR("LONG windows=%u triggered=%u frames=%u\n"),result.windows,result.triggered,result.packet.length!=0);
    return true;
  }
  if(!strcmp(cmd,"LISTEN")&&n>=50&&n<=5000){
    unsigned scans=0,frames=0;
    uint32_t start=millis();
    do{
      Serial.flush();
      ++scans;
      if(!R::capture())return false;
      R::Packet p;if(R::decode(p)){report(p);++frames;}
      yield();
    }while(millis()-start<unsigned(n)&&!Serial.available());
    Serial.printf_P(PSTR("LISTEN windows=%u frames=%u\n"),scans,frames);
    return true;
  }
  return !strcmp(cmd,"STOP")&&!n;
}
static bool hexLE(const char* p,uint8_t* dst,unsigned bytes){
  for(unsigned i=0;i<2*bytes;++i){
    const char c=p[i];
    const unsigned v=c>='0'&&c<='9'?c-'0':c>='A'&&c<='F'?c-'A'+10:16;
    if(v>15)return false;
    auto& d=dst[bytes-1-i/2];
    if(i&1)d|=v;else d=v<<4;
  }
  return true;
}
static void printId(const uint8_t* p){
  for(int i=7;i>=0;--i)Serial.printf_P(PSTR("%02X"),p[i]);
}
static void row(const ZigDevice::Row& r){
  if(r.type==ZigDevice::Row::Child){
    Serial.printf_P(PSTR("ZCHILD addr=%04X eui="),r.address);printId(r.eui);
    Serial.printf_P(PSTR(" sleepy=%u queued=%u age=%u active=%u left=%u\n"),
      r.sleepy,r.queued,r.age,r.active,r.left);
  }else if(r.type==ZigDevice::Row::Neighbor){
    Serial.printf_P(PSTR("ZNEIGHBOR addr=%04X cost=%u age=%u\n"),r.address,r.cost,r.age);
  }else Serial.printf_P(PSTR("ZROUTE dst=%04X via=%04X cost=%u age=%u\n"),r.address,r.via,r.cost,r.age);
}
static void zig(char* arg){
  Serial.flush();
  const bool probe=!strcmp(input,"ZCHECK");
  const auto& current=ZigDevice::status();
  if(!arg&&!strcmp(input,"ZADMIT")){
    if(!current.router){Serial.println(F("ERR ROLE"));return;}
    const auto& a=current.admit;
    Serial.printf_P(PSTR("ZADMIT addr=%04X eui="),a.addr?a.addr:0xffffu);printId(a.eui);
    Serial.printf_P(PSTR(" stage=%s assoc=%u resp=%u update=%u tunnel=%u keySent=%u keyAck=%u polls=%u pending=%u secure=%u req=%u queued=%u delivered=%u rsp=%u relayed=%u lost=%u reject=%u tries=%u tcAck=%u tcDrop=%u tunnelReject=%u removeNwk=%u removeAps=%u grant=%s\nOK ZADMIT\n"),
      a.stage?a.stage:"none",a.assoc,a.resp,a.update,a.tunnel,a.keySent,a.keyAck,a.polls,a.pending,
      a.secure,a.req,a.queued,a.delivered,a.rsp,a.relayed,a.lost,a.reject,a.tries,a.tcAck,a.tcDrop,a.tunnelReject,
      a.removeNwk,a.removeAps,!a.addr?"none":a.broadcast?"broadcast":"unicast");
    return;
  }
  if(!arg&&!strcmp(input,"ZFLOW")){
    if(!current.router){Serial.println(F("ERR ROLE"));return;}
    const auto& f=current.flow;
    Serial.printf_P(PSTR("ZFLOW queued=%u offered=%u delivered=%u expired=%u retries=%u replies=%u relayed=%u stale=%u overflow=%u\nOK ZFLOW\n"),
      f.queued,f.offered,f.delivered,f.expired,f.retries,f.replies,f.relayed,f.stale,f.overflow);
    return;
  }
  if(!arg&&!strcmp(input,"ZPATH")){
    if(!current.router){Serial.println(F("ERR ROLE"));return;}
    Serial.printf_P(PSTR("ZPATH req=%u rsp=%u child=%04X tsn=%u\nOK ZPATH\n"),
      current.pathRequests,current.pathReplies,current.pathReplies?current.pathChild:0xffffu,current.pathTsn);
    return;
  }
  if(current.running&&strcmp(input,"ZSTOP")&&strcmp(input,"ZTABLE")&&strcmp(input,"ZSTATUS")){
    Serial.println(F("ERR RUNNING"));return;
  }
  if(current.epActive&&!strcmp(input,"ZLEAVE")){Serial.println(F("ERR RUNNING"));return;}
  if(current.router&&(!strcmp(input,"ZSET")||!strcmp(input,"ZREPORT")||!strcmp(input,"ZPOLL")||!strcmp(input,"ZAUTO"))){
    Serial.println(F("ERR ROLE"));return;
  }
  if(arg&&!strcmp(input,"ZROLE")&&(!strcmp(arg,"END")||!strcmp(arg,"ROUTER"))){
    if(current.saved){Serial.println(F("ERR PAIRED"));return;}
    if(!ZigDevice::selectRouter(!strcmp(arg,"ROUTER"))){Serial.println(F("ERR STORAGE"));return;}
  }else if(!arg&&(!strcmp(input,"ZTABLE")||!strcmp(input,"ZSTART")||!strcmp(input,"ZSTOP"))){
    if(!current.router){Serial.println(F("ERR ROLE"));return;}
    if(!strcmp(input,"ZTABLE"))ZigDevice::table(row);
    else if(!strcmp(input,"ZSTOP")){
      if(!ZigDevice::stopRouter()){Serial.println(F("ERR STORAGE"));return;}
    }else{
      if(!current.saved||strcmp(current.stage,"secure")){Serial.println(F("ERR NOT_AUTHORIZED"));return;}
      ZigDevice::startRouter();
    }
  }else if((!strcmp(input,"ZJOIN")||probe)&&arg){
    uint8_t pan[2],ext[8],via[2]={};
    const unsigned len=strlen(arg);
    if((len!=24&&len!=29)||(len==29&&(arg[24]!=' '||!hexLE(arg+25,via,2)))||arg[2]!=' '||arg[7]!=' '||
       (arg[0]!='1'&&arg[0]!='2')||arg[1]<'0'||arg[1]>'9'||
       !hexLE(arg+3,pan,2)||!hexLE(arg+8,ext,8)){
      Serial.println(F("ERR ARG"));return;
    }
    const unsigned ch=(arg[0]-'0')*10+arg[1]-'0';
    if(ch<11||ch>26||(pan[0]==255&&pan[1]==255)){Serial.println(F("ERR ARG"));return;}
    const uint16_t parent=via[0]|(via[1]<<8),network=pan[0]|(pan[1]<<8);
    if(parent>=0xfff8){Serial.println(F("ERR ARG"));return;}
    if(probe)ZigDevice::check(ch,network,ext,parent);
    else ZigDevice::join(ch,network,ext,parent);
  }else if(arg&&!strcmp(input,"ZAUTO")){
    bool enable;uint16_t gap,period;
    if(!zigauto::parse(arg,enable,gap,period)){Serial.println(F("ERR ARG"));return;}
    if(!ZigDevice::configureEndpoint(enable,gap,period)){Serial.println(F("ERR STORAGE"));return;}
  }else if(arg&&!strcmp(input,"ZSET")){
    auto values=ZigDevice::status().readings;
    if(!zigsensor::parse(arg,values)){Serial.println(F("ERR ARG"));return;}
    if(!ZigDevice::setReadings(values.temp,values.rh,values.mv)){
      Serial.println(F("ERR STORAGE"));return;
    }
  }else if(!arg&&!strcmp(input,"ZREPORT")){
    const auto& before=ZigDevice::status();
    if(!before.saved||strcmp(before.stage,"secure")){Serial.println(F("ERR NOT_AUTHORIZED"));return;}
    ZigDevice::reportReadings();
  }else if(arg&&!strcmp(input,"ZRESUME")){
    uint8_t addr[2];
    if(strlen(arg)!=4||!hexLE(arg,addr,2)){Serial.println(F("ERR ARG"));return;}
    const uint16_t address=addr[0]|(uint16_t(addr[1])<<8);
    if(!ZigDevice::canResumeJoin(address)){Serial.println(F("ERR RESUME"));return;}
    ZigDevice::resumeJoin(address);
  }else if(arg&&!strcmp(input,"ZCANCEL")){
    uint8_t addr[2];
    if(strlen(arg)!=4||!hexLE(arg,addr,2)){Serial.println(F("ERR ARG"));return;}
    if(!ZigDevice::cancelJoin(addr[0]|(uint16_t(addr[1])<<8))){
      Serial.println(F("ERR CANCEL"));return;
    }
  }else if(!arg&&!strcmp(input,"ZPOLL"))ZigDevice::poll();
  else if(!arg&&!strcmp(input,"ZLEAVE"))ZigDevice::forget();
  else if(arg||strcmp(input,"ZSTATUS")){Serial.println(F("ERR ARG"));return;}
  const auto& s=ZigDevice::status();
  Serial.printf_P(PSTR("ZSTATE stage=%s ch=%u pan=%04X ext="),s.stage,s.channel,s.pan);
  printId(s.ext);Serial.printf_P(PSTR(" addr=%04X eui="),s.address);printId(s.eui);
  Serial.printf_P(PSTR(" saved=%u polls=%u rx=%u reads=%u reason=%s sent=%u acks=%u pending=%u replies=%u bad=%u busy=%u available=%u"),
    s.saved,s.polls,s.rx,s.reads,s.reason,s.sent,s.acks,s.pending,s.replies,s.bad,s.busy,s.available);
  Serial.printf_P(PSTR(" parent=%04X scans=%u requests=%u beacons=%u matches=%u"),s.parent,s.scans,s.requests,s.beacons,s.matches);
  const auto& t=s.transport;
  Serial.printf_P(PSTR(" data=%u repeat=%u secured=%u format=%u authfail=%u mismatch=%u"),
    unsigned(t.data),unsigned(t.repeat),unsigned(t.secured),unsigned(t.format),unsigned(t.authfail),unsigned(t.mismatch));
  Serial.printf_P(PSTR(" role=%s running=%u children=%u capacity=%u queued=%u neighbors=%u routes=%u forwarded=%u dropped=%u duplicates=%u windows=%u permit=%u"),
    s.router?"ROUTER":"END",s.running,s.children,s.capacity,s.queued,s.neighbors,s.routes,s.forwarded,s.dropped,s.duplicates,s.windows,s.permit);
  Serial.printf_P(PSTR(" joinDirect=%u joinVia=%u joinReject=%u joinDrop=%u joinReq=%u joinVerify=%u"),
    s.join.direct,s.join.via,s.join.rejected,s.join.overflow,s.join.requests,s.join.verifies);
  Serial.printf_P(PSTR(" joinTc=%u joinAck=%u joinAnn=%u"),
    s.join.tc,s.join.acks,s.join.announcements);
  Serial.printf_P(PSTR(" joinRetry=%u joinAssoc=%u joinVRetry=%u"),
    unsigned(s.join.retry),unsigned(s.join.reassociated),unsigned(s.join.verifyRetried));
  if(s.router)Serial.printf_P(PSTR(" lqiReq=%u lqiAck=%u rtgReq=%u rtgAck=%u childUp=%u childDown=%u childMiss=%u"),
    s.lqiReq,s.lqiAck,s.rtgReq,s.rtgAck,s.childUp,s.childDown,s.childMiss);
  if(s.router)Serial.printf_P(PSTR(" bReq=%lu bTx=%lu bBusy=%lu bHeld=%lu bLater=%lu"),
    (unsigned long)s.beaconHeard,(unsigned long)s.beaconSent,(unsigned long)s.beaconBusy,
    (unsigned long)s.beaconHeld,(unsigned long)s.beaconDeferred);
  Serial.printf_P(PSTR(" temp=%d rh=%u reports=%u mv=%u battery=%u auto=%u pollMs=%u reportSec=%u gain=%u\n"),
    int(s.readings.temp),unsigned(s.readings.rh),unsigned(s.reports),unsigned(s.readings.mv),s.readings.battery(),
    s.automatic,unsigned(s.pollMs),unsigned(s.reportSec),R::gain());
  Serial.print(F("OK "));Serial.println(input);
}
static void dispatch(){
  input[pos]=0;
  char* arg=strchr(input,' ');
  if(arg)*arg++=0;
  if(!strcmp(input,"STATUS")&&!arg){status();return;}
  if(input[0]=='Z'){zig(arg);return;}
  const auto& role=ZigDevice::status();
  if((role.running||role.epActive)&&strcmp(input,"HELP")){Serial.println(F("ERR RUNNING"));return;}
  long n=0;
  if(arg){
    char* end;
    n=strtol(arg,&end,10);
    if(!*arg||*end||n<(!strcmp(input,"TRIM")?-100:-1)||n>5000){Serial.println(F("ERR ARG"));return;}
  }
  const bool hasArg=!strcmp(input,"TRIM")||!strcmp(input,"FILTER")||!strcmp(input,"CENTER")||!strcmp(input,"STREAM")||!strcmp(input,"RESPOND")||!strcmp(input,"RELIABLE")||!strcmp(input,"LPING")||!strcmp(input,"TXMAX")||!strcmp(input,"LONG")||
      captureVerb(input)||!strcmp(input,"GAIN")||!strcmp(input,"CH")||!strcmp(input,"POL")||
      !strcmp(input,"TX")||!strcmp(input,"PING")||!strcmp(input,"LISTEN")||!strcmp(input,"CAP");
  if(!R::halfClockAvailable()&&((!strcmp(input,"CAP")&&n==20)||!strcmp(input,"LISTEN"))){
    Serial.println(F("ERR HALF_CLOCK_DISABLED_AFTER_BOOST_USE_CAP_40_OR_LONG"));
    return;
  }
  if(bool(arg)!=hasArg||!run(input,int(n)))Serial.println(F("ERR COMMAND_OR_RADIO"));
  else{Serial.print(F("OK "));Serial.println(input);}
}
static void poll(){
  while(Serial.available()){
    char c=Serial.read();
    if(c=='\n'){
      if(overflow)Serial.println(F("ERR INVALID_LINE"));
      else if(pos)dispatch();
      overflow=false;pos=0;
    }else if(c!='\r'){
      if(c<32||c>126||pos>=sizeof(input)-1)overflow=true;
      else input[pos++]=c;
    }
  }
  if(ZigDevice::needsService()){
    // Finish the entire response before switching the peripheral clock.
    Serial.flush();
    if(!Serial.available())ZigDevice::service();
  }
  yield();
}
}
