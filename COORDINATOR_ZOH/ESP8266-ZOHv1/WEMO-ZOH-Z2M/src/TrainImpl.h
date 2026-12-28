// SPDX-License-Identifier: GPL-3.0-or-later
// Included in the staged Radio154 translation unit, in namespace wb.
// Fast clock only in bounded windows. Both sides return to the SDK between windows.
static bool sessionOK(){
  return session && ram.raw[LONG_N]==0x16487531 && nominal() && canCapture() &&
    wifi_get_opmode()==STATION_MODE && wifi_station_get_connect_status()==STATION_IDLE &&
    sdm()==sessionWord;
}
static bool waitPin(unsigned pin,bool state,unsigned us){
  const unsigned start=now();
  while(bool(GPIP(pin))!=state){
    const unsigned elapsed=now()-start;
    if(elapsed>us*160u)return false;
    if(elapsed>160000)yield();
  }
  return true;
}
// Diagnostics run after returning to the stock clock, never in the RX loop.
static void showClockFailure(const Boost& b){
  Serial.printf("QUAL quick=%u pre=%u short=%u long=%u diff=%u post=%u bus=%u/%u/%u/%u/%u\n",
    b.rapid,b.pre.cpuKHz(),b.shortWin.cpuKHz(),b.longWin.cpuKHz(),b.diff.cpuKHz(),b.post.cpuKHz(),
    b.pre.busKHz(),b.shortWin.busKHz(),b.longWin.busKHz(),b.diff.busKHz(),b.post.busKHz());
}
#if MASTER
#include "LiveTx.h"
static int trimKhz=0;
static unsigned filterMode=26,cut=24;
static unsigned coarseMode=2,pathMode=1;
static unsigned rapidMode=1,phaseMode=0,sampleWidth=16;
static unsigned trackMode=2;
#if COHERENT_TX
static unsigned coherentRequest=0;
#endif
static void setTrack(const char* line){
  if(line[0]<'0'||line[0]>'3'||line[1]){Serial.println("ERR TRACK");return;}
  trackMode=line[0]-'0';
  Serial.printf("TRACK mode=%u\n",trackMode);
}
static void setTiming(const char* line){
  unsigned quick,phase,width;char extra;
  int n=sscanf(line,"%u %u %u %c",&quick,&phase,&width,&extra);
  if(n!=3||quick>1||phase>3||width<8||width>18){
    Serial.println("ERR TIMING");return;
  }
  rapidMode=quick;phaseMode=phase;sampleWidth=width;
  Serial.printf("TIMING quick=%u phase=%u width=%u\n",rapidMode,phaseMode,sampleWidth);
}
static void setRf(const char* line){
  unsigned coarse,path;char extra;
  if(sscanf(line,"%u %u %c",&coarse,&path,&extra)!=2||coarse>6||path>2){
    Serial.println("ERR RF");return;
  }
  coarseMode=coarse;pathMode=path;
  Serial.printf("RF coarse=%u path=%u\n",coarse,path);
}
static void tuneTrain(const char* line){
  int trim;unsigned f,c;char extra;
  if(sscanf(line,"%d %u %u %c",&trim,&f,&c,&extra)!=3 || trim<-100 || trim>100 ||
     f>31 || c<20 || c>32){Serial.println("ERR TUNE");return;}
  filterMode=f;trimKhz=trim;cut=c;
  Serial.printf("TUNE trim=%d filter=%u threshold=%u\n",trim,f,c);
}
static bool writeParams(){
  uint32_t a[9]={2};
  memcpy(reinterpret_cast<uint8_t*>(a)+2,&params,sizeof params);
  for(unsigned j=0;j<9;++j)wr(0x60000140u+4*j,a[j]);
  return shift(34);
}
static_assert(1024+sizeof(StreamState)/4<=slotsBase,"secondary frame bank");
static unsigned diversity=1,localBank,secondGain=2;
static unsigned autoZero=1;
static void setZero(const char* p){
  if(p[0]<'0'||p[0]>'3'||p[1]){Serial.println("ERR ZERO2");return;}
  autoZero=p[0]-'0';Serial.printf("ZERO2 mode=%u\n",autoZero);
}
static void setSecondGain(const char* p){
  if(p[0]<'0'||p[0]>'7'||p[1]){Serial.println("ERR GAIN2");return;}
  secondGain=p[0]-'0';Serial.printf("GAIN2 gain=%u\n",secondGain);
}
static void setDiversity(const char* p){
  if((p[0]!='0'&&p[0]!='1')||p[1]){Serial.println("ERR DIVERSITY");return;}
  diversity=p[0]-'0';
  Serial.printf("DIVERSITY mode=%u\n",diversity);
}
struct TrainTx {
  unsigned sent,fail,readMax,readyMax,lateMax,apwr;
  unsigned second,rescue,slip2,crc2,bad2,preempt,sync2;
  unsigned calibrated,shift,zeroAt;
  unsigned delayed,shift2;
  int firstI,firstQ;
  bool dirty,pendingZero;
};
// A TX/RX transition can move the estimator baseline. Take the median
// of three 32-sample means between searches, with a D2 check before
// every conversion. Never interrupt a PSDU or postpone the SPI reader.
static bool IRAM_ATTR __attribute__((noinline,optimize("O2")))
recenter(StreamState& s,TrainTx& t,unsigned base,bool delayed){
  using namespace estbench;
  int axes[2][3];
  for(unsigned block=0;block<3;++block){
    int si=0,sq=0;
    for(unsigned j=0;j<32;++j){
      if(GPIP(4))return true;
      wr(ctl,base|2u);
      if(!waitLevel(true,now())){wr(ctl,base);return false;}
      si+=int16_t(rd(sumI)>>6);sq+=int16_t(rd(sumQ)>>6);
      wr(ctl,base);
      if(!waitLevel(false,now()))return false;
    }
    axes[0][block]=si*2;
    axes[1][block]=sq*2;
  }
  for(unsigned axis=0;axis<2;++axis){
    int a=axes[axis][0],b=axes[axis][1],c=axes[axis][2];
    int lo=a<b?a:b,hi=a>b?a:b;
    int mid=c<lo?lo:c>hi?hi:c;
    int& current=axis?s.dcQ:s.dcI;
    // Compare the two measured medians even when TrackDC ran between them.
    const int previous=delayed?(axis?t.firstQ:t.firstI):current;
    unsigned delta=unsigned(mid>previous?mid-previous:previous-mid);
    unsigned& peak=delayed?t.shift2:t.shift;
    if(delta>peak)peak=delta;
    current=mid;
  }
  if(delayed)++t.delayed;
  else ++t.calibrated;
  t.pendingZero=autoZero==3&&!delayed;
  if(t.pendingZero){t.firstI=s.dcI;t.firstQ=s.dcQ;}
  // 1200 chips are 600 us. Only bound SFD search, never a locked PSDU.
  s.limit=t.pendingZero?1200u:10000u;
  t.dirty=false;t.zeroAt=now();
  return true;
}
static bool IRAM_ATTR __attribute__((noinline,optimize("O2")))
startSecond(StreamState& s,unsigned base){
  using namespace estbench;
  wr(ctl,base);
  if(!waitLevel(false,now())||(rd(ctl)&~DONE)!=base)return false;
  wr(ctl,base|2u);
  bool ok=waitLevel(true,now());
  wr(ctl,base);
  s.dcI=s.dcQ=0;
  if(!ok||!waitLevel(false,now())||!centerStream(s,base))return false;
  s.padding[0]=params.cut();
  s.tracking=params.filter()&Radio154::TrackDC;
  s.limitBursts=params.filter()&Radio154::LimitBursts;
  s.dcI*=64;s.dcQ*=64;
  s.limit=10000;
  return true;
}
// A rising D2 can stop a bogus PHR even during the payload. While in
// boost no ISR runs. Clear only our pin and check its level before seek.
static unsigned IRAM_ATTR __attribute__((noinline,optimize("O2")))
secondListen(StreamState& s,TrainTx& t,unsigned base,unsigned& stamp){
  GPIEC=1u<<4;
  if(GPIP(4))return 0;
  unsigned code=stream154(&s,base,estbench::ctl);
  if(code==6){++t.preempt;stamp=s.end;return 0;}
  if(s.late>=160){++t.slip2;return 0;}
  if(!code)return 0;
  ++t.sync2;
  if(code==4){++t.crc2;return 0;}
  if(code!=5||s.buf[1]<2||s.buf[1]>127||s.symbols!=2*(s.buf[1]+1u)||
     s.padding[55]+64u>=128u||s.end-s.phr-s.padding[55]!=s.symbols*32*160||s.crc){
    ++t.bad2;return 0;
  }
  const uint8_t* d=s.buf+2;
  if(liveActive){
    ++bridge.second;
    // The slave posts the first data block directly, except when it
    // first announces an ACK at end + edgeUs. Prioritize either event.
    while(!GPIP(4)&&now()-s.end<(edgeUs+12)*320u){}
    if(GPIP(4))return 0;
    storeFrame(d,s.buf[1],0);
    if(!liveRecord()){++bridge.bad;return 0;}
    ++bridge.extra;
    return labAck(d,s.buf[1])?1:0;
  }
  unsigned bit=trainMatch(d,s.buf[1]);
  if(!bit||(t.second&bit))return 0;
  storeFrame(d,s.buf[1],(d[2]-params.first)&255u);
  t.second|=bit;
  if(!(d[0]&32)||(t.sent&bit))return 0;
  // RX has priority. A local-only response uses the measured local
  // end of the PSDU, independently of the time spent awaiting D2.
  while(!GPIP(4)&&now()-s.end<(edgeUs+12)*320u){}
  return GPIP(4)?0:bit;
}
#if ZOH_RCP
static bool IRAM_ATTR rcpSend(Boost& b,Radio& r);
#endif
static bool IRAM_ATTR __attribute__((noinline,optimize("O2")))
trainTX(StreamState& s,Boost& b,TrainTx& t){
  using namespace estbench;
  const unsigned ps=xt_rsil(15);
  Radio r;r.open();
  const unsigned saved=rd(ctl)&~DONE,gpio=GPC(4);
  const unsigned base=(saved&0x7ffa0001u)|1u|((params.width()-1u)<<2);
  bool ok=b.enter()&&sdm()==sessionWord&&r.receive();
  if(ok&&trainActive){
    GPC(4)=(gpio&~(7u<<GPCI))|(1u<<GPCI);
    ok=startSecond(s,base);
  }
  if(ok&&liveActive&&bridge.baud==1500000)U0D=107;
  SPI1CLK=(15u<<12)|(7u<<6)|15u;
  const unsigned start=now();
  t.zeroAt=start;
  const unsigned limit=(params.duration()+12500u)*320u;
  if(liveActive){bridge.refill=start;bridge.budget=24;bridge.expect2=false;}
  while(ok && now()-start<limit){
#if ZOH_RCP
    if(zoh::job.active && !zoh::job.finished && !bridge.held && !bridge.part &&
       !GPIP(4) && now()-start>1300u*320u &&
       // RX may shorten a quiet window on its own. Keep the full
       // PSDU + ACK margin against that earlier response deadline.
       (zoh::job.waiting || now()-start<(rcpResponseUs-7000u)*320u) &&
       (!zoh::job.attempted || zoh::job.acked || int32_t(now()-zoh::job.due)>=0)){
      ok=rcpSend(b,r);
      continue;
    }
#endif
    if(liveActive&&bridge.held){
      if(!GPIP(4)){GP16O=0;bridge.held=false;}
      liveWriteByte();
      continue;
    }
    unsigned local=0,stamp=0;
    // Keep SPI handshakes and USB pacing ahead of the secondary path.
    // Stop new secondary searches early enough for a full PSDU and ACK.
    if(trainActive&&(!liveActive||(!bridge.part&&bridge.head==bridge.tail))&&
       !GPIP(4)&&now()-start<(params.duration()-11000u)*320u){
      // A new TX supersedes a pending follow-up. An interrupted calibration
      // leaves both flags untouched so D2 is always serviced first.
      const bool delayed=t.pendingZero&&!t.dirty&&now()-t.zeroAt>=600u*320u;
      if((autoZero&&t.dirty)||delayed||(autoZero==2&&now()-t.zeroAt>20000u*320u)){
        if(!recenter(s,t,base,delayed)){ok=false;break;}
      }
      local=secondListen(s,t,base,stamp);
    }
    if(!local&&!GPIP(4)){
      if(liveActive)liveWriteByte();
      continue;
    }
    const unsigned edge=local?s.end+edgeUs*320u:(stamp?stamp:now());
    unsigned status;
    if(local){
      const unsigned dsn=s.buf[4];
      status=signature|((255u-dsn)<<8)|dsn;
    }else{
      SPI1W0=4;SPI1W1=0;
      if(!shift(5)){ok=false;break;}
      status=(SPI1W0>>8)|(SPI1W1<<24);
    }
    if((status&0xffff0000u)==trainEnd)break;
    if(liveActive&&(status&0xff000000u)==liveBlock){
      if(!livePull(status)){++bridge.bad;ok=false;}
      continue;
    }
    bool pending=false;
#if ZOH_RCP
    pending=(status>>16)&1u;
    status&=~0x10000u;
#endif
    const unsigned seq=status&255,idx=(seq-params.first)&255;
    const unsigned cost=now()-edge;
    if(!local&&cost>t.readMax)t.readMax=cost;
    if(status!=(signature|((255u-seq)<<8)|seq) ||
       (!liveActive&&(idx>=params.count || (t.sent&(1u<<idx))))){
      ++t.fail;
      while(GPIP(4)&&now()-edge<200u*320u){}
      if(GPIP(4))break;
      continue;
    }
    s.buf[4]=seq;
    buildAck(s,pending);
    if(!local)GP16O=1;
    ok=(!trainActive||waitLevel(false,now()))&&b.profile()&&sdm()==sessionWord&&r.tx();
    if(ok){
      t.apwr=ir(119,0,9);
      ok=!ioBad&&t.apwr==txScale;
    }
    const unsigned readyTime=now()-edge;
    if(readyTime>t.readyMax)t.readyMax=readyTime;
    const unsigned budget=(192-edgeUs)*320u-ackLead;
    unsigned late=0;
    if(ok&&readyTime+600<budget){
      ok=send(704,edge+budget,160,&late);
      if(ok){
        if(liveActive){
          ++bridge.sent;
          if(local){
            ++bridge.rescued;bridge.expect2=true;
            bridge.rescueTime=s.end;bridge.rescueSeq=seq;
          }
        }
        else t.sent|=1u<<idx;
        if(local)t.rescue|=local;
      }
      if(late>t.lateMax)t.lateMax=late;
    }else ++t.fail;
    GP16O=0;
    if(ok)ok=r.receive();
    t.dirty=true;
  }
  GP16O=0;SPI1CLK=0x70c7;
  if(trainActive){
    GPC(4)=gpio;
    GPIEC=1u<<4;
    wr(ctl,base);
    if(!waitLevel(false,now()))ok=false;
    wr(ctl,saved);
    if((rd(ctl)&~DONE)!=saved)ok=false;
  }
  if(liveActive&&ok)ok=liveFlush();
  if(!b.leave())safe=false;
  if(!r.close()||!nominal())safe=false;
  xt_wsr_ps(ps);
  return ok&&safe&&!ioBad;
}
static bool syncPeer(){
  GP16O=1;
  const bool ok=waitPin(4,false,15000);
  GP16O=0;
  return ok;
}
static void fetchFrame(const char* line){
  unsigned index;char extra;
  if(sscanf(line,"%u %c",&index,&extra)!=1 || index>=32 || !(readable&(1u<<index))){
    Serial.println("ERR EMPTY");return;
  }
  uint8_t data[128]={};
  bool valid=false;
  if(localBank&(1u<<index)){
    memcpy(data,ram.packed+slotsBase+index*slotWords,128);
    valid=data[0]>=12&&data[0]<=127&&(!params.length||data[0]==params.length)&&
          data[3]==uint8_t(params.first+index)&&Radio154::fcs(data+1,data[0])==0;
    if(!valid){Serial.println("ERR LOCAL");return;}
  }
  digitalWrite(5,HIGH);pinMode(5,OUTPUT);digitalWrite(5,HIGH);
  // The receiver transmits 32-byte blocks at the stock APB frequency.
  // Leave setup margin for MISO on the jumper wires. Only the short
  // status read in the ACK path runs at the higher clock during a train.
  const unsigned previous=SPI1CLK;
  SPI1CLK=(15u<<12)|(7u<<6)|15u;
  unsigned tries=valid?1:0;
  while(!valid&&tries<4){
    ++tries;
    delayMicroseconds(180);
    bool ok=waitPin(4,false,15000);
    // Read the length from the first block. Validate before using it to
    // request another block or computing the PSDU checksum.
    for(unsigned part=0;part<4&&ok;++part){
      const unsigned cmd=fetchTag|((params.tag&65535u)<<8)|(index<<2)|part;
      ok=block(2,cmd)&&waitPin(4,true,4000);
      if(ok){
        delayMicroseconds(15);
        ok=block(3,0,data+32*part)&&syncPeer();
        delayMicroseconds(140);
        if(!part && (data[0]<12||data[0]>127||(params.length&&data[0]!=params.length)))ok=false;
        if(!ok || (part+1)*32u>data[0])break;
      }
    }
    valid=ok&&data[3]==uint8_t(params.first+index)&&
          Radio154::fcs(data+1,data[0])==0;
  }
  SPI1CLK=previous;
  pinMode(5,INPUT);
  if(!valid){Serial.println("ERR FRAME");return;}
  Serial.printf("FRAME idx=%u n=%u tries=%u psdu=",index,data[0],tries);
  static const char hex[]="0123456789abcdef";
  for(unsigned k=1;k<=data[0];++k){Serial.write(hex[data[k]>>4]);Serial.write(hex[data[k]&15]);}
  Serial.println();
}
static void runTrain(const char* line,bool flow=false){
  static unsigned id;
  char extra;
  params={};readable=0;
  params.tag=trainReq|(++id&65535u);
  params.radio=Radio154::channel()|(Radio154::gain()<<8)|((filterMode&15u)<<12)|(unsigned(trimKhz+100)<<16);
  params.radio|=(filterMode&16u)<<24;
  params.radio|=(coarseMode<<24)|(unsigned(pathMode!=0)<<27);
  params.radio|=(rapidMode<<29)|(phaseMode<<30);
  params.threshold=cut|(sampleWidth<<8)|(trackMode<<16);
  if(pathMode==2)params.threshold|=1u<<20;
#if COHERENT_TX
  params.threshold|=coherentRequest<<21;
#endif
  unsigned span=330;
  if(flow){
    // 500k gives an integral UART divider both at 80 and 160 MHz APB.
    unsigned baud=500000;int used=0;
    if(sscanf(line,"%u %n",&params.windows,&used)!=1 || params.windows>100 ||
       (line[used]&&sscanf(line+used,"%u %c",&baud,&extra)!=1) ||
       (baud!=115200&&baud!=500000&&baud!=1000000&&baud!=1500000) || !fullDrive || !sdkPath){
      Serial.println("ERR LIVE");return;
    }
    params.count=32;params.threshold|=1u<<19;
    bridge={};bridge.baud=baud;span=660;
  }else{
    int end=0;
    int fields=sscanf(line,"%u %u %u %u %n",&params.first,&params.count,&params.length,&params.windows,&end);
    if(fields!=4 || (line[end] && sscanf(line+end,"%u %c",&span,&extra)!=1) || (span!=330&&span!=660)){
      Serial.println("ERR TRAIN");return;
    }
  }
  if(span==660)params.threshold|=1u<<18;
  params.check=params.checksum();
  if(!params.valid()||!Radio154::ready()){Serial.println("ERR CONFIG");return;}
  Serial.flush();
  digitalWrite(5,HIGH);pinMode(5,OUTPUT);digitalWrite(5,HIGH);
  delayMicroseconds(120);
  bool started=false;
  for(unsigned k=0;k<3&&!started;++k){
    if(!writeParams())break;
    delay(4);
    SPI1W0=4;SPI1W1=0;
    if(shift(5))started=((SPI1W0>>8)|(SPI1W1<<24))==params.tag;
    if(!started)delay(3);
  }
  liveActive=flow;
  trainActive=diversity;
  unsigned savedGain=gain;
  localBank=0;
  if(trainActive){
    static const unsigned ladder[]={0,0x40,0x60,0x70,0x78,0x7c,0x7f};
    rxCoarse=ladder[coarseMode];rxPath=pathMode?0x1fe:0x1c6;
    gain=secondGain;
  }
  bool ok=started&&ziglink::startSession();
  if(ok&&txOffsetKhz)ok=synth(frequency(),sessionWord,sessionHz,txOffsetKhz);
  if(ok){
    limitIQ=63;
    for(unsigned v:{cx,cy,127u-cx,127u-cy})if(v<limitIQ)limitIQ=v;
    ok=scaleAck(*session,txShape)&&waitPin(4,true,250000);
  }
  unsigned elapsed=0,completed=0,total=0,decoded=0,sent=0,slips=0,failures=0,off=0;
  uint64_t liveUs=0;
  bool fastPort=false,stopped=false;
  unsigned kept=0,quick=0,calibration=0;
  Stats report{};
  TrainTx tx{};
  if(ok){
    if(flow){
      liveTable=session->table;
      Serial.printf("GO id=%u windows=%u span=%u baud=%u\n",id,params.windows,span,bridge.baud);
      Serial.flush();
      if(bridge.baud!=115200){
        delay(60);
        Serial.updateBaudRate(bridge.baud==1500000?1481481:bridge.baud);
        fastPort=true;
      }
    }else{Serial.printf("GO id=%u windows=%u span=%u\n",id,params.windows,span);Serial.flush();}
    sessionTime={T2V,0,0};
  }
  for(unsigned j=0;(!params.windows||j<params.windows)&&ok;++j){
    ok=sessionOK()&&syncPeer();
    if(!ok)break;
    Boost b{};b.trackUart=true;b.rapid=params.rapid(j);
    tx={};
    ok=trainTX(*session,b,tx);
    if(!ok&&!flow&&nominal())showClockFailure(b);
    sessionTime.advance(T2V,b.fastTicks);
    yield();
    if(!ok||!waitPin(4,true,30000)){ok=false;break;}
    bool valid=false;
    for(unsigned n=0;n<4&&!valid;++n){
      delayMicroseconds(40);
      valid=block(3,0,&report)&&report.check==report.checksum()&&
        report.tag==(trainReply|((id+j)&65535u))&&
        (flow?report.seen+bridge.extra==bridge.frames:
         (!(report.seen & ~(0xffffffffu>>(32-params.count)))&&!(tx.sent & ~(report.seen|tx.rescue))));
    }
    if(!valid){ok=false;break;}
    ++completed;
    if(flow){
      liveUs+=report.listen;
      bridge.slip2+=tx.slip2;
      bridge.preempt+=tx.preempt;
      bridge.calibrated+=tx.calibrated;
      if(tx.shift>bridge.maxShift)bridge.maxShift=tx.shift;
      bridge.delayed+=tx.delayed;
      if(tx.shift2>bridge.maxShift2)bridge.maxShift2=tx.shift2;
      if(tx.readyMax>bridge.ready)bridge.ready=tx.readyMax;
      slips+=report.errors>>24;
      failures+=tx.fail;
      elapsed=sessionTime.advance(T2V);
      while(Serial.available())if(Serial.read()=='!')stopped=true;
      if(stopped)break;
      continue;
    }
    quick+=b.rapid;
    calibration+=b.pre.quartz+b.shortWin.quartz+b.longWin.quartz+b.post.quartz;
    kept|=report.seen;
    total+=report.listen;
    localBank|=tx.second;
    decoded+=__builtin_popcount(report.seen|tx.second);
    sent+=__builtin_popcount(tx.sent);
    slips+=report.errors>>24;
    failures+=tx.fail;
    elapsed=sessionTime.advance(T2V);
    if(!Serial.available())continue;
    break;
  }
  if(completed && GPIP(4)){
    // Final handshake. A long high level requests early termination.
    GP16O=1;
    if(!waitPin(4,false,20000))ok=false;
    if(completed<params.windows||stopped)delay(3);
    GP16O=0;
  }else if(completed)ok=false;
  if(!ziglink::endSession())ok=false;
  trainActive=false;rxPath=0x1c6;rxCoarse=0x60;gain=savedGain;
  localBank&=~kept;
  if(!flow&&ok&&completed==params.windows)readable=kept|localBank;
  pinMode(5,INPUT);
  liveActive=false;
  if(flow){
    ok=ok&&(stopped||completed==params.windows)&&bridge.echo==report.echo+bridge.echo2&&
       bridge.sent==report.active+bridge.rescued&&!bridge.bad;
    char lineEnd[640];
    snprintf(lineEnd,sizeof(lineEnd),"END ok=%u windows=%u queued=%u frames=%u sent=%u echo=%u overflow=%u retries=%u bad=%u slips=%u fail=%u peak=%u listen=%llu elapsed_ms=%u ready=%u wire_peak=%u data=%u mac_ack=%u commands=%u stopped=%u dual=%u gain2=%u second=%u extra=%u rescue=%u echo2=%u slip2=%u preempt=%u zero=%u centered=%u delta=%u centered2=%u delta2=%u\n",
      ok,completed,report.seen+bridge.extra,bridge.frames,bridge.sent,bridge.echo,report.quality,bridge.retries,
      bridge.bad,slips,failures+(report.echoCycles>>8),report.echoCycles&255u,liveUs,elapsed,
      bridge.ready,bridge.peak,bridge.kinds[1],bridge.kinds[2],bridge.kinds[3],stopped,
      diversity,secondGain,bridge.second,bridge.extra,bridge.rescued,bridge.echo2,bridge.slip2,bridge.preempt,
      autoZero,bridge.calibrated,bridge.maxShift,bridge.delayed,bridge.maxShift2);
    sendLiveEnd(lineEnd);
    if(fastPort)Serial.updateBaudRate(115200);
    return;
  }
  if(elapsed*1000u>total)off=elapsed*1000u-total;
  Serial.printf("DONE id=%u ok=%u windows=%u rx=%08x active=%08x sent=%08x echo=%08x decoded=%u emitted=%u slips=%u fail=%u sync=%u bad=%u crc=%u drop=%u wrong=%u late=%u spi=%u ready=%u ackgap=%u listen=%u elapsed_ms=%u off_est=%u iq=%u apwr=%d kept=%08x quick=%u cal_tx_us=%u phase=%u shape=%u track=%u cx=%u cy=%u primary=%08x second=%08x rescue=%08x slip2=%u crc2=%u bad2=%u preempt=%u sync2=%u centered=%u delta=%u zero=%u gain2=%u centered2=%u delta2=%u\n",
    id,ok,completed,report.seen|tx.second,report.active,tx.sent,report.echo,decoded,sent,slips,failures,
    report.errors&255,(report.errors>>8)&255,(report.errors>>16)&255,report.quality&255,
    (report.quality>>8)&255,tx.lateMax,tx.readMax,tx.readyMax,report.echoCycles,total,elapsed,off,
    peakIQ,tx.sent?int(tx.apwr):-1,readable,quick,calibration/26,params.correction(),txShape,trackMode,cx,cy,
    report.seen,tx.second,tx.rescue,tx.slip2,tx.crc2,tx.bad2,tx.preempt,tx.sync2,
    tx.calibrated,tx.shift,autoZero,secondGain,tx.delayed,tx.shift2);
}
#else
static bool rxSync(bool* stop=nullptr){
  GPOS=1u<<4;
  const bool ok=waitPin(5,true,300000);
#if ZOH_RCP
  if(ok && stop && params.rcp())diagAccept();
#endif
  GPOC=1u<<4;
  if(!ok)return false;
  if(waitPin(5,false,2000))return true;
  // A long high level is the master's deliberate early-stop handshake.
  // Require the line to be released as well. A stuck pin is a failure.
  if(!stop||!waitPin(5,false,6000))return false;
  *stop=true;
  return true;
}
static unsigned clipByte(unsigned n){return n<256?n:255;}
static void serveChunk(unsigned tag){
  const unsigned idx=(tag>>2)&31,part=tag&3;
  if(((tag>>8)&65535u)!=(params.tag&65535u) || !(readable&(1u<<idx)))return;
  const uint32_t* ptr=ram.packed+slotsBase+slotWords*idx+8*part;
  rearm();
  for(unsigned i=0;i<8;i++)wr(0x60000160u+4*i,ptr[i]);
  GPOS=1u<<4;
  waitPin(5,true,12000);GPOC=1u<<4;waitPin(5,false,2000);
  rearm();
}
static void receiveTrain(const Parameters& p){
  params=p;readable=0;
  liveActive=p.live();fq={};
  decisions={};
#if COHERENT_RX
  coherentMode=(p.threshold>>21)&1;
  memset(bins,0,sizeof bins);
#endif
  rearm();SPI1WS=p.tag;
  Serial.flush();
  trainActive=true;
  static const unsigned ladder[]={0,0x40,0x60,0x70,0x78,0x7c,0x7f};
  rxCoarse=ladder[p.coarse()];rxPath=p.frontE6()?0x1e6:(p.path()?0x1fe:0x1c6);
#if TRACE_IQ
  if(!liveActive && p.length==127 && p.windows==1 && p.path() && nextPath){
    rxPath=nextPath;estimatorMode=nextEstimator;
  }
  nextPath=nextEstimator=0;
  const unsigned testedPath=rxPath,testedMode=estimatorMode;
#endif
  bool ok=Radio154::setChannel(p.channel())&&Radio154::setGain(p.gain())&&ziglink::startSession();
  if(ok&&liveActive)liveTable=session->table;
  if(ok&&p.trim())ok=synth(frequency(),sessionWord,sessionHz,p.trim());
#if TRACE_FRAME
  frameSlot=32;
  ram.raw[3072]=(!liveActive&&p.length==127&&p.windows==1&&frameTarget)?2:0;
#endif
  unsigned completed=0,kept=0;
  bool stopped=false;
#if ZOH_RCP
  if(p.rcp())diagSession(p);
#endif
  if(ok){rearm();SPI1WS=trainIdle|(p.tag&65535u);ok=rxSync();}
  // One bank per train. Keep the latest valid frame for each DSN even
  // when the final window contains no traffic. ACK decisions stay local.
  memset(ram.packed+slotsBase,0,32*slotWords*sizeof(uint32_t));
  for(unsigned k=0;(!p.windows||k<p.windows)&&ok;++k){
    stats={};
    lastEnd=lastBit=echoCount=wrong=miss=0;
    Boost b{};b.trackUart=true;b.rapid=p.rapid(k);
    Radio154::StreamResult r{};
    ok=sessionOK()&&streamWindow(*session,r,false,sessionWord,b,p.duration(),true,p.filter());
#if !ZOH_RCP
    if(!ok&&nominal())showClockFailure(b);
#endif
    sessionTime.advance(T2V,b.fastTicks);
    GPOC=1u<<4;
    if(!ok)break;
    stats.tag=trainReply|((p.tag+k)&65535u);
    stats.listen=r.listenTicks/10;
    stats.errors=clipByte(r.sync)|(clipByte(r.ambiguous+r.phrBad)<<8)|
                   (clipByte(r.crcBad)<<16)|(clipByte(r.slips)<<24);
    stats.quality=clipByte(miss)|(clipByte(wrong)<<8);
    if(echoCount)stats.echoCycles=stats.echoCycles/echoCount-352u*320u;
    if(liveActive){
      stats.seen=fq.in;stats.active=fq.acks;stats.echo=fq.echo;
      stats.quality=fq.overflow>65535u?65535u:fq.overflow;
      stats.echoCycles=(fq.missed<<8)|fq.peak;
    }
    stats.check=stats.checksum();
#if ZOH_RCP
    if(p.rcp())diagWindow(k,r,b.fastTicks,stats.tag);
#endif
    kept|=stats.seen;
    uint32_t words[8];memcpy(words,&stats,sizeof words);
    rearm();
    SPI1WS=trainEnd|(p.tag&65535u);
    for(unsigned i=0;i<8;i++)wr(0x60000160u+4*i,words[i]);
    ++completed;
    yield();
    ok=rxSync(liveActive?&stopped:nullptr);
    if(stopped)break;
  }
  trainActive=false;
  rxCoarse=0x60;rxPath=0x1c6;
#if TRACE_IQ
  estimatorMode=0;
#endif
  if(!ziglink::endSession())ok=false;
#if TRACE_FRAME
  if(!ok || frameSlot>=32)frameTarget=0;
  ram.raw[3072]=0;
#endif
  if(!liveActive&&ok&&completed==params.windows)readable=kept;
  liveActive=false;
  rearm();SPI1WS=0;
#if ZOH_RCP
  diagEnd();
#elif TRACE_IQ
  Serial.printf("RXEND ok=%u windows=%u stopped=%u path=%x est=%u\n",ok,completed,stopped,testedPath,testedMode);
#elif COHERENT_RX
  Serial.printf("RXEND ok=%u windows=%u stopped=%u path=%x est=0 coherent=%u\n",ok,completed,stopped,
                p.frontE6()?0x1e6:(p.path()?0x1fe:0x1c6),coherentMode);
#else
  Serial.printf("RXEND ok=%u windows=%u stopped=%u path=%x est=0\n",ok,completed,stopped,
                p.frontE6()?0x1e6:(p.path()?0x1fe:0x1c6));
#endif
}
#endif
