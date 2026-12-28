// SPDX-License-Identifier: GPL-3.0-or-later
// Inside wb on the master. Only rcpSend runs with interrupts masked.
// Service one bounded radio window at a time, keeping the same SPI session.
static_assert(wireStart+wireBytes/4<=dataBase && dataBase+4256<=WORDS,"RCP waveform bounds");
static_assert((signature&0x10000u)==0,"reserved pending bit");
static unsigned rcpId,rcpWindow,rcpEpoch,rcpReset,rcpMissed,rcpOverflow;
static uint32_t retryAfter;
static bool rcpPriority;
static bool reusePeer;
static ziglink::mac::SessionClock diagClock;
// Only after the slave's normal report has been received and validated.
// No retries on the diagnostic link and no dependency on the serial reader.
static void rcpPostStats(unsigned index,unsigned tag){
  static zoh::Snapshot snap;
  static uint16_t generation;
  const unsigned part=index%zoh::diagPeriod;
  if(part>=zoh::diagParts||!GPIP(4))return;
  if(!part){
    snap={zoh::meter,ESP.getFreeHeap(),diagClock.ms,unsigned(zoh::saved)|(zoh::lastLqi<<8)};
    ++generation;
  }
  zoh::Slice s{};
  s.tag=zoh::diagTag(tag,part);
  s.generation=generation;
  memcpy(s.data,reinterpret_cast<const uint8_t*>(&snap)+part*sizeof(s.data),sizeof(s.data));
  s.crc=Radio154::fcs(reinterpret_cast<const uint8_t*>(&s),30);
  uint32_t a[9]={2};
  memcpy(reinterpret_cast<uint8_t*>(a)+2,&s,sizeof s);
  for(unsigned k=0;k<9;++k)wr(0x60000140u+4*k,a[k]);
  shift(34);
}

// Unslotted CSMA-CA. A unit backoff period is 20 symbols (320 us).
// A scheduled attempt must never block service of D2 or SPI.
static inline __attribute__((always_inline)) void rcpBackoff(){
  auto& j=zoh::job;
  j.seed^=j.seed<<13;j.seed^=j.seed>>17;j.seed^=j.seed<<5;
  const unsigned be=j.nb<2?3+j.nb:5;
  // macMaxCSMABackoffs limits retries after busy CCA. The initial
  // random backoff is still required when this limit is zero.
  const unsigned slots=j.cca?(j.seed&((1u<<be)-1)):0;
  j.due=now()+slots*320u*320u;
}
static bool IRAM_ATTR __attribute__((noinline,optimize("O2"))) rcpSend(Boost& b,Radio& r){
  auto& j=zoh::job;
  if(!j.attempted){
    j.attempted=true;rcpBackoff();return true;
  }
  if(j.waiting){
    j.waiting=false;
    if(j.acked||j.tries>j.budget){j.finished=true;return true;}
    j.nb=0;rcpBackoff();return true;
  }
  bool busy=false;
  if(j.cca&&!dataClear(busy))return false;
  if(GPIP(4)){rcpBackoff();return true;}
  if(busy){
    if(j.nb>=j.limit){j.busy=j.finished=true;return true;}
    ++j.nb;++zoh::meter.backoff;rcpBackoff();return true;
  }
  if(!b.profile()||sdm()!=sessionWord||!r.tx()||ir(119,0,9)!=txScale||ioBad)return false;
  if(GPIP(4)){rcpBackoff();return r.receive();}
  GP16O=1;
  unsigned late=0;
  const unsigned at=now()+600;
  if(!send(j.pairs,at,160,&late,ram.packed+dataBase)){GP16O=0;return false;}
  j.end=at+j.pairs*160u;
  const bool listening=r.receive();
  while(now()-j.end<52u*320u){}
  GP16O=0;
  if(j.tries++)++zoh::meter.retry;
  j.sent=true;
  j.waiting=j.frame[0]&32;
  j.finished=!j.waiting;
  // Allow the ACK to finish and the receiver to deliver its SPI record.
  j.due=j.end+1100u*320u;
  return listening;
}
static void rcpFinish(){
  auto& j=zoh::job;
  if(!j.active)return;
  uint8_t status=0;
  if(j.sent)++zoh::meter.tx;
  if(j.failed)status=1;
  else if(j.busy){status=18;++zoh::meter.busy;}
  else if(!j.sent)status=1;
  else{
    if(j.frame[0]&32){
      if(j.acked){++zoh::meter.txAck;if(j.tries>1)++zoh::meter.recovered;}
      else{++zoh::meter.noAck;status=17;}
    }
  }
  j.active=false;
  if(j.reset==zoh::resetCount)zoh::txDone(j.tid,status,j.pending);
}
static bool rcpRelevant(const uint8_t* d,unsigned n){
  if(n<5||(d[0]&7)==2)return false;
  const auto& j=zoh::job;
  if(j.sent && n==j.len && !memcmp(d,j.frame,n))return false;
  const unsigned dst=d[1]&12;
  if(dst==0)return (d[0]&7)==0 && n>=9 && (d[3]|(d[4]<<8))==zoh::pan;
  if(n<9)return false;
  const unsigned pan=d[3]|(d[4]<<8);
  if(pan!=zoh::pan && pan!=0xffff)return false;
  if(dst==8){
    unsigned addr=d[5]|(d[6]<<8);
    return addr==zoh::shortAddr||addr==0xffff;
  }
  return dst==12 && n>=15 && !memcmp(d+5,zoh::eui,8);
}
// Only deduplicate byte-identical unicast frames that requested an ACK.
// The slave ACKs every valid copy independently, including a retransmission.
struct Recent { uint32_t at;uint8_t n,d[127]; };
static Recent recent[6];
static unsigned recentIndex;
static bool rcpDuplicate(const uint8_t* p,unsigned n){
  if(n<9 || !(p[0]&32) || (p[1]&1) || (p[1]&192)<128 ||
     (p[1]&12)<8 || ((p[1]&12)==8 && p[5]==255 && p[6]==255))return false;
  const unsigned t=millis();
  for(const auto& a:recent)
    if(a.n==n && t-a.at<200 && !memcmp(p,a.d,n))return true;
  auto& a=recent[recentIndex++%6];
  a.n=n;a.at=t;memcpy(a.d,p,n);
  return false;
}
static void rcpDeliver(){
  uint8_t d[134];
  while(bridge.tail<bridge.head){
    unsigned n=serialRing()[(bridge.tail+2)&(wireBytes-1)]&127u;
    if(n<2||n+7>bridge.head-bridge.tail){++zoh::meter.errors;break;}
    for(unsigned k=0;k<n+7;++k)d[k]=serialRing()[bridge.tail++&(wireBytes-1)];
    if(d[0]!=0xd3||d[1]!=0x91||liveCRC(d,n+7)){++zoh::meter.errors;continue;}
    if(!(d[2]&128u)&&rcpRelevant(d+5,n)){
      if(rcpDuplicate(d+5,n)){++zoh::meter.dup;continue;}
      ++zoh::meter.rx;
      // The quality byte follows this PSDU over SPI. RSSI remains unknown.
      const bool reply=zoh::responded;
      zoh::lastLqi=d[4];
      zoh::rx(d+5,n,-128,zoh::lastLqi);
      if(rcpPriorityCmd(d+5,n))rcpPriority=true;
      // A data unicast may immediately elicit an APS reply from the PC.
      // Give its USB packets the same nominal-clock handoff as a txDone.
      // Broadcast traffic must not add a guard to every receive window.
      zoh::responded=reply||rcpPriority||((d[5]&0x27u)==0x21u);
    }
  }
  bridge.tail=bridge.head=0;
}
static void rcpUART(){
  const unsigned n=zoh::used;
  zoh::used=0;
  for(unsigned i=0;i<n;++i)zoh::feed(zoh::input[i]);
  int budget=1024;
  while(budget-- && Serial.available())zoh::feed(Serial.read());
  if(zoh::job.active && zoh::job.reset!=zoh::resetCount)zoh::job={};
}
static void rcpStop(bool fault){
  if(zoh::connected && GPIP(4)){
    GP16O=1;
    waitPin(4,false,10000);
    delay(3);GP16O=0;
  }
  if(session)ziglink::endSession();
  GP16O=0;pinMode(5,INPUT);liveActive=trainActive=false;
  if(fault || !reusePeer){reusePeer=false;cable::idle();}
  zoh::connected=false;
  if(!reusePeer)zoh::lastLqi=0;
  if(fault){
    ++zoh::meter.errors;retryAfter=millis()+400;
    if(zoh::job.active){zoh::job.failed=true;rcpFinish();}
  }
}
static bool rcpStart(){
  if(!Radio154::ready()||!Radio154::setChannel(zoh::channel)||!Radio154::setGain(zoh::fine))return false;
  params={};
  params.tag=trainReq|(++rcpId&65535u);
  params.radio=zoh::channel|(zoh::fine<<8)|(10u<<12)|(100u<<16)|(2u<<24)|
               (1u<<27)|(1u<<28)|(1u<<29);
  params.threshold=24|(16u<<8)|(2u<<16)|(1u<<19)|((zoh::profile==2?1u:0u)<<20)|
                   (zoh::coherent<<21)|(1u<<22);
  params.first=zoh::pan|(uint32_t(zoh::shortAddr)<<16);
  memcpy(&params.count,zoh::eui,4);
  memcpy(&params.length,zoh::eui+4,4);
  params.check=params.checksum();
  if(!params.valid())return false;
  const bool reuse=reusePeer;
  reusePeer=false;
  if(!reuse && !cable::discover())return false;
  digitalWrite(5,HIGH);pinMode(5,OUTPUT);digitalWrite(5,HIGH);
  delayMicroseconds(120);
  if(!writeParams())return false;
  delay(4);
  SPI1W0=4;SPI1W1=0;
  if(!shift(5)||((SPI1W0>>8)|(SPI1W1<<24))!=params.tag)return false;
  liveActive=true;
  // TX remains available to consume UART bytes and service urgent ACKs.
  // The dedicated slave performs all receive decisions in RCP mode.
  trainActive=false;
  if(!ziglink::startSession())return false;
  limitIQ=63;
  for(unsigned v:{cx,cy,127u-cx,127u-cy})if(v<limitIQ)limitIQ=v;
  if(!scaleAck(*session,txShape)||!waitPin(4,true,250000))return false;
  memset(recent,0,sizeof recent);
  bridge={};bridge.baud=500000;liveTable=session->table;
  rcpWindow=rcpMissed=rcpOverflow=0;
  rcpEpoch=zoh::configEpoch;rcpReset=zoh::resetCount;
  zoh::connected=true;
  return true;
}
static bool rcpCurrent(){
  return zoh::phyEnabled&&zoh::streamEnabled && rcpEpoch==zoh::configEpoch &&
         rcpReset==zoh::resetCount && params.channel()==zoh::channel &&
         (params.first&65535)==zoh::pan && (params.first>>16)==zoh::shortAddr &&
         !memcmp(&params.count,zoh::eui,4)&&!memcmp(&params.length,zoh::eui+4,4);
}
static bool rcpCycle(){
  auto& j=zoh::job;
  if(j.active){
    if(j.waiting)return false;
    j.attempted=false;
    j.pairs=ziglink::mac::modulate(*session,ram.packed,j.frame,j.len,ram.packed+dataBase,WORDS-dataBase);
    if(j.pairs!=64u*(j.len+6u)||Radio154::fcs(j.frame,j.len))return false;
  }
  Serial.flush();
  if(!sessionOK()||!syncPeer())return false;
  TrainTx tx{};Boost b{};b.trackUart=true;b.rapid=params.rapid(rcpWindow);
  const unsigned sent=bridge.sent;
  // The SDK may have moved a prefix into its software ring since rcpUART().
  // Freeze its RX interrupt and append that prefix before liveWriteByte()
  // polls the hardware FIFO. Feed HDLC only after returning to normal speed.
  const uint32_t irq=U0IE;
  U0IE=0;
  const int prefix=Serial.read(zoh::input+zoh::used,sizeof(zoh::input)-zoh::used);
  if(prefix>0)zoh::used+=unsigned(prefix);
  bool ok=trainTX(*session,b,tx);
  U0IE=irq;
  sessionTime.advance(T2V,b.fastTicks);
  diagClock.advance(T2V,b.fastTicks);
  if(!ok||!waitPin(4,true,30000))return false;
  Stats report{};
  bool valid=false;
  for(unsigned k=0;k<4&&!valid;++k){
    delayMicroseconds(40);
    valid=block(3,0,&report)&&report.check==report.checksum()&&
          report.tag==(trainReply|((rcpId+rcpWindow)&65535u)) && report.seen==bridge.frames;
  }
  if(!valid)return false;
  ++rcpWindow;
  auto& m=zoh::meter;
  // Carry fractional milliseconds between windows without changing the wire format.
  const unsigned listenUs=report.listen+zoh::listenRemainderUs;
  ++m.windows;m.listenMs+=listenUs/1000u;
  zoh::listenRemainderUs=listenUs%1000u;
  m.acks+=bridge.sent-sent;m.slips+=report.errors>>24;
  m.errors+=tx.fail+(report.echoCycles>>8)-rcpMissed;
  m.drops+=report.quality-rcpOverflow;
  rcpMissed=report.echoCycles>>8;rcpOverflow=report.quality;
  // ZOH arms its APS transaction after resolving the Spinel send. A peer
  // may already have answered over the air within this same RX window.
  // Complete the MAC transaction before forwarding those buffered frames.
  if(j.active&&j.finished){
    rcpFinish();
    if(bridge.head!=bridge.tail){Serial.flush();delayMicroseconds(1800);}
  }
  rcpDeliver();
  rcpPostStats(rcpWindow-1,report.tag);
  return true;
}
static void rcpSetup(){
  diagClock={T2V,uint32_t(millis()),0};
  Serial.setRxBufferSize(1024);Serial.begin(500000);Serial.setDebugOutput(false);
  Radio154::begin();cable::idle();
  uint8_t mac[6]={};wifi_get_macaddr(STATION_IF,mac);
  uint8_t id[]={mac[5],mac[4],mac[3],0xfe,0xff,mac[2],mac[1],mac[0]};
  memcpy(zoh::eui,id,8);zoh::begin();zoh::restore();
}
static void rcpLoop(){
  rcpUART();
  // Finish the previous response at the nominal clock. A USB write may
  // span several driver packets. Never put the tail ahead of a buffered
  // prefix when handing off from the SDK UART to the polling loop.
  if(zoh::responded && zoh::connected){
    zoh::responded=false;
    Serial.flush();
    unsigned start=micros(),last=start;
    const unsigned guard=rcpPriority?9500u:3000u;
    rcpPriority=false;
    while(!zoh::job.active && micros()-start<14000u && micros()-last<(last==start?guard:1200u)){
      if(Serial.available()){rcpUART();last=micros();}
    }
  }
  if(zoh::connected&&(!rcpCurrent()||rcpWindow>=512)){
    reusePeer=rcpWindow>=512 && rcpCurrent();
    rcpStop(false);
    retryAfter=millis();
  }
  if(zoh::phyEnabled&&zoh::streamEnabled){
    if(!zoh::connected && int32_t(millis()-retryAfter)>=0){
      if(!rcpStart())rcpStop(true);
    }
    if(zoh::connected&&!rcpCycle())rcpStop(true);
  }else if(zoh::job.active)rcpFinish();
  if(!zoh::connected){diagClock.advance(T2V);delay(1);}
  yield();
}
