// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
namespace wb {
struct StreamBatch {
  unsigned size, dropped;
  Radio154::CapturedFrame frames[64];
};
struct StreamState {
  // Keep the 256-byte prefix and the fixed IRAM assembly offsets intact.
  // The unused part lives in the borrowed IQ buffer, not static storage.
  uint32_t bits[4],tracking,limitBursts,lastWeight,lastPeak,padding[56];
  unsigned low,high,limit,first,phr,end,late,symbols,crc;
  uint8_t buf[132]; // one-based: PHR, then PSDU with FCS
  uint16_t table[256];
  int dcI,dcQ;
  uint32_t signs[32];
  uint32_t wave[2][16][16];
  uint8_t lastBit[16];
};
static_assert(offsetof(StreamState,tracking)==16&&offsetof(StreamState,limitBursts)==20&&
              offsetof(StreamState,lastWeight)==24&&offsetof(StreamState,lastPeak)==28&&
              offsetof(StreamState,low)==256&&offsetof(StreamState,buf)==292&&
              offsetof(StreamState,table)==424&&offsetof(StreamState,dcI)==936&&
              offsetof(StreamState,dcQ)==940&&offsetof(StreamState,signs)==944,"stream154 assembler offsets");
static_assert(1024+sizeof(StreamState)/4<LONG_N,"stream workspace");
struct MonitorSpace { StreamState state; StreamBatch batch; };
static_assert(1024*4+sizeof(MonitorSpace)<=LONG_N*4,"stream queue overflow");
extern "C" unsigned stream154(StreamState*,unsigned,unsigned);

// Estimate the zero level with the receiver already set to the current gain,
// channel, integration width and clock. A short burst can spoil two blocks
// without pulling either axis outside the three remaining block means.
static bool IRAM_ATTR __attribute__((noinline,optimize("O2")))
centerStream(StreamState& s,unsigned base){
  using namespace estbench;
  int axisI[5],axisQ[5];
  for(int j=0;j<5;++j){
    int si=0,sq=0;
    for(int k=0;k<64;++k){
      wr(ctl,base|2u);
      if(!waitLevel(true,now())){wr(ctl,base);return false;}
      si+=int16_t(rd(sumI)>>6);
      sq+=int16_t(rd(sumQ)>>6);
      wr(ctl,base);
      if(!waitLevel(false,now()))return false;
    }
    int i=(si+32)>>6,q=(sq+32)>>6;
    int a=j,b=j;
    while(a&&axisI[a-1]>i){axisI[a]=axisI[a-1];--a;}
    while(b&&axisQ[b-1]>q){axisQ[b]=axisQ[b-1];--b;}
    axisI[a]=i;axisQ[b]=q;
  }
  s.dcI=axisI[2];s.dcQ=axisQ[2];
  return true;
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Integer coefficients in RAM before disabling the flash cache.
// Frequency step 2 MHz / 128. Remove the alternating quadrature first.
static void initCoherent(StreamState& s){
  static_assert(3072+9*64<=LONG_N && offsetof(StreamState,signs)+64==1008,"coherent ABI");
  if(!trainActive||!coherentMode)return;
  s.signs[16]|=(1u<<16);
  static const int16_t sine[128]={
    0,1608,3212,4808,6393,7962,9512,11039,12539,14010,15446,16846,18204,19519,20787,22005,
    23170,24279,25329,26319,27245,28105,28898,29621,30273,30852,31356,31785,32137,32412,32609,32728,
    32767,32728,32609,32412,32137,31785,31356,30852,30273,29621,28898,28105,27245,26319,25329,24279,
    23170,22005,20787,19519,18204,16846,15446,14010,12539,11039,9512,7962,6393,4808,3212,1608,
    0,-1608,-3212,-4808,-6393,-7962,-9512,-11039,-12539,-14010,-15446,-16846,-18204,-19519,-20787,-22005,
    -23170,-24279,-25329,-26319,-27245,-28105,-28898,-29621,-30273,-30852,-31356,-31785,-32137,-32412,-32609,-32728,
    -32767,-32728,-32609,-32412,-32137,-31785,-31356,-30852,-30273,-29621,-28898,-28105,-27245,-26319,-25329,-24279,
    -23170,-22005,-20787,-19519,-18204,-16846,-15446,-14010,-12539,-11039,-9512,-7962,-6393,-4808,-3212,-1608
  };
  constexpr unsigned pn=0xd9c3522eu;
  uint32_t* p=ram.packed+3072;
  for(int f=-4;f<=4;++f)for(int k=0;k<32;++k){
    unsigned angle=unsigned(-f*k-32*(k&1))&127;
    *p++=uint16_t(sine[(angle+32)&127])|(uint32_t(uint16_t(sine[angle]))<<16);
    unsigned mask=0;
    for(unsigned code=0;code<8;++code)mask|=((pn>>(31-((k-4*code)&31)))&1u)<<code;
    *p++=mask;
  }
}

static void initStream(StreamState& s,bool respond){ initPhase(s.padding+1); static_assert(offsetof(StreamState,padding)+51*4==236,"phase table"); initCorrection(reinterpret_cast<int8_t*>(s.padding+51), trainActive?params.correction():0);
  for(unsigned k=0;k<32;++k){
    unsigned m=0;
    for(unsigned j=0;j<16;++j)
      if(phy154::estimator::transitions(j)&(1u<<(31-k)))m|=1u<<j;
    s.signs[k]=m;
  }
  // Optional RX clock tracking. The first 16 bits of signs[k] retain
  // the complete original DSSS sign table. The two high bytes contain
  // the 4-chip selector and the signed correction, respectively.
  static_assert(offsetof(StreamState,padding)+49*4==228 &&
                offsetof(StreamState,padding)+55*4==252 &&
                offsetof(StreamState,signs)==944,"RX tracker ABI");
  {
    const unsigned mode=trainActive ? ((params.threshold>>16)&3u) : 0u;
    // The lower 16 bits remain the original DSSS signs. The upper
    // halves configure two independent receiver treatments for TRAIN.
    const unsigned option=trainActive ? decisionMode : 0u;
    s.signs[17]|=(option&1u)<<16;
    s.signs[18]|=(option&2u)<<15;
    if(option&4u)s.padding[50]=1;
    // For the winning DSSS symbol, four transitions starting at j have
    // (changes vs. next chip) - (changes vs. previous chip) = +,-,+,-.
    // Inverting a DSSS code preserves these changes. Chip 30 is bit 0.
    constexpr uint8_t start[8]={22,26,5,9,13,17,21,25};
    for(unsigned k=0;k<8;++k)s.signs[k]|=uint32_t(27-start[k])<<16;
    for(unsigned k=0;k<16;++k){
      const int d=int(k&1)+int((k>>2)&1)-int((k>>1)&1)-int((k>>3)&1);
      const int step=mode==1 ? ((d>0)-(d<0)) : mode==2 ? d : mode==3 ? 2*d : 0;
      s.signs[k]|=uint32_t(uint8_t(step))<<24;
    }
  }
  initCoherent(s);
  s.bits[0]=0x55555555u;s.bits[1]=0x33333333u;
  s.bits[2]=0x0f0f0f0fu;s.bits[3]=0x01010101u;
  s.low=phy154::estimator::transitions(7);
  s.high=phy154::estimator::transitions(10);
  for(unsigned j=0;j<256;++j){
    uint8_t b=j;
    s.table[j]=phy154::crc(&b,1);
  }
  if(!respond)return;
  // Preamble, SFD, PHR and low FCF nibble are common to every ACK.
  // Each later symbol depends only on the previous chip and its own nibble.
  uint8_t ack[5]={2,0,0,0,0};
  phy154::modulate(ack,5,ram.packed,704,cx,cy,radius,72,0,1);
  for(unsigned prev=0;prev<2;++prev)for(unsigned j=0;j<16;++j){
    uint8_t d[2]={uint8_t(prev<<7),uint8_t(j)};
    uint32_t temp[256];
    phy154::modulate(d,2,temp,512,cx,cy,radius,72,0,1);
    for(unsigned i=0;i<16;++i)s.wave[prev][j][i]=temp[224+i];
    s.lastBit[j]=phy154::detail::spread(j)&1;
  }
}
static bool IRAM_ATTR wantsAck(const uint8_t* p,unsigned n){
  return n>=11&&p[0]==0x61&&(p[1]==0x88||p[1]==0x98)&&
    p[3]==0xfe&&p[4]==0xca&&p[5]==0x66&&p[6]==0x82&&p[7]==0x40&&p[8]==0x15;
}
static void IRAM_ATTR __attribute__((noinline,optimize("O2"))) buildAck(const StreamState& s,bool pending){
  ziglink::mac::renderAck(s,ram.packed,s.buf[4],pending);
}
static ziglink::mac::Reply IRAM_ATTR __attribute__((noinline,optimize("O2")))
routerFrame(const ziglink::Exchange& x,const uint8_t* d,unsigned n){
  if(x.broadcastOnly&&(n<11||(d[0]&0xaf)!=1||(d[1]&12)!=8||d[5]!=255||d[6]!=255))
    return ziglink::mac::Reply::Ignore;
  return ziglink::mac::routerReply(x,d,n);
}
// Legacy MAC unicast only. Never ACK other devices or broadcast traffic.
static bool IRAM_ATTR addressed(const ziglink::Peer& peer,const uint8_t* d,unsigned n,unsigned address){
  if(n==27&&address==peer.address&&peer.repeatAssociation(d,n))return true;
  if(n<11||(d[0]&0x8f)!=((address==0xffff)?3:1)||(d[1]&0x23)||
      (d[3]|(d[4]<<8))!=peer.pan)return false;
  unsigned at=5;
  if((d[1]&12)==12){
    if(n<17)return false;
    for(unsigned j=0;j<8;++j)if(d[at++]!=peer.eui[j])return false;
  }else if((d[1]&12)==8&&address!=0xffff&&(d[5]|(d[6]<<8))==address)at+=2;
  else return false;
  if(!(d[0]&64)){
    if(at+2>n-2||(d[at]|(d[at+1]<<8))!=peer.pan)return false;
    at+=2;
  }
  if((d[1]>>6)==2){
    if(at+2>n-2)return false;
    const unsigned hop=d[at]|(d[at+1]<<8);
    // An awake router can hear its trust center directly after announcing.
    // Only admit short 0000 as an additional candidate at that stage.
    // The network and APS layers independently authenticate it outside IRAM.
    if(hop!=peer.via&&!(peer.allowCenter&&peer.via&&address!=0xffff&&!hop))return false;
    at+=2;
  }else if((d[1]>>6)==3){
    if(at+8>n-2)return false;
    if(peer.known)for(unsigned j=0;j<8;++j)if(peer.parent[j]!=d[at+j])return false;
    at+=8;
  }else return false;
  return address==0xffff?(at+6==n&&d[at]==2):at+10<=n;
}
static bool IRAM_ATTR __attribute__((noinline,optimize("O2")))
streamWindow(StreamState& s,Radio154::StreamResult& result,bool respond,unsigned rfWord,Boost& b,unsigned us,bool center,unsigned filter,StreamBatch* batch=nullptr,ziglink::Exchange* link=nullptr,bool awakeJoin=false){
  using namespace estbench;
  unsigned ps=xt_rsil(15);
  if(T1C||(TEIE&TEIE1)){xt_wsr_ps(ps);return false;}
  const unsigned load=T1L;
  Radio r;
  r.open();
  const unsigned saved=rd(ctl)&~DONE;
  const unsigned base=(saved&0x7ffa0001u)|1u|((trainActive?params.width()-1u:15u)<<2);
  bool ok=b.enter()&&sdm()==rfWord&&r.receive();
  if(ok){
    wr(ctl,base);
    ok=waitLevel(false,now())&&(rd(ctl)&~DONE)==base;
    if(ok){
      wr(ctl,base|2u);
      ok=waitLevel(true,now());
      wr(ctl,base);
      ok=waitLevel(false,now())&&ok;
    }
    s.dcI=s.dcQ=0;
    if(ok&&center)ok=centerStream(s,base);
    result.dcI=s.dcI;result.dcQ=s.dcQ;
    s.padding[0]=trainActive?params.cut():22; s.tracking=center&&(filter&Radio154::TrackDC);
    s.limitBursts=filter&Radio154::LimitBursts;
    // Signed fixed-point accumulators. Keep the fractional residue across
    // successive searches in this window. Each new boost recalibrates.
    s.dcI*=64;s.dcQ*=64;
    if(ok&&link&&link->pairs)ok=b.profile()&&sdm()==rfWord&&r.tx()&&
      send(link->pairs,now()+600,160,nullptr,ram.packed+(batch?4096:2048))&&r.receive();
    // FRC1 / 16 = 10 ticks/us at the qualified bus clock. No IRQ, no
    // timer read on the chip path. CCOUNT independently bounds a stuck FRC1.
    T1C=(1u<<TCTE)|(1u<<TCPD);
    T1L=0x7fffff;
    T1I=0;
    const unsigned origin=T1V, start=now(); unsigned ackEnd=0; bool recentAck=false;
    unsigned address=link?link->peer.address:0;
    while(ok){
      const unsigned elapsed=(origin-T1V)&0x7fffff;
      if(elapsed>=us*10u)break;
      if(now()-start>(us+5000u)*320u){ok=false;break;}
      const unsigned left=us*10u-elapsed;
      if(left<500)break;
      s.limit=left>=100000?20000:(left*13107u)>>16;
      if(liveActive){
        livePumpRX();
        // Poll only when a block is outstanding. An acquired SFD always
        // runs through the entire PSDU before returning to this point.
        if(fq.out!=fq.in && s.limit>200)s.limit=200;
      }
      unsigned code=stream154(&s,base,ctl);
      const unsigned decided=now();
      ++result.calls;
      if(s.late>result.maxLate)result.maxLate=s.late;
      if(s.late>=160){if(trainActive&&s.late>decisions.late){decisions.late=s.late;decisions.miss=s.symbols;}++result.slips;continue;}
      if(!code)continue;
      if(trainActive && coherentMode && s.symbols>=2){unsigned bin=s.signs[16]>>24;if(bin<9)++bins[bin];}
      ++result.sync;
      if(trainActive){
        if(code==5 && s.buf[1]>=12)decisions.driftOK+=int(s.padding[55]);
        if(!params.rcp())recordDecision(code,s.buf,s.symbols,s.late,int(s.padding[55]));
      }
      if(s.symbols>result.best)result.best=s.symbols;
      if(code==2){++result.ambiguous;continue;}
      if(code==3){++result.phrBad;continue;}
      if(code==4){++result.crcBad;continue;}
      if(code!=5||s.buf[1]<2||s.buf[1]>127||s.symbols!=2*(s.buf[1]+1u)||
         s.padding[55]+64u>=128u||s.end-s.phr-s.padding[55]!=s.symbols*32*160||s.crc){ok=false;break;}
      result.decision=decided-s.end;
      result.sampleLate=s.late;
      if(trainActive){        const unsigned echoes=fq.echo;
        const unsigned before=fq.in;
        trainFrame(s.buf+2,s.buf[1],s.end);
        if(params.rcp()){
          const uint8_t* d=s.buf+2;
          const unsigned n=s.buf[1];
          saveLiveQuality(before,n,s.lastPeak,s.lastWeight,coherentMode);
          const bool peer=n==5 && (d[0]&0xef)==2 && !d[1] && fq.echo==echoes;
          if(peer){
            ackEnd=s.end;recentAck=true;
          }
          // Amortize clock switching in silence. Retain the previous
          // host budget for a unicast or a peer ACK. If it arrives after
          // that deadline, allow a short follow-up before handoff.
          if(us>rcpResponseUs && (peer || ((d[0]&7)==1 && rcpAck(d,n)))){
            const unsigned after=((origin-T1V)&0x7fffff)/10u+6000u;
            const unsigned bound=after>rcpResponseUs?after:rcpResponseUs;
            if(bound<us)us=bound;
          }
          if((d[0]&7)==3 && rcpPriorityCmd(d,n)){
            // Some sleepy devices poll between their MAC ACK and APS reply.
            // Allow one more SFD after this short poll, within the original
            // window. Never defer association, beacon or ordinary poll traffic.
            if(!recentAck || s.end-ackEnd>6000u*320u || n!=12 ||
               (d[0]&0xef)!=0x63 || (d[1]&0xcc)!=0x88 || d[9]!=4)break;
            recentAck=false;
            const unsigned cutoff=((origin-T1V)&0x7fffff)/10u+3000u;
            if(cutoff<us)us=cutoff;
          }
        }
        continue;}
      if(singleActive && benchRx(s.buf+2,s.buf[1],s.end))continue;
      bool queued=false;
      if(link&&!batch){
        const uint8_t* d=s.buf+2;
        if(link->pairs&&s.buf[1]==5&&(d[0]&0xef)==2&&!d[1]&&d[2]==link->seq&&
           (!link->router||s.end-start<=1000u*320u)){
          link->ack=true;link->pending=d[0]&16;
          // In a router session keep listening after a TX ACK. The next
          // unicast can arrive before four successive MAC retries fit in
          // the clock restoration + calibration interval.
          continue;
        }
        if(link->router){
          // Don't replace queued data or consume the expected TX ACK. A
          // follow-up slot can coalesce discovery into one later response.
          if(s.buf[1]==10&&(link->pairs||link->frame.length)&&!link->broadcastOnly&&
             ziglink::mac::beaconRequest(link->peer,d,10)){
            link->sawBeaconRequest=true;
            continue;
          }
          const auto reply=routerFrame(*link,d,s.buf[1]);
          if(reply==ziglink::mac::Reply::Ignore)continue;
          queued=reply==ziglink::mac::Reply::PendingAck;
        }else if(!addressed(link->peer,d,s.buf[1],address))continue;
      }
      if(batch){
        // An active discovery only queues beacons. Never send an ACK here.
        if(link&&(s.buf[1]<28||(s.buf[2]&7)))continue;
        // Stay in IRAM at the qualified clock. Avoid libc and UART while
        // interrupts are masked. Re-arm before the next preamble.
        if(batch->size<64){
          auto& f=batch->frames[batch->size++];
          f.endUs=(s.end-start)/320u;
          f.length=s.buf[1];
          volatile uint8_t* dst=f.data;
          for(unsigned k=0;k<f.length;++k)dst[k]=s.buf[k+2];
        }else ++batch->dropped;
        continue;
      }
      if(respond&&(link?bool(s.buf[2]&32):wantsAck(s.buf+2,s.buf[1]))){
        buildAck(s,queued);
        const unsigned due=s.end+192*320;
        ok=waitLevel(false,now())&&b.profile()&&sdm()==rfWord&&r.tx();
        result.ready=now()-s.end;
        if(ok&&result.ready+600<192*320){
          ok=send(704,due,160,&result.startLate);
          result.sent=ok;
          if(link)link->pendingSent=ok&&queued;
        }else if(ok)++result.missed;
      }
      // A non-sleeping node may get the first trust-center frame before
      // the CPU can re-enter a qualified boost window. Retain the MAC
      // response and continue at the newly allocated address in this one.
      const bool moreData=link&&link->router&&link->receiveAfter&&(s.buf[2]&7)==1;
      if(ok&&(awakeJoin||moreData)&&link&&!link->frame.length&&result.sent){
        const unsigned n=s.buf[1];
        const auto d=s.buf+2;
        // A router can also get an APS ACK and TC confirmation back to
        // back. Retain both before writing any security journal entries.
        const unsigned assigned=address!=0xffff?address:d[n-5]|(unsigned(d[n-4])<<8);
        if((address!=0xffff||!d[n-3])&&assigned&&assigned<0xfff8&&assigned!=link->peer.via){
          ok=r.receive();
          link->frame.length=n;
          link->firstWeight=s.lastWeight;link->firstPeak=s.lastPeak;
          volatile uint8_t* dst=link->frame.data;
          for(unsigned k=0;k<n;++k)dst[k]=d[k];
          link->ackSent=true;
          result.sent=0;
          address=assigned;
          const unsigned used=((origin-T1V)&0x7fffff)/10u;
          if(moreData)us=ziglink::mac::followWindow(used,link->indirect);
          else if(used+15000u>us)us+=20000u;
          continue;
        }
      }
      if(ok)result.length=s.buf[1];
      break;
    }
    result.finalI=s.dcI>>6;result.finalQ=s.dcQ>>6;
    result.listenTicks+=(origin-T1V)&0x7fffff;
    if(ok&&liveActive)ok=liveSettle();
    T1C=0;
    T1L=load?load:0x7fffff; T1I=0;
    if(T1C)ok=false;
    wr(ctl,base);
    if(!waitLevel(false,now()))ok=false;
    wr(ctl,saved);
    if((rd(ctl)&~DONE)!=saved)ok=false;
  }
  if(!b.leave())safe=false;
  if(!r.close()||!nominal())safe=false;
  xt_wsr_ps(ps);
  return ok&&safe&&!ioBad;
}
} // wb

