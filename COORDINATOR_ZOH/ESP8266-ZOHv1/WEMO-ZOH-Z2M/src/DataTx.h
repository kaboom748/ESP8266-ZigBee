// SPDX-License-Identifier: GPL-3.0-or-later
// Included after TrainImpl.h on the master only. Bounded lab DATA bursts.
// The shape, clock, power readback and 160-cycle chip timer match the ACK path.
constexpr unsigned dataBase=ZOH_RCP?3584:2048;
static_assert(dataBase+32*(127+6)<=WORDS,"waveform overlaps sensing scratch space");
static_assert(WORDS+256<=LONG_N,"CCA overflow");
static bool IRAM_ATTR __attribute__((noinline,optimize("O2"))) dataClear(bool& busy){
  using namespace estbench;
  busy=true;
  const unsigned saved=rd(ctl)&~DONE;
  if(saved&2u)return false;
  const unsigned base=(saved&0x7ffa0001u)|1u|((integration-1)<<2);
  wr(ctl,base);
  bool ok=waitLevel(false,now())&&(rd(ctl)&~DONE)==base;
  auto* p=ram.packed+WORDS;
  const unsigned start=now()+200;
  for(unsigned i=0;i<256&&ok;++i){
    const unsigned at=start+160*i;
    while(int(now()-at)<0){}
    issue(base|2u);
    if(!waitLevel(true,now())){ok=false;break;}
    unsigned iv=fetch(sumI),qv=fetch(sumQ);
    issue(base);
    p[i]=((iv>>6)&65535u)|((qv<<10)&0xffff0000u);
    ok=waitLevel(false,now()) && now()-at<320u;
  }
  wr(ctl,base);
  const bool stopped=waitLevel(false,now());
  wr(ctl,saved);
  if(!stopped||(rd(ctl)&~DONE)!=saved){safe=false;return false;}
  if(!ok)return false;
  unsigned energy=0;
  for(unsigned j=0;j<256;j+=64){
#if ZOH_RCP
    // Evaluate the same variance with the fractional part of the DC
    // estimate intact. Truncating the DC before squaring biases CCA high.
    int32_t sx=0,sy=0;
    uint64_t ss=0;
    for(unsigned k=0;k<64;k++){
      const int x=int16_t(p[j+k]),y=int16_t(p[j+k]>>16);
      sx+=x;sy+=y;ss+=unsigned(x*x)+unsigned(y*y);
    }
    energy+=unsigned(((ss<<6)-int64_t(sx)*sx-int64_t(sy)*sy)>>12);
#else
    energy+=blockPower(p+j);
#endif
  }
  busy=energy>4*busyPower;
  return true;
}
static bool IRAM_ATTR __attribute__((noinline,optimize("O2")))
emitData(unsigned pairs,Boost& b,bool& busy,unsigned& late,unsigned& apwr,
         unsigned randomSlots,unsigned& checks){
  const unsigned ps=xt_rsil(15);
  Radio r;r.open();
  bool ok=b.enter()&&sdm()==sessionWord&&r.receive();
  // Up to three extra clear-channel assessments. Never repeat a frame
  // that was already sent. No SDK calls while the PLL is boosted.
  for(unsigned j=0;ok&&j<4;++j){
    if(j){
      const unsigned slots=1u+(randomSlots&7u);
      randomSlots>>=3;
      const unsigned at=now();
      while(now()-at<slots*320u*320u){}
    }
    ++checks;
    ok=dataClear(busy);
    if(!busy)break;
  }
  if(ok&&!busy){
    GP16O=1;
    ok=b.profile()&&sdm()==sessionWord&&r.tx();
    if(ok){
      apwr=ir(119,0,9);
      ok=!ioBad&&apwr==txScale&&send(pairs,now()+600,160,&late,ram.packed+dataBase);
    }
    GP16O=0;
  }
  if(!b.leave())safe=false;
  if(!r.close()||!nominal())safe=false;
  xt_wsr_ps(ps);
  return ok&&safe&&!ioBad;
}
static void runData(const char* line){
  unsigned first,count,n;char extra;
  if(sscanf(line,"%u %u %u %c",&first,&count,&n,&extra)!=3 || first>255 ||
     count<1||count>24||n<12||n>127||!fullDrive||!sdkPath||!Radio154::ready()){
    Serial.println("ERR DATA");return;
  }
  Serial.flush();
  unsigned sent=0,skipped=0,lateMax=0,power=256,deferred=0,checks=0;
  bool ok=ziglink::startSession();
  if(ok&&txOffsetKhz)ok=synth(frequency(),sessionWord,sessionHz,txOffsetKhz);
  if(ok){
    limitIQ=63;
    for(unsigned v:{cx,cy,127u-cx,127u-cy})if(v<limitIQ)limitIQ=v;
    ok=scaleAck(*session,dataShape);
  }
  uint8_t d[127]={0x41,0x88,0,0xfe,0xca,0x66,0x82,0x40,0x15,0xa5};
  for(unsigned i=0;ok&&i<count;++i){
    d[2]=uint8_t(first+i);
    for(unsigned k=10;k<n-2;++k)d[k]=uint8_t(29*k+d[2]);
    const uint16_t sum=Radio154::fcs(d,n-2);
    d[n-2]=sum;d[n-1]=sum>>8;
    const unsigned pairs=ziglink::mac::modulate(*session,ram.packed,d,n,
                                               ram.packed+dataBase,WORDS-dataBase);
    unsigned late=0,tries=0;bool busy=true;
    Boost b{};b.trackUart=true;b.rapid=i%16!=0;
    ok=sessionOK()&&pairs==(6+n)*64&&!Radio154::fcs(d,n)&&emitData(pairs,b,busy,late,power,os_random(),tries);
    if(!ok)break;
    if(tries>1)deferred|=1u<<i;
    checks+=tries;
    if(busy)skipped|=1u<<i;
    else sent|=1u<<i;
    if(late>lateMax)lateMax=late;
    if(i+1<count)delay(10);
  }
  if(!ziglink::endSession())ok=false;
  Serial.printf("DATA ok=%u first=%u n=%u len=%u ch=%u tx=%08x busy=%08x apwr=%d shape=%u cx=%u cy=%u i0=%u q0=%u i1=%u q1=%u late=%u deferred=%08x checks=%u\n",
    ok,first,count,n,Radio154::channel(),sent,skipped,power==256?-1:int(power),dataShape,cx,cy,
    txLevels[0],txLevels[1],txLevels[2],txLevels[3],lateMax,deferred,checks);
}
