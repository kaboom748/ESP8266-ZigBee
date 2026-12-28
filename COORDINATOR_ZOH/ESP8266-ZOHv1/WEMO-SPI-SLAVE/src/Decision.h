// SPDX-License-Identifier: GPL-3.0-or-later
// Receiver-only diagnostics. No diagnostic value is ever used to select
// data, repair a PSDU or decide whether an ACK is allowed.
static unsigned decisionMode=0;
#if COHERENT_RX
static unsigned coherentMode=0;
static unsigned bins[9];
static void showCarrier(){
  Serial.printf("CARRIER mode=%u bins=",coherentMode);
  for(unsigned j=0;j<9;++j)Serial.printf("%s%u",j?",":"",bins[j]);
  Serial.println();
}
#endif
#if DOUBLE_LAG
extern "C" void dual154Votes();
#endif
struct DecisionStats {
  unsigned early,foreign,weak,corrupt,one,two,many,late,match,miss;
  unsigned failAt[4],weakMask,crcMask;
  int driftOK,driftBad;
  // Totals over corrupt - match payloads, in DSSS symbols (low nibble first).
  unsigned wrongSymbols,head,span,gap,tail;
  // Overlapping counts restricted to many (at least three wrong symbols).
  unsigned compact32,tail32,end4,gap16;
#if !DOUBLE_LAG
  uint8_t firstFault[32]; // one-based symbol, payload only; 0 means unknown
#endif
#if TRACE_IQ
  uint8_t sampleIndex[32];
#endif
};
static DecisionStats decisions;
#if TRACE_IQ
static_assert(slotsBase+32*slotWords==3072 && 3072+4096<=LONG_N,"IQ ring bounds");
// RX-only, one non-live test train per request. Direct PBUS words from
// WLAN_PHY Part 3, table 05. All preserve path bits (mask 0x185).
static unsigned nextPath=0,nextEstimator=0,estimatorMode=0;
static void setProbe(const char *line){
  unsigned word,mode;char extra;
  if(sscanf(line,"%x %u %c",&word,&mode,&extra)!=2||mode>1||
     !(word==0x1fe||word==0x1fc||word==0x1f6||word==0x1f4||word==0x1e6)){
    nextPath=nextEstimator=0;Serial.println("ERR RXPROBE");return;
  }
  nextPath=word;nextEstimator=mode;
  Serial.printf("RXPROBE path=%x est=%u\n",word,mode);
}
#if TRACE_FRAME
// PHR + max PSDU + one lookahead chip, after stride word and scratch.
static_assert(3072+2+4096<=LONG_N,"Frame bounds");
static unsigned frameTarget=0,frameSlot=32;
static void IRAM_ATTR saveFrameTrace(unsigned slot,unsigned target){
  if(frameTarget==target && ram.raw[3072]==2 && slot<32){
    ram.raw[3072]=0;frameSlot=slot;
  }
}
static void showFrameTrace(){
  if(frameSlot>=32){Serial.println("FRAME empty");return;}
  const uint8_t *p=reinterpret_cast<const uint8_t*>(ram.packed+3072)+6;
  Serial.printf("FRAME slot=%u target=%u crc=%04x\n",frameSlot,frameTarget,Radio154::fcs(p,16384));
  Serial.write(p,16384);
  frameSlot=32;
}
#else
static void IRAM_ATTR __attribute__((noinline)) traceOne(unsigned idx,unsigned symbol,unsigned symbols){
  if(liveActive||params.length!=127||idx>=32||symbol<22||symbol>=252||
     symbol>symbols||symbols-symbol>=128)return;
  volatile uint32_t* dst=ram.packed+idx*32;
  const uint32_t* src=ram.packed+3072+(symbol&127u)*32;
  for(unsigned k=0;k<32;++k)dst[k]=src[k];
  decisions.sampleIndex[idx]=symbol-21;
}
static void showIQ(const char* line){
  unsigned i;char more;
  if(sscanf(line,"%u %c",&i,&more)!=1||i>=32||!decisions.sampleIndex[i]){
    Serial.println("IQ empty");return;
  }
  const uint32_t* data=ram.packed+32*i;
  Serial.printf("IQ slot=%u symbol=%u crc=%04x hex=",i,decisions.sampleIndex[i],
    Radio154::fcs(reinterpret_cast<const uint8_t*>(data),128));
  for(unsigned k=0;k<32;++k)Serial.printf("%08x",data[k]);
  Serial.println();
}
#endif
#endif
static void IRAM_ATTR __attribute__((noinline,optimize("O2")))
recordDecision(unsigned code, const uint8_t* buf, unsigned symbols, unsigned late, int drift) {
  if(late>decisions.late)decisions.late=late;
  if(code==5)return;
  // Number of completed bytes including the length byte. Do not inspect
  // any bytes beyond this point, even after an early symbol rejection.
  const unsigned bytes=symbols/2;
  if(code==3 || bytes<4){++decisions.early;return;}
  const uint8_t* d=buf+2;
  const unsigned seq=d[2],idx=(seq-params.first)&255u;
  if((params.length && buf[1]!=params.length)||buf[1]<12||
     (d[0]!=0x61&&d[0]!=0x41)||d[1]!=0x88||idx>=params.count){
    ++decisions.foreign;
    return;
  }
  if(bytes<11){++decisions.early;return;}
  if(d[3]!=0xfe||d[4]!=0xca||(d[5]!=0x66&&d[5]!=0x67)||d[6]!=0x82||
     d[7]!=0x40||d[8]!=0x15||d[9]!=0xa5){++decisions.foreign;return;}
  const unsigned bit=1u<<idx;
  decisions.driftBad+=drift;
  unsigned at=bytes-1;
  if(code==4){
#if TRACE_FRAME
    if(d[0]==0x41&&d[5]==0x66&&symbols==256)saveFrameTrace(idx,4);
#endif
    ++decisions.corrupt;
    decisions.crcMask|=bit;
    unsigned n=0,first=0,last=0,gap=0;
    // Post-mortem only. Count nibble differences in the test payload
    // (exclude the FCS, which must be accepted on air without edits).
    for(unsigned i=10;i+2<buf[1];++i){
      const unsigned diff=uint8_t(29*i+seq)^d[i];
      if(!diff)continue;
      // Zero-based positions from the first test byte, in on-air order.
      const unsigned lo=2*(i-10)+unsigned(!(diff&15));
      const unsigned hi=2*(i-10)+unsigned(diff>=16);
      if(!n){first=lo;at=i;}
      else if(lo-last-1>gap)gap=lo-last-1;
      last=hi;
      n+=hi-lo+1;
    }
    if(!n)++decisions.match;
    else {
      const unsigned span=last-first+1,tail=2u*(buf[1]-12u)-last-1;
      decisions.wrongSymbols+=n;
#if !DOUBLE_LAG
      if(!liveActive&&params.length==127)decisions.firstFault[idx]=first+1;
#if TRACE_IQ && !TRACE_FRAME
      if(d[0]==0x41)traceOne(idx,first+22,symbols);
#endif
#endif
      decisions.head+=first;
      decisions.span+=span;
      decisions.gap+=gap; // longest clean run strictly between errors
      decisions.tail+=tail;
      if(n==1)++decisions.one;
      else if(n==2)++decisions.two;
      else {
        ++decisions.many;
        // One symbol lasts 16 us. A compact span and a long clean tail
        // are evidence of recovery, without identifying the RF cause.
        if(tail>=32){
          ++decisions.tail32;
          if(span<=32)++decisions.compact32;
        }
        if(tail<4)++decisions.end4;
        if(gap>=16)++decisions.gap16;
      }
    }
  }else{
    ++decisions.weak;
    decisions.weakMask|=bit;
#if !DOUBLE_LAG
    // PHR (two symbols) and the ten validated fixture header bytes
    // precede the payload. Exclude the FCS and never retain the bytes.
    if(!liveActive&&params.length==127&&symbols>=22&&symbols<252)
      decisions.firstFault[idx]=symbols-21;
#if TRACE_IQ && !TRACE_FRAME
    if(d[0]==0x41)traceOne(idx,symbols,symbols);
#endif
#endif
  }
  ++decisions.failAt[at>>5];
}
static void showDecisions(){
  const DecisionStats& d=decisions;
  Serial.printf("DECISION mode=%u id=%u early=%u other=%u weak=%u corrupt=%u same=%u one=%u two=%u many=%u late=%u miss=%u wmask=%08x cmask=%08x q0=%u q1=%u q2=%u q3=%u drift_ok=%d drift_bad=%d",
    decisionMode,params.tag&65535u,d.early,d.foreign,d.weak,d.corrupt,d.match,d.one,d.two,d.many,d.late,d.miss,
    d.weakMask,d.crcMask,d.failAt[0],d.failAt[1],d.failAt[2],d.failAt[3],d.driftOK,d.driftBad);
  Serial.printf(" wrong_sym=%u head=%u span=%u gap=%u tail=%u compact32=%u tail32=%u end4=%u gap16=%u\n",
    d.wrongSymbols,d.head,d.span,d.gap,d.tail,d.compact32,d.tail32,d.end4,d.gap16);
}
#if !DOUBLE_LAG
static void showFaultPositions(){
  Serial.printf("POSITIONS id=%u first=%u n=%u fault=",params.tag&65535u,params.first,params.count);
  for(unsigned i=0;i<32;i++)Serial.printf("%02x",unsigned(decisions.firstFault[i]));
  Serial.println();
}
#endif
