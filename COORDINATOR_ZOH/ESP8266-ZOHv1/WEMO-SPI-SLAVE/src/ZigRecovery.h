// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Zigbee R23 Annex E. The saved channel is authoritative until the
// candidate has supplied an authenticated, fresh one-hop Link Status.
// No beacons, joins, polls, MAC ACKs or relays during candidate validation.
void heardNetwork(uint32_t now){
  if(rt->scanStep)st.reason="authorized";
  rt->lastNetwork=now;rt->lostAfter=90000;
  rt->scanStep=rt->bestCh=0;
}
void lostBeacon(const Radio154::CapturedFrame& frame,void*){
  if(frame.length<28)return;
  const auto via=le(frame.data+5);
  if(via&&via!=st.parent)return;
  zigparent::Discovery d{};
  d.observe(frame.data,frame.length,st.pan,st.ext,via);
  if(!d.matches)return;
  const uint8_t delta=d.updateId-store.updateId;
  if(delta>=128)return;
  const uint8_t best=rt->bestId-store.updateId;
  if(!rt->bestCh||delta>best||(delta==best&&rt->scanStep==st.channel)){
    rt->bestCh=rt->scanStep;rt->bestId=d.updateId;
  }
}
bool tuneForRecovery(unsigned ch){
  if(ziglink::retuneSession(ch))return true;
  rt->healthy=false;st.reason="radio";return false;
}
bool recoveryStep(uint32_t now){
  if(link.broadcastOnly){
    if(now-rt->probeTime<21500)return false;
    link.broadcastOnly=false;rt->bestCh=0;
    rt->lastNetwork=now;rt->lostAfter=30000;
    if(tuneForRecovery(st.channel))st.reason="authorized";
    return true;
  }
  if(rt->change.channel||rt->left(now)||rt->size||rt->pool.queued()||
     now-rt->lastNetwork<rt->lostAfter||now-rt->probeTime<160)return false;
  rt->scanStep=rt->scanStep?rt->scanStep+1:11;
  st.reason="scanning_channel";
  uint8_t req[10]={3,8,++macSeq,255,255,255,255,7};
  put(req+8,Radio154::fcs(req,8));
  if(!ziglink::probeSession(rt->scanStep,req,lostBeacon)){
    rt->healthy=false;st.reason="radio";return true;
  }
  rt->probeTime=tick();
  if(rt->scanStep<26)return true;
  ++st.sweeps;
  rt->scanStep=0;rt->lastNetwork=rt->probeTime;rt->lostAfter=30000;
  if(rt->bestCh&&rt->bestCh!=st.channel){
    if(tuneForRecovery(rt->bestCh)){
      link.broadcastOnly=true;rt->duration=0;st.reason="verifying_channel";
    }
  }else {rt->bestCh=0;st.reason="authorized";}
  return true;
}
bool verifyRecovery(uint16_t src,uint16_t hop,uint16_t dst,const uint8_t* aux,
                    unsigned len,uint32_t now){
  const auto body=aux+14;
  if(src!=hop||(hop&&hop!=st.parent)||dst!=zigmesh::allRouters||
     len<2||body[0]!=8||(body[1]&128)||len!=2+3u*(body[1]&31)||
     !checkCounter(aux+5,le32(aux+1),false))return false;
  // Only the coordinator or the joining router can corroborate this
  // channel. The caller checked the corresponding IEEE, key id and MIC.
  if(!store.updateChannel(rt->bestCh,rt->bestId,st.pan)){
    st.reason="storage";rt->healthy=false;return false;
  }
  st.channel=rt->bestCh;link.broadcastOnly=false;
  st.sent=st.acks=st.busy=0;st.reason="authorized";++st.recovered;
  rt->mesh.reset(st.address);rt->mesh.confirm(hop,now);
  resetMap();
  if(hop)rt->mesh.learn(0,hop,6,now);
  rt->head=rt->size=rt->duration=0;
  memset(rt->reads,0,sizeof rt->reads);rt->pool.clearDirectReturns();
  rt->linkTime=now-14000;
  memset(rt->orphans,0,sizeof rt->orphans);rt->orphanNext=0;
  heardNetwork(now);topologyStart(now);
  return true;
}
