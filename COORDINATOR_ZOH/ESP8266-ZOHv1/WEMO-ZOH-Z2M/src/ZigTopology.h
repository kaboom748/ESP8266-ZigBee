// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Private helpers included by ZigRouter.h. Zigbee 05-3474-23,
// sections 2.4.3.1.11-12 and 2.4.4.2.22. All incoming ZDO frames here
// have already passed NWK authentication, replay and duplicate checks.
static_assert(zigchild::capacity<=32,"Parent announce uses 32-bit slot masks");
constexpr unsigned topoBatch=9; // fits 127 bytes with room for an IEEE field
uint32_t topologySlot(const Child& c){
  return uint32_t(1)<<unsigned(&c-rt->pool.children);
}
void topologyDelay(uint32_t now){
  rt->topoAt=now;
  rt->topoWait=10000u+os_random()%10001u;
}
void topologyStart(uint32_t now){
  rt->topoPending=rt->topoLive=rt->topoSent=rt->topoWait=0;
  rt->topoSeq=uint8_t(os_random());
  unsigned count=0;
  for(auto& c:rt->pool.children)if(c.phase==zigchild::Active){
    rt->topoPending|=topologySlot(c);
    ++count;
  }
  rt->topoMulti=count>topoBatch;
  if(count)topologyDelay(now);
}
void topologyLive(const Child& c){
  const auto bit=topologySlot(c);
  rt->topoLive|=bit;
  // A local poll, a secure rejoin or authenticated traffic wins a race
  // with a delayed response, including after reuse of this pool slot.
  rt->topoSent&=~bit;
  if(rt->topoMulti)rt->topoPending&=~bit;
}
bool topologyTick(uint32_t now){
  if(rt->topoSent&&now-rt->topoAskedAt>=zigmesh::duplicateMs)rt->topoSent=0;
  if(!rt->topoWait||now-rt->topoAt<rt->topoWait)return false;
  rt->topoWait=0;
  uint8_t msg[10+8*topoBatch]={8,0,0x1f};
  uint32_t batch=0;
  for(auto& c:rt->pool.children){
    const auto bit=topologySlot(c);
    if(!(rt->topoPending&bit))continue;
    if(c.phase!=zigchild::Active){rt->topoPending&=~bit;continue;}
    memcpy(msg+10+8*msg[9],c.eui,8);
    batch|=bit;
    if(++msg[9]==topoBatch)break;
  }
  if(!batch)return false;
  msg[7]=++apsSeq;msg[8]=++rt->topoSeq;
  if(directAps(msg,10+8*msg[9],zigmesh::allRouters,0xffff)){
    rt->topoPending&=~batch;
    rt->topoSent=batch&~rt->topoLive;
    rt->topoAskedAt=now;
  }else ++st.dropped;
  if(rt->topoPending)topologyDelay(now);
  return true;
}

// Device_annce does not name the parent. A relay may even send back our
// own child's announcement. Seek confirmation, never evict on that alone.
void topologyCheck(Child* c,uint32_t now){
  if(!c||c->phase!=zigchild::Active)return;
  const auto bit=topologySlot(*c);
  if((rt->topoLive|rt->topoSent)&bit)return;
  rt->topoPending|=bit;
  if(!rt->topoWait)topologyDelay(now);
}
void topologyReply(uint8_t* msg,uint16_t src,uint16_t hop){
  msg[7]=++apsSeq;
  if(!directAps(msg,11+8*msg[10],src,hop))++st.dropped;
  msg[10]=0;
}
bool topologyData(const uint8_t* p,unsigned n,uint16_t src,uint16_t hop,bool broadcast,uint16_t dst){
  if(n<9||p[1]||p[6]||le(p+4))return false;
  const auto cluster=le(p+2);
  const auto now=tick();
  if(cluster==0x13){
    if(n==20&&broadcast&&dst==0xfffd&&p[0]==8&&src&&src==le(p+9)&&zigparent::ieee(p+11)){
      topologyCheck(rt->pool.find(p+11),now);
      topologyCheck(rt->pool.find(src),now);
    }
    return true;
  }
  const bool response=cluster==0x801f;
  if(!response&&cluster!=0x1f)return false;
  // Do not process a claim from an end device or an unsupported APS
  // delivery mode. A broadcast response can never authorize a removal.
  if(rt->pool.find(src)||rt->pool.find(hop)||
     (broadcast?(response||dst!=zigmesh::allRouters||p[0]!=8):(p[0]&~0x40)))return true;
  const unsigned start=response?11:10;
  if(n<start||!p[start-1]||n!=start+8u*p[start-1]||(response&&p[9]))return true;
  // Validate the entire list before touching flash or the child table.
  for(unsigned i=start;i<n;i+=8){
    if(!zigparent::ieee(p+i))return true;
    for(unsigned j=start;j<i;j+=8)if(!memcmp(p+j,p+i,8))return true;
  }
  if(p[0]&64){
    uint8_t ack[]={2,0,p[2],p[3],0,0,0,p[7]};
    if(!directAps(ack,sizeof ack,src,hop))++st.dropped;
    if(!rt->healthy)return true;
  }
  if(response){
    if(!rt->topoSent||p[8]!=rt->topoSeq||now-rt->topoAskedAt>=zigmesh::duplicateMs)return true;
    for(unsigned i=start;i<n;i+=8){
      auto c=rt->pool.find(p+i);
      if(!c||c->phase!=zigchild::Active)continue;
      const auto bit=topologySlot(*c);
      if(!(rt->topoSent&bit)||(rt->topoLive&bit))continue;
      // This is a change of parent, not a departure from the network.
      // Commit deletion first. Never send a Leave or clear replay state.
      if(!keepChild(*c,false))return true;
      rt->topoSent&=~bit;
      clearChildRoutes(c->addr);
      st.dropped+=rt->pool.queued(c->addr);
      rt->pool.remove(*c);
    }
    return true;
  }
  if(broadcast&&rt->topoWait)topologyDelay(now);
  uint8_t reply[11+8*topoBatch]={0x40,0,0x1f,0x80};
  reply[8]=p[8];
  for(unsigned i=start;i<n;i+=8){
    auto c=rt->pool.find(p+i);
    if(!c||c->phase!=zigchild::Active)continue;
    // Two rebooted routers can both have stale lists. Never schedule an
    // extra broadcast from a peer's list: the two could ping-pong forever.
    if(!(rt->topoLive&topologySlot(*c)))continue;
    memcpy(reply+11+8*reply[10],c->eui,8);
    if(++reply[10]==topoBatch)topologyReply(reply,src,hop);
  }
  if(reply[10])topologyReply(reply,src,hop);
  return true;
}
