// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Private helpers included by ZigRouter.h, after updateDevice().
// Zigbee 05-3474-23 §§3.4.6–7, 3.6.1.6, 3.6.10.4, 4.6.3.3.1.
bool checkCounter(const uint8_t*,uint32_t,bool);
void topologyLive(const Child&);

// A child can return with a new short address. Do not let duplicate or
// discovery state for either address survive reuse by a different endpoint.
// Never touch the separate per-IEEE security counter.
void clearChildRoutes(uint16_t addr){
  if(auto c=rt->pool.find(addr))c->tcValid=false;
  for(auto& q:rt->reads)if(q.child==addr)q={};
  for(auto& slot:rt->orphans)if(slot==addr)slot=0;
  rt->mesh.failed(addr);
  for(auto& r:rt->mesh.routes)if(r.cost&&r.dst==addr)r={};
  for(auto& d:rt->mesh.recent)if(d.used&&d.src==addr)d={};
  for(auto& s:rt->mesh.searches)if(s.used&&(s.src==addr||s.dst==addr))s={};
}

// A poll can arrive long after the parent's child timeout. Only its short
// address is known. Do not allocate a child or adjust a replay counter on
// the strength of an unauthenticated poll. Queue the intent, then assemble
// the secured Leave-with-Rejoin only on a subsequent poll with Pending set.
bool childAddress(uint16_t addr,bool authenticated=false){
  if(!addr||addr>=0xfff8||addr==st.parent||addr==st.address)return false;
  // A passive NWK observation can mistake an unattached child for a router.
  // A bidirectionally confirmed router must never be overwritten.
  for(auto& n:rt->mesh.neighbors)
    if(n.in&&n.addr==addr&&(!authenticated||n.out))return false;
  return true;
}
void orphanPoll(uint16_t addr,bool pending){
  if(!childAddress(addr)||rt->pool.find(addr))return;
  for(auto& slot:rt->orphans)if(slot==addr){
    if(pending){
      const uint8_t leave[]={4,0x60}; // Request=1, Rejoin=1, Remove Children=0
      ++st.pending;
      if(commandTo(addr,addr,leave,sizeof leave,1))slot=0;
      else ++st.dropped;
    }
    return;
  }
  // Use free slots before evicting an old intent. A burst cannot evict a
  // queued data frame or consume the reserved child association slots.
  for(auto& slot:rt->orphans)if(!slot){slot=addr;return;}
  const unsigned capacity=sizeof rt->orphans/sizeof rt->orphans[0];
  rt->orphans[rt->orphanNext++%capacity]=addr;
}
void prepareOrphans(){
  for(auto& addr:rt->orphans)if(addr){
    if(!childAddress(addr)||rt->pool.find(addr)){addr=0;continue;}
    if(link.queued>=zigchild::slots)continue;
    auto& entry=rt->pool.pending[link.queued++];
    entry.address=addr;
    // A short-only poll must never advertise data to an extended source.
    // The MAC filter always rejects our own IEEE as a possible source.
    memcpy(entry.eui,st.eui,8);
  }
}

// Rejoin and timeout responses both require the child's destination IEEE
// and the parent's source IEEE. Use the poll queue only for a sleepy child.
bool childCommand(const Child& child,const uint8_t* body,unsigned length){
  uint8_t n[24]={9,0x1a,0,0,0,0,1,++nwkSeq};
  put(n+2,child.addr);put(n+4,st.address);
  memcpy(n+8,child.eui,8);memcpy(n+16,st.eui,8);
  return emit(child.addr,n,sizeof n,body,length);
}

// The TC is notified after MAC delivery, not at indirect enqueue time.
// Only this router's own 24-byte NWK command header, radius 1, addressing
// both IEEE identities and carrying a four-byte response has this shape.
void noteRejoinDelivery(Child& c,const zigchild::Frame& f){
  const uint8_t* n=f.data+9;
  if(f.length==29+24+4&&n[0]==9&&n[1]==0x1a&&n[6]==1&&le(n+2)==c.addr&&
     le(n+4)==st.address&&c.matches(n+8)&&!memcmp(n+16,st.eui,8)&&!updateDevice(c,0))
    ++st.dropped;
}

// Called ONLY after a direct, radius-one, two-byte NWK Rejoin Request
// addressed to us passes NWK authentication with the active network key.
// routeFrame verifies that the source IEEE equals the authenticated sender.
// Unsecured TC rejoin and address conflicts require separate procedures.
bool secureChildRejoin(uint16_t addr,const uint8_t* id,uint8_t cap,uint32_t counter,uint32_t now){
  if(!id||!zigparent::ieee(id)||!childAddress(addr,true)||(cap&2)||
     !memcmp(id,st.eui,8)||!memcmp(id,store.route.center,8)||!memcmp(id,link.peer.parent,8))return false;
  auto& pool=rt->pool;
  auto c=pool.find(id);
  auto owner=pool.find(addr);
  if((owner&&owner!=c)||(c&&c->phase!=zigchild::Active))return false;
  if(!c&&pool.count()>=zigchild::capacity)return false;
  const bool changed=!c||c->addr!=addr||c->cap!=cap;
  if(changed&&store.remaining()<5)return false;
  if(!(cap&8)&&pool.queued()>=zigchild::slots&&(!c||!pool.queued(c->addr)))return false;
  if(!checkCounter(id,counter,true))return false;

  // Keep a returning child's negotiated timeout. Retire stale indirect
  // data and duplicate sequence numbers when it reboots or changes address.
  // Never retire the per-IEEE security watermark.
  const uint8_t timeout=c?c->timeoutCode:2;
  if(c){
    if(c->addr!=addr)clearChildRoutes(c->addr);
    st.dropped+=pool.queued(c->addr);
    pool.remove(*c);
  }
  c=pool.add(addr,id,cap,now);
  if(!c)return false;
  c->phase=zigchild::Active;
  c->timeoutCode=timeout;
  if(changed&&!keepChild(*c,true))return false;
  clearChildRoutes(addr);
  topologyLive(*c);

  uint8_t response[]={7,0,0,0}; // current address, SUCCESS
  put(response+1,addr);
  if(!childCommand(*c,response,sizeof response))return false;
  if(!c->sleepy()&&!updateDevice(*c,0))++st.dropped;
  return true;
}
