// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Private to ZigRouter.h. Zigbee 05-3474-23, tables 2-101 to 2-104.
// Requests here have passed NWK authentication and replay checks.
void resetMap(){
  rt->lqiView.valid=rt->routeView.valid=false;
  for(auto& entry:rt->rx){entry.samples=0;memset(entry.quality,0,sizeof entry.quality);}
}
unsigned mapSlot(const uint8_t* eui){
  for(unsigned i=0;i<48;++i)if(!memcmp(rt->rx[i].eui,eui,8))return i+1;
  return 0;
}
void recordMapSender(uint16_t hop,const uint8_t* eui,bool child,unsigned quality){
  const unsigned slot=mapSlot(eui);
  if(!slot)return;
  if(quality<=255)rt->rx[slot-1].sample(quality);
  if(!child)for(auto& peer:rt->mesh.neighbors)
    if(peer.in&&peer.addr==hop){peer.markSlot=slot;break;}
}
// Index 0 is unknown. The journal's peer slots remain stable for the
// lifetime of this router session. Restored children may lack a watermark.
const uint8_t* mapIdentity(unsigned slot,uint16_t addr){
  if(slot&&slot<=48)return rt->rx[slot-1].eui;
  if(auto c=rt->pool.find(addr))return c->eui;
  if(addr==st.parent)return store.id.parent;
  if(!addr)return store.route.center;
  return nullptr;
}
void addNeighbor(uint16_t addr,unsigned slot,uint8_t flags){
  auto& view=rt->lqiView;
  const auto eui=mapIdentity(slot,addr);
  for(unsigned i=0;i<view.count;++i){
    const auto r=view.rows[i];
    if(le(r)==addr)return;
    const auto known=mapIdentity(r[2],le(r));
    if(eui&&known&&!memcmp(eui,known,8))return;
  }
  if(view.count>=48)return;
  auto row=view.rows[view.count++];
  put(row,addr);row[2]=slot;row[3]=flags;
  row[4]=slot&&slot<=48?rt->rx[slot-1].lqi():0;
}
void collectNeighbors(uint32_t now){
  // Child rows come first, even on a busy network where a scan might
  // end before the last page. A provisional address is not a child link.
  for(const auto& c:rt->pool.children)
    if(c.phase==zigchild::Active&&now-c.seen<c.life())
      addNeighbor(c.addr,mapSlot(c.eui),c.sleepy()?0x12:0x16);
  for(const auto& n:rt->mesh.neighbors){
    if(!n.in||now-n.seen>=zigmesh::neighborMs||rt->pool.find(n.addr))continue;
    unsigned slot=n.markSlot;
    if(!slot&&n.addr==st.parent)slot=mapSlot(store.id.parent);
    if(!slot&&!n.addr)slot=mapSlot(store.route.center);
    // Rx-on, device type router or coordinator. The selected association
    // parent has affinity 0, other router neighbors have affinity 2.
    addNeighbor(n.addr,slot,uint8_t((n.addr?5:4)|(n.addr==st.parent?0:0x20)));
  }
}
unsigned neighborPage(uint8_t* out,uint16_t src,unsigned start,uint32_t now){
  auto& view=rt->lqiView;
  if(view.refresh(src,start,now))collectNeighbors(now);
  out[0]=view.count;out[1]=start;out[2]=0;
  for(unsigned i=start;i<view.count&&out[2]<2;++i){
    const auto row=view.rows[i];
    const auto addr=le(row);
    auto d=out+3+22*out[2]++;
    memcpy(d,st.ext,8);
    auto id=mapIdentity(row[2],addr);
    if(id)memcpy(d+8,id,8);else memset(d+8,255,8);
    put(d+16,addr);d[18]=row[3];
    const bool child=(row[3]&3)==2;
    d[19]=child?0:2; // A neighbor's joining policy is independent of ours.
    // Depth is a tree estimate, not a route cost. Reserve 0 for 0000.
    const unsigned own=st.depth?st.depth:(st.parent?2:1);
    d[20]=!addr?0:child?own+1:addr==st.parent&&own>1?own-1:own;
    d[21]=row[4];
  }
  return 3+22*out[2];
}
unsigned routingPage(uint8_t* out,uint16_t src,unsigned start,uint32_t now){
  auto& view=rt->routeView;
  if(view.refresh(src,start,now)){
    for(const auto& r:rt->mesh.routes){
      if(!r.cost||now-r.seen>=zigmesh::routeMs)continue;
      auto row=view.rows[view.count++];
      put(row,r.dst);put(row+3,r.via);
      // Passively learned routes can be superseded by a direct link.
      // Do not claim such a route is currently used.
      row[2]=(rt->mesh.next(r.dst,now)==r.via?0:3)|
             (r.many==2?8:0)|(r.many?16:0)|(r.record?32:0);
    }
  }
  out[0]=view.count;out[1]=start;out[2]=0;
  // 90 APS bytes minus header, TSN, status and table metadata fits 15 rows.
  for(unsigned i=start;i<view.count&&out[2]<15;++i)
    memcpy(out+3+5*out[2]++,view.rows[i],5);
  return 3+5*out[2];
}
void mapRequest(const uint8_t* p,unsigned n,uint16_t src,uint16_t hop){
  if(n!=10||(p[0]&~0x40)||p[1]||p[6]||src>=0xfff8||hop>=0xfff8)return;
  const bool lqi=p[2]==0x31;
  if(lqi)++st.lqiReq;else ++st.rtgReq;
  if(p[0]&64){
    const uint8_t ack[]={2,0,p[2],0,0,0,0,p[7]};
    directAps(ack,sizeof ack,src,hop);
    if(!rt->healthy)return;
  }
  uint8_t reply[90]={0x40,0,p[2],0x80,0,0,0,++apsSeq,p[8],0};
  const auto length=10+(lqi?neighborPage(reply+10,src,p[9],tick()):
                            routingPage(reply+10,src,p[9],tick()));
  auto child=rt->pool.find(hop);
  const bool indirect=child&&child->sleepy();
  if(!directAps(reply,length,src,hop)){++st.dropped;return;}
  if(!indirect){if(lqi)++st.lqiAck;else ++st.rtgAck;}
}
