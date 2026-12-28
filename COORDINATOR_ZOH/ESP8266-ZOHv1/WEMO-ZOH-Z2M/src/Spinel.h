// SPDX-License-Identifier: GPL-3.0-or-later
// Single-translation-unit Spinel subset for zigbee-on-host's OTRCPDriver.
// Call from the foreground, never inside the radio loop. No heap allocation.
#pragma once
#include <stdint.h>

namespace zoh {
// All callback pointers expire on return. Copy the PSDU, including its two
// verified MAC FCS bytes, before returning true. No PHR is passed.
void output(const uint8_t* hdlc, unsigned n);
bool enqueue(uint8_t tid, const uint8_t* psdu, unsigned n, bool cca);
// Return the number of JSON bytes, excluding NUL. GET supplies an empty cmd.
unsigned vendor(const char* cmd, char* dst, unsigned cap);

static uint8_t channel=16, txChannel=0, rxChannelAfterTxDone=0, eui[8]={};
static uint8_t maxBackoffs=0, maxRetries=0;
static uint16_t pan=0xffff, shortAddr=0xfffe;
static bool phyEnabled=false, streamEnabled=false;
// The radio owner can discard outstanding jobs if this changes during feed().
static uint32_t resetCount=0;

namespace detail {
enum : unsigned {
  pStatus=0, pVersion=1, pFirmware=2, pInterface=3, pVendorId=4, pCaps=5,
  pCount=6, pHardware=8, pEnabled=0x20, pChannel=0x21, pSupported=0x22,
  pCca=0x24, pPower=0x25, pRssi=0x26, pSensitivity=0x27, pPreferred=0x29,
  pScanState=0x30, pScanMask=0x31, pScanPeriod=0x32, pLong=0x34,
  pShort=0x35, pPan=0x36, pStream=0x37, pPromiscuous=0x38, pIdle=0x3b,
  pRaw=0x71, pApi=0xb0, pMinHost=0xb1, pVendor=0x3c01,
  stOk=0, stUnimplemented=2, stArgument=3, stState=4, stCommand=5,
  stInterface=6, stParse=9, stMemory=11, stBusy=12, stProperty=13,
  stReadOnly=21, stReset=114
};
// SET STREAM_RAW fits in 150 unescaped bytes including its HDLC checksum.
// Vendor output shares the HDLC buffer. Escaping works backwards in place.
constexpr unsigned vendorCap=640;
static uint8_t input[192], wire[2*(4+vendorCap+2)+2], hardware[8];
static unsigned used=0, lastStatus=0;
static uint16_t pendingTids=0;
static bool active=false, escaping=false;
static uint8_t power=0, threshold=uint8_t(-75), rssi=0x80, promiscuous=0, idle=0;
static uint16_t scanPeriod=100;
static uint8_t scanMask[16], scanLen=0;

inline uint16_t crc(const uint8_t* data, unsigned n, uint16_t v) {
  // Same reflected polynomial, different initial values and final XORs:
  // Spinel HDLC starts at FFFF and inverts. IEEE 802.15.4 starts at zero.
  while(n--){
    v^=*data++;
    for(unsigned j=0;j<8;++j)v=(v>>1)^((v&1)?0x8408u:0u);
  }
  return v;
}
inline uint16_t le16(const uint8_t* p){return uint16_t(p[0]|(unsigned(p[1])<<8));}
inline bool unpack(const uint8_t*& p, unsigned& n, unsigned& v) {
  v=0;
  for(unsigned shift=0;shift<=14 && n;shift+=7){
    unsigned ch=*p++;--n;
    v|=(ch&127u)<<shift;
    if(!(ch&128u))return true;
  }
  return false;
}
struct Reply {
  unsigned size=0;
  void byte(unsigned v){wire[size++]=uint8_t(v);}
  void word(unsigned v){byte(v);byte(v>>8);}
  void packed(unsigned v){
    while(v>=128){byte(v|128u);v>>=7;}
    byte(v);
  }
  void bytes(const uint8_t* p,unsigned n){while(n--)byte(*p++);}
  Reply(uint8_t tid,unsigned prop){
    byte(0x80u|(tid&15u));byte(6);packed(prop); // PROP_VALUE_IS
  }
  void send(){
    word(crc(wire,size,0xffff)^0xffffu);
    unsigned at=sizeof wire;
    wire[--at]=0x7e;
    while(size){
      const uint8_t c=wire[--size];
      if(c==0x7e||c==0x7d||c==0x11||c==0x13||c==0xf8){
        wire[--at]=c^0x20;wire[--at]=0x7d;
      }else wire[--at]=c;
    }
    wire[--at]=0x7e;
    output(wire+at,sizeof wire-at);
  }
};
inline void status(uint8_t tid,unsigned code){
  lastStatus=code;
  Reply r(tid,pStatus);r.packed(code);r.send();
}
inline void defaults(){
  channel=16;txChannel=rxChannelAfterTxDone=0;
  phyEnabled=streamEnabled=false;pan=0xffff;shortAddr=0xfffe;
  pendingTids=0;power=promiscuous=idle=0;threshold=uint8_t(-75);rssi=0x80;
  scanPeriod=100;scanLen=16;
  for(unsigned i=0;i<16;++i)scanMask[i]=uint8_t(11+i);
  for(unsigned i=0;i<8;++i)eui[i]=hardware[i];
}
inline bool radioChannel(unsigned v){return v>=11 && v<=26;}
inline void transmit(uint8_t tid,const uint8_t* p,unsigned n){
  if(!phyEnabled)return status(tid,stState);
  if(n<2)return status(tid,stParse);
  const unsigned len=le16(p);p+=2;n-=2;
  if(len<5||len>127||len>=n)return status(tid,stArgument);
  const uint8_t* meta=p+len;
  const unsigned count=n-len;
  // The channel byte is mandatory. Unspecified trailing fields take their
  // defaults. The two optional uint32 delay fields must each be complete.
  if(count>16||(count>7&&count<11)||(count>11&&count<15))return status(tid,stParse);
  for(unsigned i=3;i<count&&i<7;++i)if(meta[i]>1)return status(tid,stArgument);
  if(crc(p,len,0))return status(tid,stArgument);
  if(count>=11&&(meta[7]|meta[8]|meta[9]|meta[10]))return status(tid,stUnimplemented);
  const uint8_t tx=meta[0], after=count==16?meta[15]:0;
  if((tx&&!radioChannel(tx))||(after&&!radioChannel(after)))return status(tid,stArgument);
  const uint16_t bit=uint16_t(1u<<tid);
  if(pendingTids&bit)return status(tid,stBusy);
  txChannel=tx;rxChannelAfterTxDone=after;
  pendingTids|=bit;
  // STREAM_RAW metadata is CC C b... (channel, CSMA backoffs, MAC retries).
  // Retransmit the original protected bytes, never regenerate MAC/security fields.
  maxBackoffs=count>1?meta[1]:0;
  maxRetries=count>2?meta[2]:0;
  if(maxBackoffs>5 || maxRetries>7){
    pendingTids&=~bit;
    return status(tid,stArgument);
  }
  if(!enqueue(tid,p,len,count<4||meta[3])){
    pendingTids&=~bit;
    status(tid,stBusy);
  }
}
inline void property(uint8_t tid,unsigned id,bool set,const uint8_t* p,unsigned n){
  if(!set&&n)return status(tid,stParse);
  if(id==pRaw){
    if(!set)return status(tid,stReadOnly);
    return transmit(tid,p,n);
  }
  Reply r(tid,id);
  if(id==pVendor){
    // A SET may optionally carry a trailing NUL. Reject embedded controls.
    if(n&&!p[n-1])--n;
    for(unsigned i=0;i<n;++i)if(p[i]<32||p[i]>126)return status(tid,stArgument);
    // The two validated HDLC FCS octets are still reserved after p[n].
    input[(p-input)+n]=0;
    const unsigned len=vendor(reinterpret_cast<const char*>(p),
                              reinterpret_cast<char*>(wire+r.size),vendorCap);
    if(len>vendorCap)return status(tid,stMemory);
    r.size+=len;r.send();return;
  }
  if(set){
    switch(id){
      case pEnabled: case pIdle: case pStream:
        if(n!=1||p[0]>1)return status(tid,stArgument);
        if(id==pEnabled)phyEnabled=p[0];
        else if(id==pIdle)idle=p[0];
        else streamEnabled=p[0];
        break;
      case pChannel:
        if(n!=1||!radioChannel(p[0]))return status(tid,stArgument);
        channel=p[0];break;
      case pPower: case pCca:
        if(n!=1)return status(tid,stArgument);
        // Requested settings only. No calibrated dBm readback on this radio.
        (id==pPower?power:threshold)=p[0];break;
      case pPromiscuous:
        if(n!=1||p[0]>2)return status(tid,stArgument);
        promiscuous=p[0];break;
      case pLong:
        if(n!=8)return status(tid,stArgument);
        for(unsigned i=0;i<8;++i)eui[i]=p[7-i]; // writePropertyE is BE
        break;
      case pPan: case pShort: case pScanPeriod:
        if(n!=2)return status(tid,stArgument);
        if(id==pPan)pan=le16(p);
        else if(id==pShort)shortAddr=le16(p);
        else scanPeriod=le16(p);
        break;
      case pScanMask:
        if(n>16)return status(tid,stArgument);
        for(unsigned i=0;i<n;++i)if(!radioChannel(p[i]))return status(tid,stArgument);
        scanLen=n;
        for(unsigned i=0;i<n;++i)scanMask[i]=p[i];
        break;
      case pScanState:
        if(n!=1)return status(tid,stArgument);
        if(p[0])return status(tid,stUnimplemented);
        break;
      default:return status(tid,stReadOnly);
    }
  }
  switch(id){
    case pStatus:r.packed(lastStatus);break;
    case pVersion:r.packed(4);r.packed(3);break;
    case pFirmware:{
      const char version[]="Dual154/ESP8266 ZOH Spinel subset";
      r.bytes(reinterpret_cast<const uint8_t*>(version),sizeof version);break;
    }
    case pInterface:r.packed(3);break;
    case pApi:r.packed(10);break;
    case pMinHost:r.packed(4);break;
    case pVendorId:r.packed(0);break;
    case pCount:r.byte(1);break;
    case pCaps:break;
    case pHardware:case pLong:
      for(unsigned i=0;i<8;++i)r.byte((id==pLong?eui:hardware)[7-i]);
      break;
    case pEnabled:r.byte(phyEnabled);break;
    case pChannel:r.byte(channel);break;
    case pSupported:case pPreferred:
      for(unsigned i=11;i<=26;++i)r.byte(i);
      break;
    case pPower:r.byte(power);break;
    case pCca:r.byte(threshold);break;
    case pRssi:r.byte(rssi);break;
    case pSensitivity:r.byte(uint8_t(-100));break; // ZOH StackContext default
    case pShort:r.word(shortAddr);break;
    case pPan:r.word(pan);break;
    case pStream:r.byte(streamEnabled);break;
    case pIdle:r.byte(idle);break;
    case pPromiscuous:r.byte(promiscuous);break;
    case pScanState:r.byte(0);break;
    case pScanPeriod:r.word(scanPeriod);break;
    case pScanMask:r.bytes(scanMask,scanLen);break;
    default:return status(tid,stProperty);
  }
  r.send();
}
inline void dispatch(unsigned len){
  if(len<2||(input[0]&0xc0)!=0x80)return;
  const uint8_t tid=input[0]&15;
  if(input[0]&0x30)return status(tid,stInterface);
  const uint8_t* p=input+1;
  unsigned n=len-1,cmd,id;
  if(!unpack(p,n,cmd))return status(tid,stParse);
  if(cmd==0)return status(tid,stOk); // NOOP heartbeat
  if(cmd==1){
    if(n>1||(n&&p[0]!=1&&p[0]!=2))return status(tid,stUnimplemented);
    defaults();++resetCount;return status(0,stReset);
  }
  if(cmd!=2&&cmd!=3)return status(tid,stCommand);
  if(!unpack(p,n,id))return status(tid,stParse);
  property(tid,id,cmd==3,p,n);
}
} // namespace detail

inline void begin(){
  for(unsigned i=0;i<8;++i)detail::hardware[i]=eui[i];
  detail::defaults();
  detail::used=detail::lastStatus=0;resetCount=0;
  detail::active=detail::escaping=false;
}
inline void feed(uint8_t octet){
  using namespace detail;
  if(octet==0x7e){
    if(active&&!escaping&&used>=4&&crc(input,used,0xffff)==0xf0b8)dispatch(used-2);
    active=true;escaping=false;used=0;return;
  }
  if(!active)return;
  if(escaping){octet^=0x20;escaping=false;}
  else if(octet==0x7d){escaping=true;return;}
  if(used>=sizeof input){active=false;return;}
  input[used++]=octet;
}
inline void rx(const uint8_t* psduInclFCS,unsigned length,int rssi,unsigned lqi){
  if(!phyEnabled||!streamEnabled||!psduInclFCS||length<5||length>127||
     detail::crc(psduInclFCS,length,0))return;
  detail::rssi=uint8_t(rssi < -128 ? -128 : rssi > 127 ? 127 : rssi);
  detail::Reply r(0,detail::pRaw);
  r.word(length);r.bytes(psduInclFCS,length);
  r.byte(detail::rssi);r.byte(0x80);r.word(0); // no measured noise floor
  r.word(2);r.byte(channel);r.byte(lqi>255?255:lqi);
  r.word(0); // empty vendor metadata
  r.send();
}
inline void txDone(uint8_t tid,unsigned status,bool pending){
  if(tid>15||!(detail::pendingTids&(1u<<tid)))return;
  detail::pendingTids&=~(1u<<tid);
  detail::lastStatus=status;
  detail::Reply r(tid,detail::pStatus);
  r.packed(status);r.byte(pending);r.byte(0); // frame pending, header updated
  r.send();
}
} // namespace zoh
