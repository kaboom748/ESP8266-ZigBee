// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <string.h>

// Local simulator for HA temperature, humidity and battery state.
// Match the existing Zigbee2MQTT WSDCGQ01LM converter via the Basic model ID.
// The simulated cell is independent of the board's physical DC power source.
namespace zigsensor {
constexpr uint16_t power=0x0001, temperature=0x0402, humidity=0x0405;
constexpr uint16_t lumiCode=0x115f, lumiAttribute=0xff01, defaultMv=2970;
constexpr uint8_t endpoint=1;
constexpr char model[]="lumi.sensor_ht";
constexpr char manufacturer[]="LUMI";
constexpr char version[]="0.2.10";
constexpr uint8_t descriptor[]={
  16,endpoint,4,1,2,3,0,4, 0,0,1,0,2,4,5,4, 0
}; // length, EP, profile 0104, device 0302, version, four inputs, no outputs
static_assert(sizeof descriptor==descriptor[0]+1,"simple descriptor length");

struct Readings {
  int16_t temp;
  uint16_t rh,mv;
  constexpr Readings(int16_t t=2250,uint16_t h=4800,uint16_t m=defaultMv):temp(t),rh(h),mv(m){}
  bool set(int t,int h,int millivolts){
    if(t < -4000||t>8500||h<0||h>10000||millivolts<2000||millivolts>3300)return false;
    temp=int16_t(t);rh=uint16_t(h);mv=uint16_t(millivolts);return true;
  }
  bool set(int t,int h){return set(t,h,mv);}
  // Zigbee2MQTT WSDCGQ01LM battery.voltageToPercentage, rounded and clamped.
  unsigned battery()const{return mv<=2850?0:mv>=3000?100:((mv-2850u)*100u+75u)/150u;}
  uint16_t value(uint16_t cluster)const{return cluster==temperature?uint16_t(temp):rh;}
};

inline bool number(const char*& p,int& out){
  if(*p<'0'||*p>'9')return false;
  out=0;
  while(*p>='0'&&*p<='9'){
    out=out*10+(*p++-'0');
    if(out>10000)return false;
  }
  return true;
}
// An omitted voltage preserves the current value. Reject invalid input atomically.
inline bool parse(const char* p,Readings& values){
  if(!p)return false;
  const bool negative=*p=='-';
  if(negative)++p;
  int t,h,mv=values.mv;
  if(!number(p,t)||*p++!=' '||!number(p,h))return false;
  if(*p&&(*p++!=' '||!number(p,mv)||*p))return false;
  return values.set(negative?-t:t,h,mv);
}

inline void put16(uint8_t* out,uint16_t v){out[0]=uint8_t(v);out[1]=uint8_t(v>>8);}
inline uint8_t type(uint16_t cluster){return cluster==temperature?0x29:0x21;}

// Xiaomi's FF01 string contains binary typed fields. Include just field 1
// (uint16 in mV). The four binary octets may include zero.
inline void lumiValue(uint8_t* out,const Readings& v){
  out[0]=0x42;out[1]=4;out[2]=1;out[3]=0x21;put16(out+4,v.mv);
}

// Read Attributes response body, including the individual status per attribute.
inline unsigned attribute(uint8_t* out,unsigned capacity,uint16_t cluster,
                          uint16_t attr,const Readings& v,bool router=false){
  if(capacity<3)return 0;
  if(!cluster&&attr==lumiAttribute){
    if(capacity<9)return 0;
    put16(out,attr);out[2]=0;lumiValue(out+3,v);return 9;
  }
  const char* str=nullptr;
  uint16_t value=0;
  uint8_t kind=0;
  if(attr==0xfffd){kind=0x21;value=1;}
  else if(!cluster){
    if(attr==4||attr==5||attr==0x4000){
      kind=0x42;
      str=router?(attr==4?"ESP8266":attr==5?"KaBoOm748 Router":"0.3.20"):
                 (attr==4?manufacturer:attr==5?model:version);
    }else if(attr<=3||attr==7){
      kind=attr==7?0x30:0x20;value=attr==0?3:attr==7?4:1;
    }
  }else if(cluster==power&&(attr==0x20||attr==0x21)){
    kind=0x20;value=attr==0x20?(v.mv+50u)/100u:2u*v.battery();
  }else if((cluster==temperature||cluster==humidity)&&attr<=2){
    kind=type(cluster);
    if(!attr)value=v.value(cluster);
    else if(cluster==temperature)value=attr==1?uint16_t(-4000):8500;
    else value=attr==1?0:10000;
  }
  const unsigned len=str?strlen(str):0;
  const unsigned size=!kind?3:str?5+len:kind==0x20||kind==0x30?5:6;
  if(size>capacity)return 0;
  put16(out,attr);out[2]=kind?0:0x86;
  if(!kind)return 3;
  out[3]=kind;
  if(str){out[4]=uint8_t(len);memcpy(out+5,str,len);}
  else if(size==5)out[4]=uint8_t(value);
  else put16(out+4,value);
  return size;
}

// Build the complete ZCL response (APS handled by the caller). A request
// that will not fit gets a bounded failure instead of a truncated success.
inline unsigned read(uint16_t cluster,const uint8_t* request,unsigned size,
                     const Readings& v,uint8_t* out,unsigned capacity,bool router=false){
  if((cluster&&cluster!=power&&cluster!=temperature&&cluster!=humidity)||!request||size<5||
     !(size&1)||(request[0]&0xeb)||!out)return 0;
  const bool vendor=request[0]&4;
  const unsigned head=vendor?5u:3u;
  if(size<head+2||capacity<head+2||request[head-1])return 0;
  if(vendor&&(cluster||request[1]!=uint8_t(lumiCode)||request[2]!=(lumiCode>>8)))return 0;
  out[0]=vendor?0x1c:0x18;
  if(vendor)put16(out+1,lumiCode);
  out[head-2]=request[head-2];out[head-1]=1;
  unsigned at=head;
  for(unsigned i=head;i+1<size;i+=2){
    const uint16_t id=uint16_t(request[i])|(uint16_t(request[i+1])<<8);
    const unsigned used=attribute(out+at,capacity-at,cluster,id,v,router);
    if(!used){out[head-1]=0x0b;out[head]=0;out[head+1]=0x89;return head+2;}
    at+=used;
  }
  return at;
}

constexpr unsigned reportLength=16;
constexpr unsigned lumiReportLength=21;
inline void lumiReport(const Readings& v,uint8_t apsSeq,uint8_t zclSeq,
                       uint8_t (&a)[lumiReportLength]){
  a[0]=0;a[1]=1;put16(a+2,0);put16(a+4,0x0104);
  a[6]=endpoint;a[7]=apsSeq;
  a[8]=0x1c;put16(a+9,lumiCode);a[11]=zclSeq;a[12]=0x0a;
  put16(a+13,lumiAttribute);lumiValue(a+15,v);
}
inline bool report(uint16_t cluster,const Readings& v,uint8_t apsSeq,
                   uint8_t zclSeq,uint8_t (&a)[reportLength]){
  if(cluster!=temperature&&cluster!=humidity)return false;
  a[0]=0;a[1]=1;put16(a+2,cluster);put16(a+4,0x0104);
  a[6]=endpoint;a[7]=apsSeq;
  a[8]=0x18;a[9]=zclSeq;a[10]=0x0a; // server to client, Report Attributes
  put16(a+11,0);a[13]=type(cluster);put16(a+14,v.value(cluster));
  return true;
}
}
