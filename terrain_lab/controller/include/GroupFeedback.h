#pragma once
#include <stdint.h>

namespace terrain {
constexpr int GROUP_JOINTS=12,GROUP_BYTES=8,GROUP_REPLY_BYTES=6+GROUP_BYTES;
constexpr uint16_t ALL_JOINTS=(1u<<GROUP_JOINTS)-1;
struct VoltageFault {int id=0,decivolts=0;};
inline bool railOutOfRange(int dV){return dV<102||dV>127;}
struct ServoReading{
  int ticks,load,decivolts,temperature;
  bool usable()const{return ticks>=0&&ticks<=4095&&!railOutOfRange(decivolts)&&temperature>=0&&temperature<65;}
};
// The status packets follow the requested ID order. A missing reply, bad checksum or status error invalidates the batch.
inline uint16_t decodeGroup(const uint8_t* bytes,int count,ServoReading (&samples)[GROUP_JOINTS],VoltageFault* fault=nullptr){
  if(fault)*fault={};
  VoltageFault first;
  if(count<=0||count>GROUP_JOINTS*GROUP_REPLY_BYTES)return ALL_JOINTS;
  uint16_t missing=ALL_JOINTS;
  unsigned last=0;
  for(int pos=0;pos+GROUP_REPLY_BYTES<=count;pos+=GROUP_REPLY_BYTES){
    const uint8_t* p=bytes+pos;
    if(p[0]!=0xff||p[1]!=0xff||p[2]<=last||p[2]>GROUP_JOINTS||p[3]!=GROUP_BYTES+2)return ALL_JOINTS;
    last=p[2];
    uint8_t sum=0;
    for(int i=2;i<GROUP_REPLY_BYTES;i++)sum+=p[i];
    if(sum!=0xff||p[4])continue;
    const int rawLoad=p[9]|(int(p[10])<<8);
    if(rawLoad>2047)continue;
    ServoReading value{p[5]|(int(p[6])<<8),(rawLoad&1024)?-(rawLoad&1023):rawLoad,p[11],p[12]};
    if(!first.id&&railOutOfRange(value.decivolts))first={int(last),value.decivolts};
    if(value.usable()){
      samples[last-1]=value;
      missing&=~(1u<<(last-1));
    }
  }
  if(fault&&count%GROUP_REPLY_BYTES==0)*fault=first;
  return missing;
}
}
