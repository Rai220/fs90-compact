#pragma once
#include <stdint.h>
struct Micolink {
  uint8_t buf[71]{}, count=0;
  uint32_t stamp=0, distance=0;
  float angularX=0,angularY=0;
  bool received=false, rangeOK=false, flowOK=false;
  void byte(uint8_t b,uint32_t now){
    if(!count && b!=0xef)return;
    buf[count++]=b;
    if(count==6 && buf[5]>64){count=0;return;}
    if(count<7 || count<buf[5]+7)return;
    uint8_t sum=0;
    for(unsigned i=0;i<count-1u;i++)sum+=buf[i];
    if(sum==b && buf[3]==0x51 && buf[5]==20){
      const uint8_t *p=buf+6;
      distance=uint32_t(p[4])|(uint32_t(p[5])<<8)|(uint32_t(p[6])<<16)|(uint32_t(p[7])<<24);
      angularX=int16_t(p[12]|(uint16_t(p[13])<<8))*.01f;
      angularY=int16_t(p[14]|(uint16_t(p[15])<<8))*.01f;
      rangeOK=p[10]==1 && distance>=80 && distance<=500;
      flowOK=p[17]==1 && p[16]>=40;
      received=true;stamp=now;
    }
    count=0;
  }
};
