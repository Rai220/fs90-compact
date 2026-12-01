#include <array>
#include <map>
#pragma once
// Host substitute for the board's ports. The firmware loop, controller, clock and trace encoder are real.
#include <cassert>
#include "SCS.h"
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <string>
#include <vector>
using std::isfinite;
constexpr int SERIAL_8N1=0,OUTPUT_OPEN_DRAIN=0,HIGH=1,LOW=0;
constexpr int SMS_STS_PRESENT_POSITION_L=56,SMS_STS_MODE=33,SMS_STS_TORQUE_ENABLE=40,SMS_STS_TORQUE_LIMIT_L=48;
inline uint64_t testNow=0;
inline uint32_t micros(){return uint32_t(testNow);}
inline uint32_t millis(){return uint32_t(testNow/1000);}
inline void delay(int ms){testNow+=1000*ms;}
inline void pinMode(int,int){}
inline void digitalWrite(int,int){}
inline std::string actions;
struct Port {
  std::string input,output;
  int space=2048;
  void begin(int,int=0,int=0,int=0){}
  void setTxBufferSize(int){}
  int availableForWrite(){return space;}
  void flush(bool){}
  int available(){return input.size();}
  int read(){int c=input[0];input.erase(0,1);return c;}
  void println(const char* text){output+=std::string(text)+"\n";}
  void printf(const char* fmt,...){
    char buffer[1024];va_list v;va_start(v,fmt);vsnprintf(buffer,sizeof buffer,fmt,v);va_end(v);output+=buffer;
  }
  void write(const uint8_t* bytes,size_t len){
    assert(space>=int(len));actions+='L';output.append((const char*)bytes,len);
  }
};
inline Port Serial,Serial1,Serial2;
#include "RadioNet.h"
#ifndef TERRAIN_HTTP_FIXTURE
namespace terrain { namespace radio {
inline bool active=false,queued=false;
inline RadioStatus status;
inline RadioTrace trace;
inline void beginCapture(const RadioCapture& c){trace.info=c;}
inline void record(const KneeTracePacket& p){trace.append(p);}
inline void endCapture(const char* reason){if(trace.info.open){trace.info.open=false;snprintf(trace.info.end,sizeof trace.info.end,"%s",reason);}}
inline RadioPacket input;
inline bool enabled(){return active;}
inline void restore(){}
inline uint32_t bootGeneration(){return 0xabc123u;}
inline void info(){Serial.println(active?"RADIO ON":"RADIO OFF");}
inline void setupCommand(bool on){active=on;info();}
inline void publish(const RadioStatus& s){status=s;}
inline bool take(RadioPacket& p){if(!queued)return false;p=input;queued=false;return true;}
}}
#endif
struct FakeWire {
  int idx=0;bool imu=true,failFinal=false;uint32_t previousRead=0;std::array<int16_t,7> axes{0,0,16384,0,0,0,0};
  void begin(int,int,int){}
  void setTimeOut(int){}
  void beginTransmission(int){}
  void write(int){}
  int endTransmission(bool=true){return 0;}
  int requestFrom(uint8_t,uint8_t n){uint32_t gap=micros()-previousRead;previousRead=micros();testNow+=432;idx=0;return imu&&!(failFinal&&gap<15000)?n:0;}
  int read(){int j=idx++;return (uint16_t(axes[j/2])>>(j%2?0:8))&255;}
};
inline FakeWire Wire;
#ifdef TERRAIN_HTTP_FIXTURE
#include "phone_sdk.h"
#else
struct Preferences{
  void begin(const char*,bool){}
  int getInt(const char*,int d){return d;}
  size_t putInt(const char*,int){return sizeof(int);}
  std::map<std::string,std::vector<uint8_t>> blobs;bool refuseSave=false;
  size_t getBytesLength(const char* k){return blobs.count(k)?blobs[k].size():0;}
  size_t getBytes(const char* k,void* out,size_t n){
    if(getBytesLength(k)!=n)return 0;
    memcpy(out,blobs[k].data(),n);return n;
  }
  size_t putBytes(const char* k,const void* v,size_t n){
    if(refuseSave)return 0;
    auto p=static_cast<const uint8_t*>(v);blobs[k]={p,p+n};return n;
  }
};
#endif
struct VL53L4CD{
  int distance=160,last_status=0;struct{int range_status=0;}ranging_data;
  bool init(){return true;}
  bool setRangeTiming(int,int){return true;}
  void startContinuous(){}
  void setAddress(int){}
  void setTimeout(int){}
  bool dataReady(){testNow+=30;return true;}
  int read(bool){testNow+=60;return distance;}
};
struct SMS_STS:public SCS{
  std::string fault="absent";
  int groupPolls=0;
  unsigned groupUs=2500;
  std::vector<uint8_t> tx;
  void rFlushSCS()override{tx.clear();}
  void wFlushSCS()override{}
  int writeSCS(uint8_t b)override{tx.push_back(b);return 1;}
  int writeSCS(uint8_t* p,int n)override{tx.insert(tx.end(),p,p+n);return n;}
  int readSCS(uint8_t*,int)override{assert(false);return 0;}
  int readSCS(uint8_t* dst,int n,unsigned long timeout)override{
    // This is the serial boundary. SCS.cpp from the pinned SDK constructs the actual transmitted bytes.
    assert(n==168&&timeout==12&&tx.size()==20);
    assert(tx[0]==255&&tx[1]==255&&tx[2]==254&&tx[3]==16&&tx[4]==130&&tx[5]==56&&tx[6]==8);
    uint8_t sum=0;for(size_t i=2;i<tx.size();i++)sum+=tx[i];assert(sum==255);
    for(int j=0;j<12;j++)assert(tx[7+j]==j+1);
    groupPolls++;
    if(fault=="absent"){testNow+=12000;return 0;}
    testNow+=groupUs;
    int used=0;
    for(int id=1;id<=12;id++){
      if(id==7&&fault=="missing")continue;
      int ticks=2048+positions[id],load=id*10+(id%2?1024:0);
      uint8_t rec[]={255,255,uint8_t(id),10,0,uint8_t(ticks),uint8_t(ticks>>8),0,0,uint8_t(load),uint8_t(load>>8),uint8_t(102+id),uint8_t(26+id),0};
      if(id==7){
        if(fault=="status")rec[4]=1;
        if(fault=="voltage"||fault=="checksum")rec[11]=99;
        if(fault=="overvoltage")rec[11]=130;
        if(fault=="temperature")rec[12]=65;
        if(fault=="duplicate")rec[2]=6;
        if(fault=="position")rec[6]=16;
      }
      for(int k=2;k<13;k++)rec[13]+=rec[k];
      rec[13]=~rec[13];if(fault=="checksum"&&id==7)rec[13]++;
      memcpy(dst+used,rec,sizeof rec);used+=sizeof rec;
    }
    return used-(fault=="truncated"?1:0);
  }

  Port* pSerial=nullptr;int IOTimeOut=2;
  unsigned readUs=395,writeUs=1040;int failId=0,present=0,reads=0,enables=0,writes=0,positions[13]{};
  int legBase=0,targets[3]{},legEnableFail=0;bool legHot=false,legUnder=false;
  void checkId(int id){if(legBase)assert(id>=legBase&&id<legBase+3);}
  int FeedBack(int id){checkId(id);testNow+=readUs;reads++;present=id;return id==failId?-1:15;}
  int torqueId=0,wrongModeId=0,movingId=0;
  int ReadPos(int){return 2048+positions[present]+(movingId==present&&reads%2?20:0);}
  int ReadVoltage(int){return legUnder?95:102+present;}
  int ReadTemper(int){return legHot?65:26+present;}
  int ReadLoad(int){return present%2?-present*10:present*10;}
  int readByte(int id,int reg){checkId(id);return (reg==SMS_STS_TORQUE_ENABLE&&id==torqueId)||(reg==SMS_STS_MODE&&id==wrongModeId);}
  int writeWord(int id,int,int){checkId(id);return fault=="limit_ack"?0:1;}
  int readWord(int,int){return 270;}
  int EnableTorque(int id,int on){if(on)checkId(id);actions+=on?'A':'O';enables+=on;testNow+=80;return on&&id==legEnableFail?0:1;}
  void SyncWritePosEx(uint8_t* ids,int n,int16_t* pos,uint16_t*,uint8_t*){
    if(legBase){assert(n==3);for(int i=0;i<3;i++){assert(ids[i]==legBase+i);targets[i]=pos[i]-2048;}}
    writes++;actions+='W';testNow+=writeUs;
  }
  int benchSpeed=0,benchAcc=0;
  int WritePosEx(int id,int pos,int speed,int acc){checkId(id);if(legBase)targets[id-legBase]=pos-2048;
    writes++;actions+='B';benchSpeed=speed;benchAcc=acc;return fault=="target_ack"&&writes==2?0:1;}
};
