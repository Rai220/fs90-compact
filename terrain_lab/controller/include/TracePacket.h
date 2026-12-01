#pragma once
#include <stdint.h>
#include <stddef.h>

namespace terrain {
// ESP32 little-endian binary32. The F2 line carries this fixed-size record in hex plus CRC-16/CCITT-FALSE.
struct TracePacket {
  uint32_t sequence;
  float raw[11],measured[12],command[5],decision[8],target[12];
  uint32_t startUs,lateUs,environmentUs,feedbackUs,workUs;
  int32_t outcome; // 0 sent, 1..12 tracking, 13 attitude, 14 deadline before send, 15 deadline after send
  int16_t load[12];
  uint8_t voltageDeci[12],tempC[12];
};
static_assert(sizeof(TracePacket)==268,"Serial format disagrees with usb.py");
constexpr size_t TRACE_LINE_SIZE=3+sizeof(TracePacket)*2+4+1;
struct KneeTracePacket {
  TracePacket frame;
  float baseHz;
  uint32_t flags; // bits 0..3 identify held knees; bit 4 marks an automatic rate request.
};
static_assert(sizeof(KneeTracePacket)==276,"F3 record disagrees with usb.py");
constexpr size_t KNEE_LINE_SIZE=3+sizeof(KneeTracePacket)*2+4+1;
template<class Packet,size_t Size>
inline void packetLine(const Packet &p,char (&line)[Size],char type,char version){
  static_assert(Size==3+sizeof(Packet)*2+4+1,"Incorrect USB line size");
  static constexpr char digits[]="0123456789abcdef";
  const auto bytes=reinterpret_cast<const uint8_t*>(&p);
  line[0]=type;line[1]=version;line[2]=' ';
  uint16_t crc=0xffff;
  size_t pos=3;
  for(size_t i=0;i<sizeof(p);i++){
    const uint8_t b=bytes[i];
    line[pos++]=digits[b>>4];line[pos++]=digits[b&15];
    crc^=uint16_t(b)<<8;
    for(int bit=0;bit<8;bit++)crc=crc&0x8000?uint16_t((crc<<1)^0x1021):uint16_t(crc<<1);
  }
  for(int shift=12;shift>=0;shift-=4)line[pos++]=digits[(crc>>shift)&15];
  line[pos]='\n';
}
inline void traceLine(const TracePacket &p,char (&line)[TRACE_LINE_SIZE]){packetLine(p,line,'F','2');}
struct LegPacket {
  uint32_t us;
  uint16_t sequence;
  int16_t targetCd[3],measuredCd[3],load[3];
  uint8_t voltage[3],temperature[3],fault,leg;
};
static_assert(sizeof(LegPacket)==32,"L1 frame must match the USB decoder");
}
