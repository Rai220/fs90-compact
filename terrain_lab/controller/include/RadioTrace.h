#pragma once
#include "TracePacket.h"

namespace terrain {
struct RadioCapture {
  uint32_t session=0,owner=0,count=0;
  float roll=0,pitch=0;
  bool open=false,edge=false,knee=false,group=false;
  char end[112]{};
  bool crawl=false,autoGait=false,traverse=false,bankStride=false;
};
struct RadioTrace {
  static constexpr uint32_t depth=128,limit=9000;
  RadioCapture info;
  KneeTracePacket frames[depth];
  void append(const KneeTracePacket& p){
    if(info.open&&p.frame.sequence==info.count&&info.count<limit){
      frames[info.count%depth]=p;++info.count;
    }
  }
  bool copy(uint32_t session,uint32_t index,KneeTracePacket& out)const{
    if(!session||session!=info.session||index>=info.count||info.count-index>depth)return false;
    out=frames[index%depth];return true;
  }
};
}
