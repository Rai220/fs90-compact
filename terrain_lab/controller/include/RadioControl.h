#pragma once
#include <stdint.h>

namespace terrain {
// Five little-endian words. stamp is echoed from a fresh robot status response.
enum class RadioAction:uint32_t { None, ArmPark, ArmEdge, Stand, Forward, Back, Left, Right, TurnLeft, TurnRight, Off, ArmCrawl, ArmAuto, ArmTraverse, ArmStride };
struct RadioPacket {uint32_t generation,client,sequence,stamp;RadioAction action;};
static_assert(sizeof(RadioPacket)==20,"wire format");
struct RadioLease {
  uint32_t generation=1,owner=0,sequence=0,last=0;
  bool releaseRequired=false;
  void invalidate(){
    if(++generation==0)++generation;
    owner=0;sequence=0;releaseRequired=false;
  }
  RadioAction timeout(uint32_t now){
    if(!owner)return RadioAction::None;
    if(now-last>=1200)return RadioAction::Off;
    if(now-last>=350&&!releaseRequired){releaseRequired=true;return RadioAction::Stand;}
    return RadioAction::None;
  }
  // mode: 0 torque off, 1 checking the ARM pose, 2 armed, 3 other bus operation.
  RadioAction accept(const RadioPacket& p,uint32_t now,int mode){
    using A=RadioAction;
    if(!p.client||!p.sequence||p.generation!=generation||now-p.stamp>250||
       p.action<=A::None||p.action>A::ArmStride)return A::None;
    if(p.action==A::Off)return A::Off;
    if(p.action==A::ArmPark||p.action==A::ArmEdge||p.action==A::ArmCrawl||p.action==A::ArmAuto||p.action==A::ArmTraverse||p.action==A::ArmStride){
      if(mode||owner)return A::None;
      invalidate();owner=p.client;sequence=p.sequence;last=p.stamp;
      return p.action;
    }
    if(p.client!=owner||p.sequence<=sequence||(mode!=1&&mode!=2)||int32_t(p.stamp-last)<0)return A::None;
    sequence=p.sequence;
    if(p.action!=A::Stand&&(releaseRequired||mode!=2))return A::None;
    last=p.stamp;releaseRequired=false;
    return p.action;
  }
};
}
