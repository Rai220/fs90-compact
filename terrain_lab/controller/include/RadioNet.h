#pragma once
#include "RadioControl.h"
#include "RadioTrace.h"

namespace terrain {
struct RadioStatus {
  uint32_t generation=0,owner=0;
  int mode=0,direction=0,state=0,valid=0,speed=0,lag=0,joint=0,rail=0;
  bool releaseRequired=false,delayed=false;
  int selectedGait=-1;
  char note[112]{};
};
namespace radio {
bool enabled();
void restore();
void setupCommand(bool enable);
void info();
uint32_t bootGeneration();
bool take(RadioPacket& packet);
void publish(const RadioStatus& state);
void beginCapture(const RadioCapture& capture);
void record(const KneeTracePacket& packet);
void endCapture(const char* reason);
}
}
