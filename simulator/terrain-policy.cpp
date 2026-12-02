#include "../firmware/RoboDogTest/TerrainGait.h"
static TerrainGait policy;
extern "C" {
  void reset(){ policy.reset(); }
  void comparison(int mode){ policy.comparisonMode(mode); }
  void tick(float left,float right,int direction,int turn){ policy.tick(left,right,direction,turn); }
  double target(int joint){ return policy.target(joint); }
  int state(){ return policy.state(); }
  int switches(){ return policy.switches(); }
  int cycles(){ return policy.cycles(); }
}
