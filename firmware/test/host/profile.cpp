// Native optimized controller math only. No ADC, serial, PWM or robot dynamics.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>
#include "../../RoboDogTest/TerrainGait.h"
#include "../../RoboDogTest/Actions.h"

using Clock = std::chrono::steady_clock;
constexpr int groups = 100, ticks = 1000;

template<class Step> void profile(const char *name, Step step){
  std::vector<double> measurements;
  double checksum=0;
  for(int group=-1;group<groups;group++){
    const auto start=Clock::now();
    for(int tick=0;tick<ticks;tick++)checksum+=step(tick);
    const auto elapsed=std::chrono::duration<double,std::micro>(Clock::now()-start).count();
    if(group>=0)measurements.push_back(elapsed/ticks);
  }
  std::sort(measurements.begin(),measurements.end());
  std::printf("%s %.6f %.6f %.6f %.3f\n",name,measurements[49],measurements[94],measurements[99],checksum);
}
int main(){
  TerrainGait gait;
  gait.reset();
  float left=homePose[0],right=homePose[2];
  profile("terrain",[&](int i){
    // Inject bounded mock ADC variations, periodically change steering.
    gait.tick(left+(i%50==0?3.f:0.f),right-(i%65==0?4.f:0.f),1,(i/250)%3-1);
    left=gait.target(0);right=gait.target(2);
    double sum=0;for(int j=0;j<8;j++)sum+=(j+1)*gait.target(j);return sum;
  });
  float pose[8];std::copy(homePose,homePose+8,pose);
  ActionPlayer action;
  action.start(ActionId::Run,pose,8);
  profile("run",[&](int){
    if(action.tick(pose))action.start(ActionId::Run,pose,8);
    double sum=0;for(int j=0;j<8;j++)sum+=(j+1)*pose[j];return sum;
  });
}
