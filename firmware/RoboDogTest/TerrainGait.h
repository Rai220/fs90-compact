#pragma once
#include "TerrainGaitTables.h"

// Call reset before starting and tick once per 20 ms sample. Only the front two
// measured hip angles enter the disturbance detector; targets are mechanical degrees.
class TerrainGait {
public:
  void reset() {
    phase_=age_=cycles_=entries_=hits_=wait_=remaining_=0;
    high_=false; score_=0;
    for (int j=0;j<8;++j) q_[j]=home(j);
  }
  // Modes 1 and 2 isolate the two trajectories for paired simulation ablations.
  void comparisonMode(int mode) { comparison_=mode; }
  int state() const { return high_ ? 1 : 0; }
  int switches() const { return entries_; }
  int cycles() const { return cycles_; }
  double target(int joint) const { return joint>=0 && joint<8 ? q_[joint]*0.01 : 0.0; }

  void tick(float leftHip, float rightHip, int direction, int turn) {
    using namespace terrain_gait_data;
    if (direction!=1 || turn!=0) {
      high_=false; hits_=wait_=remaining_=0; score_=0; age_=0;
      if (!direction && !turn) {
        phase_=0;
        for (int j=0;j<8;++j) slew(j,home(j));
        return;
      }
      if (advance(190)) ++cycles_;
      const int yaw=turn*(direction<0?-1:1);
      for (int j=0;j<8;++j) {
        int leg=j/2,column=(leg>=2?2:0)+j%2;
        int phase=(direction<0?10000-phase_:phase_)+((leg==1||leg==2)?5000:0);
        phase%=10000;
        int g=interpolate(steering,phase,column);
        const bool inner=yaw>0?leg%2==0:yaw<0 && leg%2==1;
        if (inner) {
          const int backwards=interpolate(steering,phase,column+4);
          g=direction==0?backwards:roundDivide(5*g+3*backwards,8);
        }
        slew(j,g);
      }
      return;
    }
    if (age_>50 && !high_ && comparison_==0) {
      const int bin=phase_/500;
      float excess=hipExcess(0,leftHip,flatHipTenths[bin][0])
                 +hipExcess(2,rightHip,flatHipTenths[bin][1]);
      score_+=0.22f*(excess-score_);
      if (score_>margin) ++hits_;
      else if (hits_>0) --hits_;
      if (hits_>=2 && !wait_) {
        high_=true; ++entries_; remaining_=holdCycles;
        phase_=hits_=0; score_=0;
      }
    }
    if (comparison_==2) high_=true;
    const bool useHigh=high_;
    if(age_<10000000) ++age_;
    if(wait_) --wait_;
    if(advance(useHigh?recoveryAdvance:cruiseAdvance)) {
      ++cycles_;
      if(high_ && comparison_!=2 && --remaining_<=0) {
        high_=false; wait_=rearmFrames; score_=0;
      }
    }
    for (int j=0;j<8;++j) {
      int g=interpolate(useHigh?recovery:cruise,phase_,j);
      if(age_<25) g=home(j)+roundDivide((g-home(j))*age_,25);
      slew(j,g);
    }
  }
private:
  static int home(int j) { return (j<4?1:-1)*(j%2?4000:-2000); }
  static int roundDivide(int value,int denominator) {
    // Nearest with exact ties toward positive infinity, including negative poses.
    const int shifted=value+denominator/2;
    return shifted>=0?shifted/denominator:-((-shifted+denominator-1)/denominator);
  }
  static int interpolate(const int16_t table[][8],int phase,int column) {
    const int row=phase/100, fraction=phase%100;
    return roundDivide(table[row][column]*(100-fraction)+table[(row+1)%100][column]*fraction,100);
  }
  float hipExcess(int joint,float measured,int expectedTenths) const {
    float delta=q_[joint]*0.01f-measured;
    if(delta<0) delta=-delta;
    delta-=expectedTenths*0.1f;
    return delta>0 ? delta : 0;
  }
  bool advance(int n) {
    phase_+=n;
    if(phase_<10000)return false;
    phase_-=10000; return true;
  }
  void slew(int j,int goal) {
    int delta=goal-q_[j];
    q_[j]+=delta< -700?-700:delta>700?700:delta;
  }
  int q_[8]={},phase_=0,age_=0,cycles_=0,entries_=0,hits_=0,wait_=0,remaining_=0,comparison_=0;
  bool high_=false;
  float score_=0;
};
