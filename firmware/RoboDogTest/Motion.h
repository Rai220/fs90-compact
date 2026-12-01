// Body-frame angles, degrees. Positive pitch moves a downward limb towards the nose.
#pragma once
#include <math.h>
#include "GaitTable.h"
#include "SmoothGaitTable.h"
static const float homePose[8]={-20,40,-20,40,20,-40,20,-40};
static const float lowerAngle[8]={-32,24,-32,24,-8,-64,-8,-64};
static const float upperAngle[8]={8,64,8,64,32,-24,32,-24};
inline float bounded(float v,float low,float high){return v<low?low:v>high?high:v;}
struct Gait {
  float phase=0, amplitude=0, highMix=0, smoothMix=0;
  float leftStride=1, rightStride=1;
  int direction=1;
  void reset(){phase=0;amplitude=0;highMix=smoothMix=0;direction=1;leftStride=rightStride=1;}
  void tick(float hz,int requested,bool high=false,int turn=0,bool smooth=false) {
    smoothMix=amplitude==0?float(smooth):bounded(smoothMix+(smooth?.04f:-.04f),0,1);
    bool moving=requested||turn;
    if(moving){
      direction=requested?requested:1;
      float inner=requested?.25f:-1.f,step=amplitude?.16f:2.f;
      leftStride+=bounded((turn*direction>0?inner:1.f)-leftStride,-step,step);
      rightStride+=bounded((turn*direction<0?inner:1.f)-rightStride,-step,step);
    }
    highMix=bounded(highMix+(high?.2f:-.2f),0,1);
    amplitude=bounded(amplitude+(moving?0.04f:-0.04f),0,1);
    if(amplitude>0){phase+=direction*hz*.02f;phase-=floorf(phase);}
  }
  float waypoint(int index,int column) const {
    return gaitTable[index][column]+smoothMix*(smoothGaitTable[index][column]-gaitTable[index][column]);
  }
  float angle(int channel) const {
    int leg=channel/2;
    float cycle=phase+((leg==1||leg==2)?.5f:0.f);
    float at=(cycle-floorf(cycle))*100.f;
    int index=(int)at%100,col=(leg<2?0:2)+channel%2;
    float mix=at-floorf(at);
    float goal=(waypoint(index,col)*(1-mix)+waypoint((index+1)%100,col)*mix)*.01f;
    const float stride=leg%2?rightStride:leftStride;
    if(stride!=1.f){
      const float rad=.01745329252f,fore=leg<2?1.f:-1.f;
      int base=leg<2?0:2;
      float hip=(waypoint(index,base)*(1-mix)+waypoint((index+1)%100,base)*mix)*.01f*rad;
      float knee=(waypoint(index,base+1)*(1-mix)+waypoint((index+1)%100,base+1)*mix)*.01f*rad;
      const float restX=-5*fore*sinf(20*rad);
      float x=restX+stride*(40*sinf(hip)+35*sinf(hip+knee)-restX);
      float down=40*cosf(hip)+35*cosf(hip+knee);
      knee=fore*acosf(bounded((x*x+down*down-2825)/2800,-1,1));
      goal=(channel%2?knee:atan2f(x,down)-atan2f(35*sinf(knee),40+35*cosf(knee)))/rad;
    }
    if(highMix>0){
      float t=cycle-floorf(cycle);
      const float stance=.54f,front=leg<2?1.f:-1.f;
      float p=t<stance?t/stance:(t-stance)/(1-stance);
      float stride=t<stance?1-2*p:-cosf(3.141592654f*p);
      float swing=t<stance?0:powf(fmaxf(0,sinf(3.141592654f*p)),1.2f);
      float high=channel%2?front*(29+35*swing):
        front*bounded(-14.5f+(leg<2?-4.f:5.f)+front*8*stride+14*swing,-32,8);
      goal+=highMix*(high-goal);
    }
    return bounded(homePose[channel]+amplitude*(goal-homePose[channel]),lowerAngle[channel],upperAngle[channel]);
  }
};
struct ChannelCal {int16_t center;int8_t sign;uint8_t tenthsUsPerDegree;};
inline bool valid(const ChannelCal &c){return c.center>=1150&&c.center<=1850&&(c.sign==1||c.sign==-1)&&c.tenthsUsPerDegree>=50&&c.tenthsUsPerDegree<=135;}
inline int pulseFor(int ch,float angle,const ChannelCal &c){
  float delta=bounded(angle,lowerAngle[ch],upperAngle[ch])-homePose[ch];
  return lroundf(bounded(c.center+c.sign*delta*c.tenthsUsPerDegree*.1f,900,2100));
}
