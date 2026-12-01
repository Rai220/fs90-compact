#pragma once
#include "EdgeSwing.h"

namespace terrain {
// Estimate the plane through the four measured toes in a gravity-aligned body frame.
// Opposite sides of a twisted footprint do not describe one supporting plane.
struct FootPlane {
  float fore=0,side=0,age=10;
  bool fitted=false;
  bool sample(const Observation& o,bool overlap){
    age=clip(age+DT,0,10);
    if(!o.imu){fitted=false;return false;}
    if(!overlap)return false;
    const float sr=sinf(o.roll),cr=cosf(o.roll),sp=sinf(o.pitch),cp=cosf(o.pitch);
    float x[4],y[4],z[4];
    for(int i=0;i<4;i++){
      const auto& l=LEG[i];const auto q=o.measured+3*i;
      const float a=(l.roll+q[0])*DEG,b=(l.hip+q[1])*DEG,k=(l.knee+q[2])*DEG;
      const float reach=l.a*cosf(b)+l.b*cosf(b+k)+l.drop;
      const float fx=l.originX+l.a*sinf(b)+l.b*sinf(b+k);
      const float fy=l.originY+(i%2?-1.f:1.f)*(l.offset*cosf(a)+reach*sinf(a));
      const float fz=l.offset*sinf(a)-reach*cosf(a),rz=sr*fy+cr*fz;
      x[i]=cp*fx-sp*rz;y[i]=cr*fy-sr*fz;z[i]=sp*fx+cp*rz;
    }
    auto front=[](const float p[]){return .5f*(p[0]+p[1]-p[2]-p[3]);};
    auto left=[](const float p[]){return .5f*(p[0]+p[2]-p[1]-p[3]);};
    const float det=front(x)*left(y)-front(y)*left(x);
    if(det<20000.f)return false;
    const float a=(front(z)*left(y)-front(y)*left(z))/det,b=(front(x)*left(z)-front(z)*left(x))/det;
    float residual[4];
    for(int i=0;i<4;++i)residual[i]=z[i]-a*x[i]-b*y[i];
    if(fabsf(residual[0]-residual[1])>8.f||fabsf(a)>.50f||fabsf(b)>.50f)return false;
    const float gain=fitted&&age<1.f?.24f:1.f;
    fore+=gain*(a-fore);side+=gain*(b-side);age=0;fitted=true;return true;
  }
};
// A course correction is relative to the operator's original heading; it does not reset odometry.
struct RouteSwing {
  EdgeSwing& edge;
  Footfall* footfall;
  float turn;
  bool operator()(const Controller& c,const Observation& o,const Command& cmd){return edge.select(c,o,cmd);}
};
inline float gaitSteering(const RouteSwing& swing,float base){return base+swing.turn;}

struct TraverseSwing:RouteSwing {float strength;};

inline float gaitSteering(const TraverseSwing& s,float base){return base+s.turn;}
inline float gaitRate(const TraverseSwing& s,float rate){return rate*(1.f+.35f*s.strength);}
inline float gaitDuty(const TraverseSwing& s,float duty){return duty+.30f*s.strength*(1.f-duty);}
inline float gaitHeight(const TraverseSwing& s,float down){return down-12.f*s.strength;}

// The optical odometer measures sideways displacement in the initial heading frame.
// Aim back towards that line. Slope, pace and the stance fraction come from measured feet.
struct TraverseCourse {
  float strength=0,turn=0;
  TraverseSwing plan(const FootPlane& plane,bool measured,bool onBank,const Observation& o,
                     const Controller& c,RouteSwing base,bool straight){
    const bool grade=measured&&fabsf(plane.side)>.05f&&(onBank||fabsf(plane.fore)>.04f);
    const float slope=hypotf(plane.side,.65f*fmaxf(0.f,plane.fore));
    strength=approach(strength,grade?clip((slope-.10f)/.09f,0.f,1.f):0.f,.05f);
    const float projected=c.crossTrack+.5f*c.crossSpeed;
    const float desired=measured&&o.flow?clip(-1.75f*atan2f(projected,85.f),-1.9f,1.9f):0.f;
    turn=approach(turn,desired,.035f);
    base.turn=straight?turn:0.f;
    return {base,strength};
  }
};

struct OriginalCourse {
  RouteSwing plan(const FootPlane&,bool,bool,const Observation&,const Controller&,RouteSwing base,bool){return base;}
};

struct AutoGait {
  FootPlane plane;
  EdgeSwing edge;
  Footfall feet;
  StopTargets planted;
  bool diagonal=false,initialized=false,enteredWalking=false;
  unsigned blendFrames=0,votes=0;
  int voteSign=0;
  float turn=0,correction=0;
  void tick(Controller& c,const Observation& o,const Command& cmd,StopTargets& stop){
    OriginalCourse original;tick(c,o,cmd,stop,original);
  }
  template<class Course> void tick(Controller& c,const Observation& o,const Command& cmd,StopTargets& stop,Course& course){
    const bool straight=cmd.adaptive&&cmd.forward>.45f&&fabsf(cmd.side)<.05f&&fabsf(cmd.yaw)<.05f;
    const bool overlap=c.blend<.05f||(diagonal?fmodf(c.phase,.5f)<.13f:feet.swingMask==0);
    const bool fresh=plane.sample(o,overlap&&!blendFrames);
    if(fresh&&!initialized){
      diagonal=fabsf(plane.side)>.12f;initialized=true;
    }else if(fresh&&(straight||c.blend<.05f)){
      // Change gait while all feet are commanded down. On the descent, return to single-foot transfers.
      const bool descending=plane.fore<-.070f&&o.pitch<-.035f;
      const bool enter=fabsf(plane.side)>.12f&&!descending;
      const bool leave=fabsf(plane.side)<.070f||descending;
      const int sign=diagonal?(leave?1:0):(enter?(plane.side>0?1:-1):0);
      votes=sign&&sign==voteSign?votes+1:(sign?1:0);voteSign=sign;
      if(votes>=(diagonal?7u:4u)&&!blendFrames){
        diagonal=!diagonal;enteredWalking=c.blend>.05f;
        planted=stop;blendFrames=enteredWalking?20:0;votes=0;voteSign=0;
        if(enteredWalking)c.phase=c.phase>.25f&&c.phase<.75f?.505f:.005f;
        c.angleTime=0;
      }
    }else if(plane.age>.8f||!straight){votes=0;voteSign=0;}
    const bool measured=straight&&plane.fitted&&plane.age<.8f;
    const bool uphill=measured&&plane.fore>.045f&&fabsf(plane.side)>.065f;
    correction=approach(correction,uphill&&o.range?clip(plane.fore*o.edgeLead,0,42.f):0.f,1.2f);
    Observation gaitObs=o;
    if(o.range)gaitObs.relief-=correction;
    // On a bank entered in motion, aim slightly uphill to offset measured lateral drift.
    const bool compensate=measured&&enteredWalking&&fabsf(plane.side)>.065f;
    const float bias=compensate?clip(5.f*plane.side-.00225f*c.crossTrack-.004f*c.crossSpeed,-.85f,.85f):0.f;
    turn=approach(turn,bias,.025f);
    const bool transfer=blendFrames>0;
    float previous[N];if(transfer)for(int j=0;j<N;j++)previous[j]=c.target[j];
    auto rule=course.plan(plane,measured,enteredWalking||diagonal,o,c,{edge,&feet,straight?turn:0},straight);
    if(diagonal)c.tick<false,false>(gaitObs,cmd,true,&stop,rule);
    else c.tick<false,true>(gaitObs,cmd,true,&stop,rule);
    if(!transfer)return;
    if(!straight||(c.state!=WALK&&c.state!=HIGH_STEP)){blendFrames=0;return;}
    const float u=(21-blendFrames)/20.f,t=u*u*(3-2*u);
    for(int i=0;i<4;i++){
      const auto &a=planted.feet[i];auto &b=stop.feet[i];
      const float oldDown=a.landing-a.lift,newDown=b.landing-b.lift;
      const float down=oldDown+t*(newDown-oldDown);
      b.x=a.x+t*(b.x-a.x);b.y=a.y+t*(b.y-a.y);
      b.lift=a.lift+t*(b.lift-a.lift);b.landing=down+b.lift;
      float q[3];Controller::inverse(i,b.x,b.y,down,q);
      for(int k=0;k<3;k++)c.target[3*i+k]=approach(previous[3*i+k],q[k],3.2f);
    }
    --blendFrames;
  }
};
}
