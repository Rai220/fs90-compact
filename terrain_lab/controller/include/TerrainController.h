#pragma once
#include "PlatformMath.h"
#include "Geometry.h"

namespace terrain {
constexpr float DT=.02f, DEG=.01745329252f, GAIT_PI=3.141592654f;
constexpr int N=12;
inline float clip(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
inline float approach(float current,float target,float limit){return current+clip(target-current,-limit,limit);}
enum State {STAND,WALK,HIGH_STEP,BLOCKED,UNSTABLE,NO_IMU};
enum Reason {CLEAR,EDGE,NO_PROGRESS,JOINT_LAG,TILT,IMU_LOST,COMPLETED_ATTEMPT,OPTICS_LOST,RELATIVE_EDGE};
struct Observation {
  float roll=0,pitch=0,yawRate=0;       // radians, nose-up pitch, positive counter-clockwise yaw
  float forwardSpeed=0,leftSpeed=0,relief=0,edgeLead=0; // mm/s and mm
  bool imu=false,flow=false,range=false;
  float measured[N]={};               // calibrated degrees relative to assembled CAD pose
};
struct Command {float forward=0,side=0,yaw=0,hz=.85f;bool adaptive=true;};
template<bool enabled> struct FixedSwing {
  template<class Brain> bool operator()(const Brain&,const Observation&,const Command&)const{return enabled;}
};
// Remember each planned touchdown. When parking, keep its horizontal position and
// finish the remaining swing height at 40 mm/s. The ordinary joint slew limits still apply.
struct StopTargets {
  struct Foot {float x=0,y=0,landing=0,lift=0;};
  Foot feet[4]{};
  bool active=false;
  void place(int leg,float &x,float &y,float &down,float swing){
    auto &f=feet[leg];
    if(active){
      f.lift=approach(f.lift,0.f,.8f);
      x=f.x;y=f.y;down=f.landing-f.lift;
    }else f={x,y,down+swing,swing};
  }
};
// Phase offsets in FL, FR, RL, RR order. Left rear swings first after phase zero.
inline float crawlOffset(int leg){constexpr float offset[]={.5f,0.f,.75f,.25f};return offset[leg];}
struct Footfall {unsigned swingMask=0;float cycleHz=0;};
template<class SwingRule> inline float gaitSteering(const SwingRule&,float steering){return steering;}
template<class S> inline float gaitHeading(const S&,float heading){return heading;}
template<class S> inline float gaitRate(const S&,float rate){return rate;}
template<class S> inline float gaitDuty(const S&,float duty){return duty;}
template<class S> inline float gaitHeight(const S&,float down){return down;}
template<class S> constexpr bool movesSupportForward=false;
struct Controller {
  State state=STAND; Reason reason=CLEAR;
  float target[N]{},phase=0,blend=0,liftMix=0,leanRoll=0,leanPitch=0;
  float speed=0,lowTime=0,goodTime=0,highTime=0,edgeTime=0,angleTime=0;
  float cautious=0,textureLost=0,headingError=0,crossTrack=0,crossSpeed=0;
  float clearanceRemaining=0; // estimated forward travel until the rearmost foot clears the observed spot, mm
  float edgeTravel=0,frontLift=0,stepHeight=36;
  bool trackingEdge=false;
  // Two time scales separate a local rise from slowly changing range and attitude offsets.
  float floorRelief=0,recentRelief=0,relativeTime=0;
  unsigned rangeSamples=0;
  float rate=0,tiltTime=0,lateralCmd=0,forwardCmd=0,turnCmd=0;
  unsigned ticks=0;int attempts=0;
  bool haveSpeed=false;
  // Assumed range-pair and attitude error envelope: a slope under the chassis can produce a much deeper trough.
  float referenceLevel() const {return fmaxf(floorRelief,-16.f);}
  void reset(){*this=Controller();}
  static void inverse(int index,float x,float yOut,float down,float q[3]){
    const auto &l=LEG[index];
    float vertical=sqrtf(fmaxf(1,yOut*yOut+down*down-l.offset*l.offset));
    float roll=atan2f(yOut,down)-atan2f(l.offset,vertical);
    vertical-=l.drop;
    float knee=-acosf(clip((x*x+vertical*vertical-l.a*l.a-l.b*l.b)/(2*l.a*l.b),-1,1));
    float hip=atan2f(x,vertical)-atan2f(l.b*sinf(knee),l.a+l.b*cosf(knee));
    q[0]=clip(roll/DEG-l.roll,-15,25);
    q[1]=clip(hip/DEG-l.hip,-35,50);
    q[2]=clip(knee/DEG-l.knee,-44,38);
  }

  float groundGrade=0,gradeAge=2.f;
  bool groundReady() const {return gradeAge<1.f;}
  void observeGround(const Observation &o,bool supportOverlap){
    if(!o.imu){gradeAge=2.f;groundGrade=0;return;}
    gradeAge=clip(gradeAge+DT,0.f,2.f);
    if(supportOverlap){
      const float sr=sinf(o.roll),cr=cosf(o.roll),sp=sinf(o.pitch),cp=cosf(o.pitch);
      float lateral[4],height[4];
      for(int i=0;i<4;i++){
        const auto &l=LEG[i];
        const float *q=&o.measured[3*i];
        const float roll=(q[0]+l.roll)*DEG,hip=(q[1]+l.hip)*DEG,knee=(q[2]+l.knee)*DEG;
        const float reach=l.a*cosf(hip)+l.b*cosf(hip+knee)+l.drop;
        const float x=l.originX+l.a*sinf(hip)+l.b*sinf(hip+knee);
        const float y=l.originY+(i%2?-1.f:1.f)*(l.offset*cosf(roll)+reach*sinf(roll));
        const float z=l.offset*sinf(roll)-reach*cosf(roll);
        // Project the encoder-derived toe position onto gravity-aligned axes, in mm.
        lateral[i]=cr*y-sr*z;
        height[i]=sp*x+cp*(sr*y+cr*z);
      }
      const float frontSpan=lateral[0]-lateral[1],rearSpan=lateral[2]-lateral[3];
      if(frontSpan>80.f&&rearSpan>80.f){
        const float front=(height[0]-height[1])/frontSpan,rear=(height[2]-height[3])/rearSpan;
        // A raised toe or an isolated stone can give one axle a different grade.
        if(fabsf(front-rear)<.10f){
          groundGrade+=.075f*(clip((front+rear)*.5f,-.48f,.48f)-groundGrade);
          gradeAge=0;
        }
      }
    }
    if(!groundReady())groundGrade=approach(groundGrade,0,.004f);
  }
  template<bool clearanceSwing=false,bool crawl=false,class SwingRule=FixedSwing<clearanceSwing>>
  void tick(const Observation &o,const Command &cmd,bool bankStance=false,StopTargets *stop=nullptr,SwingRule swing=SwingRule{}){
    ++ticks;
    const bool requested=fabsf(cmd.forward)+fabsf(cmd.side)+fabsf(cmd.yaw)>.05f;
    const bool forward=cmd.forward>.45f&&fabsf(cmd.yaw)<.3f;
    if(stop){
      if(requested||!cmd.adaptive||!o.imu||!bankStance||fabsf(o.roll)>.60f||fabsf(o.pitch)>.60f)stop->active=false;
      else if((state==WALK||state==HIGH_STEP)&&groundReady()&&fabsf(groundGrade)>.19f)stop->active=true;
    }
    if(o.flow){
      speed=haveSpeed?speed+.032f*(o.forwardSpeed-speed):o.forwardSpeed;
      haveSpeed=true;
    }else{haveSpeed=false;speed=0;}
    if(o.imu){leanRoll+=.075f*(o.roll-leanRoll);leanPitch+=.075f*(o.pitch-leanPitch);}
    const float tilt=fmaxf(fabsf(o.roll),fabsf(o.pitch));
    tiltTime=o.imu&&tilt>35*DEG?tiltTime+DT:0;
    if(!requested){
      state=STAND;reason=CLEAR;lowTime=goodTime=highTime=edgeTime=angleTime=0;attempts=0;
    }else if(!o.imu){state=NO_IMU;reason=IMU_LOST;}
    else if(tiltTime>.16f){state=UNSTABLE;reason=TILT;}
    else if(state==STAND){state=WALK;}
    if(state==HIGH_STEP&&(!forward||!cmd.adaptive)){
      state=WALK;reason=CLEAR;highTime=goodTime=lowTime=angleTime=0;
    }
    if(!forward||state!=HIGH_STEP){clearanceRemaining=0;trackingEdge=false;}
    const bool watchFloor=cmd.adaptive&&forward&&blend>.9f&&o.range&&
                          (state==WALK||state==HIGH_STEP);
    if(!watchFloor){rangeSamples=0;relativeTime=0;}
    else{
      if(rangeSamples==0)floorRelief=recentRelief=o.relief;
      recentRelief+=.18f*(o.relief-recentRelief);
      if(state==WALK)floorRelief+=.013f*clip(recentRelief-floorRelief,-24.f,24.f);
      if(rangeSamples<75)++rangeSamples;
    }
    const float localRise=recentRelief-referenceLevel();
    const bool rising=watchFloor&&rangeSamples>=75&&floorRelief < -8.f&&localRise>10.f;
    relativeTime=rising?relativeTime+DT:0;
    if(state==WALK||state==HIGH_STEP){
      const bool moving=forward&&blend>.9f&&o.flow;
      lowTime=moving&&speed<8?lowTime+DT:fmaxf(0,lowTime-2*DT);
      edgeTime=forward&&blend>.9f&&ticks>40&&o.range&&o.relief>10?edgeTime+DT:0;
      const bool relativeEdge=relativeTime>.18f;
      const bool edgeSeen=edgeTime>.10f||relativeEdge;
      edgeTravel=(edgeTime>0||rising)&&o.flow?fmaxf(0.f,edgeTravel+DT*clip(speed,-120.f,200.f)):0;
      // Prolong the step only after sampling the raised surface across at least a pad radius.
      if(cmd.adaptive&&edgeSeen&&edgeTravel>=7.f){
        // Rear reach includes the 9 mm offset and the stride amplitude for the selected gait.
        clearanceRemaining=o.edgeLead-LEG[2].originX+(crawl?41.f:33.f);
        trackingEdge=true;
      }
      bool lag=false;
      for(int leg=0;leg<2;++leg){
        const float ph=fmodf(phase+(crawl?crawlOffset(leg):(leg==1?.5f:0)),1);
        if(crawl?(ph>.84f&&ph<.98f):(ph>.69f&&ph<.95f))for(int axis=1;axis<3;++axis){
          const int j=3*leg+axis;lag|=fabsf(target[j]-o.measured[j])>12;
        }
      }
      angleTime=forward&&lag?angleTime+DT:fmaxf(0,angleTime-DT*.5f);
      if(state==WALK&&cmd.adaptive&&forward&&(edgeSeen||lowTime>1.5f||angleTime>.24f)){
        state=HIGH_STEP;reason=edgeTime>.10f?EDGE:(relativeEdge?RELATIVE_EDGE:(lowTime>1.5f?NO_PROGRESS:JOINT_LAG));
        stepHeight=36.f; // Recovery from lag or loss of progress, without a measured edge.
        if(edgeSeen){
          // Toe radius plus approach margin. A biased range pair also needs room for its estimated offset.
          const float rise=reason==RELATIVE_EDGE?localRise:recentRelief;
          const float allowance=reason==RELATIVE_EDGE?-referenceLevel():0.f;
          stepHeight=clip(rise+14.f+allowance,30.f,48.f);
        }
        ++attempts;highTime=goodTime=lowTime=0;
      }else if(state==HIGH_STEP){
        highTime+=DT;
        if(clearanceRemaining>0&&o.flow){
          clearanceRemaining=clip(clearanceRemaining-DT*clip(speed,-120.f,200.f),0,900.f);
        }
        const float height=reason==RELATIVE_EDGE?localRise:o.relief;
        goodTime=o.flow&&speed>14&&(!o.range||height<7)?goodTime+DT:0;
        if(o.flow&&lowTime>3.4f){
          state=BLOCKED;reason=NO_PROGRESS;
        }else if(highTime>2&&textureLost>1.25f&&(!o.range||height<10)){
          state=WALK;reason=OPTICS_LOST;edgeTime=angleTime=lowTime=0;
        }else if(highTime>3&&goodTime>1.5f&&clearanceRemaining<=0){
          state=WALK;reason=COMPLETED_ATTEMPT;edgeTime=angleTime=0;
        }
      }
    }
    bool moving=state==WALK||state==HIGH_STEP;
    blend=approach(blend,moving?1.f:0.f,.035f);
    liftMix=approach(liftMix,state==HIGH_STEP?1.f:0.f,.025f);
    // Restore the front gait as its feet clear the last observed point, one fore-aft stride before the hind pair.
    // Use the preceding encoder/IMU estimate for a continuous transition in straight travel.
    const float bankWalk=bankStance&&cmd.adaptive&&forward?clip((fabsf(groundGrade)-.24f)/.065f,0.f,1.f):0.f;
    const float axleGap=LEG[0].originX-LEG[2].originX;
    const float foreHeight=trackingEdge?clip((clearanceRemaining-axleGap+48.f)/48.f,0.f,1.f):1.f;
    frontLift=approach(frontLift,state==HIGH_STEP?foreHeight:0.f,.025f);
    // Integrate the measured turn during straight travel. A manual turn defines a new heading.
    if(!moving||!cmd.adaptive||!o.imu||fabsf(cmd.yaw)>.05f) headingError=0;
    else{
      headingError-=DT*o.yawRate;
      if(headingError>GAIT_PI)headingError-=2*GAIT_PI;
      if(headingError<-GAIT_PI)headingError+=2*GAIT_PI;
    }
    const float steering=clip(gaitSteering(swing,cmd.yaw+1.75f*headingError),-1.f,1.f);
    // Local straight-line odometry from the measured ground motion and integrated yaw.
    // Loss of texture suspends integration. Each new deliberate turn or sidestep selects a new line.
    if(!cmd.adaptive||!moving||!forward||fabsf(cmd.side)>.05f){crossTrack=crossSpeed=0;}
    else if(o.flow){
      float v=o.leftSpeed*cosf(headingError)-o.forwardSpeed*sinf(headingError);
      crossSpeed+=.045f*(v-crossSpeed);crossTrack=clip(crossTrack+DT*crossSpeed,-120.f,120.f);
    }else crossSpeed*=.95f;
    const float sideCorrection=clip(-.004f*crossTrack-.002f*crossSpeed,-.52f,.52f);
    // A straight command defines a direction on the floor. Resolve it into body axes as heading drifts.
    const float courseFraction=cmd.adaptive&&forward&&fabsf(cmd.side)<.05f?clip((fabsf(gaitHeading(swing,headingError))-.35f)*2.f,0.f,1.f):0.f;
    const float traverse=clip(cmd.side+courseFraction*1.5f*sinf(gaitHeading(swing,headingError))*cmd.forward+(cmd.adaptive&&forward?leanRoll*.85f+sideCorrection:0.f),-1.f,1.f);
    if(moving){forwardCmd=approach(forwardCmd,cmd.forward*(1.f-courseFraction*(1.f-fmaxf(.15f,cosf(gaitHeading(swing,headingError))))),.08f);
      lateralCmd=approach(lateralCmd,traverse,.08f);turnCmd=approach(turnCmd,steering,.08f);}
    textureLost=cmd.adaptive&&forward&&!o.flow?textureLost+DT:0;
    cautious=textureLost>.22f?4.0f:fmaxf(0,cautious-DT);
    const bool poorTexture=cautious>.01f;
    // Both diagonal pairs should be in stance during this part of the last commanded cycle.
    const float pairPhase=phase>=.5f?phase-.5f:phase;
    // Before a full stride on a bank, the feet are still close to their standing positions.
    // The two independent axle estimates must agree just as they do during support overlap.
    const bool startingOnBank=cmd.adaptive&&fabsf(o.roll)>.10f&&(state==STAND||(moving&&blend<.65f));
    if constexpr(crawl){
      const float quarter=fmodf(phase,.25f);
      observeGround(o,startingOnBank||(moving&&blend>.90f&&quarter>.008f&&quarter<.05f));
    }else observeGround(o,startingOnBank||(moving&&blend>.90f&&pairPhase>.035f&&pairPhase<(poorTexture?.22f:.13f)));
    const float hillside=groundGrade-clip(groundGrade,-.10f,.10f);
    rate=(poorTexture?.92f:1.f)*clip(cmd.hz,.45f,1.35f)*(1-.12f*liftMix);
    if constexpr(crawl){
      rate*=.65f;
      if(swing.footfall)*swing.footfall={0,blend>0?rate:0};
    }
    rate=gaitRate(swing,rate);
    if(blend>0){phase+=DT*rate;phase-=floorf(phase);}
    const bool shapeTransfer=swing(*this,o,cmd);
    for(int i=0;i<4;++i){
      const float s=i%2?-1.f:1.f,front=i<2?1.f:-1.f;
      const float ph=fmodf(phase+(crawl?crawlOffset(i):((i==1||i==2)?.5f:0.f)),1.f);
      float duty=crawl?.80f:(poorTexture?.74f:.65f);
      if(bankStance)duty+=bankWalk*(.84f-duty);
      duty=gaitDuty(swing,duty);
      const bool stance=ph<duty;
      if constexpr(crawl){if(swing.footfall&&blend>0&&!stance&&!(stop&&stop->active))swing.footfall->swingMask|=1u<<i;}
      const float u=stance?ph/duty:(ph-duty)/(1-duty);
      float path=stance?1-2*u:-cosf(GAIT_PI*u);
      float lift=stance?0:sinf(GAIT_PI*u)*sinf(GAIT_PI*u);
      if(shapeTransfer&&!stance){
        const float mix=i<2?frontLift:liftMix;
        // Keep the pad higher while crossing the edge and concentrate forward travel near peak lift.
        path+=mix*(-cosf(GAIT_PI*u*u*(3.f-2.f*u))-path);
        lift+=mix*.8f*lift*(1.f-lift);
      }
      float dx=(forwardCmd<-.05f?34:(crawl?32:(poorTexture?22:24)))*forwardCmd-s*12*turnCmd,dy=16*lateralCmd+front*16*turnCmd;
      // A raised step places the pad slightly closer to the forward-facing knee at touchdown.
      float forwardPlacement=6.f*(i<2?frontLift:liftMix);
      float x=-9+forwardPlacement+14*fmaxf(0,-forwardCmd)*blend+blend*path*dx;
      const float width=bankStance?71.f+20.f*bankWalk:71.f;
      float y=width+s*blend*path*dy;
      if constexpr(crawl){
        // The left legs swing a quarter cycle apart. Centre the lateral transfer between them.
        const float midLeft=(1.f+duty)*.5f-crawlOffset(2)+.125f;
        y=width+s*blend*(path*dy+22.f*cosf(2.f*GAIT_PI*(phase-midLeft)));
      }
      const float baseLift=poorTexture?25.f:18.f;
      const float height=bankStance?171.f-16.f*bankWalk:171.f;
      float down=height-blend*(baseLift+(stepHeight-baseLift)*(i<2?frontLift:liftMix))*lift;
      if(cmd.adaptive&&o.imu){
        // Lengthen the stance slightly and move the feet downhill relative to the body.
        down+=clip(50.f*fabsf(hillside),0.f,10.f);
        down-=clip(s*75*leanRoll+front*95*leanPitch,-17,17);
        y-=clip(s*leanRoll*24,-7,7)+s*clip(85.f*hillside,-16.f,16.f);
      }
      if constexpr(movesSupportForward<SwingRule>)x+=swing.shiftMm;
      down=gaitHeight(swing,down);
      if(stop)stop->place(i,x,y,down,blend*(baseLift+(stepHeight-baseLift)*(i<2?frontLift:liftMix))*lift);
      float q[3];inverse(i,x,y,down,q);
      for(int j=0;j<3;++j)target[3*i+j]=approach(target[3*i+j],q[j],3.2f);
    }
  }
};
}
