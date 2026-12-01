// C ABI for the simulator. ESP32 includes the same controller directly.
#include "include/Estimator.h"
#ifdef TERRAIN_ROUTE_AUTO
#if defined(TERRAIN_BANK_STRIDE)
#include "include/BankStride.h"
#elif defined(TERRAIN_DESCENT)
#include "include/Descent.h"
#else
#include "include/AutoGait.h"
#endif
static terrain::AutoGait route;
#ifdef TERRAIN_TRAVERSE
#if defined(TERRAIN_BANK_STRIDE)
static terrain::BankStrideCourse course;
#elif defined(TERRAIN_DESCENT)
static terrain::DescentCourse course;
#else
static terrain::TraverseCourse course;
#endif
#endif
#endif
#ifdef TERRAIN_EDGE_SWING
#include "include/EdgeSwing.h"
static terrain::EdgeSwing edgeSwing;
#ifdef TERRAIN_CRAWL
static terrain::Footfall footfall;
#endif
#endif
#ifdef TERRAIN_ARM_IMU
#include "include/ArmImu.h"
#include "include/KneeCadence.h"
static terrain::KneeCadence kneeCadence;
static terrain::ArmImu arm;
static terrain::ArmTransfer transfer;
static bool bankStance=true;
#elif defined(TERRAIN_BANK_STANCE)
static constexpr bool bankStance=true;
#else
static constexpr bool bankStance=false;
#endif
#ifdef TERRAIN_CLEARANCE_SWING
static constexpr bool clearanceSwing=true;
#else
static constexpr bool clearanceSwing=false;
#endif
static terrain::Controller controller;
#ifdef TERRAIN_ARM_IMU
static terrain::StopTargets parking;
static terrain::StopTargets *stopTargets=&parking;
#elif defined(TERRAIN_BANK_STOP)
static terrain::StopTargets parking;
static constexpr auto stopTargets=&parking;
#else
static constexpr terrain::StopTargets *stopTargets=nullptr;
#endif
static terrain::Observation obs;
static terrain::Estimator estimator;
extern "C" {
void reset(){
#ifdef TERRAIN_ROUTE_AUTO
 route=terrain::AutoGait{};
#ifdef TERRAIN_TRAVERSE
 course={};
#endif
#endif
#ifdef TERRAIN_EDGE_SWING
 edgeSwing={};
#ifdef TERRAIN_CRAWL
 footfall={};
#endif
#endif
#ifdef TERRAIN_ARM_IMU
 arm.reset();transfer=terrain::ArmTransfer{};kneeCadence=terrain::KneeCadence{};bankStance=true;stopTargets=&parking;
#endif
 controller.reset();estimator.reset();obs=terrain::Observation();if(stopTargets)*stopTargets=terrain::StopTargets{};
}
#ifdef TERRAIN_ARM_IMU
void armReset(){arm.reset();}
float kneeRate(float base,float forward,float side,float yaw,float requested,int adaptive){
 return kneeCadence.select({forward,side,yaw,requested,adaptive!=0},base,controller.state,controller.target,obs.measured);
}
unsigned kneeLegs(){return kneeCadence.legs;}
int armSample(unsigned us,float x,float y,float z,float gx,float gy,float gz,int valid){
 const float a[]={x,y,z},g[]={gx,gy,gz};return arm.add(us,a,g,valid!=0);
}
float armAngle(int axis){return axis?arm.pitch:arm.roll;}
int armCount(){return arm.count;}
void armGait(int gait){bankStance=gait>0;stopTargets=gait==2?&parking:nullptr;}
void armSeed(float roll,float pitch,int gait){
 transfer.remaining=terrain::ArmImu::needed;estimator.roll=roll;estimator.pitch=pitch;estimator.initialized=true;armGait(gait);
}
#endif
void measured(int i,float degrees){if(i>=0&&i<12)obs.measured[i]=degrees;}
void advance(float roll,float pitch,float yawRate,float speed,float relief,int flags,
             float forward,float side,float turn,float hz,int adaptive){
  obs.roll=roll;obs.pitch=pitch;obs.yawRate=yawRate;obs.forwardSpeed=speed;obs.relief=relief;
  obs.imu=flags&1;obs.flow=flags&2;obs.range=flags&4;
#if defined(TERRAIN_TRAVERSE)
 route.tick(controller,obs,{forward,side,turn,hz,adaptive!=0},parking,course);
#elif defined(TERRAIN_ROUTE_AUTO)
 route.tick(controller,obs,{forward,side,turn,hz,adaptive!=0},parking);
#elif defined(TERRAIN_CRAWL)
  edgeSwing.crawl(controller,obs,{forward,side,turn,hz,adaptive!=0},parking,&footfall);
#elif defined(TERRAIN_EDGE_SWING)
  edgeSwing.tick(controller,obs,{forward,side,turn,hz,adaptive!=0},parking);
#else
  controller.tick<clearanceSwing>(obs,{forward,side,turn,hz,adaptive!=0},bankStance,stopTargets);
#endif
}
void sensors(float ax,float ay,float az,float gx,float gy,float gz,float down,float front,float flow,float left,int flags,
             float forward,float side,float turn,float hz,int adaptive){
 const float a[3]={ax,ay,az},g[3]={gx,gy,gz};
#ifdef TERRAIN_ARM_IMU
 flags=transfer.filter(flags,a);
 if(transfer.remaining)forward=side=turn=0;
#endif
 estimator.update(obs,a,g,down,front,flow,left,flags);
#if defined(TERRAIN_TRAVERSE)
 route.tick(controller,obs,{forward,side,turn,hz,adaptive!=0},parking,course);
#elif defined(TERRAIN_ROUTE_AUTO)
 route.tick(controller,obs,{forward,side,turn,hz,adaptive!=0},parking);
#elif defined(TERRAIN_CRAWL)
 edgeSwing.crawl(controller,obs,{forward,side,turn,hz,adaptive!=0},parking,&footfall);
#elif defined(TERRAIN_EDGE_SWING)
 edgeSwing.tick(controller,obs,{forward,side,turn,hz,adaptive!=0},parking);
#else
 controller.tick<clearanceSwing>(obs,{forward,side,turn,hz,adaptive!=0},bankStance,stopTargets);
#endif
}
#ifdef TERRAIN_ROUTE_AUTO
#ifdef TERRAIN_TRAVERSE
#ifdef TERRAIN_DESCENT
float descentShift(){return 14.f*course.shift;}
#endif
float supportStrength(){return course.strength;}
float crossTrack(){return controller.crossTrack;}
float courseTurn(){return course.turn;}
#endif
int gaitMode(){return route.diagonal;}
int transition(){return route.blendFrames;}
float planeSide(){return route.plane.side;}
float planeFore(){return route.plane.fore;}
int planeFresh(){return route.plane.fitted&&route.plane.age<.8f;}
float rangeCorrection(){return route.correction;}
int edgeShape(){return route.edge.active;}
#elif defined(TERRAIN_EDGE_SWING)
#ifdef TERRAIN_CRAWL
unsigned crawlMask(){return footfall.swingMask;}
float crawlHz(){return footfall.cycleHz;}
#endif
int edgeShape(){return edgeSwing.active;}
#endif
float tilt(int axis){return axis==0?obs.roll:obs.pitch;}
float relief(){return obs.relief;}
float stepHeight(){return controller.state==terrain::HIGH_STEP?controller.stepHeight:0.f;}
int groundReady(){return controller.groundReady();}
float groundGrade(){return controller.groundGrade;}
float courseError(){return controller.headingError;}
int referenceReady(){return controller.rangeSamples>=75;}
float floorLevel(){return controller.referenceLevel();}
float localRise(){return controller.recentRelief-controller.referenceLevel();}
float clearance(){return controller.state==terrain::HIGH_STEP?controller.clearanceRemaining:0.f;}
int valid(){return (obs.imu?1:0)|(obs.flow?2:0)|(obs.range?4:0);}
float target(int i){return i>=0&&i<12?controller.target[i]:0;}
int state(){return controller.state;} int reason(){return controller.reason;}
float speed(){return controller.speed;} float phase(){return controller.phase;}
int attempts(){return controller.attempts;}
}
