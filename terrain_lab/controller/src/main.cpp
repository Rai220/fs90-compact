#include <Arduino.h>
#include <algorithm>
#include <Wire.h>
#include <Preferences.h>
#include <SCServo.h>
#include <VL53L4CD.h>
#include "Estimator.h"
#include "ArmImu.h"
#include "DriveGuard.h"
#include "Micolink.h"
#include "ControlCycle.h"
#include "TracePacket.h"
#include "GroupFeedback.h"
#include "Cadence.h"
#include "KneeCadence.h"
#include "LegTest.h"
#include "PassivePose.h"
#include "BankStride.h"
#include "RadioNet.h"

using namespace terrain;
Controller brain;
Cadence cadence;
KneeCadence kneeCadence;
bool useKneeCadence=false;
Estimator estimator;
ArmImu armImu;
ArmTransfer armTransfer;
bool awaitingArm=false;
uint32_t armStarted=0;
Observation obs;
Command cmd;
Micolink optical;
int flowAxis=1,leftSign=-1;
float forwardFlow(){
  float v=abs(flowAxis)==1?optical.angularX:optical.angularY;
  return flowAxis<0?-v:v;
}
float leftFlow(){
  float v=abs(flowAxis)==1?optical.angularY:optical.angularX;
  return leftSign*v;
}
VL53L4CD front, down;
SMS_STS bus;
Preferences prefs;
PassivePose teach;
Calibration cal[N];
constexpr uint16_t WALK_PWM=270,WALK_SPEED=1800;
constexpr uint8_t WALK_ACC=30;
uint8_t ids[N],acceleration[N];uint16_t speeds[N];int16_t position[N];
float accel[3]{},gyro[3]{},gyroBias[3]{},gyroSum[3]{};
unsigned stationary=0;
bool gyroReady=false,armed=false,logging=false,frontOnline=false,frontValid=false,downOnline=false,downValid=false;
ControlClock clock50;
uint32_t firstStart=0,lastDrive=0,frontTime=0,downTime=0,seq=0;
float forwardRange=0,downRange=0;
struct TimingCheck {
  bool active=false;
  unsigned frames=0,complete=0,late=0,badImu=0;
  uint32_t maxEnvironment=0,maxFeedback=0,maxReadAge=0;
  uint16_t badJointMask=0;
  uint32_t goodFeedbackUs[100]{};
} timing;
int voltage[N]{},tempC[N]{},loadValue[N]{};
enum class BusPreference{Auto,Single,Group};
BusPreference busPreference=BusPreference::Auto;
bool grouped=false,traceNotice=false;
enum class Gait { Normal, Bank, Park, Clearance, Edge, Crawl, Auto, Traverse, BankStride };
Gait gait=Gait::Park;
StopTargets parking;
EdgeSwing edgeSwing;
AutoGait route;
TraverseCourse traverseCourse;
BankStrideCourse bankStrideCourse;
bool selectsGait(){return gait==Gait::Auto||gait==Gait::Traverse||gait==Gait::BankStride;}
void traceReady(){
  if(gait==Gait::BankStride){Serial.println("TRACE READY bank-stride-v1");return;}
  if(gait==Gait::Traverse){Serial.println("TRACE READY traverse-v1");return;}
  if(gait==Gait::Auto){Serial.println("TRACE READY terrain-auto-v1");return;}
  if(gait==Gait::Crawl){Serial.println("TRACE READY crawl-v1");return;}
  if(gait==Gait::Edge){Serial.println("TRACE READY edge-swing-v1");return;}
  if(gait==Gait::Clearance){Serial.println("TRACE READY swing-clearance-v1");return;}
  Serial.println(gait==Gait::Park?"TRACE READY bank-stop-v1":gait==Gait::Bank?"TRACE READY bank-stance-v1":"TRACE READY support-step-v2");}
static_assert(N==GROUP_JOINTS,"Feedback ID table must match the controller");

DriveGuard driveGuard;
int benchIndex=-1;float benchDegrees=0;uint32_t benchStart=0;bool loadTest=false;
const char *const legNames[]={"FL","FR","RL","RR"};
struct LegSession {
  bool press=false;
  int leg=-1,sample=0;
  uint32_t origin=0,keep=0;
  float applied[3]{};
  LegTracking tracking;
} legTest;
char line[100];size_t len=0;bool discard=false;

RadioLease phone;
RadioAction phoneDirection=RadioAction::Stand;
char radioNote[112]{};
void noteRadio(const char* note){snprintf(radioNote,sizeof radioNote,"%s",note);}
void powerOff(){bus.EnableTorque(254,0);Serial2.flush(true);}
void finishStop(const char *why){
  if(phone.owner)radio::endCapture(why);
  phone.invalidate();phoneDirection=RadioAction::Stand;noteRadio(why);
  teach=PassivePose{};timing.active=false;awaitingArm=false;armed=false;benchIndex=-1;legTest.leg=-1;cmd=Command();logging=false;
  Serial.printf("OFF %s\n",why);
}
void stop(const char *why){powerOff();finishStop(why);}
void feedbackStop(const char* reason,const VoltageFault& fault){
  const uint32_t sampleUs=micros()-firstStart;
  powerOff();
  if(!fault.id){finishStop(reason);return;}
  char detail[110];
  snprintf(detail,sizeof detail,"%s rail_id=%d rail_dV=%d sample_us=%lu",reason,fault.id,fault.decivolts,(unsigned long)sampleUs);
  finishStop(detail);
}
bool imuWrite(uint8_t reg,uint8_t value){
  Wire.beginTransmission(0x68);Wire.write(reg);Wire.write(value);return Wire.endTransmission()==0;
}
bool imuRead(){
  Wire.beginTransmission(0x68);Wire.write(0x3b);
  if(Wire.endTransmission(false)!=0||Wire.requestFrom((uint8_t)0x68,(uint8_t)14)!=(size_t)14)return false;
  auto readSignedPair=[](){int hi=Wire.read();return int16_t((hi<<8)|Wire.read());};
  for(auto &a:accel)a=readSignedPair()*(9.80665f/16384);
  readSignedPair();for(int j=0;j<3;j++)gyro[j]=readSignedPair()*(DEG/131.f);
  if(!gyroReady){
    const float magnitude=hypotf(hypotf(accel[0],accel[1]),accel[2]);
    bool still=fabsf(magnitude-9.80665f)<.35f && hypotf(hypotf(gyro[0],gyro[1]),gyro[2])<.055f;
    if(!still){stationary=0;memset(gyroSum,0,sizeof gyroSum);return false;}
    for(int j=0;j<3;j++)gyroSum[j]+=gyro[j];
    if(++stationary<100)return false;
    for(int j=0;j<3;j++)gyroBias[j]=gyroSum[j]/stationary;
    gyroReady=true;
  }
  for(int j=0;j<3;j++)gyro[j]-=gyroBias[j];
  return true;
}
int readEnvironment(){
  int flags=imuRead()?1:0;
  if(frontOnline&&front.dataReady()){
    forwardRange=front.read(false);frontValid=front.last_status==0&&front.ranging_data.range_status==0;
    frontTime=millis();
  }
  if(downOnline&&down.dataReady()){
    downRange=down.read(false);downValid=down.last_status==0&&down.ranging_data.range_status==0;
    downTime=millis();
  }
  if(downValid&&millis()-downTime<100)flags|=2;
  if(frontValid&&millis()-frontTime<100)flags|=8;
  if(optical.received&&millis()-optical.stamp<100){
    if(optical.flowOK)flags|=4;
  }
  return flags;
}
void setFeedback(int i,const ServoReading& v){
  position[i]=v.ticks;loadValue[i]=v.load;voltage[i]=v.decivolts;tempC[i]=v.temperature;
  obs.measured[i]=(v.ticks-cal[i].zero)*cal[i].sign*(360.f/4096);
}
bool readServo(int i,VoltageFault* fault=nullptr){
  if(fault)*fault={};
  if(bus.FeedBack(ids[i])<0){position[i]=voltage[i]=tempC[i]=-1;return false;}
  ServoReading v{bus.ReadPos(-1),bus.ReadLoad(-1),bus.ReadVoltage(-1),bus.ReadTemper(-1)};
  if(fault&&bus.getState()==0&&railOutOfRange(v.decivolts))*fault={ids[i],v.decivolts};
  setFeedback(i,v);return v.usable()&&bus.getState()==0;
}
uint16_t readGroup(VoltageFault* fault=nullptr){
  if(!bus.syncReadRxBuff){if(fault)*fault={};return ALL_JOINTS;}
  const int received=bus.syncReadPacketTx(ids,N,SMS_STS_PRESENT_POSITION_L,GROUP_BYTES);
  ServoReading readings[N];
  const uint16_t mask=decodeGroup(bus.syncReadRxBuff,received,readings,fault);
  if(!mask)for(int i=0;i<N;i++)setFeedback(i,readings[i]);
  return mask;
}
bool selectFeedback(bool diagnostic){
  grouped=busPreference!=BusPreference::Single;
  if(grouped){
    const uint16_t bad=readGroup();
    if(bus.syncReadRxBuffLen==0&&busPreference==BusPreference::Auto)grouped=false;
    else if(bad&&!diagnostic){Serial.printf("ERR GROUP feedback mask=0x%03x\n",bad);return false;}
  }
  Serial.printf("BUS ACTIVE %s\n",grouped?"GROUP":"SINGLE");return true;
}
void calibrationKey(int leg,char key[8]){snprintf(key,8,"leg%d",leg);}
void loadCalibration(int leg){
  char key[8];calibrationKey(leg,key);LegCalibration group{};
  const auto bytes=prefs.getBytesLength(key);
  if(bytes){
    bool valid=bytes==sizeof group&&prefs.getBytes(key,&group,sizeof group)==sizeof group;
    for(const auto& c:group.joint)valid=valid&&usableCalibration(c);
    if(!valid)group=LegCalibration{};
  }else{
    for(int j=0;j<3;j++){
      snprintf(key,sizeof key,"j%d",leg*3+j+1);Calibration c{};
      if(prefs.getBytesLength(key)==sizeof c&&prefs.getBytes(key,&c,sizeof c)==sizeof c&&usableCalibration(c))group.joint[j]=c;
    }
  }
  std::copy_n(group.joint,3,cal+3*leg);
}
bool saveCalibration(int leg,const LegCalibration& group){
  char key[8];calibrationKey(leg,key);
  if(prefs.putBytes(key,&group,sizeof group)!=sizeof group)return false;
  std::copy_n(group.joint,3,cal+3*leg);
  return true;
}
void calibrate(int id,int sign){
  if(armed||id<1||id>N||abs(sign)!=1){Serial.println("ERR CAL id 1|-1, torque off");return;}
  if(!readServo(id-1)){Serial.println("ERR servo feedback/power");return;}
  const int zero=position[id-1];
  if(!neutralTicks(zero)){Serial.println("ERR neutral near encoder wrap; recenter shaft/horn");return;}
  const int leg=(id-1)/3;LegCalibration group;std::copy_n(cal+3*leg,3,group.joint);
  group.joint[(id-1)%3]={(int16_t)zero,(int8_t)sign,1};
  if(!saveCalibration(leg,group)){Serial.println("ERR save");return;}
  Serial.printf("CAL %d %d %d\n",id,zero,sign);
}
bool writeAccepted(int reply){return reply==1&&bus.getState()==0;}
void legError(const char *why,int joint){
  char reason[64];snprintf(reason,sizeof reason,"leg %s id=%d",why,joint+1);
  stop(reason);
}
const char* legFeedback(int i){
  const bool ok=readServo(i);
  if(position[i]<0||position[i]>4095||bus.getState())return "feedback";
  if(voltage[i]<102||voltage[i]>127)return "voltage";
  if(tempC[i]<0||tempC[i]>=65)return "temperature";
  return ok&&abs(loadValue[i])<=1023?nullptr:"feedback";
}
void startLegTest(int leg,bool press){
  if(armed){Serial.println("ERR leg requires torque off");return;}
  const int base=3*leg;
  for(int j=base;j<base+3;++j){
    const char *why=abs(cal[j].sign)!=1?"calibration":legFeedback(j);
    if(!why&&fabsf(obs.measured[j])>2.f)why="pose";
    if(!why&&(bus.readByte(ids[j],SMS_STS_MODE)!=0||bus.getState()))why="mode";
    if(why){Serial.printf("ERR leg %s id=%d\n",why,j+1);return;}
  }
  legTest=LegSession{};
  for(int j=base;j<base+3;++j){
    if(!writeAccepted(bus.writeWord(ids[j],SMS_STS_TORQUE_LIMIT_L,WALK_PWM))||
       bus.readWord(ids[j],SMS_STS_TORQUE_LIMIT_L)!=WALK_PWM||bus.getState()){legError("PWM",j);return;}
    if(legFeedback(j)||fabsf(obs.measured[j])>2.f||
       !writeAccepted(bus.WritePosEx(ids[j],position[j],speeds[j],acceleration[j]))){legError("hold",j);return;}
    legTest.applied[j-base]=obs.measured[j];
  }
  for(int j=base;j<base+3;++j)if(!writeAccepted(bus.EnableTorque(ids[j],1))){legError("enable",j);return;}
  legTest.press=press;legTest.leg=leg;legTest.origin=micros();legTest.keep=millis();clock50.reset(legTest.origin);
  Serial.printf("%s READY %s %d %d\n",press?"PRESS":"LEG",legNames[leg],LEG_LAST_SAMPLE+1,WALK_PWM);
}
void stepLegTest(uint32_t start){
  if(clock50.age(start)>=CONTROL_US){stop("leg missed period");return;}
  if(millis()-legTest.keep>350){stop("leg USB heartbeat");return;}
  const int base=3*legTest.leg;
  LegPacket packet{};packet.leg=legTest.leg;packet.sequence=legTest.sample;packet.us=start-legTest.origin;
  for(int a=0;a<3;++a){
    int j=base+a;
    if(const char *reason=legFeedback(j)){legError(reason,j);return;}
    packet.targetCd[a]=lroundf(100*legTest.applied[a]);packet.measuredCd[a]=lroundf(100*obs.measured[j]);
    packet.load[a]=loadValue[j];packet.voltage[a]=voltage[j];packet.temperature[a]=tempC[j];
  }
  char bytes[3+sizeof(packet)*2+5];
  if(Serial.availableForWrite()<int(sizeof(bytes)+80)){stop("leg USB TX full");return;}
  if(!clock50.timeForTarget(micros())){stop("leg deadline before target");return;}
  packet.fault=legTest.tracking.fault(legTest.sample,legTest.applied,obs.measured+base);
  const bool done=legTest.sample==LEG_LAST_SAMPLE;
  if(packet.fault||done)powerOff();
  else{
    if(legTest.press)legPressSetpoint(legTest.leg,legTest.sample,legTest.applied);
    else legSetpoint(legTest.leg,legTest.sample,legTest.applied);
    for(int a=0;a<3;++a)position[base+a]=cal[base+a].zero+lroundf(legTest.applied[a]*cal[base+a].sign*(4096.f/360));
    bus.SyncWritePosEx(ids+base,3,position+base,speeds+base,acceleration+base);Serial2.flush(true);
    if(clock50.age(micros())>=CONTROL_US){stop("leg deadline after target");return;}
  }
  packetLine(packet,bytes,'L','1');Serial.write((const uint8_t*)bytes,sizeof bytes);
  if(packet.fault){
    char why[44];snprintf(why,sizeof why,"leg tracking id=%d",base+packet.fault);finishStop(why);
  }else if(done)finishStop("leg complete");
  else ++legTest.sample;
}
void armError(const char* message){noteRadio(message);Serial.println(message);}
void arm(){
  if(armed)return;
  if(!gyroReady||!(readEnvironment()&1)){armError("ERR stationary IMU required");return;}
  for(int i=0;i<N;i++){
    if(abs(cal[i].sign)!=1||!readServo(i)||fabsf(obs.measured[i])>6||
       bus.readByte(ids[i],SMS_STS_MODE)!=0){snprintf(radioNote,sizeof radioNote,"ERR CAL/pose/mode/power at %d",i+1);Serial.println(radioNote);return;}
    // SRAM PWM ceiling. Its physical torque must be measured on a real output shaft.
    if(!writeAccepted(bus.writeWord(ids[i],SMS_STS_TORQUE_LIMIT_L,WALK_PWM))||bus.readWord(ids[i],SMS_STS_TORQUE_LIMIT_L)!=WALK_PWM||bus.getState()){armError("ERR PWM limit");return;}
  }
  if(!selectFeedback(false)){noteRadio("ERR feedback bus");return;}
  armImu.reset();awaitingArm=true;armStarted=micros();clock50.reset(armStarted);
}
void checkArm(uint32_t now,int flags){
  if(now-armStarted>=1000000u){awaitingArm=false;armError("ERR ARM hold stationary and level");return;}
  if(!armImu.add(now,accel,gyro,flags&1))return;
  awaitingArm=false;
  // Reacquire the holding positions with torque off, then check motion once more after the bus transaction.
  if(grouped&&readGroup()){armError("ERR final group feedback");return;}
  for(int i=0;i<N;i++){
    if((!grouped&&!readServo(i))||fabsf(obs.measured[i])>6){snprintf(radioNote,sizeof radioNote,"ERR final pose/feedback id=%d",i+1);Serial.println(radioNote);return;}
  }
  const bool valid=imuRead();
  if(!armImu.confirm(micros(),accel,gyro,valid)){armError("ERR ARM motion or stale IMU");return;}
  driveGuard.reset();cadence=Cadence{};kneeCadence=KneeCadence{};brain.reset();parking=StopTargets{};edgeSwing=EdgeSwing{};route=AutoGait{};traverseCourse={};bankStrideCourse={};estimator.reset();
  armTransfer.remaining=ArmImu::needed;estimator.roll=armImu.roll;estimator.pitch=armImu.pitch;estimator.initialized=true;
  bus.SyncWritePosEx(ids,N,position,speeds,acceleration);
  bus.EnableTorque(254,1);cmd=Command();seq=0;armed=true;lastDrive=millis();
  if(phone.owner)radio::beginCapture({phone.generation,phone.owner,0,estimator.roll,estimator.pitch,true,gait==Gait::Edge,useKneeCadence,grouped,{},gait==Gait::Crawl,gait==Gait::Auto,gait==Gait::Traverse,gait==Gait::BankStride});
  Serial.printf("ARMPOSE %.9g %.9g\n",estimator.roll,estimator.pitch);
  if(useKneeCadence)Serial.println("CADENCE ACTIVE KNEE");
  Serial.println("CAPS HZ_AUTO");Serial.println(phone.owner?"ARMED PHONE":"ARMED");clock50.reset(micros());
}
void bench(int id,float degrees,bool test=false){
  if(armed||benchIndex>=0||id<1||id>N||!isfinite(degrees)||fabsf(degrees)>12||(test&&fabsf(degrees)!=12)){Serial.println("ERR bench id/angle or torque on");return;}
  int i=id-1;
  if(abs(cal[i].sign)!=1||!readServo(i)||fabsf(obs.measured[i])>(test?2:15)||bus.readByte(id,SMS_STS_MODE)!=0){Serial.println("ERR calibration or initial pose");return;}
  if(!writeAccepted(bus.writeWord(id,SMS_STS_TORQUE_LIMIT_L,WALK_PWM))||bus.readWord(id,SMS_STS_TORQUE_LIMIT_L)!=WALK_PWM||bus.getState()){Serial.println("ERR PWM limit");return;}
  const auto speed=test?speeds[i]:400,acc=test?int(acceleration[i]):10;
  if(!writeAccepted(bus.WritePosEx(id,position[i],speed,acc))||!writeAccepted(bus.EnableTorque(id,1))){stop("bench setup failed");return;}
  benchDegrees=degrees;benchIndex=i;loadTest=test;benchStart=millis();
  if(!writeAccepted(bus.WritePosEx(id,cal[i].zero+lroundf(degrees*cal[i].sign*4096.f/360),speed,acc))){stop("bench target failed");return;}
  if(test)Serial.printf("BTEST %d %.1f %.3f %d %d %d\n",id,degrees,obs.measured[i],WALK_PWM,speed,acc);
  else Serial.printf("BENCH %d %.1f\n",id,degrees);
}
int legNumber(const char *name){
  for(int i=0;i<4;i++)if(!strcmp(name,legNames[i]))return i;
  return -1;
}
bool readPassivePose(int raw[3]){
  int low[3]={4096,4096,4096},high[3]={-1,-1,-1},sum[3]{};
  for(int n=0;n<5;n++){
    if(n)delay(35);
    for(int j=0;j<3;j++){
      const int joint=3*teach.leg+j,id=joint+1;
      if(bus.readByte(id,SMS_STS_TORQUE_ENABLE)!=0||bus.getState()){
        Serial.printf("ERR teach torque id=%d\n",id);return false;
      }
      if(!n&&(bus.readByte(id,SMS_STS_MODE)!=0||bus.getState())){
        Serial.printf("ERR teach mode id=%d\n",id);return false;
      }
      if(const char* why=legFeedback(joint)){Serial.printf("ERR teach %s id=%d\n",why,id);return false;}
      int t=position[joint];low[j]=std::min(low[j],t);high[j]=std::max(high[j],t);sum[j]+=t;
    }
  }
  for(int j=0;j<3;j++){
    if(high[j]-low[j]>8){Serial.printf("ERR teach moving id=%d\n",3*teach.leg+j+1);return false;}
    raw[j]=(sum[j]+2)/5;
  }
  return true;
}
void printCalibration(int leg,const char* label){
  const auto* c=cal+3*leg;
  Serial.printf("TEACH %s %s %d %d %d %d %d %d\n",label,legNames[leg],c[0].zero,c[0].sign,c[1].zero,c[1].sign,c[2].zero,c[2].sign);
}
void teachCommand(){
  const bool save=!strcmp(line,"TEACH SAVE");
  if(!strcmp(line,"TEACH END")||!strcmp(line,"STOP")){
    teach=PassivePose{};phone.invalidate();Serial.println("TEACH END");return;
  }
  if(!strcmp(line,"STATUS")){Serial.printf("STATUS armed=0 teach=%s pose=%d\n",legNames[teach.leg],teach.count);return;}
  const bool mark=!strncmp(line,"TEACH POSE ",11)&&strlen(line)==12&&line[11]>='0'&&line[11]<='6';
  if(!save&&!mark){Serial.println("ERR teach active");return;}
  const int index=mark?line[11]-'0':7;
  if(index>teach.count){Serial.println("ERR teach order");return;}
  if(index==teach.count){
    int raw[3];if(!readPassivePose(raw))return;
    const char* why=save?teach.checkReturn(raw):teach.mark(raw);
    if(why){Serial.printf("ERR teach %s id=%d\n",why,3*teach.leg+teach.badAxis+1);return;}
    if(save){
      if(!saveCalibration(teach.leg,teach.result)){Serial.println("ERR teach save");return;}
      printCalibration(teach.leg,"SAVED");teach=PassivePose{};phone.invalidate();return;
    }
  }
  const int* t=teach.ticks[index];
  Serial.printf("TEACH POSE %s %d %d %d %d\n",legNames[teach.leg],index,t[0],t[1],t[2]);
}
void commandLine(){
  int id,sign;float f,s,y,h;int adaptive;
  if(!strcmp(line,"OFF")){stop("operator");return;}
  if(teach.leg>=0){teachCommand();return;}
  if(phone.owner){
    if(!strcmp(line,"STOP")){stop("USB stop");return;}
    if(strcmp(line,"STATUS")){Serial.println("ERR phone owns control");return;}
  }
  if(awaitingArm){
    if(!strcmp(line,"STOP"))stop("arm cancelled");
    else if(!strcmp(line,"STATUS"))Serial.println("STATUS armed=0 waiting for stationary IMU");
    else Serial.println("ERR ARM check active");
    return;
  }
  if(legTest.leg>=0){
    if(!strcmp(line,"LEGKEEP"))legTest.keep=millis();
    else if(!strcmp(line,"STOP"))stop("leg stop");
    else if(!strcmp(line,"STATUS"))Serial.printf("STATUS armed=0 leg=%s\n",legNames[legTest.leg]);
    else Serial.println("ERR leg test active");
    return;
  }
  if(timing.active){
    if(!strcmp(line,"STOP")){timing.active=false;Serial.println("TIMING cancelled");}
    else Serial.println("TIMING in progress");
    return;
  }
  if(!strcmp(line,"TIMING")&&!armed&&benchIndex<0){
    selectFeedback(true);timing=TimingCheck{};timing.active=true;clock50.reset(micros());Serial.println("TIMING START");return;
  }
  if(benchIndex>=0){if(!strcmp(line,"STOP"))stop("bench stop");return;}
  if(!strncmp(line,"TEACH BEGIN ",12)||!strncmp(line,"TEACH GET ",10)){
    const bool begin=line[6]=='B';const int leg=legNumber(line+(begin?12:10));
    if(armed||leg<0){Serial.println("ERR teach requires idle and FL|FR|RL|RR");return;}
    if(!begin){printCalibration(leg,"CURRENT");return;}
    powerOff();teach=PassivePose{};teach.leg=leg;phone.invalidate();
    Serial.printf("TEACH READY %s\n",legNames[leg]);return;
  }
  if(!strcmp(line,"RADIO INFO")){radio::info();return;}
  if(!strcmp(line,"RADIO ON")||!strcmp(line,"RADIO OFF")){
    if(armed){Serial.println("ERR RADIO requires torque off");return;}
    radio::setupCommand(!strcmp(line,"RADIO ON"));phone.generation=radio::bootGeneration();return;
  }
  const bool press=!strncmp(line,"LEGPRESS ",9);
  if(press||!strncmp(line,"LEGTEST ",8)){
    for(int leg=0;leg<4;++leg)if(!strcmp(line+(press?9:8),legNames[leg])){startLegTest(leg,press);return;}
    Serial.println("ERR leg FL|FR|RL|RR");return;
  }
  if(!strcmp(line,"GAIT NORMAL")||!strcmp(line,"GAIT BANK")||!strcmp(line,"GAIT PARK")||!strcmp(line,"GAIT CLEARANCE")||!strcmp(line,"GAIT EDGE")||!strcmp(line,"GAIT CRAWL")||!strcmp(line,"GAIT AUTO")||!strcmp(line,"GAIT TRAVERSE")||!strcmp(line,"GAIT STRIDE")){
    if(armed){Serial.println("ERR GAIT requires torque off");return;}
    gait=!strcmp(line,"GAIT STRIDE")?Gait::BankStride:!strcmp(line,"GAIT TRAVERSE")?Gait::Traverse:!strcmp(line,"GAIT AUTO")?Gait::Auto:!strcmp(line,"GAIT CRAWL")?Gait::Crawl:!strcmp(line,"GAIT EDGE")?Gait::Edge:!strcmp(line,"GAIT CLEARANCE")?Gait::Clearance:!strcmp(line,"GAIT PARK")?Gait::Park:!strcmp(line,"GAIT BANK")?Gait::Bank:Gait::Normal;Serial.println(line);
    if(logging)traceReady();
    return;
  }
  if(!strcmp(line,"CADENCE KNEE")||!strcmp(line,"CADENCE SLOPE")){
    if(armed){Serial.println("ERR CADENCE requires torque off");return;}
    useKneeCadence=!strcmp(line,"CADENCE KNEE");Serial.println(line);return;
  }
  if(!armed&&(!strcmp(line,"BUS AUTO")||!strcmp(line,"BUS SINGLE")||!strcmp(line,"BUS GROUP"))){
    busPreference=!strcmp(line,"BUS AUTO")?BusPreference::Auto:!strcmp(line,"BUS GROUP")?BusPreference::Group:BusPreference::Single;
    Serial.printf("BUS PREF %s\n",line+4);return;
  }
  if(sscanf(line,"BENCH %d %f",&id,&f)==2){bench(id,f);return;}
  if(sscanf(line,"BTEST %d %f",&id,&f)==2){bench(id,f,true);return;}
  if(!strcmp(line,"STOP")){cmd=Command();lastDrive=millis();Serial.println("STAND");return;}
  if(!armed&&sscanf(line,"LEFT %d",&sign)==1&&abs(sign)==1){
    if(prefs.putInt("leftsign",sign)!=sizeof(int)){Serial.println("ERR save");return;}
    leftSign=sign;Serial.printf("LEFT sign=%d\n",sign);return;
  }
  char axis=0;
  if(!armed&&sscanf(line,"FLOW %c %d",&axis,&sign)==2&&(axis=='X'||axis=='Y')&&abs(sign)==1){
    int candidate=(axis=='X'?1:2)*sign;
    if(prefs.putInt("flowaxis",candidate)!=sizeof(int)){Serial.println("ERR save");return;}
    flowAxis=candidate;Serial.printf("FLOW axis=%d\n",flowAxis);return;
  }
  if(!strcmp(line,"SENSE")&&!armed){
    int flags=readEnvironment();
    Serial.printf("SENSE flags=%d down=%.1f front=%.1f flow_rad_s=%.3f xy=%.3f,%.3f accel=%.2f,%.2f,%.2f gyro=%.3f,%.3f,%.3f\n",
      flags,downRange,forwardRange,forwardFlow(),optical.angularX,optical.angularY,accel[0],accel[1],accel[2],gyro[0],gyro[1],gyro[2]);return;
  }
  if(!strcmp(line,"STATUS")){Serial.printf("STATUS armed=%d IMU=%d MTF=%d front=%d seq=%lu\n",armed,gyroReady,optical.received&&millis()-optical.stamp<100,frontValid&&millis()-frontTime<100,(unsigned long)seq);return;}
  if(!strcmp(line,"SCAN")&&!armed){
    for(int i=0;i<N;i++){bool ok=readServo(i);Serial.printf("J %d %d %d %d %d %d\n",ids[i],ok,position[i],voltage[i],tempC[i],cal[i].sign);}
    return;
  }
  if(sscanf(line,"CAL %d %d",&id,&sign)==2){calibrate(id,sign);return;}
  if(!strcmp(line,"LOG 1")&&!armed){logging=true;traceReady();return;}
  if(!strcmp(line,"ARM")){if(!armed)phone.invalidate();arm();return;}
  if(armed&&sscanf(line,"DRIVE %f %f %f %f %d",&f,&s,&y,&h,&adaptive)==5&&isfinite(f)&&isfinite(s)&&isfinite(y)&&isfinite(h)&&
    fabsf(f)<=1&&fabsf(s)<=1&&fabsf(y)<=1&&(h==0||(h>=.45f&&h<=1.35f))&&(adaptive==0||adaptive==1)){
    cmd={f,s,y,h,adaptive!=0};lastDrive=millis();return;
  }
  Serial.println("ERR command");
}
void trace(float selectedHz,int flags,uint32_t start,uint32_t environmentUs,uint32_t feedbackUs,uint32_t workUs,int outcome){
  if(logging&&Serial.availableForWrite()<int((useKneeCadence?KNEE_LINE_SIZE:TRACE_LINE_SIZE)+128)){
    logging=false;traceNotice=true;if(!phone.owner)return;
  }
  TracePacket p{};
  p.sequence=seq;
  memcpy(p.raw,accel,sizeof accel);memcpy(p.raw+3,gyro,sizeof gyro);
  p.raw[6]=downRange;p.raw[7]=forwardRange;p.raw[8]=forwardFlow();p.raw[9]=leftFlow();p.raw[10]=flags;
  memcpy(p.measured,obs.measured,sizeof p.measured);memcpy(p.target,brain.target,sizeof p.target);
  const float command[]={cmd.forward,cmd.side,cmd.yaw,selectedHz,float(cmd.adaptive)};
  const float decision[]={float(brain.state),float(brain.reason),float(brain.attempts),brain.speed,obs.relief,
                         obs.roll/DEG,obs.pitch/DEG,float((obs.imu?1:0)|(obs.flow?2:0)|(obs.range?4:0))};
  memcpy(p.command,command,sizeof command);memcpy(p.decision,decision,sizeof decision);
  p.startUs=start-firstStart;p.lateUs=clock50.age(start);p.environmentUs=environmentUs;p.feedbackUs=feedbackUs;p.workUs=workUs;p.outcome=outcome;
  for(int i=0;i<N;i++){p.load[i]=loadValue[i];p.voltageDeci[i]=voltage[i];p.tempC[i]=tempC[i];}
  const KneeTracePacket packet{p,cadence.hz,kneeCadence.legs|(cmd.hz==0?16u:0u)};
  if(phone.owner)radio::record(packet);
  if(!logging)return;
  if(useKneeCadence){
    char bytes[KNEE_LINE_SIZE];packetLine(packet,bytes,'F','3');Serial.write((const uint8_t*)bytes,sizeof bytes);
  }else{
    char bytes[TRACE_LINE_SIZE];traceLine(p,bytes);Serial.write((const uint8_t*)bytes,sizeof bytes);
  }
}
void checkReadTiming(uint32_t start,uint32_t envEnd,int flags){
  uint16_t bad=0;
  if(grouped)bad=readGroup();
  else for(int i=0;i<N;i++)if(!readServo(i))bad|=1u<<i;
  timing.badJointMask|=bad;
  const uint32_t end=micros(),age=clock50.age(end);
  timing.frames++;if(!bad)timing.goodFeedbackUs[timing.complete++]=end-envEnd;timing.badImu+=!(flags&1);timing.late+=!clock50.timeForTarget(end);
  timing.maxEnvironment=std::max(timing.maxEnvironment,envEnd-start);
  timing.maxFeedback=std::max(timing.maxFeedback,end-envEnd);
  timing.maxReadAge=std::max(timing.maxReadAge,age);
  if(timing.frames==100){
    timing.active=false;
    std::sort(timing.goodFeedbackUs,timing.goodFeedbackUs+timing.complete);
    auto quantile=[&](unsigned percent){
      return timing.complete?timing.goodFeedbackUs[(timing.complete*percent+99)/100-1]:0u;
    };
    Serial.printf("TIMING samples=%u complete12=%u bad_mask=0x%03x imu_missing=%u no_tx_margin=%u max_env_us=%lu max_bus_us=%lu max_read_age_us=%lu target_wire_us=%lu p50_bus_us=%lu p95_bus_us=%lu\n",
      timing.frames,timing.complete,timing.badJointMask,timing.badImu,timing.late,
      (unsigned long)timing.maxEnvironment,(unsigned long)timing.maxFeedback,(unsigned long)timing.maxReadAge,(unsigned long)TARGET_WIRE_US,(unsigned long)quantile(50),(unsigned long)quantile(95));
  }
}
int radioMode(){return armed?2:awaitingArm?1:(teach.leg>=0||timing.active||legTest.leg>=0||benchIndex>=0)?3:0;}
void updatePhone(){
  if(!radio::enabled())return;
  const uint32_t now=millis();
  if(phone.owner&&!armed&&!awaitingArm)phone.invalidate();
  RadioAction action=phone.timeout(now);
  if(action==RadioAction::Off){stop("radio heartbeat");}
  else if(action==RadioAction::Stand){cmd=Command();phoneDirection=action;}
  RadioPacket message;
  if(radio::take(message)){
    using A=RadioAction;
    action=phone.accept(message,now,radioMode());
    if(action==A::Off)stop("phone operator");
    else if(action==A::ArmPark||action==A::ArmEdge||action==A::ArmCrawl||action==A::ArmAuto||action==A::ArmTraverse||action==A::ArmStride){
      gait=action==A::ArmStride?Gait::BankStride:action==A::ArmTraverse?Gait::Traverse:action==A::ArmAuto?Gait::Auto:action==A::ArmCrawl?Gait::Crawl:action==A::ArmEdge?Gait::Edge:Gait::Park;logging=false;noteRadio("");arm();
      if(!awaitingArm)phone.invalidate();
    }else if(action!=A::None){
      phoneDirection=action;
      if(armed){
        cmd={float((action==A::Forward)-(action==A::Back)),float((action==A::Left)-(action==A::Right)),
             float((action==A::TurnLeft)-(action==A::TurnRight)),0,true};
        lastDrive=now;
      }
    }
  }
  // Publish one coherent snapshot to the HTTP task, without doing network I/O in the control cycle.
  static uint32_t published=0;
  if(now-published<20&&action==RadioAction::None)return;
  published=now;RadioStatus s;
  s.generation=phone.generation;s.owner=phone.owner;s.releaseRequired=phone.releaseRequired;s.mode=radioMode();
  s.direction=int(phoneDirection);s.state=brain.state;s.speed=lroundf(brain.speed);s.selectedGait=selectsGait()?int(route.diagonal):-1;s.delayed=selectsGait()?route.edge.active:(gait==Gait::Edge||gait==Gait::Crawl)&&edgeSwing.active;
  s.valid=(obs.imu?1:0)|(obs.flow?2:0)|(obs.range?4:0);
  if(armed&&seq){
    for(int i=0;i<N;i++){
      const int lag=lroundf(fabsf(brain.target[i]-obs.measured[i]));
      if(lag>s.lag){s.joint=i+1;s.lag=lag;}
      if(!i||voltage[i]<s.rail)s.rail=voltage[i];
    }
  }
  snprintf(s.note,sizeof s.note,"%s",radioNote);radio::publish(s);
}
void setup(){
  Serial.setTxBufferSize(2048);Serial.begin(460800);Serial2.begin(1000000,SERIAL_8N1,16,17);bus.pSerial=&Serial2;bus.IOTimeOut=2;
  bus.syncReadBegin(N,GROUP_BYTES,12);
  bus.EnableTorque(254,0);Serial1.begin(115200,SERIAL_8N1,32,33);
  Wire.begin(21,22,400000);Wire.setTimeOut(5);prefs.begin("terrain12",false);
  leftSign=prefs.getInt("leftsign",-1);if(abs(leftSign)!=1)leftSign=-1;
  flowAxis=prefs.getInt("flowaxis",1);if(abs(flowAxis)!=1&&abs(flowAxis)!=2)flowAxis=1;
  for(int i=0;i<N;i++){ids[i]=i+1;speeds[i]=WALK_SPEED;acceleration[i]=WALK_ACC;}
  for(int leg=0;leg<4;leg++)loadCalibration(leg);
  imuWrite(0x6b,1);imuWrite(0x1a,3);imuWrite(0x1b,0);imuWrite(0x1c,0);
  // XSHUT on the front Pololu is open-drain: release it to the onboard 2.8 V pull-up.
  pinMode(25,OUTPUT_OPEN_DRAIN);digitalWrite(25,LOW);delay(5);
  down.setTimeout(100);downOnline=down.init();
  if(downOnline){down.setAddress(0x30);downOnline=down.setRangeTiming(25,40);if(downOnline)down.startContinuous();}
  digitalWrite(25,HIGH);delay(5);
  front.setTimeout(100);frontOnline=downOnline&&front.init();
  if(frontOnline){frontOnline=front.setRangeTiming(25,40);if(frontOnline)front.startContinuous();}
  radio::restore();phone.generation=radio::bootGeneration();
  Serial.println("TERRAIN12 READY");clock50.reset(micros());
}
void loop(){
  for(int i=0;i<128&&Serial1.available();i++)optical.byte(Serial1.read(),millis());
  for(int i=0;i<110&&Serial.available();i++){
    const char c=Serial.read();if(c=='\r')continue;
    if(c=='\n'){if(!discard){line[len]=0;commandLine();}len=0;discard=false;}
    else if(len<sizeof(line)-1)line[len++]=c;else discard=true;
  }
  updatePhone();
  if(traceNotice&&Serial.availableForWrite()>=64){Serial.println("TRACE END USB TX full");traceNotice=false;}
  const uint32_t start=micros();
  if(!clock50.due(start))return;
  if(legTest.leg>=0){stepLegTest(start);return;}
  if(armed&&clock50.age(start)>=CONTROL_US){stop("missed control period");return;}
  if(benchIndex>=0){
    int i=benchIndex;
    if(millis()-benchStart>=1500){stop(loadTest?"btest complete":"bench ended");return;}
    if(!readServo(i)){stop(loadTest?"btest feedback":"bench ended");return;}
    if(loadTest&&fabsf(obs.measured[i]-benchDegrees)>23){stop("btest joint lag");return;}
    Serial.printf("B %lu %d %.2f %.2f %d %d %d\n",(unsigned long)(millis()-benchStart),i+1,benchDegrees,obs.measured[i],voltage[i],tempC[i],bus.ReadLoad(-1));return;
  }
  if(armed&&!seq)firstStart=start;
  int flags=readEnvironment();
  const uint32_t envEnd=micros();
  if(awaitingArm){checkArm(envEnd,flags);return;}
  if(timing.active){checkReadTiming(start,envEnd,flags);return;}
  if(!armed)return;
  VoltageFault rail;
  if(grouped){
    const uint16_t bad=readGroup(&rail);
    if(bad){char why[52];snprintf(why,sizeof why,"GROUP feedback mask=0x%03x",bad);feedbackStop(why,rail);return;}
  }else for(int i=0;i<N;i++)if(!readServo(i,&rail)){
    char why[64];snprintf(why,sizeof why,"servo feedback/power/temperature id=%d",i+1);feedbackStop(why,rail);return;
  }
  const uint32_t busEnd=micros();
  if(millis()-lastDrive>600)cmd=Command();
  if(millis()-lastDrive>2400){stop("USB heartbeat");return;}
  estimator.update(obs,accel,gyro,downRange,forwardRange,forwardFlow(),leftFlow(),armTransfer.filter(flags,accel));
  Command applied=cmd;applied.hz=cadence.select(cmd,brain.groundReady(),brain.groundGrade);
  if(useKneeCadence)applied.hz=kneeCadence.select(cmd,applied.hz,brain.state,brain.target,obs.measured);
  if(armTransfer.remaining)applied.forward=applied.side=applied.yaw=0;
  if(gait==Gait::BankStride)route.tick(brain,obs,applied,parking,bankStrideCourse);
  else if(gait==Gait::Traverse)route.tick(brain,obs,applied,parking,traverseCourse);
  else if(gait==Gait::Auto)route.tick(brain,obs,applied,parking);
  else if(gait==Gait::Crawl)edgeSwing.crawl(brain,obs,applied,parking);
  else if(gait==Gait::Edge)edgeSwing.tick(brain,obs,applied,parking);
  else if(gait==Gait::Clearance)brain.tick<true>(obs,applied,true,&parking);
  else brain.tick(obs,applied,gait!=Gait::Normal,gait==Gait::Park?&parking:nullptr);
  uint32_t workEnd=0;
  int outcome=0;
  const char *why=nullptr;
  if(DriveGuard::unsafeAttitude(obs.imu,brain.state,obs.roll,obs.pitch)){outcome=13;why="IMU/tilt";}
  else{
    const int joint=driveGuard.trackingFault(brain.target,obs.measured);
    if(joint>=0){outcome=joint+1;why="persistent joint tracking error";}
  }
  if(!why){
    for(int i=0;i<N;i++)position[i]=cal[i].zero+lroundf(brain.target[i]*cal[i].sign*(4096.f/360));
    if(!clock50.timeForTarget(micros())){outcome=14;why="deadline before target";}
    else{
      bus.SyncWritePosEx(ids,N,position,speeds,acceleration);Serial2.flush(true);
      workEnd=micros();if(clock50.age(workEnd)>=CONTROL_US){outcome=15;why="deadline after target";}
    }
  }
  if(why){powerOff();workEnd=micros();}
  const uint32_t workUs=workEnd-start;
  if(logging||phone.owner)trace(applied.hz,flags,start,envEnd-start,busEnd-envEnd,workUs,outcome);
  seq++;
  if(why)finishStop(why);
}
