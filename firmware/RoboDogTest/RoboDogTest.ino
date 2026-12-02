// ESP32-DevKitC V4 with WROOM-32E, Arduino-ESP32 2.x. USB UART 115200.
#include <Arduino.h>
#include <Preferences.h>
#include "Motion.h"
#include "Feedback.h"
#include "TerrainGait.h"
#include "Actions.h"

const uint8_t pwmPins[8]={13,14,16,17,18,19,23,27};
const uint8_t feedbackPins[8]={36,39,34,35,32,33,25,26};
const uint8_t packPin=4;
struct Settings {
  ChannelCal pulse[8]; FeedbackCal sense[8]; uint8_t confirmed;
} cfg{};
constexpr uint8_t FRONT_HIPS=(1<<0)|(1<<2), ALL_JOINTS=255;
uint8_t senseMask=FRONT_HIPS;
struct SavedSettings { Settings channels; uint8_t sense; };
bool sensed(int j){return (senseMask&(1<<j))!=0;}
const char *senseName(){return senseMask==ALL_JOINTS?"ALL":senseMask==FRONT_HIPS?"FRONT":"NONE";}
Preferences prefs;
Gait gait;
TerrainGait terrainGait;
ActionPlayer actionPlayer;
ActionId actionId=ActionId::Run;
float actionPose[8];
const char *actionName(){
  switch(actionId){
    case ActionId::Run:return "RUN";
    case ActionId::Crouch:return "CROUCH";
    case ActionId::Bow:return "BOW";
    case ActionId::Paw:return "PAW";
  }
  return "ACTION";
}
enum MotionProgram { LEGACY, TERRAIN, ACTION, RETURNING };
MotionProgram program=LEGACY;
bool remoteMotion=false,blendTargets=false;
unsigned requestedCycles=0;
uint32_t motionBegan=0,motionLimit=0,lastPing=0;
constexpr uint32_t controlPeriodMs=20,linkTimeoutMs=1500;
uint32_t timingSamples=0,peakControlUs=0,peakPeriodMs=0,previousTick=0;
uint8_t missingHipFrames=0;

enum Mode { OFF, SINGLE, ACTIVE } mode=OFF;
bool attached[8]{}, streamOn=false, fault=false, high=false, smoothWalk=false;
float target[8], hz=1.15, pack=0;
int mv[8]{}, badFrames[8]{}, lowFrames=0, direction=0, steering=0;
uint32_t started=0,nextTick=0,nextReport=0,finish=0;
// A flat-ground reference is specific to this session and the loaded robot.
float referenceHip[2]{};
bool learning=false,referenceReady=false,adaptive=false,attempted=false;
uint32_t contactAt[2]{},highUntil=0,warmup=0;
void clearMotion(){
  if(program!=LEGACY){gait.reset();blendTargets=true;}
  program=LEGACY;remoteMotion=false;missingHipFrames=0;
  learning=adaptive=attempted=false;highUntil=0;contactAt[0]=contactAt[1]=0;
}
void returnToStand(){
  clearMotion();program=RETURNING;direction=steering=0;high=smoothWalk=false;finish=0;
}
float feedbackAngle(int channel){
  if(!sensed(channel)||!calibrated(cfg.sense[channel])||mv[channel]<35||mv[channel]>2900)return NAN;
  return positionDeg(cfg.sense[channel],mv[channel]);
}
bool beginTerrain(int cycles,int forward,int turn,bool remote){
  if(mode!=ACTIVE||fault||cycles<1||cycles>40||forward< -1||forward>1||turn< -1||turn>1||(!forward&&!turn)){
    Serial.println("ERR terrain command, mode or range");return false;
  }
  if(!isfinite(feedbackAngle(0))||!isfinite(feedbackAngle(2))){Serial.println("ERR two calibrated front hips required");return false;}
  clearMotion();terrainGait.reset();program=TERRAIN;blendTargets=true;
  requestedCycles=cycles;direction=forward;steering=turn;finish=0;high=smoothWalk=false;
  remoteMotion=remote;lastPing=motionBegan=millis();motionLimit=4000UL*cycles;
  return true;
}
void beginAction(ActionId id,int cycles){
  clearMotion();program=ACTION;actionId=id;actionPlayer.start(id,target,cycles);
  remoteMotion=true;lastPing=motionBegan=millis();motionLimit=id==ActionId::Run?4000UL*cycles:30000;
  finish=0;direction=steering=0;high=smoothWalk=false;
}
char line[100]; size_t used=0; bool overflow=false;

void releaseAll(){
  for(int j=0;j<8;j++){
    if(attached[j]){ledcWrite(j,0);ledcDetachPin(pwmPins[j]);attached[j]=false;}
    pinMode(pwmPins[j],OUTPUT);digitalWrite(pwmPins[j],LOW);
    badFrames[j]=0;target[j]=homePose[j];
  }
  clearMotion();blendTargets=false;smoothWalk=false;lowFrames=0;mode=OFF;direction=steering=0;finish=0;high=false;gait.reset();
}
void trip(const char *why,int joint=-1){
  releaseAll();fault=true;Serial.printf("FAULT %s %d\n",why,joint);
}
void setServo(int j,float deg){
  if(!attached[j]){ledcSetup(j,50,16);ledcAttachPin(pwmPins[j],j);attached[j]=true;}
  target[j]=deg;
  ledcWrite(j,lroundf(pulseFor(j,deg,cfg.pulse[j])*65535.f/20000.f));
}
void samplePins(){
  for(int j=0;j<8;j++){
    if(!sensed(j)){mv[j]=0;continue;}
    analogReadMilliVolts(feedbackPins[j]); // discard first conversion after switching inputs
    uint32_t sum=0;
    for(int k=0;k<4;k++)sum+=analogReadMilliVolts(feedbackPins[j]);
    mv[j]=(sum+2)/4;
  }
  analogReadMilliVolts(packPin);pack=analogReadMilliVolts(packPin)*.00375f;
}
void report(){
  Serial.printf("STATE %s %s %.2f\n",mode==ACTIVE?"ARMED":mode==SINGLE?"SINGLE":"OFF",fault?"FAULT":"OK",pack);
  Serial.printf("SENSE %s\n",senseName());
  Serial.printf("PROGRAM %s %s %d %d\n",program==TERRAIN?"TERRAIN":program==RETURNING?"RETURN":program==ACTION?actionName():"LEGACY",
                remoteMotion?"USB":"LOCAL",program==TERRAIN?terrainGait.state():0,program==TERRAIN?terrainGait.cycles():0);
  Serial.printf("TIMING %lu %lu %lu\n",(unsigned long)timingSamples,(unsigned long)peakControlUs,(unsigned long)peakPeriodMs);
  Serial.printf("GAIT %s %s %.1f %.1f\n",high?"HIGH":learning?"LEARN":adaptive?"AUTO":smoothWalk?"SMOOTH":"NORMAL",referenceReady?"READY":"UNCAL",referenceHip[0],referenceHip[1]);
  for(int j=0;j<8;j++){
    Serial.printf("J %d ",j);
    if(sensed(j))Serial.printf("%d ",mv[j]);else Serial.print("- ");
    const float measured=feedbackAngle(j);
    if(isfinite(measured))Serial.printf("%.1f ",measured);else Serial.print("? ");
    if(attached[j])Serial.println(target[j],1);else Serial.println("-");
  }
}
bool allowedToPower(){
  if(fault||pack<6.8f||pack>8.85f){Serial.println("ERR check pack / STOP to clear fault");return false;}
  return true;
}
bool jointOK(int j){return j>=0&&j<8;}
void command(const char *s){
  int j,n,sign,step,end=0;float a;
  if(!strcmp(s,"STOP")||!strcmp(s,"OFF")){releaseAll();fault=false;}
  else if(!strcmp(s,"PING")){lastPing=millis();return;}
  else if(!strcmp(s,"READ")||!strcmp(s,"STATUS")){report();return;}
  else if(sscanf(s,"STREAM %d",&n)==1&&(n==0||n==1)){streamOn=n;}
  else if(mode==OFF&&(!strcmp(s,"SENSE ALL")||!strcmp(s,"SENSE FRONT")||!strcmp(s,"SENSE NONE"))){
    senseMask=!strcmp(s,"SENSE ALL")?ALL_JOINTS:!strcmp(s,"SENSE FRONT")?FRONT_HIPS:0;
    clearMotion();referenceReady=false;samplePins();report();
  }
  else if(!strcmp(s,"SAVE") && mode==OFF){
    SavedSettings settings{cfg,senseMask};
    if(prefs.putBytes("v2",&settings,sizeof(settings))!=sizeof(settings)){Serial.println("ERR save");return;}
  }
  else if(sscanf(s,"CAL %d %d %d %f",&j,&n,&sign,&a)==4&&jointOK(j)&&mode==OFF&&
          n>=1150&&n<=1850&&(sign==1||sign==-1)&&isfinite(a)&&a>=5&&a<=13.5){
    referenceReady=false;cfg.pulse[j]={(int16_t)n,(int8_t)sign,(uint8_t)lroundf(a*10)};cfg.confirmed|=1<<j;
  }
  else if(sscanf(s,"MARK %d %d %f",&j,&n,&a)==3&&jointOK(j)&&sensed(j)&&(n==0||n==1)&&(mode==OFF||(mode==SINGLE&&attached[j]))&&
          mv[j]>=50&&mv[j]<2850&&isfinite(a)&&a>=lowerAngle[j]&&a<=upperAngle[j]){
    referenceReady=false;cfg.sense[j].mv[n]=mv[j];cfg.sense[j].deg[n]=a;
    Serial.printf("MARKED %d %d %d %.1f\n",j,n,mv[j],a);
  }
  else if(sscanf(s,"CENTER %d",&j)==1&&jointOK(j)&&mode!=ACTIVE){
    if(!allowedToPower())return;
    releaseAll();mode=SINGLE;started=millis();setServo(j,homePose[j]);
  }
  else if(sscanf(s,"JOG %d %d",&j,&step)==2&&jointOK(j)&&mode==SINGLE&&attached[j]&&abs(step)<=6){
    setServo(j,bounded(target[j]+step,lowerAngle[j],upperAngle[j]));
  }
  else if(!strcmp(s,"ARM")&&mode==OFF){
    if(!allowedToPower())return;
    if(cfg.confirmed!=255){Serial.println("ERR CAL all 8 channels");return;}
    for(int k=0;k<8;k++)if(sensed(k)&&(!calibrated(cfg.sense[k])||mv[k]<35||mv[k]>2900)){Serial.printf("ERR feedback %d\n",k);return;}
    mode=ACTIVE;started=millis();
    for(int k=0;k<8;k++)setServo(k,homePose[k]);
  }
  else if(!strcmp(s,"STAND")&&mode==ACTIVE){
    if(program!=LEGACY)returnToStand();
    else{clearMotion();direction=steering=0;high=false;finish=0;}
  }
  else if(program!=LEGACY){Serial.println("ERR return to stand first");return;}
  else if(sscanf(s,"RUN %d%n",&n,&end)==1&&!s[end]&&mode==ACTIVE&&n>=1&&n<=40){
    beginAction(ActionId::Run,n);
  }
  else if(mode==ACTIVE&&(!strcmp(s,"CROUCH")||!strcmp(s,"BOW")||!strcmp(s,"PAW"))){
    beginAction(!strcmp(s,"CROUCH")?ActionId::Crouch:!strcmp(s,"BOW")?ActionId::Bow:ActionId::Paw,1);
  }
  else if(sscanf(s,"TERRAIN %d %d %d%n",&n,&sign,&step,&end)==3&&!s[end]){
    if(!beginTerrain(n,sign,step,true))return;
  }
  else if(sscanf(s,"SMOOTH %d %d %d",&n,&sign,&step)==3&&mode==ACTIVE&&
          n>=1&&n<=40&&sign>=-1&&sign<=1&&step>=-1&&step<=1&&(step||sign)){
    clearMotion();smoothWalk=true;hz=.95f;direction=sign;steering=step;high=false;
    finish=millis()+lroundf(n*1000/hz);
  }
  else if(sscanf(s,"TURN %f %d %d %d",&a,&n,&sign,&step)==4&&mode==ACTIVE&&
    isfinite(a)&&a>=.4f&&a<=1.6f&&n>=1&&n<=40&&abs(sign)<=1&&abs(step)==1){
    clearMotion();smoothWalk=false;hz=a;direction=sign;steering=step;high=false;finish=millis()+lroundf(n*1000/a);
  }
  else if(sscanf(s,"WALK %f %d %d",&a,&n,&sign)==3&&mode==ACTIVE&&isfinite(a)&&
    a>=.4f&&a<=1.6f&&n>=1&&n<=40&&abs(sign)==1){
    clearMotion();smoothWalk=false;hz=a;direction=sign;steering=0;high=false;finish=millis()+lroundf(n*1000/a);
  }
  else if(sscanf(s,"CLIMB %d",&n)==1&&mode==ACTIVE&&n>=1&&n<=20){
    clearMotion();smoothWalk=false;hz=1.45f;direction=1;steering=0;high=true;finish=millis()+lroundf(n*1000/hz);
  }
  else if((sscanf(s,"LEARN %d",&n)==1||sscanf(s,"AUTO %d",&n)==1)&&mode==ACTIVE&&n>=4&&n<=40){
    if(!senseMask){Serial.println("ERR front hip feedback required");return;}
    bool learn=s[0]=='L';
    if(!learn&&!referenceReady){Serial.println("ERR LEARN on level floor first");return;}
    clearMotion();smoothWalk=false;learning=learn;adaptive=!learn;
    if(learn){referenceReady=false;referenceHip[0]=referenceHip[1]=0;}
    hz=1.15f;direction=1;steering=0;high=false;
    warmup=millis()+900;finish=millis()+lroundf(n*1000/hz);
  }
  else {Serial.println("ERR command, mode or range");return;}
  Serial.println("OK");
}
// Onboard BOOT (GPIO0) is sampled only after the ESP32 has booted.
void localButton(uint32_t now){
  static bool raw=false,stable=false,longDone=false;
  static uint32_t changed=0,pressed=0;
  bool down=digitalRead(0)==LOW;
  if(down!=raw){raw=down;changed=now;}
  if(now-changed>=40 && stable!=raw){
    stable=raw;
    if(stable){pressed=now;longDone=false;}
    else if(!longDone && mode==ACTIVE){
      if(program!=LEGACY||finish||direction||steering)command("STAND");
      else if(senseMask==FRONT_HIPS)beginTerrain(4,1,0,false);
      else if(!senseMask)command("SMOOTH 4 1 0");
      else command(referenceReady?"AUTO 16":"LEARN 8");
    }
  }
  if(stable && !longDone && now-pressed>=1500){
    longDone=true;
    if(mode==OFF&&!fault)command("ARM");else command("STOP");
  }
}
void setup(){
  pinMode(0,INPUT_PULLUP);Serial.begin(115200);prefs.begin("fs90compact",false);
  cfg={};senseMask=FRONT_HIPS;
  for(int j=0;j<8;j++)cfg.pulse[j]={1500,1,100};
  SavedSettings settings{};
  if(prefs.getBytesLength("v2")){
    if(prefs.getBytesLength("v2")==sizeof(settings)&&prefs.getBytes("v2",&settings,sizeof(settings))==sizeof(settings)&&
       (settings.sense==0||settings.sense==FRONT_HIPS||settings.sense==ALL_JOINTS)){
      cfg=settings.channels;senseMask=settings.sense;
    }
  }else if(prefs.getBytesLength("v1")==sizeof(cfg) && prefs.getBytes("v1",&cfg,sizeof(cfg))==sizeof(cfg)){
    senseMask=ALL_JOINTS; // The original calibration format was for eight feedback servos.
  }
  for(int j=0;j<8;j++){
    if(!valid(cfg.pulse[j])){cfg.pulse[j]={1500,1,100};cfg.confirmed&=~(1<<j);}
    for(float a:cfg.sense[j].deg){
      if(!isfinite(a)||a<lowerAngle[j]||a>upperAngle[j]){cfg.sense[j]={};break;}
    }
  }
  analogReadResolution(12);
  for(auto pin:feedbackPins)analogSetPinAttenuation(pin,ADC_11db);
  analogSetPinAttenuation(packPin,ADC_11db);
  releaseAll();samplePins();Serial.println("FS90-FB Compact ready");
}
void loop(){
  for(unsigned bytes=0;bytes<100&&Serial.available();bytes++){
    char c=Serial.read();
    if(c=='\n'||c=='\r'){
      if(overflow)Serial.println("ERR line too long");
      else if(used){line[used]=0;command(line);}
      used=0;overflow=false;
    }else if(used<sizeof(line)-1)line[used++]=c;else overflow=true;
  }
  uint32_t now=millis();
  if((int32_t)(now-nextTick)<0)return;
  nextTick=now+controlPeriodMs;
  const uint32_t tickUs=micros(),period=now-previousTick;
  if(timingSamples&&period>peakPeriodMs)peakPeriodMs=period;
  previousTick=now;timingSamples++;
  if(mode==ACTIVE&&program!=LEGACY&&timingSamples>1&&period>100)trip("timing");
  samplePins();localButton(now);
  if(mode!=OFF){
    lowFrames=(pack<6.6f||pack>8.85f)?lowFrames+1:0;
    if(lowFrames>=10)trip("battery");
  }
  if(mode==ACTIVE){
    if(program==LEGACY&&finish&&(int32_t)(now-finish)>=0){
      if(learning)referenceReady=true;
      clearMotion();finish=0;direction=steering=0;high=false;
    }
    if((learning||adaptive)&&(int32_t)(now-warmup)>=0){
      for(int i=0;i<2;i++){
        int j=2*i;
        float lag=target[j]-positionDeg(cfg.sense[j],mv[j]);
        if(learning)referenceHip[i]=fmaxf(referenceHip[i],lag);
        if(adaptive&&lag>fmaxf(1.75f,referenceHip[i]+.65f))contactAt[i]=now;
      }
      if(adaptive&&!attempted&&contactAt[0]&&contactAt[1]&&now-contactAt[0]<1100&&now-contactAt[1]<1100){
        attempted=true;high=true;hz=1.45f;highUntil=now+2800;Serial.println("EVENT high step");
      }
      if(highUntil&&(int32_t)(now-highUntil)>=0){
        clearMotion();direction=0;high=false;finish=0;Serial.println("EVENT inspect footing");
      }
    }
    if(remoteMotion&&now-lastPing>linkTimeoutMs){trip("link");}
    if(mode==ACTIVE&&(program==TERRAIN||program==ACTION)&&now-motionBegan>=motionLimit){
      Serial.println("EVENT motion timeout");returnToStand();
    }
    if(mode==ACTIVE&&program!=LEGACY&&senseMask){
      const float left=feedbackAngle(0),right=feedbackAngle(2);
      missingHipFrames=(isfinite(left)&&isfinite(right))?0:missingHipFrames+1;
      if(missingHipFrames>=3)trip("feedback",!isfinite(left)?0:2);
      else if(program==TERRAIN){
        if(terrainGait.cycles()>=(int)requestedCycles)returnToStand();
        else terrainGait.tick(left,right,direction,steering);
      }
    }
    bool actionDone=false;
    if(mode==ACTIVE&&program==ACTION)actionDone=actionPlayer.tick(actionPose);
    if(program==LEGACY&&mode==ACTIVE)gait.tick(hz,direction,high,steering,smoothWalk);
    bool reached=true;
    for(int j=0;j<8&&mode==ACTIVE;j++){
      const float wanted=program==TERRAIN?terrainGait.target(j):program==ACTION?actionPose[j]:program==RETURNING?homePose[j]:gait.angle(j);
      if(!isfinite(wanted)){trip("invalid target",j);break;}
      const float goal=bounded(wanted,lowerAngle[j],upperAngle[j]);
      const float next=(program==RETURNING||blendTargets)?target[j]+bounded(goal-target[j],-3.f,3.f):goal;
      if(fabsf(goal-next)>.001f)reached=false;
      setServo(j,next);
      badFrames[j]=(sensed(j)&&now-started>500 && trackingError(cfg.sense[j],mv[j],target[j]))?badFrames[j]+1:0;
      if(badFrames[j]>=20){trip("position",j);break;}
    }
    if(mode==ACTIVE&&actionDone)returnToStand();
    else if(mode==ACTIVE&&reached){
      blendTargets=false;
      if(program==RETURNING){clearMotion();blendTargets=false;Serial.println("EVENT standing");}
    }
  }
  const uint32_t usedUs=micros()-tickUs;
  if(usedUs>peakControlUs)peakControlUs=usedUs;
  if(streamOn&&(int32_t)(now-nextReport)>=0){report();nextReport=now+200;}
}
