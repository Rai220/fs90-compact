// ESP32-DevKitC V4 with WROOM-32E, Arduino-ESP32 2.x. USB UART 115200.
#include <Arduino.h>
#include <Preferences.h>
#include "Motion.h"
#include "Feedback.h"

const uint8_t pwmPins[8]={13,14,16,17,18,19,23,27};
const uint8_t feedbackPins[8]={36,39,34,35,32,33,25,26};
const uint8_t packPin=4;
struct Settings {
  ChannelCal pulse[8]; FeedbackCal sense[8]; uint8_t confirmed;
} cfg{};
constexpr uint8_t FRONT_HIPS=(1<<0)|(1<<2), ALL_JOINTS=255;
uint8_t senseMask=ALL_JOINTS;
struct SavedSettings { Settings channels; uint8_t sense; };
bool sensed(int j){return (senseMask&(1<<j))!=0;}
const char *senseName(){return senseMask==ALL_JOINTS?"ALL":senseMask==FRONT_HIPS?"FRONT":"NONE";}
Preferences prefs;
Gait gait;
enum Mode { OFF, SINGLE, ACTIVE } mode=OFF;
bool attached[8]{}, streamOn=false, fault=false, high=false, smoothWalk=false;
float target[8], hz=1.15, pack=0;
int mv[8]{}, badFrames[8]{}, lowFrames=0, direction=0, steering=0;
uint32_t started=0,nextTick=0,nextReport=0,finish=0;
// A flat-ground reference is specific to this session and the loaded robot.
float referenceHip[2]{};
bool learning=false,referenceReady=false,adaptive=false,attempted=false;
uint32_t contactAt[2]{},highUntil=0,warmup=0;
void clearAdaptive(){learning=adaptive=attempted=false;highUntil=0;contactAt[0]=contactAt[1]=0;}
char line[100]; size_t used=0; bool overflow=false;

void releaseAll(){
  for(int j=0;j<8;j++){
    if(attached[j]){ledcWrite(j,0);ledcDetachPin(pwmPins[j]);attached[j]=false;}
    pinMode(pwmPins[j],OUTPUT);digitalWrite(pwmPins[j],LOW);
    badFrames[j]=0;target[j]=homePose[j];
  }
  clearAdaptive();smoothWalk=false;lowFrames=0;mode=OFF;direction=steering=0;finish=0;high=false;gait.reset();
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
  Serial.printf("GAIT %s %s %.1f %.1f\n",high?"HIGH":learning?"LEARN":adaptive?"AUTO":smoothWalk?"SMOOTH":"NORMAL",referenceReady?"READY":"UNCAL",referenceHip[0],referenceHip[1]);
  for(int j=0;j<8;j++){
    Serial.printf("J %d ",j);
    if(sensed(j))Serial.printf("%d ",mv[j]);else Serial.print("- ");
    if(sensed(j)&&calibrated(cfg.sense[j]))Serial.printf("%.1f ",positionDeg(cfg.sense[j],mv[j]));else Serial.print("? ");
    if(attached[j])Serial.println(target[j],1);else Serial.println("-");
  }
}
bool allowedToPower(){
  if(fault||pack<6.8f||pack>8.85f){Serial.println("ERR check pack / STOP to clear fault");return false;}
  return true;
}
bool jointOK(int j){return j>=0&&j<8;}
void command(const char *s){
  int j,n,sign,step;float a;
  if(!strcmp(s,"STOP")||!strcmp(s,"OFF")){releaseAll();fault=false;}
  else if(!strcmp(s,"READ")||!strcmp(s,"STATUS")){report();return;}
  else if(sscanf(s,"STREAM %d",&n)==1&&(n==0||n==1)){streamOn=n;}
  else if(mode==OFF&&(!strcmp(s,"SENSE ALL")||!strcmp(s,"SENSE FRONT")||!strcmp(s,"SENSE NONE"))){
    senseMask=!strcmp(s,"SENSE ALL")?ALL_JOINTS:!strcmp(s,"SENSE FRONT")?FRONT_HIPS:0;
    clearAdaptive();referenceReady=false;samplePins();report();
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
  else if(!strcmp(s,"STAND")&&mode==ACTIVE){clearAdaptive();direction=steering=0;high=false;finish=0;}
  else if(sscanf(s,"SMOOTH %d %d %d",&n,&sign,&step)==3&&mode==ACTIVE&&
          n>=1&&n<=40&&sign>=-1&&sign<=1&&step>=-1&&step<=1&&(step||sign)){
    clearAdaptive();smoothWalk=true;hz=.95f;direction=sign;steering=step;high=false;
    finish=millis()+lroundf(n*1000/hz);
  }
  else if(sscanf(s,"TURN %f %d %d %d",&a,&n,&sign,&step)==4&&mode==ACTIVE&&
    isfinite(a)&&a>=.4f&&a<=1.6f&&n>=1&&n<=40&&abs(sign)<=1&&abs(step)==1){
    clearAdaptive();smoothWalk=false;hz=a;direction=sign;steering=step;high=false;finish=millis()+lroundf(n*1000/a);
  }
  else if(sscanf(s,"WALK %f %d %d",&a,&n,&sign)==3&&mode==ACTIVE&&isfinite(a)&&
    a>=.4f&&a<=1.6f&&n>=1&&n<=40&&abs(sign)==1){
    clearAdaptive();smoothWalk=false;hz=a;direction=sign;steering=0;high=false;finish=millis()+lroundf(n*1000/a);
  }
  else if(sscanf(s,"CLIMB %d",&n)==1&&mode==ACTIVE&&n>=1&&n<=20){
    clearAdaptive();smoothWalk=false;hz=1.45f;direction=1;steering=0;high=true;finish=millis()+lroundf(n*1000/hz);
  }
  else if((sscanf(s,"LEARN %d",&n)==1||sscanf(s,"AUTO %d",&n)==1)&&mode==ACTIVE&&n>=4&&n<=40){
    if(!senseMask){Serial.println("ERR front hip feedback required");return;}
    bool learn=s[0]=='L';
    if(!learn&&!referenceReady){Serial.println("ERR LEARN on level floor first");return;}
    clearAdaptive();smoothWalk=false;learning=learn;adaptive=!learn;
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
      if(finish||direction||steering)command("STAND");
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
  for(int j=0;j<8;j++)cfg.pulse[j]={1500,1,100};
  SavedSettings settings{};
  if(prefs.getBytesLength("v2")){
    if(prefs.getBytesLength("v2")==sizeof(settings)&&prefs.getBytes("v2",&settings,sizeof(settings))==sizeof(settings)&&
       (settings.sense==0||settings.sense==FRONT_HIPS||settings.sense==ALL_JOINTS)){
      cfg=settings.channels;senseMask=settings.sense;
    }
  }else if(prefs.getBytesLength("v1")==sizeof(cfg))prefs.getBytes("v1",&cfg,sizeof(cfg));
  for(int j=0;j<8;j++)if(!valid(cfg.pulse[j])){cfg.pulse[j]={1500,1,100};cfg.confirmed&=~(1<<j);}
  analogReadResolution(12);
  for(auto pin:feedbackPins)analogSetPinAttenuation(pin,ADC_11db);
  analogSetPinAttenuation(packPin,ADC_11db);
  releaseAll();samplePins();Serial.println("FS90-FB Compact ready");
}
void loop(){
  while(Serial.available()){
    char c=Serial.read();
    if(c=='\n'||c=='\r'){
      if(overflow)Serial.println("ERR line too long");
      else if(used){line[used]=0;command(line);}
      used=0;overflow=false;
    }else if(used<sizeof(line)-1)line[used++]=c;else overflow=true;
  }
  uint32_t now=millis();
  if((int32_t)(now-nextTick)<0)return;
  nextTick=now+20;samplePins();localButton(now);
  if(mode!=OFF){
    lowFrames=(pack<6.6f||pack>8.85f)?lowFrames+1:0;
    if(lowFrames>=10)trip("battery");
  }
  if(mode==ACTIVE){
    if(finish&&(int32_t)(now-finish)>=0){
      if(learning)referenceReady=true;
      clearAdaptive();finish=0;direction=steering=0;high=false;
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
        clearAdaptive();direction=0;high=false;finish=0;Serial.println("EVENT inspect footing");
      }
    }
    gait.tick(hz,direction,high,steering,smoothWalk);
    for(int j=0;j<8;j++){
      setServo(j,gait.angle(j));
      badFrames[j]=(sensed(j)&&now-started>500 && trackingError(cfg.sense[j],mv[j],target[j]))?badFrames[j]+1:0;
      if(badFrames[j]>=20){trip("position",j);break;}
    }
  }
  if(streamOn&&(int32_t)(now-nextReport)>=0){report();nextReport=now+200;}
}
