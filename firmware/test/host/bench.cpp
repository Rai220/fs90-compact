#include "../../RoboDogTest/RoboDogTest.ino"
void frames(int n,bool follow=true){
 for(int i=0;i<n;i++){
   if(follow)for(int j=0;j<8;j++)adc[feedbackPins[j]]=int(1000+(target[j]-homePose[j])*5);
   clockMs+=20;loop();
 }
}
void remoteFrames(int n){
  for(int i=0;i<n;i++){if(i%20==0)command("PING");frames(1);}
}
void shortPress(){boot=LOW;frames(5);boot=HIGH;frames(5);}
void expectStanding(){
  assert(mode==ACTIVE&&program==LEGACY&&direction==0&&steering==0);
  for(int j=0;j<8;j++)assert(fabsf(target[j]-homePose[j])<.01f);
}
void modernTests(){
  // The actual .ino reads only the two populated ADC channels in the school kit.
  assert(mode==ACTIVE&&senseMask==FRONT_HIPS);
  adc[feedbackPins[0]]=1015;adc[feedbackPins[2]]=975;frames(1,false);
  assert(feedbackAngle(0)==-17&&feedbackAngle(2)==-25&&std::isnan(feedbackAngle(1)));
  command("TERRAIN 1 0 0");command("TERRAIN 1 0 1 x");command("RUN 41");command("RUN 2turn");
  assert(program==LEGACY);
  Serial.receive(std::string(101,'x')+"\nRUN 2");frames(2);assert(program==LEGACY);
  assert(Serial.output.find("ERR line too long")!=std::string::npos);
  Serial.receive(" invalid\nTERRAIN 2 1 ");frames(1);assert(program==LEGACY);
  Serial.receive("0\r\n");frames(1);assert(program==TERRAIN&&remoteMotion);
  remoteFrames(30);command("BOW");assert(program==TERRAIN);
  command("STAND");assert(program==RETURNING);command("PAW");assert(program==RETURNING);
  for(int t=0;t<30;t++){
    float previous[8];memcpy(previous,target,sizeof(previous));frames(1);
    for(int j=0;j<8;j++)assert(fabsf(target[j]-previous[j])<=3.001f);
  }
  expectStanding();
  for(const char *line:{"RUN 2","CROUCH","BOW","PAW"}){
    command(line);assert(program==ACTION&&remoteMotion);bool moved=false;
    for(int t=0;t<1600&&program!=LEGACY;t++){
      command("PING");frames(1);assert(mode==ACTIVE);
      for(int j=0;j<8;j++){
        assert(isfinite(target[j])&&target[j]>=lowerAngle[j]&&target[j]<=upperAngle[j]);
        if(fabsf(target[j]-homePose[j])>.5f)moved=true;
      }
    }
    assert(moved);expectStanding();
  }
  command("TERRAIN 1 0 -1");assert(program==TERRAIN);remoteFrames(240);expectStanding();
  command("TERRAIN 2 1 0");motionLimit=40;remoteFrames(30);expectStanding();
  assert(Serial.output.find("EVENT motion timeout")!=std::string::npos);
  command("TERRAIN 40 1 0");remoteFrames(75);assert(terrainGait.state()==0);
  for(int frame=0;frame<12;frame++){
    for(int j:{0,2})adc[feedbackPins[j]]=int(1000+(target[j]+12-homePose[j])*5);
    frames(1,false);
  }
  assert(mode==ACTIVE&&terrainGait.state()==1);
  remoteFrames(900);assert(mode==ACTIVE&&terrainGait.state()==0);
  command("STAND");frames(30);expectStanding();
  command("RUN 40");frames(76);assert(mode==OFF&&fault);for(int v:duty)assert(v==0);
  command("STOP");frames(1);command("ARM");
  command("TERRAIN 40 1 0");frames(76);assert(mode==OFF&&fault);
  command("STOP");frames(1);command("ARM");command("TERRAIN 2 1 0");
  adc[feedbackPins[2]]=0;frames(2,false);assert(mode==ACTIVE);
  frames(1,false);assert(mode==OFF&&fault);assert(Serial.output.find("FAULT feedback 2")!=std::string::npos);
  command("STOP");frames(1);command("ARM");command("PAW");
  clockMs+=120;frames(1);assert(mode==OFF&&fault);assert(Serial.output.find("FAULT timing")!=std::string::npos);
  command("STOP");frames(1);command("ARM");command("BOW");adc[packPin]=1600;
  frames(10);assert(mode==OFF&&fault);adc[packPin]=2000;
  command("STOP");frames(1);command("ARM");shortPress();assert(program==TERRAIN&&!remoteMotion);
  frames(76);assert(mode==ACTIVE&&program==TERRAIN);shortPress();frames(25);expectStanding();
  shortPress();assert(program==TERRAIN);frames(850);expectStanding();
  command("STOP");command("SENSE NONE");frames(1,false);command("ARM");
  command("TERRAIN 4 1 0");assert(mode==ACTIVE&&program==LEGACY);
  command("PAW");assert(program==ACTION);command("STOP");assert(mode==OFF&&!fault);
  command("SENSE FRONT");command("SAVE");setup();assert(senseMask==FRONT_HIPS&&cfg.confirmed==255);
  frames(1);command("ARM");assert(mode==ACTIVE);
}
int main(){
 setup();assert(senseMask==FRONT_HIPS);command("ARM");assert(mode==OFF);command("SENSE ALL");
 adc[packPin]=2000;frames(1);command("CENTER 0");assert(mode==SINGLE&&bound[13]);
 command("JOG 0 5");assert(target[0]==-15);command("STOP");
 command("ARM");assert(mode==OFF);
 for(int j=0;j<8;j++){
   char b[50];snprintf(b,sizeof(b),"CAL %d 1500 1 10",j);command(b);
   for(int i=0;i<2;i++){
    float a=i?upperAngle[j]:lowerAngle[j];
    adc[feedbackPins[j]]=int(1000+(a-homePose[j])*5);frames(1,false);
    snprintf(b,sizeof(b),"MARK %d %d %.1f",j,i,a);command(b);
   }
   assert(calibrated(cfg.sense[j]));
 }
 FeedbackCal reversed={{900,1100},{40,20}};assert(positionDeg(reversed,1000)==30);
 FeedbackCal missing={};assert(!calibrated(missing));
 frames(1);command("ARM");assert(mode==ACTIVE);command("AUTO 8");assert(!adaptive);
 command("LEARN 4");frames(180);assert(referenceReady&&!learning);
 command("AUTO 8");frames(50);
 adc[feedbackPins[0]]-=35;adc[feedbackPins[2]]-=35;
 frames(1,false);assert(high&&attempted);frames(145);assert(!adaptive&&direction==0);
 command("TURN 1.15 4 0 -1");frames(50);assert(mode==ACTIVE&&steering==-1);
 command("WALK 1.15 4 -1");frames(100);assert(mode==ACTIVE&&direction==-1);
 frames(100);assert(direction==0);
 adc[feedbackPins[2]]=0;frames(19,false);assert(mode==ACTIVE);
 frames(1,false);assert(mode==OFF&&fault);for(int v:duty)assert(v==0);
 command("STOP");frames(1);command("ARM");frames(40);
 adc[feedbackPins[0]]=1250;frames(20,false);assert(mode==OFF&&fault);
 command("STOP");frames(1);command("ARM");adc[packPin]=1700;frames(10);assert(mode==OFF&&fault);
 command("STOP");adc[packPin]=2000;frames(1);boot=LOW;frames(80);assert(mode==ACTIVE);boot=HIGH;frames(5);
 referenceReady=false;boot=LOW;frames(5);boot=HIGH;frames(5);assert(learning);
 frames(360);assert(referenceReady);boot=LOW;frames(5);boot=HIGH;frames(5);assert(adaptive);
 boot=LOW;frames(80);assert(mode==OFF);boot=HIGH;frames(5);assert(mode==OFF);
 // A fresh school kit has no feedback calibration and no leads on the ADC pins.
 Settings factoryCal=cfg;cfg={};senseMask=ALL_JOINTS;setup();
 command("SENSE NONE");assert(senseMask==0);command("ARM");assert(mode==OFF); // PWM calibration still required
 cfg=factoryCal;for(auto &f:cfg.sense)f={};for(auto pin:feedbackPins)adc[pin]=0;
 frames(1,false);command("ARM");assert(mode==ACTIVE);
 Serial.output.clear();report();assert(Serial.output.find("J 0 - ? -20.0\n")!=std::string::npos);
 command("SENSE ALL");assert(senseMask==0);
 command("WALK 1.15 4 1");frames(50,false);assert(direction==1&&mode==ACTIVE);
 command("SMOOTH 2 1 0");assert(smoothWalk&&hz==.95f&&direction==1);frames(108,false);
 assert(mode==ACTIVE&&!finish&&!direction&&!steering);
 command("SMOOTH 0 1 0");assert(!direction&&!finish);
 command("SMOOTH 2 0 1");assert(steering==1&&smoothWalk);
 command("TURN 1.15 4 0 -1");frames(4,false);assert(steering==-1&&!smoothWalk);
 command("CLIMB 3");assert(high&&direction==1);command("STAND");
 command("LEARN 8");command("AUTO 8");assert(!learning&&!adaptive&&!direction);
 adc[packPin]=1600;frames(10,false);assert(mode==OFF&&fault);
 command("STOP");adc[packPin]=2000;frames(1,false);command("SAVE");
 cfg={};senseMask=ALL_JOINTS;setup();assert(senseMask==0&&cfg.confirmed==255);
 command("SENSE FRONT");command("ARM");assert(mode==OFF);
 cfg.sense[0]=factoryCal.sense[0];cfg.sense[2]=factoryCal.sense[2];
 adc[feedbackPins[0]]=adc[feedbackPins[2]]=1000;frames(1,false);command("ARM");assert(mode==ACTIVE);
 Serial.output.clear();report();assert(Serial.output.find("J 0 1000 -20.0 -20.0\n")!=std::string::npos);
 assert(Serial.output.find("J 1 - ? 40.0\n")!=std::string::npos);
 modernTests();
 command("LEARN 4");frames(180);assert(referenceReady);command("AUTO 8");frames(50);
 adc[feedbackPins[0]]-=35;adc[feedbackPins[2]]-=35;frames(1,false);assert(high&&attempted);
 adc[feedbackPins[0]]=0;frames(20,false);assert(mode==OFF&&fault);
 command("STOP");command("SENSE ALL");command("ARM");assert(mode==OFF);
 prefs.values.clear();prefs.putBytes("v1",&factoryCal,sizeof(factoryCal));
 cfg={};senseMask=ALL_JOINTS;setup();assert(cfg.confirmed==255&&senseMask==ALL_JOINTS);
 prefs.values["v2"]={0xa5};cfg={};setup();assert(senseMask==FRONT_HIPS&&cfg.confirmed==0);
 Gait test;for(int i=0;i<140;i++){test.tick(1.15,1);for(int j=0;j<8;j++)printf("%.6f%c",test.angle(j),j==7?'\n':',');}
 Gait high;for(int i=0;i<140;i++){high.tick(1.45,1,true);for(int j=0;j<8;j++)printf("%.6f%c",high.angle(j),j==7?'\n':',');}
 for(int f=-1;f<=1;f++)for(int side: {-1,1}){
   Gait turning;for(int i=0;i<70;i++){turning.tick(1.15,f,false,side);for(int j=0;j<8;j++)printf("%.6f%c",turning.angle(j),j==7?'\n':',');}
 }
 for(int f: {-1,0,1})for(int side: {-1,0,1}){
   if(!f&&!side)continue;
   Gait smooth;
   for(int i=0;i<100;i++){
     smooth.tick(.95f,i<70?f:0,false,i<70?side:0,true);
     for(int j=0;j<8;j++)printf("%.6f%c",smooth.angle(j),j==7?'\n':',');
   }
 }
}
