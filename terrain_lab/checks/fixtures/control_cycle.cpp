#include "ControlIOFixture.h"
#include "../../controller/src/main.cpp"
#include <iostream>

void issue(const char* c){strcpy(line,c);commandLine();}
void tick(unsigned late=0){testNow+=uint32_t(clock50.next-micros())+late;loop();}
void command(const char* c){issue(c);if(!strcmp(c,"ARM"))for(int i=0;i<55&&awaitingArm;i++)tick();}
void initialise(){
  setup();
  for(int i=0;i<100;i++)tick();
  assert(gyroReady);
  for(auto &c:cal)c={2048,1,1};
}
void beginRun(){
  command("GAIT NORMAL");command("LOG 1");command("ARM");assert(armed);
  assert(Serial.output.find("TRACE READY support-step-v2")!=std::string::npos);
  actions.clear();Serial.output.clear();
}
#include "radio_cases.h"
#include "teach_fixture.h"
int main(int argc,char** argv){
  assert(argc==2);std::string mode=argv[1];initialise();
  if(mode=="teach_io")return teachFixture();
  if(mode.rfind("phone_",0)==0){testRadio(mode);return 0;}
  if(mode.rfind("arm_",0)==0){
    Serial.output.clear();actions.clear();command("LOG 1");issue("ARM");
    assert(awaitingArm&&!armed&&bus.enables==0);
    if(mode=="arm_roll")Wire.axes={0,3410,16026,0,0,0,0}; // about +12 degrees
    if(mode=="arm_rotate")Wire.axes[4]=2300;
    if(mode=="arm_inverted")Wire.axes[2]=-16384;
    if(mode=="arm_nodata")Wire.imu=false;
    if(mode=="arm_lowg")Wire.axes[2]=8000;
    if(mode=="arm_cancel")issue("STOP");
    if(mode=="arm_cancel_off")issue("OFF");
    for(int i=0;i<55&&awaitingArm;i++){
      if(mode=="arm_rocking")Wire.axes[0]=i%2?1100:-1100;
      if(i==4&&mode=="arm_bad_joint")bus.positions[3]=150;
      if(i==4&&mode=="arm_slow_bus")bus.readUs=3000;
      if(i==5&&mode=="arm_interrupted")Wire.axes[2]=0;
      if(i==6&&mode=="arm_interrupted")Wire.axes[2]=16384;
      if(i==5&&mode=="arm_final_missing")Wire.failFinal=true;
      tick();
      if(i<5||(mode=="arm_interrupted"&&i<11))assert(bus.enables==0);
    }
    if(mode=="arm_fall"){
      assert(armed);issue("DRIVE 1 0 0 0 1");Wire.axes[2]=0;for(int i=0;i<5;i++){tick();assert(armed&&brain.state==STAND);}
      tick();assert(!armed&&bus.enables==1);
    }else if(mode=="arm_roll"||mode=="arm_interrupted"){
      assert(armed&&bus.enables==1&&estimator.initialized);
      if(mode=="arm_roll")assert(fabsf(estimator.roll-.2096f)<.003f);
      Wire.axes[2]=8000;Wire.axes[1]=0;tick();assert(armed&&obs.imu);
      Wire.imu=false;tick();assert(!armed&&actions.back()=='L');
    }else assert(!armed&&!awaitingArm&&bus.enables==0);
    std::cout<<Serial.output;return 0;
  }
  const bool press=mode.rfind("press_",0)==0;
  if(press)mode.replace(0,5,"leg");
  if(mode.rfind("leg_",0)==0){
    actions.clear();Serial.output.clear();
    const int leg=mode=="leg_FL"?0:mode=="leg_FR"?1:mode=="leg_RL"?2:3;
    const int base=3*leg+1;bus.legBase=base;
    Wire.imu=false;gyroReady=false; // no body sensors on a one-leg fixture
    for(int i=0;i<12;i++)cal[i].sign=i>=base-1&&i<base+2?(i%2?-1:1):0;
    if(mode=="leg_enable")bus.legEnableFail=base+1;
    if(mode=="leg_absent")bus.failId=base+2;
    if(mode=="leg_pose")bus.positions[base]=50;
    if(mode=="leg_pwm")bus.fault="limit_ack";
    if(mode=="leg_wrap")testNow=(1ull<<32)-100000;
    std::string start=std::string(press?"LEGPRESS ":"LEGTEST ")+legNames[leg];command(start.c_str());
    if(mode=="leg_enable"||mode=="leg_absent"||mode=="leg_pose"||mode=="leg_pwm"){
      assert(legTest.leg<0);
      if(mode=="leg_enable")assert(actions=="BBBAAO");
      else assert(bus.enables==0);
    }else{
      assert(legTest.leg==leg&&actions=="BBBAAA");
      for(int t=0;t<=205&&legTest.leg>=0;t++){
        for(int j=0;j<3;j++)if(!((mode=="leg_jam"&&j==2)||(mode=="leg_jam_hip"&&j==1)||(mode=="leg_jam_roll"&&j==0)))bus.positions[base+j]=bus.targets[j];
        if(t%4==0&&mode!="leg_heartbeat")command("LEGKEEP");
        if(t==3){
          if(mode=="leg_feedback")bus.failId=base+1;
          if(mode=="leg_temperature")bus.legHot=true;
          if(mode=="leg_voltage")bus.legUnder=true;
          if(mode=="leg_stop")command("STOP");
          if(mode=="leg_slow")bus.writeUs=21000;
          if(mode=="leg_tx")Serial.space=20;
          if(mode=="leg_busy"){command("ARM");command("CAL 1 1");}
        }
        if(legTest.leg>=0)tick(t==3&&mode=="leg_missed"?22000:0);
      }
      assert(legTest.leg<0&&!armed&&bus.enables==3&&actions.find('O')!=std::string::npos);
    }
    std::cout<<Serial.output;return 0;
  }
  if(mode=="knee_cadence"){
    KneeCadence selector;float angles[N]{};
    assert(selector.select({1,0,0,.45f,true},.45f,WALK,angles,angles)==.45f);
    assert(selector.select({1,0,0,0,true},.66f,WALK,angles,angles)==.66f);
    Serial.output.clear();command("CADENCE KNEE");command("LOG 1");command("ARM");
    assert(armed&&useKneeCadence);
    command("CADENCE SLOPE");assert(useKneeCadence);
    for(int i=0;i<210&&armed;++i){
      const char* drive=i>=115&&i<125 ? "DRIVE 1 0 0 0.95 1" :
                        i>=125&&i<130 ? "DRIVE 0 0 1 0 1" : "DRIVE 1 0 0 0 1";
      command(drive);
      for(int j=0;j<12;j++)bus.positions[j+1]=position[j]-2048;
      if(i>=75&&i<90)bus.positions[3]-=205;  // About 18 degrees behind the last transmitted target.
      if(i>=154)bus.positions[6]-=420;
      tick();
      if(i==78)assert(kneeCadence.legs==1&&brain.state==HIGH_STEP);
      if(i==88)assert(kneeCadence.hz==.75f);
      if(i==115)assert(kneeCadence.legs==0&&kneeCadence.hz==.95f);
    }
    assert(!armed&&Serial.output.find("OFF persistent joint tracking error")!=std::string::npos);
    command("CADENCE SLOPE");assert(!useKneeCadence);std::cout<<Serial.output;return 0;
  }
  if(mode=="auto_gait"||mode=="traverse_gait"||mode=="stride_gait"){
    const bool stride=mode=="stride_gait",traverse=stride||mode=="traverse_gait";
    const auto selected=stride?Gait::BankStride:traverse?Gait::Traverse:Gait::Auto;
    Serial.output.clear();command(stride?"GAIT STRIDE":traverse?"GAIT TRAVERSE":"GAIT AUTO");command("LOG 1");command("ARM");
    assert(armed&&gait==selected);command("GAIT EDGE");assert(gait==selected);
    front.distance=276;int previous=-1;std::string choices;
    for(int i=0;i<620&&armed;i++){
      command("DRIVE 1 0 0 0 1");
      for(int j=0;j<N;j++)bus.positions[j+1]=position[j]-2048;
      optical.received=optical.flowOK=true;optical.stamp=millis();optical.angularX=.4f;
      if(traverse)optical.angularY=i>=120&&i<200?.25f:0.f;
      const bool tilted=i>=90&&i<330;Wire.axes[1]=tilted?5063:0;Wire.axes[2]=tilted?15582:16384;
      if(i==600)Wire.imu=false;
      tick();
      if(int(route.diagonal)!=previous){choices+=" "+std::to_string(i);previous=route.diagonal;}
    }
    assert(!armed&&Serial.output.find("OFF IMU/tilt")!=std::string::npos);
    std::cout<<Serial.output<<"GAIT_CHANGES"<<choices<<"\n";return 0;
  }
  if(mode=="crawl_gait"){
    Serial.output.clear();command("GAIT CRAWL");command("LOG 1");command("ARM");
    assert(armed&&gait==Gait::Crawl);command("GAIT EDGE");assert(gait==Gait::Crawl);
    front.distance=276;
    for(int i=0;i<290&&armed;i++){
      command("DRIVE 1 0 0 0 1");
      for(int j=0;j<N;j++)bus.positions[j+1]=position[j]-2048;
      optical.received=optical.flowOK=true;optical.stamp=millis();optical.angularX=.4f;
      if(i==155)front.distance=248;
      if(i>=230)bus.positions[6]-=500;
      tick();
    }
    assert(!armed&&Serial.output.find("OFF persistent joint tracking error")!=std::string::npos);
    std::cout<<Serial.output;return 0;
  }
  if(mode=="edge_gait"){
    front.distance=276; // With the level 160 mm down reading, the forward ray hits the same floor.
    Serial.output.clear();command("GAIT EDGE");command("LOG 1");command("ARM");
    assert(armed&&gait==Gait::Edge);
    command("GAIT CLEARANCE");assert(gait==Gait::Edge);
    int first=-1,last=-1;
    bool targetsChanged=false;
    for(int i=0;i<240&&armed;i++){
      command("DRIVE 1 0 0 0 1");
      for(int j=0;j<N;j++)bus.positions[j+1]=position[j]-2048;
      optical.received=optical.flowOK=true;optical.stamp=millis();optical.angularX=.4f;
      if(i==90)front.distance=248;
      if(i==148)front.ranging_data.range_status=1;
      if(i>=190)bus.positions[6]-=500;
      Controller baseline=brain,delayed=brain;StopTargets p0=parking,p1=parking;
      tick();
      if(i>=6&&armed){
        Command applied=cmd;applied.hz=cadence.hz;
        baseline.tick(obs,applied,true,&p0);delayed.tick<true>(obs,applied,true,&p1);
        if(edgeSwing.active){if(first<0)first=i;last=i;}
        for(int j=0;j<N;j++){
          assert(fabsf(brain.target[j]-(edgeSwing.active?delayed:baseline).target[j])<1e-5f);
          if(edgeSwing.active&&fabsf(brain.target[j]-baseline.target[j])>.1f)targetsChanged=true;
        }
      }
    }
    assert(first>=90&&first<120&&last==161&&targetsChanged&&!armed);
    assert(Serial.output.find("OFF persistent joint tracking error")!=std::string::npos);
    std::cout<<Serial.output<<"EDGE_FRAMES "<<first<<" "<<last<<"\n";return 0;
  }
  if(mode=="clearance_gait"){
    Serial.output.clear();command("GAIT CLEARANCE");command("LOG 1");command("ARM");
    assert(armed&&gait==Gait::Clearance);
    command("GAIT PARK");assert(gait==Gait::Clearance);
    bool differs=false;
    for(int i=0;i<220&&armed;i++){
      command("DRIVE 1 0 0 0 1");
      for(int j=0;j<N;j++)bus.positions[j+1]=position[j]-2048;
      if(i>=165)bus.positions[6]-=500;
      Controller original=brain,modified=brain;StopTargets p0=parking,p1=parking;
      tick();
      if(i>=6&&armed){
        Command applied=cmd;applied.hz=cadence.hz;
        original.tick(obs,applied,true,&p0);modified.tick<true>(obs,applied,true,&p1);
        for(int j=0;j<N;j++){
          assert(fabsf(brain.target[j]-modified.target[j])<1e-5f);
          differs|=fabsf(original.target[j]-modified.target[j])>.1f;
        }
      }
    }
    assert(differs&&!armed&&Serial.output.find("OFF persistent joint tracking error")!=std::string::npos);
    std::cout<<Serial.output;return 0;
  }
  if(mode=="bank_gait"){
    assert(gait==Gait::Park);Serial.output.clear();actions.clear();
    command("LOG 1");command("GAIT NORMAL");command("GAIT BANK");command("ARM");
    assert(armed&&gait==Gait::Bank);command("GAIT NORMAL");assert(gait==Gait::Bank);
    command("DRIVE 1 0 0 0 1");
    bool changed=false;
    for(int i=0;i<10;i++){
      brain.groundGrade=.33f;brain.gradeAge=0;
      Controller wide=brain,normal=brain;tick();
      Command applied=cmd;applied.hz=cadence.hz;
      wide.tick(obs,applied,true);normal.tick(obs,applied,false);
      for(int j=0;j<N;j++){
        assert(fabsf(wide.target[j]-brain.target[j])<1e-5f);
        changed|=fabsf(normal.target[j]-brain.target[j])>.1f;
      }
    }
    assert(changed);
    command("OFF");command("GAIT NORMAL");assert(!armed&&gait==Gait::Normal);
    std::cout<<Serial.output;return 0;
  }
  if(mode=="park_stop"){
    Serial.output.clear();actions.clear();
    command("GAIT PARK");command("LOG 1");command("ARM");assert(armed&&gait==Gait::Park);
    command("DRIVE 1 0 0 .65 1");
    for(int i=0;i<8;i++){brain.groundGrade=.32f;brain.gradeAge=0;tick();}
    command("STOP");brain.groundGrade=.32f;brain.gradeAge=0;tick();
    assert(parking.active&&brain.state==STAND);
    for(int i=0;i<4;i++)tick();
    command("DRIVE 1 0 0 .65 1");tick();assert(!parking.active&&brain.state==WALK);
    command("STOP");brain.groundGrade=-.32f;brain.gradeAge=0;tick();assert(parking.active);
    command("OFF");command("ARM");assert(armed&&!parking.active);
    command("OFF");std::cout<<Serial.output;return 0;
  }
  if(mode=="rate_vectors"){
    Cadence selector;Command c;float grade;int fresh,adaptive;
    while(std::cin>>c.hz>>c.forward>>c.side>>c.yaw>>adaptive>>fresh>>grade){
      c.adaptive=adaptive;const float rate=selector.select(c,fresh,grade);uint32_t bits;
      memcpy(&bits,&rate,sizeof bits);std::cout<<bits<<'\n';
    }
    return 0;
  }
  if(mode=="group_auto"){
    bus.fault="ok";beginRun();command("DRIVE 1 0 0 0 1");assert(cmd.hz==0);
    for(int i=0;i<37;i++){
      // Inject a prior valid support estimate at the scheduler boundary; all new I/O still goes through the loop.
      if(i==20)command("DRIVE 1 0 0 0 1");
      brain.groundGrade=i<25?-.25f:0.f;brain.gradeAge=0;tick();
    }
    assert(armed&&seq==37);
    std::cout<<Serial.output;return 0;
  }
  if(mode.rfind("btest_",0)==0){
    actions.clear();Serial.output.clear();
    if(mode=="btest_pose")bus.positions[3]=80;
    if(mode=="btest_ack")bus.fault="target_ack";
    if(mode=="btest_limit_ack")bus.fault="limit_ack";
    const int sign=mode=="btest_negative"?-1:1;
    command(sign<0?"BTEST 3 -12":"BTEST 3 12");
    if(mode=="btest_pose"||mode=="btest_limit_ack"){assert(benchIndex==-1&&actions.empty());}
    else if(mode=="btest_ack"){assert(benchIndex==-1&&actions=="BABO");}
    else{
      assert(benchIndex==2&&bus.benchSpeed==1800&&bus.benchAcc==30&&actions=="BAB");
      for(int i=1;i<=80&&benchIndex>=0;i++){
        bus.positions[3]=sign*std::min(137,14*i);
        if(i==8&&mode=="btest_fault")bus.failId=3;
        if(i==8&&mode=="btest_stop")command("STOP");
        if(i==8&&mode=="btest_lag")bus.positions[3]=-180;
        tick();
      }
      assert(!armed&&benchIndex==-1&&actions=="BABO");
    }
    std::cout<<Serial.output;return 0;
  }
  if(mode=="group_timing"){
    bus.fault="ok";actions.clear();Serial.output.clear();command("TIMING");
    for(int i=0;i<100;i++){bus.groupUs=i<50?2350:i<94?2900:3300;tick();}
    assert(timing.frames==100&&timing.complete==100&&bus.groupPolls==101&&bus.reads==0);
    assert(actions.empty()&&bus.writes==0&&bus.enables==0);
    std::cout<<Serial.output;return 0;
  }
  if(mode=="force_group"||mode=="auto_partial"){
    if(mode=="force_group")command("BUS GROUP");else bus.fault="missing";
    actions.clear();Serial.output.clear();command("ARM");assert(!armed&&actions.empty()&&bus.enables==0);
    std::cout<<Serial.output;return 0;
  }
  if(mode=="manual_single"){bus.fault="ok";command("BUS SINGLE");}
  if(mode.rfind("group_",0)==0){
    bus.fault="ok";beginRun();assert(grouped&&bus.groupPolls==2);
    bus.fault=mode.substr(6);const int oldReads=bus.reads;
    if(mode=="group_walk"){
      bus.groupUs=2675;command("BUS SINGLE");assert(grouped);Serial.output.clear();command("DRIVE 1 0 0 0.85 1");
      for(int i=0;i<25;i++)tick(i%3==0?250:0);
      assert(armed&&seq==25&&actions.size()==50&&bus.groupPolls==27);
    }else{
      bus.positions[1]=128;const int prior=position[0];tick();assert(!armed&&actions=="O"&&position[0]==prior);
    }
    assert(bus.reads==oldReads);std::cout<<Serial.output;return 0;
  }
  if(mode=="timing"||mode=="missing"){
    if(mode=="missing"){bus.failId=5;bus.readUs=1650;}
    const int before=bus.reads;actions.clear();Serial.output.clear();command("TIMING");
    command("ARM");for(int i=0;i<100;i++)tick(i%2?190:0);
    assert(!armed&&!timing.active&&bus.reads-before==1200&&actions.empty()&&bus.writes==0&&bus.enables==0);
    std::cout<<Serial.output;return 0;
  }
  if(mode=="wrap")testNow=0xffffffffULL-28000;
  beginRun();
  if(mode=="single_voltage"){
    command("DRIVE 1 0 0 0.85 1");
    for(int i=0;i<45;i++){
      for(int j=0;j<N;j++)bus.positions[j+1]=position[j]-2048;
      tick();
    }
    bus.legUnder=true;const int writes=bus.writes;tick();
    assert(!armed&&bus.writes==writes&&actions.back()=='O');
    std::cout<<Serial.output;return 0;
  }
  if(mode=="knee_lag"){
    // An early contact clears, then the same knee stays compressed for twenty genuine reads.
    for(int i=0;i<35;i++){
      bus.positions[3]=(i>=3&&i<14)||i>=15?-430:0;
      tick();
      assert(armed==(i<34));
    }
    assert(actions.substr(actions.size()-2)=="OL"&&actions.size()==70);
    std::cout<<Serial.output;return 0;
  }
  if(mode=="manual_single"){assert(!grouped&&bus.groupPolls==0);tick();assert(actions=="WL");std::cout<<Serial.output;return 0;}
  if(mode=="late")bus.readUs=1550;
  if(mode=="slow_tx")bus.writeUs=16000;
  if(mode=="imu")Wire.imu=false;
  if(mode=="joint")driveGuard.lagFrames[4]=19,bus.positions[5]=500;
  if(mode=="gap")bus.failId=7;
  if(mode=="backpressure")Serial.space=0;
  const bool walking=mode=="nominal"||mode=="wrap";
  if(walking)command("DRIVE 1 0 0 0.85 1");
  if(mode=="missed_slot")tick(20000);
  else{
    const int ticks=walking?25:1;
    for(int i=0;i<ticks;i++)tick(i%3==0?250:0);
  }
  if(walking){assert(armed&&actions.size()==50);for(int i=0;i<25;i++)assert(actions.substr(2*i,2)=="WL");}
  else if(mode=="slow_tx")assert(!armed&&actions=="WOL");
  else if(mode=="gap"||mode=="missed_slot")assert(!armed&&actions=="O");
  else if(mode=="backpressure"){
    assert(armed&&!logging&&actions=="W");Serial.space=2048;loop();assert(!traceNotice);
  }else assert(!armed&&actions=="OL");
  std::cout<<Serial.output;
}
