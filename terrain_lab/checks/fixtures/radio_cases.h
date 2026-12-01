// Runs inside the firmware I/O harness. Only the network queue and physical devices are substituted.
void testRadio(const std::string& mode){
  using A=RadioAction;
  Serial.output.clear();command("RADIO ON");tick();
  const uint32_t client=921;uint32_t seqNo=0;
  auto submit=[&](A action,uint32_t sender,uint32_t generation,uint32_t number,uint32_t stamp){
    radio::input={generation,sender,number,stamp,action};radio::queued=true;updatePhone();
  };
  auto send=[&](A a){submit(a,client,phone.generation,++seqNo,millis());};
  auto follow=[](){for(int j=0;j<N;j++)bus.positions[j+1]=position[j]-2048;tick();};
  const uint32_t initial=phone.generation;
  if(mode=="phone_usb"){
    command("ARM");assert(armed&&!phone.owner);send(A::ArmEdge);send(A::Forward);
    assert(armed&&!phone.owner&&cmd.forward==0);send(A::Off);assert(!armed);
    command("BTEST 1 12");assert(benchIndex>=0);send(A::ArmPark);assert(!phone.owner&&!awaitingArm);
    send(A::Off);assert(benchIndex<0);
    std::cout<<"USB ownership, bench exclusion and phone OFF passed\n";return;
  }
  submit(A::ArmEdge,client,initial,++seqNo,millis()-251);assert(!awaitingArm);
  if(mode=="phone_capture_knee")command("CADENCE KNEE");
  send(A::ArmEdge);assert(awaitingArm&&!armed&&phone.owner==client&&gait==Gait::Edge&&phone.generation!=initial);
  send(A::Forward);assert(!armed&&phoneDirection==A::Stand);
  for(int i=0;i<30&&awaitingArm;i++)tick();
  assert(armed);
  send(A::Stand);for(int j=0;j<6;j++)follow();
  for(const auto a:{A::Forward,A::Back,A::Left,A::Right,A::TurnLeft,A::TurnRight}){
    send(a);follow();assert(phoneDirection==a&&cmd.adaptive&&cmd.hz==0);
    assert(cmd.forward==(a==A::Forward)-(a==A::Back)&&cmd.side==(a==A::Left)-(a==A::Right)&&cmd.yaw==(a==A::TurnLeft)-(a==A::TurnRight));
  }
  send(A::Forward);const auto active=phone.generation;
  submit(A::Back,client+1,active,++seqNo,millis());submit(A::Back,client,active,phone.sequence,millis());
  submit(A::Back,client,active,++seqNo,millis()-251);submit(A::Back,client,initial,++seqNo,millis());
  command("DRIVE -1 0 0 0 1");assert(cmd.forward==1&&phoneDirection==A::Forward);
  if(mode=="phone_capture"||mode=="phone_capture_knee"){
    for(int i=0;i<50;i++){send(A::Forward);follow();}
    Wire.imu=false;follow();
    auto c=radio::trace.info;
    assert(!armed&&!c.open&&c.session==active&&c.owner==client&&c.count>50&&strstr(c.end,"IMU"));
    std::cout<<"CAP "<<c.session<<" "<<c.count<<" "<<c.roll<<" "<<c.pitch<<" "<<c.edge<<" "<<c.knee<<" "<<c.group<<"\n";
    for(uint32_t i=0;i<c.count;i++){
      KneeTracePacket p;assert(radio::trace.copy(c.session,i,p)&&p.frame.sequence==i);
      for(const auto* b=reinterpret_cast<const uint8_t*>(&p);b!=reinterpret_cast<const uint8_t*>(&p)+sizeof p;++b)printf("%02x",*b);
      puts("");
    }
    // Exercise a reader that fell behind, and a reader crossing a new ARM session.
    RadioTrace ring;ring.info={14,21,0,0,0,true};
    for(uint32_t i=0;i<180;i++){KneeTracePacket p{};p.frame.sequence=i;ring.append(p);}
    KneeTracePacket last;assert(!ring.copy(14,51,last)&&ring.copy(14,52,last)&&last.frame.sequence==52);
    assert(!ring.copy(13,179,last)&&ring.copy(14,179,last)&&!ring.copy(14,180,last));
    return;
  }
  if(mode=="phone_loss"){
    while(millis()-phone.last<350)follow();
    updatePhone();assert(armed&&cmd.forward==0&&phone.releaseRequired);
    const auto cutoff=phone.last;send(A::Forward);assert(cmd.forward==0&&phone.last==cutoff);
    while(armed)follow();
    assert(millis()-cutoff>=1200&&millis()-cutoff<1230&&!phone.owner);
    submit(A::Forward,client,active,++seqNo,millis());assert(!armed&&!awaitingArm);
    std::cout<<"Radio loss: stand after 350 ms, torque off after 1200 ms, stale commands rejected\n";
  }else if(mode=="phone_recover"){
    while(millis()-phone.last<350)follow();updatePhone();
    send(A::Forward);assert(cmd.forward==0);send(A::Stand);send(A::Right);assert(cmd.side==-1);
    command("OFF");assert(!armed&&!phone.owner);
    submit(A::ArmPark,client,initial,++seqNo,millis());assert(!awaitingArm);
    std::cout<<"Release and repress restored control; USB OFF invalidated the session\n";
  }else if(mode=="phone_fault"){
    Wire.imu=false;follow();assert(!armed&&!phone.owner);follow();assert(strstr(radio::status.note,"IMU"));
    Wire.imu=true;for(int j=0;j<N;j++)bus.positions[j+1]=0;send(A::ArmPark);assert(awaitingArm);send(A::Off);assert(!awaitingArm&&!armed);
    std::cout<<"IMU cutoff and cancellation of pending ARM passed\n";
  }else assert(false);
}
