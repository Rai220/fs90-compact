// Drive the normal line parser with a computer-controlled passive three-encoder rig.
inline int teachFixture(){
  Serial.output.clear();actions.clear();bus.enables=bus.writes=0;
  std::string s;
  while(std::getline(std::cin,s)){
    if(s.rfind("@",0)==0){
      int a=0,b=0,c=0,d=0;
      if(sscanf(s.c_str(),"@POSE %d %d %d %d",&a,&b,&c,&d)==4){
        assert(a>=1&&a<=10);bus.positions[a]=b-2048;bus.positions[a+1]=c-2048;bus.positions[a+2]=d-2048;
      }else if(sscanf(s.c_str(),"@TORQUE %d",&a)==1)bus.torqueId=a;
      else if(sscanf(s.c_str(),"@MODE %d",&a)==1)bus.wrongModeId=a;
      else if(sscanf(s.c_str(),"@MOVING %d",&a)==1)bus.movingId=a;
      else if(sscanf(s.c_str(),"@ABSENT %d",&a)==1)bus.failId=a;
      else if(sscanf(s.c_str(),"@NVS %d",&a)==1)prefs.refuseSave=a!=0;
      else if(s=="@RESET"){
        teach=PassivePose{};std::fill_n(cal,12,Calibration{});for(int leg=0;leg<4;leg++)loadCalibration(leg);
      }else if(s=="@OLD"){
        for(int i=0;i<12;i++){char key[8];snprintf(key,sizeof key,"j%d",i+1);Calibration v{int16_t(1900+i),1,1};prefs.putBytes(key,&v,sizeof v);}
      }else if(s=="@COUNTS"){std::cout<<"COUNTS "<<bus.enables<<" "<<bus.writes<<" "<<radioMode()<<"\n";}
      else if(s=="@PHONE"){
        RadioPacket packet{phone.generation,1,1,millis(),RadioAction::ArmPark};
        std::cout<<"PHONE "<<int(phone.accept(packet,millis(),radioMode()))<<"\n";
      }else return 2;
    }else{
      Serial.input=s+"\n";loop();std::cout<<Serial.output;Serial.output.clear();
    }
    std::cout<<"."<<std::endl;
  }
  return 0;
}
