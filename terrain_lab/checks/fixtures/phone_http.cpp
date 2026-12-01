#include "ControlIOFixture.h"
#include "../../controller/src/main.cpp"
#include <chrono>
#include <iostream>
#include <sstream>

static void stepBoard(){
  if(armed)for(int j=0;j<N;j++)bus.positions[j+1]=position[j]-2048;
  const int32_t until=int32_t(clock50.next-micros());
  if(until>0)testNow+=until;
  loop();
}
int main(){
  setup();assert(!radio::enabled());
  for(int i=0;i<101;i++)stepBoard();
  for(auto& c:cal)c={2048,1,1};
  radio::setupCommand(true);assert(radio::enabled()&&routes.size()==4);
  phone.generation=radio::bootGeneration();updatePhone();
  const auto wall=std::chrono::steady_clock::now();const auto origin=testNow;
  std::cout<<"READY"<<std::endl;
  std::string input;
  while(std::getline(std::cin,input)){
    const auto elapsed=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-wall).count();
    while(testNow+20000<=origin+elapsed)stepBoard();
    if(input=="NEUTRAL"){
      assert(!armed&&!awaitingArm);for(int i=0;i<N;i++)bus.positions[i+1]=0;
      std::cout<<"200"<<std::endl;continue;
    }
    std::istringstream fields(input);std::string method,target,hex;
    httpd_req_t req;fields>>method>>target>>req.host>>req.header>>hex;
    auto pos=target.find('?');req.path=target.substr(0,pos);if(pos!=std::string::npos)req.query=target.substr(pos+1);
    for(size_t i=0;i+1<hex.size();i+=2)req.body.push_back(char(std::stoi(hex.substr(i,2),nullptr,16)));
    req.content_len=req.body.size();
    auto it=routes.find(req.path);
    if(it!=routes.end()&&it->second.method==(method=="GET"?HTTP_GET:HTTP_POST))it->second.handler(&req);
    else req.status="404";
    updatePhone();
    const char digits[]="0123456789abcdef";std::string out;out.reserve(req.response.size()*2);
    for(unsigned char v:req.response){out.push_back(digits[v>>4]);out.push_back(digits[v&15]);}
    std::cout<<req.status.substr(0,3)<<" "<<out<<std::endl;
  }
}
