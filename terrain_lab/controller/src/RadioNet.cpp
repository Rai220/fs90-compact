#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_http_server.h>
#include <esp_system.h>
#include "RadioNet.h"

extern const uint8_t phoneStart[] asm("_binary_data_phone_html_start");
extern const uint8_t phoneEnd[] asm("_binary_data_phone_html_end");
namespace terrain { namespace radio {
static httpd_handle_t server=nullptr;
static portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
static RadioStatus snapshot;
static RadioTrace trace;
static KneeTracePacket batch[16];
void beginCapture(const RadioCapture& c){portENTER_CRITICAL(&mux);trace.info=c;portEXIT_CRITICAL(&mux);}
void record(const KneeTracePacket& p){portENTER_CRITICAL(&mux);trace.append(p);portEXIT_CRITICAL(&mux);}
void endCapture(const char* reason){
  portENTER_CRITICAL(&mux);
  if(trace.info.open){trace.info.open=false;strncpy(trace.info.end,reason,sizeof(trace.info.end)-1);}
  portEXIT_CRITICAL(&mux);
}
static RadioPacket pending{};
static bool waiting=false;
static char ssid[24],password[25];
static Preferences store;
bool enabled(){return server!=nullptr;}
uint32_t bootGeneration(){return esp_random()|1u;}
void publish(const RadioStatus& s){portENTER_CRITICAL(&mux);snapshot=s;portEXIT_CRITICAL(&mux);}
bool take(RadioPacket& p){
  portENTER_CRITICAL(&mux);const bool ready=waiting;if(ready){p=pending;waiting=false;}portEXIT_CRITICAL(&mux);
  return ready;
}
static esp_err_t fail(httpd_req_t* req,const char* status){
  httpd_resp_set_status(req,status);httpd_resp_send(req,"",0);return ESP_FAIL;
}
static bool headers(httpd_req_t* req){
  char host[30];
  if(httpd_req_get_hdr_value_str(req,"Host",host,sizeof host)!=ESP_OK||
       (strcmp(host,"192.168.4.1")&&strcmp(host,"192.168.4.1:80")))return false;
  httpd_resp_set_hdr(req,"Cache-Control","no-store");httpd_resp_set_hdr(req,"X-Frame-Options","DENY");
  return true;
}
static esp_err_t page(httpd_req_t* req){
  if(!headers(req))return fail(req,"403 Forbidden");
  httpd_resp_set_type(req,"text/html; charset=utf-8");
  return httpd_resp_send(req,(const char*)phoneStart,phoneEnd-phoneStart);
}
static esp_err_t state(httpd_req_t* req){
  if(!headers(req))return fail(req,"403 Forbidden");
  RadioStatus s;RadioCapture c;
  portENTER_CRITICAL(&mux);s=snapshot;c=trace.info;portEXIT_CRITICAL(&mux);
  char result[900];
  // Notes and capture_end only contain firmware literals and numeric readings.
  int n=snprintf(result,sizeof result,
    "{\"stamp\":%u,\"generation\":%u,\"owner\":%u,\"mode\":%d,\"direction\":%d,\"state\":%d,\"valid\":%d,\"speed\":%d,\"lag\":%d,\"joint\":%d,\"rail\":%d,\"release\":%d,\"delayed\":%d,\"selectedGait\":%d,\"note\":\"%s\","
    "\"capture\":{\"id\":%u,\"owner\":%u,\"count\":%u,\"first\":%u,\"open\":%d,\"edge\":%d,\"crawl\":%d,\"autoGait\":%d,\"traverse\":%d,\"bankStride\":%d,\"knee\":%d,\"group\":%d,\"roll\":%.9g,\"pitch\":%.9g,\"end\":\"%s\"}}",
    (unsigned)millis(),(unsigned)s.generation,(unsigned)s.owner,s.mode,s.direction,s.state,s.valid,s.speed,s.lag,s.joint,s.rail,s.releaseRequired,s.delayed,s.selectedGait,s.note,
    (unsigned)c.session,(unsigned)c.owner,(unsigned)c.count,(unsigned)(c.count>RadioTrace::depth?c.count-RadioTrace::depth:0),
    c.open,c.edge,c.crawl,c.autoGait,c.traverse,c.bankStride,c.knee,c.group,c.roll,c.pitch,c.end);
  if(n<=0||size_t(n)>=sizeof result)return fail(req,"500 Status overflow");
  httpd_resp_set_type(req,"application/json");return httpd_resp_send(req,result,n);
}
static esp_err_t readTrace(httpd_req_t* req){
  if(!headers(req))return fail(req,"403 Forbidden");
  char query[72],tail;
  unsigned id,first;
  if(httpd_req_get_url_query_str(req,query,sizeof query)!=ESP_OK||sscanf(query,"id=%u&first=%u%c",&id,&first,&tail)!=2)
    return fail(req,"400 Bad cursor");
  portENTER_CRITICAL(&mux);const RadioCapture c=trace.info;portEXIT_CRITICAL(&mux);
  if(!id||id!=c.session||first>c.count||c.count-first>RadioTrace::depth)return fail(req,"409 Capture changed");
  unsigned n=0;
  while(n<sizeof(batch)/sizeof(batch[0])&&first+n<c.count){
    portENTER_CRITICAL(&mux);const bool ok=trace.copy(id,first+n,batch[n]);portEXIT_CRITICAL(&mux);
    if(!ok)return fail(req,"409 Capture changed");
    ++n;
  }
  httpd_resp_set_type(req,"application/octet-stream");return httpd_resp_send(req,(const char*)batch,n*sizeof(batch[0]));
}
static esp_err_t command(httpd_req_t* req){
  char header[4];
  if(!headers(req)||httpd_req_get_hdr_value_str(req,"X-Terrain-Panel",header,sizeof header)!=ESP_OK||strcmp(header,"1"))return fail(req,"403 Forbidden");
  if(req->content_len!=sizeof(RadioPacket))return fail(req,"400 Bad packet");
  RadioPacket p{};size_t n=0;
  while(n<sizeof p){int got=httpd_req_recv(req,(char*)&p+n,sizeof p-n);if(got<=0)return fail(req,"408 Timeout");n+=got;}
  if(millis()-p.stamp>250||!p.client||!p.sequence||p.action<=RadioAction::None||p.action>RadioAction::ArmStride)return fail(req,"400 Stale or invalid packet");
  portENTER_CRITICAL(&mux);
  const bool accepted=snapshot.generation==p.generation&&(!waiting||p.action==RadioAction::Off);
  if(accepted){pending=p;waiting=true;}
  portEXIT_CRITICAL(&mux);
  httpd_resp_set_status(req,accepted?"202 Accepted":"409 Busy");return httpd_resp_send(req,"",0);
}
static void shutdown(){
  if(server){httpd_stop(server);server=nullptr;}
  WiFi.softAPdisconnect(true);WiFi.mode(WIFI_OFF);
  waiting=false;snapshot=RadioStatus{};
}
static bool start(){
  WiFi.persistent(false);
  if(!WiFi.mode(WIFI_AP))return false;
  uint8_t key[12];
  if(store.getBytesLength("key")!=sizeof key||store.getBytes("key",key,sizeof key)!=sizeof key){
    esp_fill_random(key,sizeof key);
    if(store.putBytes("key",key,sizeof key)!=sizeof key){shutdown();return false;}
  }
  for(unsigned i=0;i<sizeof key;i++)snprintf(password+2*i,3,"%02x",key[i]);
  snprintf(ssid,sizeof ssid,"Terrain-%06X",(unsigned)(ESP.getEfuseMac()>>24)&0xffffffu);
  IPAddress addr(192,168,4,1);
  if(!WiFi.softAPConfig(addr,addr,IPAddress(255,255,255,0))||!WiFi.softAP(ssid,password,1,0,1)){shutdown();return false;}
  httpd_config_t config=HTTPD_DEFAULT_CONFIG();config.core_id=0;config.max_open_sockets=4;
  config.lru_purge_enable=true;config.recv_wait_timeout=1;config.send_wait_timeout=1;
  if(httpd_start(&server,&config)!=ESP_OK){server=nullptr;shutdown();return false;}
  const httpd_uri_t routes[]={{"/",HTTP_GET,page,nullptr},{"/state",HTTP_GET,state,nullptr},{"/command",HTTP_POST,command,nullptr},{"/trace",HTTP_GET,readTrace,nullptr}};
  for(const auto& route:routes)if(httpd_register_uri_handler(server,&route)!=ESP_OK){shutdown();return false;}
  return true;
}
void info(){
  if(enabled())Serial.printf("RADIO SSID %s PASSWORD %s URL http://192.168.4.1/\n",ssid,password);
  else Serial.println("RADIO OFF");
}
void restore(){
  // Only create the NVS namespace when the owner explicitly enables the radio.
  if(!store.begin("terrain-radio",true))return;
  bool saved=store.getBool("enabled",false);store.end();
  if(saved&&store.begin("terrain-radio",false)){if(!start())Serial.println("ERR RADIO start");store.end();}
}
void setupCommand(bool enable){
  if(!store.begin("terrain-radio",false)){Serial.println("ERR RADIO storage");return;}
  if(!enable){
    if(!store.putBool("enabled",false))Serial.println("ERR RADIO save");
    if(enabled())shutdown();
  }else if((!enabled()&&!start())||!store.putBool("enabled",true)){
    if(enabled())shutdown();Serial.println("ERR RADIO start or save");
  }
  store.end();info();
}
}}
