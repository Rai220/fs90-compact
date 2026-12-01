#pragma once
// Substitute only the board SDK and NVS. The HTTP routes and their bodies are the production ones.
#include <map>
#include <algorithm>
struct Preferences{
  inline static std::map<std::string,std::vector<uint8_t>> values;
  std::string space;
  bool begin(const char* s,bool){space=s;return true;}
  void end(){}
  int getInt(const char*,int d){return d;}
  size_t putInt(const char*,int){return sizeof(int);}
  bool getBool(const char* k,bool fallback){auto v=values[space+k];return v.empty()?fallback:v[0]!=0;}
  size_t putBool(const char* k,bool b){values[space+k]={uint8_t(b)};return 1;}
  size_t getBytesLength(const char* k){return values[space+k].size();}
  size_t getBytes(const char* k,void* dst,size_t n){auto& v=values[space+k];if(v.size()!=n)return 0;memcpy(dst,v.data(),n);return n;}
  size_t putBytes(const char* k,const void* p,size_t n){auto b=(const uint8_t*)p;values[space+k]={b,b+n};return n;}
};
constexpr int WIFI_AP=1,WIFI_OFF=0;
struct IPAddress {IPAddress(int,int,int,int){}};
inline struct {void persistent(bool){}bool mode(int){return true;}bool softAPConfig(IPAddress,IPAddress,IPAddress){return true;}
  bool softAP(const char* name,const char* key,int channel,int hidden,int limit){
    return strlen(name)>6&&strlen(key)==24&&channel==1&&!hidden&&limit==1;}
  void softAPdisconnect(bool){}
} WiFi;
inline struct {uint64_t getEfuseMac(){return 0x123456789abcu;}} ESP;
inline uint32_t esp_random(){return 1337;}
inline void esp_fill_random(void* p,size_t n){memset(p,0x57,n);}
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(p) (void)(p)
#define portEXIT_CRITICAL(p) (void)(p)
using esp_err_t=int;using httpd_handle_t=void*;
constexpr int ESP_OK=0,ESP_FAIL=-1,HTTP_GET=1,HTTP_POST=2;
struct httpd_req_t{
  std::string path,host,header,query,body,response,status="200 OK",type;size_t content_len=0,read=0;
};
struct httpd_uri_t{const char* uri;int method;int(*handler)(httpd_req_t*);void* user_ctx;};
struct httpd_config_t{int core_id=0,max_open_sockets=0,recv_wait_timeout=0,send_wait_timeout=0;bool lru_purge_enable=false;};
#define HTTPD_DEFAULT_CONFIG() httpd_config_t{}
inline std::map<std::string,httpd_uri_t> routes;
inline int httpd_start(httpd_handle_t* s,httpd_config_t* c){assert(c->core_id==0);*s=(void*)1;return ESP_OK;}
inline void httpd_stop(httpd_handle_t){routes.clear();}
inline int httpd_register_uri_handler(httpd_handle_t,const httpd_uri_t* h){routes.insert_or_assign(h->uri,*h);return ESP_OK;}
inline int field(const std::string& v,char* dst,size_t n){if(v.empty()||v.size()>=n)return ESP_FAIL;strcpy(dst,v.c_str());return ESP_OK;}
inline int httpd_req_get_hdr_value_str(httpd_req_t* r,const char* k,char* dst,size_t n){return field(!strcmp(k,"Host")?r->host:r->header,dst,n);}
inline int httpd_req_get_url_query_str(httpd_req_t* r,char* dst,size_t n){return field(r->query,dst,n);}
inline int httpd_req_recv(httpd_req_t* r,char* dst,size_t n){
  const size_t take=std::min({n,size_t(5),r->body.size()-r->read});memcpy(dst,r->body.data()+r->read,take);r->read+=take;return int(take);}
inline void httpd_resp_set_status(httpd_req_t* r,const char* s){r->status=s;}
inline void httpd_resp_set_hdr(httpd_req_t*,const char*,const char*){}
inline void httpd_resp_set_type(httpd_req_t* r,const char* s){r->type=s;}
inline int httpd_resp_send(httpd_req_t* r,const char* p,int n){assert(n>=0);r->response.assign(p,n);return ESP_OK;}
