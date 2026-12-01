#pragma once
#include <map>
#include <vector>
struct Preferences{
 std::map<std::string,std::vector<uint8_t>> values;
 bool begin(const char*,bool){return true;}
 size_t getBytesLength(const char* key){return values.count(key)?values.at(key).size():0;}
 size_t getBytes(const char* key,void* dst,size_t n){
   if(!values.count(key)||n<values.at(key).size())return 0;
   const auto &bytes=values.at(key);memcpy(dst,bytes.data(),bytes.size());return bytes.size();
 }
 size_t putBytes(const char* key,const void* src,size_t n){
   auto p=static_cast<const uint8_t*>(src);values[key]={p,p+n};return n;
 }
};
