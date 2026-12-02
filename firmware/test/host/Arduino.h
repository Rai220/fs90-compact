#pragma once
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <cmath>
#include <string>
#include <cassert>
using std::isfinite;
#define LOW 0
#define HIGH 1
#define OUTPUT 1
#define INPUT 0
struct MockSerial{
 std::string output,input;
 size_t cursor=0;
 void receive(const std::string &bytes){input=input.substr(cursor)+bytes;cursor=0;}
 void begin(int){} void println(const char* s){output+=s;output+='\n';} void print(const char* s){output+=s;}
 void println(float x,int precision){printf("%.*f\n",precision,x);}
 template<class...A>void printf(const char* fmt,A...args){char b[160];std::snprintf(b,sizeof(b),fmt,args...);output+=b;}
 int available(){return int(input.size()-cursor);} int read(){return available()?input[cursor++]:-1;}
} Serial;
static uint32_t clockMs=200; static int adc[40]{},duty[8]{},bound[40]{};
unsigned long millis(){return clockMs;}
unsigned long micros(){return clockMs*1000UL;}
void digitalWrite(int,int){} void pinMode(int,int){}
void ledcSetup(int,int,int){} void ledcWrite(int j,int d){duty[j]=d;}
void ledcAttachPin(int p,int ch){bound[p]=ch+1;} void ledcDetachPin(int p){bound[p]=0;}
void analogReadResolution(int){} void analogSetPinAttenuation(int,int){}
int analogReadMilliVolts(int p){return adc[p];}
#define ADC_11db 3
#define INPUT_PULLUP 2
static int boot=HIGH;int digitalRead(int){return boot;}
