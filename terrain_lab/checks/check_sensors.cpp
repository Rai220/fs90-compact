// Native parser-level check using a complete Micolink frame and a deliberately corrupted frame.
#include <cassert>
#include <cmath>
#include "../controller/include/Micolink.h"
int main(){
  Micolink parser;uint8_t frame[27]={0xef,1,1,0x51,7,20};
  uint8_t *p=frame+6;p[4]=160;p[10]=1;p[12]=48;p[14]=0xe2;p[15]=0xff;p[16]=80;p[17]=1;
  for(unsigned i=0;i<26;i++)frame[26]+=frame[i];
  for(auto v:frame)parser.byte(v,42);
  assert(parser.flowOK&&parser.rangeOK&&parser.distance==160&&parser.stamp==42);
  assert(std::abs(parser.angularX-.48f)<.001f&&std::abs(parser.angularY+.30f)<.001f);
  frame[12]^=1;for(auto v:frame)parser.byte(v,50);assert(parser.stamp==42);
  frame[12]^=1;p[17]=0;frame[26]-=1;for(auto v:frame)parser.byte(v,62);
  assert(parser.stamp==62&&!parser.flowOK&&parser.rangeOK);
}
