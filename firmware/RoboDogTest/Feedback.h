#pragma once
#include <stdint.h>
#include <math.h>
struct FeedbackCal { uint16_t mv[2]; float deg[2]; };
inline bool calibrated(const FeedbackCal &c) {
  return c.mv[0]>=50 && c.mv[1]>=50 && c.mv[0]<2850 && c.mv[1]<2850
    && isfinite(c.deg[0]) && isfinite(c.deg[1])
    && abs(int(c.mv[1])-int(c.mv[0]))>=30 && fabsf(c.deg[1]-c.deg[0])>=10;
}
inline float positionDeg(const FeedbackCal &c, int mv) {
  return c.deg[0]+(mv-int(c.mv[0]))*(c.deg[1]-c.deg[0])/(int(c.mv[1])-int(c.mv[0]));
}
inline bool trackingError(const FeedbackCal &c,int mv,float target) {
  return !calibrated(c)||mv<35||mv>2900||fabsf(positionDeg(c,mv)-target)>20;
}
