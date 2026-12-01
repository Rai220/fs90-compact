#include "include/LegTest.h"
using namespace terrain;
static LegTracking tracking;
extern "C" {
int legLastSample(){return LEG_LAST_SAMPLE;}
void legReset(){tracking=LegTracking{};}
float legTarget(int leg,int tick,int j){float q[3];legSetpoint(leg,tick,q);return q[j];}
float legPressTarget(int leg,int tick,int j){float q[3];legPressSetpoint(leg,tick,q);return q[j];}
float legCoord(int leg,float a,float b,float c,int axis){float q[]={a,b,c},p[3];legFoot(leg,q,p);return p[axis];}
int legFault(int tick,float a,float b,float c,float x,float y,float z){
  const float q[]={a,b,c},m[]={x,y,z};return tracking.fault(tick,q,m);
}
}
