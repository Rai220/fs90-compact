#pragma once
#include "TerrainController.h"

namespace terrain {
// Select the transfer shape at the start of an adaptive high step. A high absolute
// range reading alone is common when starting on a sloping or uneven surface.
struct EdgeSwing {
  bool active=false,previousHigh=false;
  unsigned missing=0;
  bool select(const Controller& c,const Observation& o,const Command& cmd){
    const bool high=c.state==HIGH_STEP;
    if(o.range)missing=0;else if(missing<15)++missing;
    const bool straight=cmd.adaptive&&cmd.forward>.45f&&fabsf(cmd.side)<.05f&&fabsf(cmd.yaw)<.05f;
    if(!straight||!o.imu||missing>=15||(c.state!=HIGH_STEP&&c.state!=WALK))active=false;
    else if(high&&!previousHigh){
      const bool sawEdge=c.reason==EDGE||c.reason==RELATIVE_EDGE;
      active=sawEdge&&o.range&&o.flow&&c.speed>8.f&&c.rangeSamples>=25&&c.recentRelief-c.referenceLevel()>=8.f;
    }else if(!high&&c.liftMix<=0)active=false;
    previousHigh=high;
    return active;
  }
  void tick(Controller& c,const Observation& o,const Command& cmd,StopTargets& park){
    c.tick(o,cmd,true,&park,[this](const Controller& state,const Observation& sensors,const Command& command){
      return select(state,sensors,command);
    });
  }
  struct CrawlRule {
    EdgeSwing& edge;
    Footfall* footfall;
    bool operator()(const Controller& c,const Observation& o,const Command& cmd){return edge.select(c,o,cmd);}
  };
  void crawl(Controller& c,const Observation& o,const Command& cmd,StopTargets& park,Footfall* footfall=nullptr){
    c.tick<false,true>(o,cmd,true,&park,CrawlRule{*this,footfall});
  }
};
}
