#pragma once
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <memory>
#include <new>
namespace Espfc {
// Timestamped gyro history. Integrals partition host FLOW intervals exactly.
// A bounded last-value tail (<=5 ms) is explicit; sensor exposure latency is unknown.
class FlowGyroWindow {
  struct Point {uint32_t t;float r,p,yaw;};
  std::unique_ptr<Point[]> points{new(std::nothrow) Point[192]()};
  unsigned head=0,count=0;
  uint32_t added=0,duplicates=0,overwrites=0,orderErrors=0,clears=0,epochOverwrites=0,maxAddedGap=0,epochFirst=0;
  uint8_t resetReason=2;

public:
  struct Result {float roll=0,pitch=0,yaw=0;bool yawValid=false;uint32_t covered=0,tail=0,first=0,last=0,samples=0;bool valid=false;};
  enum Reason:uint8_t { OK,PRIMING,NO_HISTORY,HISTORY_LATE,INTERNAL_GAP,TAIL_GAP,ORDER_ERROR,BUFFER_OVERFLOW,FLOW_DT,IMU_INVALID,QUEUE_OVERFLOW,REASON_COUNT };
  struct Diagnostics {
    uint32_t start=0,end=0,oldest=0,newest=0,fill=0,capacity=192;
    uint32_t usedSamples=0,windowPoints=0;
    uint32_t minSpacing=0,maxSpacing=0,spacingCount=0,spacingSum=0,tail=0;
    int32_t oldestMargin=0;
    uint32_t added=0,duplicates=0,overwrites=0,orderErrors=0,clears=0,maxAddedGap=0;
    Reason reason=NO_HISTORY;bool tailKnown=false,historyAllocated=false;
  };
  void clear(Reason why=NO_HISTORY){head=count=0;epochOverwrites=0;resetReason=why;++clears;}

  void add(uint32_t t,float r,float p,float yaw=NAN){
    if(!points){clear();return;}
    if(!std::isfinite(r)||!std::isfinite(p)){clear(IMU_INVALID);return;}
    if(count){const int32_t d=int32_t(t-points[(head+191)%192].t);if(d==0){++duplicates;return;}if(d<0){++orderErrors;clear(ORDER_ERROR);}else maxAddedGap=std::max(maxAddedGap,uint32_t(d));}
    if(!count)epochFirst=t;
    points[head]={t,r,p,yaw};head=(head+1)%192;++added;if(count<192)++count;else{++overwrites;++epochOverwrites;}
  }
  bool covers(uint32_t start,uint32_t end,Diagnostics* d=nullptr)const{return start==end?false:integrate(start,end,d,false).valid;}
  Result integrate(uint32_t start,uint32_t end,Diagnostics* diagnostic=nullptr,bool computeRotation=true) const {
    // Metadata-only pass: include all adjacent gaps intersecting the requested
    // interval, including a bracketing future point, even after the first failure.
    if(diagnostic){
      auto& d=*diagnostic;d=Diagnostics();d.historyAllocated=bool(points);d.start=start;d.end=end;d.fill=count;
      d.added=added;d.duplicates=duplicates;d.overwrites=overwrites;d.orderErrors=orderErrors;d.clears=clears;d.maxAddedGap=maxAddedGap;
      if(count){d.oldest=points[(head+192-count)%192].t;d.newest=points[(head+191)%192].t;d.oldestMargin=int32_t(start-d.oldest);}
      for(unsigned i=0;i<count;++i){const auto& q=points[(head+192-count+i)%192];
        if(int32_t(q.t-start)>0&&int32_t(end-q.t)>=0)++d.windowPoints;
        if(int32_t(end-q.t)>=0){d.tail=end-q.t;d.tailKnown=true;}
        if(i){const auto& p=points[(head+192-count+i-1)%192];
          if(int32_t(q.t-start)>0&&int32_t(end-p.t)>0){const uint32_t gap=q.t-p.t;
            d.minSpacing=d.spacingCount?std::min(d.minSpacing,gap):gap;d.maxSpacing=std::max(d.maxSpacing,gap);d.spacingSum+=gap;++d.spacingCount;}}
      }
    }
    const auto reason=[diagnostic](Reason r){if(diagnostic)diagnostic->reason=r;};
    const auto missing=[this,start](){return epochOverwrites&&int32_t(start-epochFirst)>=0?BUFFER_OVERFLOW:resetReason==ORDER_ERROR?ORDER_ERROR:resetReason==QUEUE_OVERFLOW?QUEUE_OVERFLOW:HISTORY_LATE;};
    Result out;const uint32_t duration=end-start;
    if(!count){reason(resetReason==IMU_INVALID?IMU_INVALID:resetReason==QUEUE_OVERFLOW?QUEUE_OVERFLOW:NO_HISTORY);return out;}
    if(!duration||duration>120000){reason(FLOW_DT);return out;}
    bool have=false,yawFinite=true;Point prev={};int32_t cursor=0;
    for(unsigned i=0;i<count;++i){const auto& q=points[(head+192-count+i)%192];const int32_t x=int32_t(q.t-start);
      if(x<=0){prev=q;have=true;continue;}
      if(!have){reason(missing());return out;}
      const int32_t a=int32_t(prev.t-start),b=x;
      if(a>cursor||b-a>10000){reason(a>cursor?ORDER_ERROR:INTERNAL_GAP);return out;}
      const int32_t stop=std::min<int32_t>(b,duration);
      if(stop>cursor){const float dt=(stop-cursor)*1e-6f;
        if(!out.samples)out.first=prev.t;
        out.last=prev.t;++out.samples;
        // Causal zero-order hold: a gyro value after the FLOW endpoint
        // must never change an earlier interval. Disjoint intervals add exactly.
        if(b>int32_t(duration)){out.tail=duration-a;if(out.tail>5000){reason(TAIL_GAP);return out;}}
        if(diagnostic)++diagnostic->usedSamples;
        if(computeRotation){out.roll+=prev.r*dt;out.pitch+=prev.p*dt;if(std::isfinite(prev.yaw))out.yaw+=prev.yaw*dt;else yawFinite=false;}
        out.covered+=stop-cursor;cursor=stop;
      }
      if(cursor==int32_t(duration)){out.valid=true;out.yawValid=computeRotation&&yawFinite;reason(OK);return out;}prev=q;
    }
    if(!have){reason(missing());return out;}
    const uint32_t tail=end-prev.t;
    if(tail>5000||int32_t(prev.t-start)>cursor){reason(tail>5000?TAIL_GAP:ORDER_ERROR);return out;}
    const uint32_t remain=duration-cursor;
    if(remain){if(diagnostic)++diagnostic->usedSamples;if(!out.samples)out.first=prev.t;out.last=prev.t;++out.samples;}
    if(computeRotation){out.roll+=prev.r*remain*1e-6f;out.pitch+=prev.p*remain*1e-6f;if(remain){if(std::isfinite(prev.yaw))out.yaw+=prev.yaw*remain*1e-6f;else yawFinite=false;}}out.covered+=remain;out.tail=tail;out.valid=true;out.yawValid=computeRotation&&yawFinite;reason(OK);return out;
  }
};
}
