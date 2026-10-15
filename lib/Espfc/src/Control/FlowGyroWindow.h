#pragma once
#include <cstdint>
#include <cmath>
#include <algorithm>
namespace Espfc {
// Timestamped gyro history. Integrals partition host FLOW intervals exactly.
// A bounded last-value tail (<=5 ms) is explicit; sensor exposure latency is unknown.
class FlowGyroWindow {
  struct Point {uint32_t t;float r,p;};
  Point points[192] = {};unsigned head=0,count=0;
public:
  struct Result {float roll=0,pitch=0;uint32_t covered=0,tail=0,first=0,last=0,samples=0;bool valid=false;};
  void clear(){head=count=0;}
  void add(uint32_t t,float r,float p){
    if(!std::isfinite(r)||!std::isfinite(p)){clear();return;}
    if(count){const int32_t d=int32_t(t-points[(head+191)%192].t);if(d==0)return;if(d<0)clear();}
    points[head]={t,r,p};head=(head+1)%192;if(count<192)++count;
  }
  Result integrate(uint32_t start,uint32_t end) const {
    Result out;const uint32_t duration=end-start;if(!count||!duration||duration>120000)return out;
    bool have=false;Point prev={};int32_t cursor=0;
    for(unsigned i=0;i<count;++i){const auto& q=points[(head+192-count+i)%192];const int32_t x=int32_t(q.t-start);
      if(x<=0){prev=q;have=true;continue;}
      if(!have)return out;
      const int32_t a=int32_t(prev.t-start),b=x;
      if(a>cursor||b-a>10000)return out;
      const int32_t stop=std::min<int32_t>(b,duration);
      if(stop>cursor){const float dt=(stop-cursor)*1e-6f;
        if(!out.samples)out.first=prev.t;
        out.last=prev.t;++out.samples;
        // Causal zero-order hold: a gyro value after the FLOW endpoint
        // must never change an earlier interval. Disjoint intervals add exactly.
        if(b>int32_t(duration)){out.tail=duration-a;if(out.tail>5000)return out;}
        out.roll+=prev.r*dt;out.pitch+=prev.p*dt;
        out.covered+=stop-cursor;cursor=stop;
      }
      if(cursor==int32_t(duration)){out.valid=true;return out;}prev=q;
    }
    if(!have)return out;
    const uint32_t tail=end-prev.t;
    if(tail>5000||int32_t(prev.t-start)>cursor)return out;
    const uint32_t remain=duration-cursor;
    if(remain){if(!out.samples)out.first=prev.t;out.last=prev.t;++out.samples;}
    out.roll+=prev.r*remain*1e-6f;out.pitch+=prev.p*remain*1e-6f;out.covered+=remain;out.tail=tail;out.valid=true;return out;
  }
};
}
