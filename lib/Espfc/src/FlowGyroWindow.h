#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
namespace Espfc { namespace Diagnostic {
struct FlowGyroPoint {uint32_t us=0;float roll=0,pitch=0;bool valid=false;};
// Single gyro-filter producer, single serial consumer; overflow is never overwritten.
class FlowGyroQueue {
 FlowGyroPoint data[128];std::atomic<uint32_t> head{0},tail{0};
public:
 std::atomic<uint32_t> dropped{0};
 void push(const FlowGyroPoint& p){auto h=head.load(std::memory_order_relaxed);if(h-tail.load(std::memory_order_acquire)>=128){++dropped;return;}data[h%128]=p;head.store(h+1,std::memory_order_release);}
 bool pop(FlowGyroPoint& p){auto t=tail.load(std::memory_order_relaxed);if(t==head.load(std::memory_order_acquire))return false;p=data[t%128];tail.store(t+1,std::memory_order_release);return true;}
};
class FlowGyroWindow {
 FlowGyroPoint data[128];uint32_t count=0,head=0;
public:
 uint32_t newest=0;
 void add(const FlowGyroPoint& p){if(count&&p.us==newest)return;data[head++%128]=p;if(count<128)++count;newest=p.us;}
 bool brackets(uint32_t end) const {return count&&int32_t(newest-end)>=0;}
 bool integrate(uint32_t start,uint32_t end,float& roll,float& pitch,uint32_t& covered,bool& gap) const {
   roll=pitch=0;covered=0;gap=false;const uint32_t duration=end-start;if(!duration||duration>120000)return false;
   for(uint32_t i=1;i<count;++i){const auto& a=data[(head-count+i-1)%128];const auto& b=data[(head-count+i)%128];
     const int32_t x=int32_t(a.us-start),y=int32_t(b.us-start);if(y<=0||x>=int32_t(duration))continue;
     const uint32_t span=b.us-a.us;if(!span||span>10000||!a.valid||!b.valid||!std::isfinite(a.roll)||!std::isfinite(b.roll)||!std::isfinite(a.pitch)||!std::isfinite(b.pitch)){gap=true;continue;}
     const int32_t lo=x<0?0:x,hi=y>int32_t(duration)?int32_t(duration):y;if(hi<=lo)continue;
     const float f0=float(lo-x)/span,f1=float(hi-x)/span,dt=(hi-lo)*1e-6f;
     roll+=(a.roll+(b.roll-a.roll)*(f0+f1)*.5f)*dt;pitch+=(a.pitch+(b.pitch-a.pitch)*(f0+f1)*.5f)*dt;covered+=hi-lo;
   }
   return !gap&&covered==duration;
 }
};
}}
