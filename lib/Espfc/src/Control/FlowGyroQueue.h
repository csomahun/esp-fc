#pragma once
#include <atomic>
#include <memory>
#include <new>
#include <algorithm>
#include <cstdint>
#include <cmath>
#include <limits>
namespace Espfc {
// One gyro-read publisher, one serial consumer. Never reset indices at runtime.
// Slots become visible via release/acquire; producer never touches a live slot.
class FlowGyroQueue {
public:
  static constexpr uint32_t CAPACITY=32;
  struct Sample { uint32_t timestamp=0, lossEpoch=0; float roll=0,pitch=0,yaw=std::numeric_limits<float>::quiet_NaN(); bool valid()const{return std::isfinite(roll)&&std::isfinite(pitch); } };
  static_assert(sizeof(Sample)==20,"Bounded gyro record size");
  struct Statistics { uint32_t inserted=0,dropped=0,fill=0,maxLagUs=0,lossResets=0,discarded=0;
    uint32_t observed=0,invalid=0,readFailures=0,minInterval=0,maxInterval=0,intervalCount=0,meanInterval=0; bool direct=false,allocated=false; };
  // Called only by the physical read owner, independently of accel/fusion.
  void readFailure(uint32_t t) { _direct.store(1,std::memory_order_relaxed); increment(_readFailures); push(t,0,0,false); }
  bool directSample(uint32_t t,float roll,float pitch,bool usable,float yaw=std::numeric_limits<float>::quiet_NaN()) {
    _direct.store(1,std::memory_order_relaxed);
    if(_observed.load()) {
      const uint32_t dt=t-_lastRead;
      _minInterval.store(std::min(_minInterval.load(),dt));
      _maxInterval.store(std::max(_maxInterval.load(),dt));
      uint32_t intervals=_intervalCount.load(std::memory_order_relaxed)+1;
      if(!intervals){intervals=1;_intervalTotal=0;}
      _intervalTotal+=dt;
      _intervalCount.store(intervals,std::memory_order_relaxed);
      _meanInterval.store(uint32_t(_intervalTotal/intervals),std::memory_order_relaxed);
    }
    _lastRead=t; increment(_observed);
    usable=usable&&std::isfinite(roll)&&std::isfinite(pitch);
    if(!usable)increment(_invalid);
    return push(t,roll,pitch,usable,yaw);
  }
  bool push(uint32_t t,float r,float p,bool valid,float yaw=std::numeric_limits<float>::quiet_NaN()) {
    const uint32_t w=_write.load(std::memory_order_relaxed);
    if(!_slots || uint32_t(w-_read.load(std::memory_order_acquire))==CAPACITY){_dropped.store(_dropped.load(std::memory_order_relaxed)+1,std::memory_order_release);return false;}
    Sample& s=_slots[w&(CAPACITY-1)];s.timestamp=t;s.roll=valid?r:std::numeric_limits<float>::quiet_NaN();s.pitch=p;s.yaw=yaw;s.lossEpoch=_dropped.load(std::memory_order_relaxed);
    _write.store(w+1,std::memory_order_release);return true;
  }
  // Consume only observations at/before this FLOW endpoint/serial visit.
  bool popThrough(uint32_t end,Sample& s) {
    const uint32_t r=_read.load(std::memory_order_relaxed);
    if(r==_write.load(std::memory_order_acquire))return false;
    const auto& next=_slots[r&(CAPACITY-1)];
    if(int32_t(end-next.timestamp)<0)return false;
    s=next;_read.store(r+1,std::memory_order_release);return true;
  }
  uint32_t dropped()const{return _dropped.load(std::memory_order_acquire);}
  Statistics snapshot()const {
    Statistics s;s.dropped=dropped();
    const uint32_t r=_read.load(std::memory_order_relaxed),w=_write.load(std::memory_order_acquire);
    s.inserted=w;s.fill=w-r;
    s.observed=_observed.load();s.invalid=_invalid.load();s.readFailures=_readFailures.load();
    s.intervalCount=_intervalCount.load();s.minInterval=s.intervalCount?_minInterval.load():0;
    s.maxInterval=_maxInterval.load();s.meanInterval=_meanInterval.load();s.direct=_direct.load();s.allocated=bool(_slots);return s;
  }
private:
  static void increment(std::atomic<uint32_t>& value){value.store(value.load(std::memory_order_relaxed)+1,std::memory_order_relaxed);}
  static_assert(ATOMIC_INT_LOCK_FREE==2,"Gyro transport requires lock-free integer atomics");
  std::atomic<uint32_t> _observed{0},_invalid{0},_readFailures{0},_minInterval{UINT32_MAX},_maxInterval{0},_intervalCount{0},_meanInterval{0},_direct{0};
  uint32_t _lastRead=0; uint64_t _intervalTotal=0; // producer-owned
  // Fixed lifetime allocation keeps the record array out of scarce static DRAM.
  std::unique_ptr<Sample[]> _slots{new(std::nothrow) Sample[CAPACITY]};
  std::atomic<uint32_t> _write{0},_read{0},_dropped{0};
};
}
