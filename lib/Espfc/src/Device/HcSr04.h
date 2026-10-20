#pragma once
#include <atomic>
#include <cstdint>

namespace Espfc { namespace Device {
// Single ISR producer / sensor-task consumer. A completed pulse is never overwritten.
class HcSr04Pulse {
public:
  static constexpr uint32_t PERIOD_US=50000, TIMEOUT_US=25000;
  static constexpr uint16_t MIN_MM=50, MAX_MM=3000;
  bool start(uint32_t now) {
    if(_phase.load(std::memory_order_acquire)!=IDLE)return false;
    _start=now;_phase.store(RISE,std::memory_order_release);return true;
  }
  __attribute__((always_inline)) void edge(bool high,uint32_t now) {
    if(uint32_t(now-_start)>=TIMEOUT_US)return;
    const auto phase=_phase.load(std::memory_order_acquire);
    if(phase==RISE&&high){_rise=now;_phase.store(FALL,std::memory_order_release);}
    else if(phase==FALL&&!high){_width=now-_rise;_end=now;_phase.store(DONE,std::memory_order_release);}
  }
  // 0 pending/idle, 1 pulse, -1 timeout. Timestamp is physical falling edge.
  int poll(uint32_t now,uint32_t& width,uint32_t& stamp) {
    auto phase=_phase.load(std::memory_order_acquire);
    if((phase==RISE||phase==FALL)&&uint32_t(now-_start)>=TIMEOUT_US){
      if(_phase.compare_exchange_strong(phase,IDLE,std::memory_order_acq_rel))return -1;
    }
    if(_phase.load(std::memory_order_acquire)!=DONE)return 0;
    width=_width;stamp=_end;_phase.store(IDLE,std::memory_order_release);return 1;
  }
  void cancel(){_phase.store(IDLE,std::memory_order_release);}
  static uint32_t millimeters(uint32_t width){return uint32_t(width*0.1715f+.5f);}
private:
  enum:uint32_t {IDLE,RISE,FALL,DONE};
  std::atomic<uint32_t> _phase{IDLE};
  uint32_t _start=0,_rise=0,_width=0,_end=0;
};
}}
