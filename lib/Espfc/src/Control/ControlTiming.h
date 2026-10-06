#pragma once
#include <cstdint>
#include <algorithm>
namespace Espfc { namespace Diagnostic {
// Single writer: controller task, including gyro filtering and mixer writes.
struct TimingInterval {
  uint32_t last=0, dt=0, minimum=UINT32_MAX, maximum=0;
  uint64_t count=0, sum=0;
  bool primed=false;
  void tick(uint32_t now) {
    if(primed) { dt=uint32_t(now-last); ++count; sum+=dt;
      minimum=std::min(minimum,dt); maximum=std::max(maximum,dt); }
    last=now; primed=true;
  }
  double average() const { return count?double(sum)/double(count):0; }
};
struct ControlTiming {
  TimingInterval loop, gyro, pid, motor;
  uint64_t cycles=0, freshSamples=0, withoutFresh=0, pidUpdates=0, pidReused=0;
  uint32_t consecutive=0, maxConsecutive=0, sequence=0, cycleSequence=0, timestamp=0;
  bool fresh=false, reused=false, pidExecuted=false;
  float configuredPidDt=0;
  void freshGyro(uint32_t now, uint32_t seq) {
    if(!seq || seq==sequence)return;
    sequence=seq; gyro.tick(now); ++freshSamples;
  }
  void enter(uint32_t now) {
    timestamp=now; loop.tick(now); ++cycles;
    fresh=sequence!=cycleSequence; reused=!fresh; pidExecuted=false;
    cycleSequence=sequence;
    if(fresh)consecutive=0;
    else { ++withoutFresh; ++consecutive; maxConsecutive=std::max(maxConsecutive,consecutive); }
  }
  void updatePid(uint32_t now,float dt) {
    pid.tick(now); ++pidUpdates; pidExecuted=true; configuredPidDt=dt;
    if(!fresh)++pidReused;
  }
  void output(uint32_t now) { motor.tick(now); timestamp=now; }
  static int16_t bounded(uint32_t v) { return int16_t(std::min(v,uint32_t(32767))); }
  void fill(int16_t* d) const {
    d[0]=bounded(loop.dt); d[1]=bounded(gyro.dt); d[2]=bounded(pid.dt); d[3]=bounded(motor.dt);
    d[4]=(fresh?1:0)|(reused?2:0)|(pidExecuted?4:0)|(loop.count?8:0)|(gyro.count?16:0)|(pid.count?32:0)|(motor.count?64:0);
    d[5]=bounded(consecutive); d[6]=bounded(maxConsecutive); d[7]=int16_t(cycles&32767u);
  }
};
} }
