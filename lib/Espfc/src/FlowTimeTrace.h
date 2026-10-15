#pragma once
#include <cstdint>
#include <cstdio>
#include <cmath>
#include "Control/FlowGyroWindow.h"
namespace Espfc { namespace Diagnostic {
// Serial-task-owned bounded diagnostic. No controller/settings writes.
class FlowTimeTrace {
public:
  struct Row {
    uint32_t sequence=0,poll=0,firstPoll=0,publishedObserved=0,previous=0,start=0;
    FlowGyroWindow::Result gyro;
    int16_t rawX=0,rawY=0;
    float biasX=0,biasY=0,correctedX=0,correctedY=0;
    float rotX=0,rotY=0,translationX=0,translationY=0;
    bool biasValid=false,heightValid=false,gyroValid=false,rotationValid=false;
    bool timing=false,previousKnown=false;
  };
  static constexpr unsigned capacity=32;
  Row rows[capacity];unsigned head=0,count=0;uint32_t total=0;
  void add(const Row& r){rows[head]=r;head=(head+1)%capacity;if(count<capacity)++count;++total;}
  const Row& row(unsigned i)const{return rows[(head+capacity-count+i)%capacity];}
  void format(unsigned i,char* out,size_t n)const{
    const auto& r=row(i);const auto& g=r.gyro;
    std::snprintf(out,n,"FLOWTIME sequence=%lu frame_poll_us=%lu first_byte_poll_us=%lu publish_observed_us=%lu previous_flow_us=%lu previous_known=%d flow_dt_us=%lu gyro_start_us=%lu gyro_end_us=%lu gyro_midpoint_us=%lu gyro_points_used=%lu delta_roll=%.9g delta_pitch=%.9g gyro_first_us=%lu gyro_last_us=%lu gyro_covered_us=%lu gyro_tail_us=%lu timing_valid=%d coverage_valid=%d physical_rx_us=UNKNOWN exposure_us=UNKNOWN raw_x=%d raw_y=%d bias_x=%.9g bias_y=%.9g corrected_x=%.9g corrected_y=%.9g gyro_delta_norm=%.9g flow_corrected_norm=%.9g bias_valid=%d height_valid=%d gyro_coverage_valid=%d rotation_valid=%d rX=%.9g rY=%.9g tX=%.9g tY=%.9g\n",
      (unsigned long)r.sequence,(unsigned long)r.poll,(unsigned long)r.firstPoll,(unsigned long)r.publishedObserved,(unsigned long)r.previous,int(r.previousKnown),(unsigned long)(r.previousKnown?r.poll-r.previous:0),(unsigned long)r.start,(unsigned long)r.poll,(unsigned long)(r.start+(r.poll-r.start)/2),(unsigned long)g.samples,double(g.roll),double(g.pitch),(unsigned long)g.first,(unsigned long)g.last,(unsigned long)g.covered,(unsigned long)g.tail,int(r.timing),int(g.valid),int(r.rawX),int(r.rawY),double(r.biasX),double(r.biasY),double(r.correctedX),double(r.correctedY),std::sqrt(double(g.roll)*g.roll+double(g.pitch)*g.pitch),std::sqrt(double(r.correctedX)*r.correctedX+double(r.correctedY)*r.correctedY),int(r.biasValid),int(r.heightValid),int(r.gyroValid),int(r.rotationValid),double(r.rotX),double(r.rotY),double(r.translationX),double(r.translationY));
  }
};
}}
