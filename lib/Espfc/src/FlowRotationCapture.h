#pragma once
#include "Control/FlowVelocity.h"
namespace Espfc { namespace Diagnostic {
class FlowRotationCapture {
public:
  enum State {IDLE,CAPTURING,DUMPING,COMPLETE,CANCELLED,ABORTED_ARMED};
  static constexpr unsigned CAPACITY=256;
  State state=IDLE;
  unsigned count=0,dropped=0;
  bool translation=false, configurationChanged=false;
  FlowVelocitySettings settings;
  uint32_t revision=0;
  int swapXY=0,invertX=0,invertY=0;
  struct Summary {
    unsigned valid=0, unknownTime=0;
    double validTime=0,invalidTime=0,sumX=0,sumY=0,squareX=0,squareY=0;
    double sumVx=0,sumVy=0,squareVx=0,squareVy=0,maxVx=0,maxVy=0,dx=0,dy=0;
  };
  Summary summary() const {
    Summary a;
    for(unsigned i=0;i<count;++i) {
      const auto& v=_samples[i];
      a.sumX+=v.translationX;a.sumY+=v.translationY;
      a.squareX+=double(v.translationX)*v.translationX;a.squareY+=double(v.translationY)*v.translationY;
      const bool dt=std::isfinite(v.dt)&&v.dt>0&&v.dt<=0.12f;
      if(!dt)++a.unknownTime;
      if(!v.valid||!dt) {if(dt)a.invalidTime+=v.dt;continue;}
      ++a.valid;a.validTime+=v.dt;a.sumVx+=v.lateral;a.sumVy+=v.longitudinal;
      a.squareVx+=double(v.lateral)*v.lateral;a.squareVy+=double(v.longitudinal)*v.longitudinal;
      a.maxVx=fmax(a.maxVx,fabs(v.lateral));a.maxVy=fmax(a.maxVy,fabs(v.longitudinal));
      a.dx+=double(v.lateral)*v.dt;a.dy+=double(v.longitudinal)*v.dt;
    }
    return a;
  }
  const char* analyze(char axis,float actual,float& oldScale,float& measured,float& proposed) const {
    const auto a=summary();
    if(!translation||state!=COMPLETE||configurationChanged||dropped)return "capture_incomplete_changed_or_dropped";
    if(axis!='X'&&axis!='Y')return "axis_must_be_X_or_Y";
    if(!std::isfinite(actual)||fabsf(actual)<0.05f||fabsf(actual)>10)return "actual_distance_out_of_range";
    if(a.valid<20||a.validTime<0.5)return "insufficient_valid_samples";
    if(a.unknownTime||a.invalidTime>0.05*a.validTime||a.validTime<0.8*double(_duration)*1e-6)return "invalid_time_coverage";
    // X/Y refer to SENSOR scale; swapping routes the corresponding body distance.
    oldScale=axis=='X'?settings.scaleX:settings.scaleY;
    measured=(axis=='X')?(swapXY?a.dy:a.dx):(swapXY?a.dx:a.dy);
    if(!std::isfinite(measured)||fabsf(measured)<0.05f)return "measured_distance_near_zero";
    if(actual*measured<=0)return "direction_mismatch";
    for(unsigned i=0;i<count;++i) {
      const auto& v=_samples[i];
      if(v.valid&&(!v.calibrated||!v.timingValid||!v.gyroTimingValid||!v.heightValid||(settings.rotEnable&&!v.rotationValid)))return "invalid_calibration_height_or_timing";
    }
    const double cross=(axis=='X')?(swapXY?a.dx:a.dy):(swapXY?a.dy:a.dx);
    if(fabs(cross)>0.25*fabs(measured))return "excess_cross_axis_distance";
    proposed=oldScale*actual/measured;
    if(!std::isfinite(proposed)||proposed<=0||proposed>0.1f||actual/measured<0.25f||actual/measured>4)return "unrealistic_scale_or_ratio";
    return "PROPOSAL_ONLY_not_applied";
  }
  void translationMode(const FlowVelocitySettings& c,uint32_t rev,int swap,int ix,int iy) {
    translation=true;settings=c;revision=rev;swapXY=swap;invertX=ix;invertY=iy;
  }
  bool busy() const {return state==CAPTURING||state==DUMPING;}
  bool start(uint32_t now,uint32_t seconds,bool armed) {
    if(armed||busy()||seconds<1||seconds>10)return false;
    translation=false;configurationChanged=false;state=CAPTURING;_start=now;_duration=seconds*1000000u;count=dropped=_dump=0;_haveSequence=false;return true;
  }
  void cancel() {state=CANCELLED;count=0;}
  void tick(uint32_t now,bool armed) {
    if(!busy())return;
    if(armed){state=ABORTED_ARMED;count=0;return;}
    if(state==CAPTURING&&uint32_t(now-_start)>=_duration)state=DUMPING;
  }
  void observe(const FlowVelocitySample& sample,uint32_t now,bool armed) {
    tick(now,armed);if(state!=CAPTURING)return;
    if(_haveSequence&&_sequence==sample.sequence)return;
    _sequence=sample.sequence;_haveSequence=true;
    if(count==CAPACITY){++dropped;return;}
    if(translation && sample.revision!=revision) {configurationChanged=true;state=CANCELLED;count=0;return;}
    _samples[count++]=sample;
  }
  const FlowVelocitySample& sample(unsigned n) const {return _samples[n];}
  bool row(char* out,size_t size) {
    if(state!=DUMPING)return false;
    if(_dump<count) {
      const auto& s=_samples[_dump++];
      if(translation) {
        std::snprintf(out,size,"FLOWTRANS,timestamp_us=%lu,sequence=%lu,raw_x=%.7g,raw_y=%.7g,bias_x=%.7g,bias_y=%.7g,corrected_x=%.7g,corrected_y=%.7g,delta_roll_rad=%.7g,delta_pitch_rad=%.7g,rotational_x=%.7g,rotational_y=%.7g,translational_x=%.7g,translational_y=%.7g,flow_dt_s=%.7g,height_m=%.7g,height_valid=%d,height_source=%u,flow_scale_x=%.7g,flow_scale_y=%.7g,velocity_lateral_mps=%.7g,velocity_longitudinal_mps=%.7g,velocity_valid=%d,flow_timing_valid=%d,gyro_timing_valid=%d,rotation_comp_valid=%d,calibration_valid=%d\n",
          (unsigned long)s.timestampUs,(unsigned long)s.sequence,double(s.rawX),double(s.rawY),double(s.biasX),double(s.biasY),double(s.correctedX),double(s.correctedY),double(s.deltaRoll),double(s.deltaPitch),double(s.rotX),double(s.rotY),double(s.translationX),double(s.translationY),double(s.dt),double(s.height),int(s.heightValid),unsigned(s.heightSource),double(settings.scaleX),double(settings.scaleY),double(s.lateral),double(s.longitudinal),int(s.valid),int(s.timingValid),int(s.gyroTimingValid),int(s.rotationValid),int(s.calibrated));
        return true;
      }
      std::snprintf(out,size,"FLOWROT,timestamp_us=%lu,sequence=%lu,gyro_timestamp_us=%lu,gyro_age_us=%lu,raw_x=%.9g,raw_y=%.9g,bias_x=%.9g,bias_y=%.9g,corrected_x=%.9g,corrected_y=%.9g,gyro_roll_rad_s=%.9g,gyro_pitch_rad_s=%.9g,flow_dt_s=%.9g,gyro_dt_s=%.9g,delta_roll_rad=%.9g,delta_pitch_rad=%.9g,flow_timing_valid=%d,gyro_timing_valid=%d,calibration_valid=%d\n",(unsigned long)s.timestampUs,(unsigned long)s.sequence,(unsigned long)s.gyroTimestampUs,(unsigned long)(s.timestampUs-s.gyroTimestampUs),double(s.rawX),double(s.rawY),double(s.biasX),double(s.biasY),double(s.correctedX),double(s.correctedY),double(s.gyroRoll),double(s.gyroPitch),double(s.dt),double(s.gyroDt),double(s.deltaRoll),double(s.deltaPitch),int(s.timingValid),int(s.gyroTimingValid),int(s.calibrated));
    } else if(translation) {
      const auto a=summary();const double n=count?count:1,k=a.valid?a.valid:1;
      std::snprintf(out,size,"FLOWTRANS SUMMARY samples=%u dropped=%u valid_velocity_samples=%u capture_duration_s=%.6g valid_time_s=%.7g invalid_time_s=%.7g unknown_time_samples=%u uncovered_time_s=%.7g configuration_changed=%d sum_translational_x=%.7g sum_translational_y=%.7g mean_translational_x=%.7g mean_translational_y=%.7g RMS_translational_x=%.7g RMS_translational_y=%.7g mean_velocity_lateral_mps=%.7g mean_velocity_longitudinal_mps=%.7g RMS_velocity_lateral=%.7g RMS_velocity_longitudinal=%.7g stddev_lateral=%.7g stddev_longitudinal=%.7g max_abs_lateral=%.7g max_abs_longitudinal=%.7g integrated_lateral_distance_m=%.7g integrated_longitudinal_distance_m=%.7g\n",
        count,dropped,a.valid,double(_duration)*1e-6,a.validTime,a.invalidTime,a.unknownTime,fmax(0,double(_duration)*1e-6-a.validTime-a.invalidTime),int(configurationChanged),a.sumX,a.sumY,a.sumX/n,a.sumY/n,sqrt(a.squareX/n),sqrt(a.squareY/n),a.sumVx/k,a.sumVy/k,sqrt(a.squareVx/k),sqrt(a.squareVy/k),sqrt(fmax(0,a.squareVx/k-(a.sumVx/k)*(a.sumVx/k))),sqrt(fmax(0,a.squareVy/k-(a.sumVy/k)*(a.sumVy/k))),a.maxVx,a.maxVy,a.dx,a.dy);
      state=COMPLETE;
    } else {std::snprintf(out,size,"FLOW rotation capture COMPLETE samples=%u dropped=%u\n",count,dropped);state=COMPLETE;}
    return true;
  }
private:
  FlowVelocitySample _samples[CAPACITY];
  uint32_t _start=0,_duration=0,_sequence=0;
  unsigned _dump=0;bool _haveSequence=false;
};
}}
