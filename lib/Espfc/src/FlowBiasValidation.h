#pragma once
#include "MotionEstimator.h"
#include <cstdio>

namespace Espfc { namespace Diagnostic {
// Independent diagnostic only. No calibration or configuration writes.
class FlowBiasValidation {
  FlowBiasWindow window;
  uint32_t start=0, duration=0, elapsed=0, last=0, lastAccepted=0, rejected=0;
  uint32_t timingRejected=0, imuRejected=0;
  uint32_t biasEpoch=0;
  float bias[2]={}; VectorFloat attitude;
  bool have=false, haveAttitude=false, complete=false;
  const char* fatal="none";
  void invalidate(const char* reason) { if(!strcmp(fatal,"none"))fatal=reason; }
public:
  bool running=false;
  bool begin(uint32_t now,uint32_t seconds,const MotionEstimator& m,bool armed) {
    if(armed||running||seconds<1||seconds>10)return false;
    start=lastAccepted=now;duration=seconds*1000000u;elapsed=0;window={};
    rejected=timingRejected=imuRejected=0;have=haveAttitude=complete=false;fatal="none";
    biasEpoch=m.calibrationAttempts;
    bias[0]=m.biasX;bias[1]=m.biasY;running=true;return true;
  }
  void tick(uint32_t now,bool armed) {
    if(!running)return;
    elapsed=uint32_t(now-start);if(elapsed>duration)elapsed=duration;
    // Compare against the requested deadline, not a late status-query time.
    if(uint32_t(start+elapsed-lastAccepted)>=120000u)invalidate("timing_invalid");
    if(armed){invalidate("armed");running=false;complete=true;}
    else if(elapsed>=duration){running=false;complete=true;}
  }
  void observe(uint32_t now,const MotionEstimator& m,bool reliable,bool armed) {
    tick(now,armed);if(!running)return;
    const auto& v=m.controlVelocity;
    if(m.calibrationAttempts!=biasEpoch||m.biasX!=bias[0]||m.biasY!=bias[1]||m.calibration==MotionEstimator::COLLECTING)invalidate("bias_changed");
    const bool imuGood=m.imuValid&&m.imu.valid&&uint32_t(now-m.imu.timestampUs)<MotionEstimator::IMU_MAX_DT_US
      &&MotionEstimator::finite(m.imu.gyro)&&MotionEstimator::finite(m.imu.accel)&&MotionEstimator::finite(m.imu.euler);
    if(imuGood) {
      if(!m.stationary(now))invalidate("motion_detected");
      if(haveAttitude) {
        const VectorFloat d(m.imu.euler.x-attitude.x,m.imu.euler.y-attitude.y,m.imu.euler.z-attitude.z);
        if(fabsf(std::remainder(d.x,6.283185307f))>.035f||fabsf(std::remainder(d.y,6.283185307f))>.035f||fabsf(std::remainder(d.z,6.283185307f))>.035f)invalidate("motion_detected");
      } else {attitude=m.imu.euler;haveAttitude=true;}
    }
    const bool timingGood=reliable&&m.measurementValid&&m.frameTimingValid&&std::isfinite(v.rawX)&&std::isfinite(v.rawY)
      &&int32_t(v.timestampUs-start)>0&&(!have||(uint32_t(v.timestampUs-last)>=5000&&uint32_t(v.timestampUs-last)<120000));
    have=true;last=v.timestampUs;
    if(!timingGood||!imuGood||strcmp(fatal,"none")) {
      ++rejected;if(!timingGood)++timingRejected;if(!imuGood)++imuRejected;return;
    }
    window.add(v.rawX,v.rawY);lastAccepted=now;
  }
  const char* failureReason() const {
    if(!complete)return "capture_incomplete";
    if(strcmp(fatal,"none"))return fatal;
    if(window.count<50)return "insufficient_samples";
    // At most 20% skipped rows; long blind intervals already latch timing_invalid.
    if(rejected*5u>window.count+rejected)return "timing_invalid";
    if(!window.quiet())return "variance_too_high";
    for(unsigned a=0;a<2;++a)
      if(fabs(window.mean[a]-bias[a])>FlowBiasWindow::tolerance(0,100,window.sigma(a),window.count))return "mean_mismatch";
    return "none";
  }
  bool passedFor(const MotionEstimator& m)const {
    return complete&&!running&&!strcmp(failureReason(),"none")&&m.biasCalibrated&&m.calibration!=MotionEstimator::COLLECTING
      &&m.calibrationAttempts==biasEpoch&&m.biasX==bias[0]&&m.biasY==bias[1];
  }
  void format(char* out,size_t size) const {
    const char* reason=failureReason();const bool pass=!strcmp(reason,"none");
    const bool usable=complete&&!strcmp(fatal,"none")&&window.count>=50&&rejected*5u<=window.count+rejected&&window.quiet();
    std::snprintf(out,size,
      "FLOW_BIAS_VALIDATE state=%s result=%s samples=%lu rejected=%lu failure_reason=%s fatal_invalidation_reason=%s elapsed_ms=%lu remaining_ms=%lu timing_rejected=%lu imu_rejected=%lu NOT_APPLIED\n"
      "stored_bias_x=%.7g stored_bias_y=%.7g raw_mean_x=%.7g raw_mean_y=%.7g raw_stddev_x=%.7g raw_stddev_y=%.7g\n"
      "corrected_mean_x=%.7g corrected_mean_y=%.7g corrected_stddev_x=%.7g corrected_stddev_y=%.7g\n"
      "recommended_bias_x=%.7g recommended_bias_y=%.7g stored_minus_observed_x=%.7g stored_minus_observed_y=%.7g recommendations_valid=%d\n",
      running?"capturing":complete?"complete":"idle",!complete?"PENDING":pass?"PASS":"FAIL",
      (unsigned long)window.count,(unsigned long)rejected,reason,fatal,(unsigned long)(elapsed/1000),(unsigned long)((duration-elapsed+999)/1000),(unsigned long)timingRejected,(unsigned long)imuRejected,double(bias[0]),double(bias[1]),window.mean[0],window.mean[1],window.sigma(0),window.sigma(1),
      window.mean[0]-bias[0],window.mean[1]-bias[1],window.sigma(0),window.sigma(1),window.mean[0],window.mean[1],bias[0]-window.mean[0],bias[1]-window.mean[1],int(usable));
  }
};
}}
