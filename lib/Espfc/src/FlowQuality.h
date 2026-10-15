#pragma once
#include "MotionEstimator.h"
#include <algorithm>
namespace Espfc { namespace Diagnostic {
class FlowQuality {
  static constexpr unsigned N=256;
  struct Row {float v[6];bool translation;};Row rows[N]={};
  float scratch[N]={},deviations[N]={}; // on-demand workspace, never CLI stack
  unsigned head=0,count=0;uint32_t start=0,duration=0,last=0,lastValid=0;
  double dtSum=0,dtSquare=0;uint32_t dtCount=0,dtMin=UINT32_MAX,dtMax=0;
  double biasMean[2]={},biasM2[2]={};
  bool have=false,stale=false;
public:
  bool capturing=false,frozen=false;uint32_t frames=0,accepted=0,rejected=0,batches=0,late=0,duplicates=0,staleEvents=0;
  uint32_t heightReject=0,gyroReject=0,rotReject=0,scaleReject=0,timingReject=0,outliers[2]={},biasCount=0;
  float relativeX=0,relativeY=0;
  bool begin(uint32_t now,uint32_t seconds,bool armed){if(armed||seconds<1||seconds>10||capturing)return false;
    // Reset counters without putting this large object on the stack.
    head=count=0;frames=accepted=rejected=batches=late=duplicates=staleEvents=0;
    heightReject=gyroReject=rotReject=scaleReject=timingReject=0;outliers[0]=outliers[1]=0;
    dtSum=dtSquare=0;dtCount=0;dtMin=UINT32_MAX;dtMax=0;have=stale=false;
    biasCount=0;biasMean[0]=biasMean[1]=biasM2[0]=biasM2[1]=0;
    start=now;duration=seconds*1000000u;capturing=true;frozen=false;return true;}
  void tick(uint32_t now,bool armed){if(capturing&&(armed||uint32_t(now-start)>=duration)){capturing=false;frozen=true;}
    if(have&&!stale&&uint32_t(now-lastValid)>=120000){stale=true;++staleEvents;}}
  void resetPosition(){relativeX=relativeY=0;}
  void observe(const FlowVelocitySample& v,bool reliable,bool candidate){
    if(v.valid){relativeX+=v.lateral*v.dt;relativeY+=v.longitudinal*v.dt;}
    if(frozen)return;
    const uint32_t dt=v.timestampUs-last;
    if(have){if(!dt)++duplicates;else if(reliable&&v.timingValid){++dtCount;dtSum+=dt;dtSquare+=double(dt)*dt;dtMin=std::min(dtMin,dt);dtMax=std::max(dtMax,dt);if(dt>60000)++late;}}
    have=true;last=v.timestampUs;++frames;if(!reliable)++batches;
    if(v.valid){++accepted;lastValid=v.timestampUs;stale=false;}else ++rejected;
    if(!v.timingValid)++timingReject;
    if(!v.heightValid)++heightReject;
    if(!v.gyroTimingValid)++gyroReject;
    if(!v.rotationValid)++rotReject;
    if(v.scaleX<=0||v.scaleY<=0)++scaleReject;
    if(!strcmp(v.reason,"velocity_outlier")){if(v.outlierX)++outliers[0];if(v.outlierY)++outliers[1];}
    rows[head]={{v.rawX,v.rawY,v.correctedX,v.correctedY,v.translationX,v.translationY},v.rotationValid&&v.calibrated&&v.timingValid};
    head=(head+1)%N;if(count<N)++count;
    if(candidate&&v.valid&&v.rotationValid){++biasCount;for(unsigned j=0;j<2;++j){const double x=j?v.rawY-v.rotY:v.rawX-v.rotX;const double d=x-biasMean[j];biasMean[j]+=d/biasCount;biasM2[j]+=d*(x-biasMean[j]);}}
  }
  void timingFormat(char* out,size_t n) const {
    const double mean=dtCount?dtSum/dtCount:0;
    std::snprintf(out,n,"FLOW_TIMING_STATISTICS source=serial_diagnostic_window independent_of_controller_snapshot samples=%lu min_ms=%.7g max_ms=%.7g average_ms=%.7g stddev_ms=%.7g rate_hz=%.7g\n",
      (unsigned long)dtCount,dtCount?dtMin*.001:0,dtMax*.001,mean*.001,dtCount?sqrt(fmax(0,dtSquare/dtCount-mean*mean))*.001:0,mean?1e6/mean:0);
  }
  void format(char* out,size_t n,uint32_t now,const Device::FlowState& uart,const MotionEstimator& m){
    const double mean=dtCount?dtSum/dtCount:0;
    size_t used=std::snprintf(out,n,"FLOWQUALITY state=%s window_samples=%u frames=%lu valid_frames=%lu estimator_invalid_frames=%lu parser_invalid_frames=%lu timeout_events=%lu buffered_batch_frames=%lu duplicate_host_timestamps=%lu duplicate_frames=UNKNOWN dropped_frames=UNKNOWN late_frames=%lu stale_events=%lu last_valid_age_ms=%lu frame_rate_hz=%.7g frame_dt_ms=%.7g frame_dt_min_ms=%.7g frame_dt_max_ms=%.7g frame_dt_average_ms=%.7g frame_dt_stddev_ms=%.7g height_rejections=%lu gyro_coverage_rejections=%lu rotation_unavailable_frames=%lu scale_rejections=%lu dt_rejections=%lu relative_x_m=%.7g relative_y_m=%.7g position_frame=body_axes_not_world\n",
      capturing?"capturing":frozen?"complete":"rolling",count,(unsigned long)frames,(unsigned long)accepted,(unsigned long)rejected,(unsigned long)uart.invalidFrames,(unsigned long)uart.timeoutErrors,(unsigned long)uart.bufferedBatchFrames,(unsigned long)duplicates,(unsigned long)late,(unsigned long)staleEvents,(unsigned long)(accepted?uint32_t(now-lastValid)/1000:UINT32_MAX),mean?1e6/mean:0,double(m.controlVelocity.dt*1000),dtCount?dtMin*.001:0,dtMax*.001,mean*.001,dtCount?sqrt(fmax(0,dtSquare/dtCount-mean*mean))*.001:0,(unsigned long)heightReject,(unsigned long)gyroReject,(unsigned long)rotReject,(unsigned long)scaleReject,(unsigned long)timingReject,double(relativeX),double(relativeY));
    for(unsigned k=0;k<6&&used<n;++k){unsigned c=0,zc=0;double sum=0,sq=0,ds=0;float prev=0;unsigned pairs=0;
      for(unsigned j=0;j<count;++j){const auto& r=rows[(head+N-count+j)%N];if(k>=4&&!r.translation)continue;const float x=r.v[k];if(!std::isfinite(x))continue;
        if(c){ds+=double(x-prev)*(x-prev);++pairs;if(x*prev<0)++zc;}prev=x;scratch[c++]=x;sum+=x;sq+=double(x)*x;}
      if(!c){used+=std::snprintf(out+used,n-used,"channel=%u unavailable\n",k);continue;}
      std::sort(scratch,scratch+c);const float med=(scratch[(c-1)/2]+scratch[c/2])*.5f;
      for(unsigned j=0;j<c;++j){deviations[j]=fabsf(scratch[j]-med);}
      std::sort(deviations,deviations+c);
      const float mad=(deviations[(c-1)/2]+deviations[c/2])*.5f;unsigned outs=0;for(unsigned j=0;j<c;++j)if(fabsf(scratch[j]-med)>fmaxf(1,6*1.4826f*mad))++outs;
      used+=std::snprintf(out+used,n-used,"channel=%s_%c units=counts_per_frame samples=%u mean=%.7g stddev=%.7g median=%.7g MAD=%.7g min=%.7g max=%.7g RMS=%.7g delta_RMS=%.7g zero_crossings=%u outliers_MAD=%u\n",k<2?"raw":k<4?"corrected":"translation",k%2?'Y':'X',c,sum/c,sqrt(fmax(0,sq/c-(sum/c)*(sum/c))),double(med),double(mad),double(scratch[0]),double(scratch[c-1]),sqrt(sq/c),pairs?sqrt(ds/pairs):0,zc,outs);
    }
    if(used<n)used+=std::snprintf(out+used,n-used,"bias_x=%.7g bias_y=%.7g bias_stddev_x=%.7g bias_stddev_y=%.7g airborne_bias_candidate_x=%.7g airborne_bias_candidate_y=%.7g difference_from_boot_bias_x=%.7g difference_from_boot_bias_y=%.7g candidate_samples=%lu delayed_assembly_frames=%lu candidate_confidence=%.3g confidence_kind=sample_support_not_proof_of_stationarity calibration_attempts=%lu calibration_successes=%lu calibration_failures=%lu last_calibration_result=%s last_failure_reason=%s retry_count=%lu retry_pending=%d time_to_next_retry_ms=%lu\n",double(m.biasX),double(m.biasY),double(m.stddevX),double(m.stddevY),biasMean[0],biasMean[1],biasMean[0]-m.biasX,biasMean[1]-m.biasY,(unsigned long)biasCount,(unsigned long)uart.delayedAssemblyFrames,fmin(1,biasCount/100.),(unsigned long)m.calibrationAttempts,(unsigned long)m.calibrationSuccesses,(unsigned long)m.calibrationFailures,m.lastCalibrationResult,m.lastCalibrationFailure,(unsigned long)m.calibrationRetries,int(m.calibrationRetryPending()),(unsigned long)m.calibrationRetryMs(now));
    if(used<n)std::snprintf(out+used,n-used,"BOOT_HEALTH valid_frames=%lu invalid_frames=%lu stale_events=%lu dt_rejections=%lu height_rejections=%lu gyro_coverage_rejections=%lu rotation_rejections=%lu scale_rejections=%lu x_outliers=%lu y_outliers=%lu\n",
      (unsigned long)m.health.valid,(unsigned long)m.health.invalid,(unsigned long)m.health.stale,(unsigned long)m.health.dt,(unsigned long)m.health.height,(unsigned long)m.health.gyro,(unsigned long)m.health.rotation,(unsigned long)m.health.scale,(unsigned long)m.health.outlierX,(unsigned long)m.health.outlierY);

  }
};
}}
