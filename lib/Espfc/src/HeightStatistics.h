#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <cstdio>
#include <cstring>
namespace Espfc { namespace Diagnostic {
struct HeightStats {
  uint32_t n=0;double mean=0,m2=0,squares=0,minimum=0,maximum=0;
  void add(double x){if(!std::isfinite(x))return;if(!n)minimum=maximum=x;minimum=fmin(minimum,x);maximum=fmax(maximum,x);++n;const double d=x-mean;mean+=d/n;m2+=d*(x-mean);squares+=x*x;}
  double sd()const{return n>1?sqrt(fmax(0,m2/(n-1))):0;}
  double rms()const{return n?sqrt(squares/n):0;}
};
// All window-dependent values remain unavailable until their full intervals exist.
struct GroundCalibrationStatus {
  uint32_t elapsedUs=0,totalElapsedUs=0,attemptCount=0,rejectionCount=0;
  uint32_t rejectNoise=0,rejectDrift=0,rejectMotion=0,rejectInsufficient=0,timeouts=0;
  uint32_t samples=0,candidateSamples=0,isolatedOutliers=0;
  unsigned completeHalf=0,completeSecond=0,completeTwo=0;
  float mean=NAN,sd=NAN,mad=NAN,naiveSE=NAN,blockSE=NAN,candidate=NAN,inlierSD=NAN;
  float halfCurrent=NAN,halfPrevious=NAN,secondCurrent=NAN,secondPrevious=NAN;
  float firstTwo=NAN,lastTwo=NAN,halvesDifference=NAN,uncertainty=NAN;
  bool enough=false,noiseOK=false,driftOK=false,imuOK=false;
  const char* reason="COLLECTING";const char* lastRejection="NONE";
  void format(char* out,size_t size,bool baseline,bool stationary,bool gyro,bool accel) const {
    size_t used=0;
    auto number=[&](const char* name,double value){if(used>=size)return;int n=std::isfinite(value)?std::snprintf(out+used,size-used,"%s=%.9g\n",name,value):std::snprintf(out+used,size-used,"%s=N/A\n",name);if(n>0)used+=size_t(n);};
    int n=std::snprintf(out,size,"state=%s baseline_valid=%d rejection_reason=%s last_rejection=%s\n",baseline?"ACCEPTED":reason,int(baseline),reason,lastRejection);if(n>0)used=size_t(n);
    number("calibration_total_elapsed_s",totalElapsedUs*1e-6);number("calibration_attempt_elapsed_s",elapsedUs*1e-6);
    number("calibration_attempt_count",attemptCount);number("calibration_rejection_count",rejectionCount);
    number("reject_noise_count",rejectNoise);number("reject_window_drift_count",rejectDrift);number("reject_imu_motion_count",rejectMotion);number("reject_insufficient_data_count",rejectInsufficient);number("timeout_count",timeouts);
    number("samples_in_current_window",samples);number("candidate_interval_samples",candidateSamples);
    number("complete_0.5s_windows",completeHalf);number("complete_1s_windows",completeSecond);number("complete_2s_windows",completeTwo);
    number("pressure_mean",mean);number("raw_pressure_stddev",sd);number("pressure_MAD",mad);number("naive_standard_error_diagnostic_only",naiveSE);
    number("block_standard_error",blockSE);number("inlier_pressure_stddev",inlierSD);number("isolated_outliers",isolatedOutliers);
    number("current_complete_0.5s_mean",halfCurrent);number("previous_complete_0.5s_mean",halfPrevious);number("half_second_difference",halfCurrent-halfPrevious);
    number("current_complete_1s_mean",secondCurrent);number("previous_complete_1s_mean",secondPrevious);number("one_second_difference",secondCurrent-secondPrevious);
    number("first_complete_2s_mean",firstTwo);number("last_complete_2s_mean",lastTwo);number("two_second_mean_difference",halvesDifference);
    number("baseline_uncertainty_estimate",uncertainty);number("candidate_baseline",candidate);
    if(used<size)std::snprintf(out+used,size-used,"imu_stationary=%d gyro_stationary=%d accel_stationary=%d enough_samples=%d raw_noise_ok=%d long_window_stability_ok=%d imu_stationary_ok=%d\n",int(stationary),int(gyro),int(accel),int(enough),int(noiseOK),int(driftOK),int(imuOK));
  }
};
class GroundPressureWindow {
public:
  static constexpr unsigned CAPACITY=256;
  static constexpr uint32_t HALF_US=500000,ATTEMPT_US=20000000;
  GroundCalibrationStatus status;
  void reset(){status=GroundCalibrationStatus();_timing=_accepted=false;_count=_head=0;_evaluated=0;}
  void tick(uint32_t now) {
    if(_accepted)return;
    if(!_timing){_timing=true;_totalStart=_attemptStart=now;status.attemptCount=1;}
    status.totalElapsedUs=now-_totalStart;status.elapsedUs=now-_attemptStart;
    if(status.elapsedUs>=ATTEMPT_US){record(!status.enough?"INSUFFICIENT_DATA":!status.noiseOK?"PRESSURE_NOISE":"WINDOW_MEANS_DRIFTING");++status.timeouts;restart(now,"TIMEOUT_RETRY");}
  }
  // Sensor/motion interruptions discard the usable interval once, not each IMU tick.
  void interrupt(const char* why,uint32_t now) {
    tick(now);
    if(_count){record(why);restart(now,why);}
    status.reason=why;status.imuOK=false;
  }
  bool add(float pressure,uint32_t now,bool stationary) {
    tick(now);if(_accepted)return true;
    if(!stationary){interrupt("IMU_MOVING",now);return false;}
    if(!std::isfinite(pressure)||pressure<30000||pressure>120000){interrupt("BARO_INVALID",now);return false;}
    if(_count&&uint32_t(now-_lastSample)>150000)interrupt("BARO_GAP",now);
    if(!_count){_sampleStart=now;_evaluated=0;}
    _lastSample=now;status.imuOK=true;
    const uint32_t elapsed=now-_sampleStart,end=elapsed/HALF_US;
    // Twelve complete half-second blocks plus the current partial block (~6 s).
    const uint32_t lower=end>12?(end-12)*HALF_US:0;
    while(_count&&uint32_t(_samples[_head].time-_sampleStart)<lower){_head=(_head+1)%CAPACITY;--_count;}
    if(_count==CAPACITY){interrupt("BUFFER_FULL",now);return add(pressure,now,stationary);}
    auto& sample=_samples[(_head+_count)%CAPACITY];sample.time=now;sample.pressure=pressure;
    ++_count;status.samples=_count;
    // Only completed half-second boundaries evaluate/reject a candidate.
    refresh(elapsed,end);
    if(end>=8&&end!=_evaluated){
      _evaluated=end;
      if(status.enough&&status.noiseOK&&status.driftOK){status.reason="ACCEPTED";_accepted=true;return true;}
      status.reason=!status.enough?"INSUFFICIENT_DATA":!status.noiseOK?"PRESSURE_NOISE":"WINDOW_MEANS_DRIFTING";
      record(status.reason); // Keep the ring; next complete interval advances 0.5 s.
    } else if(end<8)status.reason="COLLECTING";
    return false;
  }
private:
  struct Sample {uint32_t time=0;float pressure=0;};
  Sample _samples[CAPACITY];float _sorted[CAPACITY];HeightStats _blocks[13];
  unsigned _head=0,_count=0;uint32_t _totalStart=0,_attemptStart=0,_sampleStart=0,_lastSample=0,_evaluated=0;
  bool _timing=false,_accepted=false;
  void record(const char* reason) {
    status.lastRejection=reason;++status.rejectionCount;
    if(!std::strcmp(reason,"PRESSURE_NOISE"))++status.rejectNoise;
    else if(!std::strcmp(reason,"WINDOW_MEANS_DRIFTING"))++status.rejectDrift;
    else if(!std::strcmp(reason,"IMU_MOVING")||!std::strcmp(reason,"IMU_INVALID"))++status.rejectMotion;
    else ++status.rejectInsufficient;
  }
  void restart(uint32_t now,const char* reason) {
    const auto old=status;status=GroundCalibrationStatus();
    status.totalElapsedUs=old.totalElapsedUs;status.attemptCount=old.attemptCount+1;status.rejectionCount=old.rejectionCount;
    status.rejectNoise=old.rejectNoise;status.rejectDrift=old.rejectDrift;status.rejectMotion=old.rejectMotion;status.rejectInsufficient=old.rejectInsufficient;status.timeouts=old.timeouts;status.lastRejection=old.lastRejection;status.reason=reason;
    _attemptStart=now;_head=_count=0;_evaluated=0;
  }
  // Width is measured in half-second bins; incomplete bins never enter a mean.
  bool complete(unsigned start,unsigned width,unsigned end,unsigned first) const {
    if(start<first||start+width>end)return false;
    for(unsigned b=start;b<start+width;++b)if(_blocks[b-first].n<8)return false;
    return true;
  }
  double blockMean(unsigned start,unsigned width,unsigned first) const {
    double sum=0;unsigned n=0;for(unsigned b=start;b<start+width;++b){const auto& s=_blocks[b-first];sum+=s.mean*s.n;n+=s.n;}return sum/n;
  }
  void refresh(uint32_t elapsed,unsigned end) {
    const unsigned first=end>12?end-12:0;
    // Statistics describe the candidate's last four COMPLETE seconds; before
    // four seconds, raw sample statistics alone may use the partial interval.
    const uint32_t begin=end>=8?(end-8)*HALF_US:0,finish=end>=8?end*HALF_US:elapsed+1;
    HeightStats raw;unsigned n=0;
    for(unsigned i=0;i<_count;++i){const auto& p=_samples[(_head+i)%CAPACITY];const uint32_t t=p.time-_sampleStart;if(t>=begin&&t<finish){raw.add(p.pressure);_sorted[n++]=p.pressure;}}
    status.candidateSamples=n;status.mean=n?raw.mean:NAN;status.sd=n>1?raw.sd():NAN;status.naiveSE=n>1?raw.sd()/sqrt(double(n)):NAN;
    if(!n)return;
    std::sort(_sorted,_sorted+n);const float median=_sorted[n/2];
    const unsigned trim=n/5;double sum=0;for(unsigned i=trim;i<n-trim;++i)sum+=_sorted[i];status.candidate=sum/(n-2*trim);
    for(unsigned i=0;i<n;++i)_sorted[i]=fabsf(_sorted[i]-median);
    std::sort(_sorted,_sorted+n);status.mad=_sorted[n/2];
    // Permit rare spikes, not a broad unstable distribution. 15 Pa floor keeps
    // quantized low-MAD traces from classifying normal pressure variation as bad.
    const float limit=fmaxf(15.f,6.f*1.4826f*status.mad);
    HeightStats inliers;status.isolatedOutliers=0;for(auto& b:_blocks)b=HeightStats();
    for(unsigned i=0;i<_count;++i){const auto& p=_samples[(_head+i)%CAPACITY];const uint32_t t=p.time-_sampleStart;const bool good=fabsf(p.pressure-median)<=limit;
      if(t>=begin&&t<finish){if(good)inliers.add(p.pressure);else ++status.isolatedOutliers;}
      const unsigned bin=t/HALF_US;if(good&&bin>=first&&bin<end)_blocks[bin-first].add(p.pressure);
    }
    status.inlierSD=inliers.n>1?inliers.sd():NAN;
    status.completeHalf=status.completeSecond=status.completeTwo=0;
    for(unsigned b=first;b<end;++b)if(complete(b,1,end,first))++status.completeHalf;
    for(unsigned b=end;b>=first+2;b-=2)if(complete(b-2,2,end,first))++status.completeSecond;
    HeightStats twoMeans;
    for(unsigned b=end;b>=first+4;b-=4)if(complete(b-4,4,end,first)){++status.completeTwo;twoMeans.add(blockMean(b-4,4,first));}
    status.blockSE=twoMeans.n>=2?twoMeans.sd()/sqrt(double(twoMeans.n)):NAN;
    status.halfCurrent=end>=1&&complete(end-1,1,end,first)?blockMean(end-1,1,first):NAN;
    status.halfPrevious=end>=2&&complete(end-2,1,end,first)?blockMean(end-2,1,first):NAN;
    status.secondCurrent=end>=2&&complete(end-2,2,end,first)?blockMean(end-2,2,first):NAN;
    status.secondPrevious=end>=4&&complete(end-4,2,end,first)?blockMean(end-4,2,first):NAN;
    status.firstTwo=end>=8&&complete(end-8,4,end,first)?blockMean(end-8,4,first):NAN;
    status.lastTwo=end>=4&&complete(end-4,4,end,first)?blockMean(end-4,4,first):NAN;
    status.halvesDifference=status.lastTwo-status.firstTwo;
    // Two-block disagreement / 2 is a descriptive uncertainty estimate, not an
    // independence-based confidence bound and not an additional acceptance gate.
    status.uncertainty=std::isfinite(status.halvesDifference)?fabsf(status.halvesDifference)*.5f:NAN;
    status.enough=end>=8&&n>=100&&complete(end-8,8,end,first);
    status.noiseOK=inliers.n>1&&status.inlierSD<=15.f&&status.isolatedOutliers<=n/20;
    status.driftOK=status.enough&&fabsf(status.halvesDifference)<=6.f;
  }
};
}}
