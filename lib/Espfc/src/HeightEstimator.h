#pragma once
#include "HeightSettings.h"
#include "HeightStatistics.h"
#include "MotionEstimator.h"
#include <algorithm>
namespace Espfc { namespace Diagnostic {
struct HeightPressureSample {float pressure=0,temperature=0;uint32_t timestampUs=0,sequence=0;bool valid=false;};
struct HeightCounters {
  uint32_t baselineAcquired=0,initialized=0,toFallback=0,toFused=0,invalid=0,recovery=0,divergence=0,heightMath=0,velocityMath=0;
};
struct HeightObserverTrace {
  uint32_t timestamp=0;float dt=0,baselinePressure=0,pressure=0,raw=0,median=0,filtered=0;
  float accelBefore=0,bias=0,accelAfter=0,deltaH=0,deltaV=0,previousH=0,previousV=0,predictedH=0,predictedV=0;
  float innovation=0,kh=0,kv=0,trust=1,correctionH=0,correctionV=0,finalH=0,finalV=0;
  bool baseline=false,valid=false;uint8_t source=0;
  const char* reason="NO_BASELINE";const char* event="NONE";
};
class HeightEstimator {
public:
  HeightSettings config;HeightTelemetry state;HeightCounters counters;HeightObserverTrace trace;
  GroundPressureWindow ground;
  static constexpr float MAX_INNOVATION=1.5f,MAX_VELOCITY=3.f,MAX_HEIGHT=10.f;
  bool calibrate(bool armed) {
    if(armed)return false;
    reset(false);state.baseline=false;state.groundPressure=0;state.accelBias=0;state.groundSamples=0;state.groundMean=state.groundStd=0;
    ground.clear();state.groundResult="COLLECTING";state.reason="NO_BASELINE";_biasSum=0;_biasCount=0;return true;
  }
  bool reset(bool armed) {
    if(armed)return false;
    state.height=state.velocity=state.accelFiltered=state.accelAfter=0;state.filtered=state.median=state.raw=state.baroVelocity=0;
    state.noiseMean=state.noiseStd=state.innovation=state.innovationRms=0;state.trust=1;
    state.valid=state.fusionValid=state.baroValid=false;state.source=0;state.reason="MANUAL_RESET";
    _accepted=_primed=_diverged=_fallback=false;_lastSource=0;_medianCount=_medianIndex=_noiseCount=_noiseIndex=_candidateCount=0;
    clearPrediction();++counters.initialized;return true;
  }
  void context(bool armed,uint32_t now){if(_armed&&!armed)calibrate(false);_armed=armed;tick(now);}
  void imu(const ImuSample& s,uint32_t now) {
    if(_haveImu&&s.sequence==_imuSeq)return;
    const uint32_t elapsed=s.timestampUs-_imuUs;
    const bool timing=_haveImu&&elapsed>0&&elapsed<=50000&&uint32_t(now-s.timestampUs)<50000;
    _haveImu=true;_imuSeq=s.sequence;_imuUs=s.timestampUs;
    const auto& q=s.attitude;const float norm=q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
    const bool attitude=std::isfinite(norm)&&fabsf(norm-1)<.05f;
    state.imuValid=s.valid&&MotionEstimator::finite(s.accel)&&MotionEstimator::finite(s.gyro)&&timing&&attitude;
    _imuReason=!attitude?"ATTITUDE_INVALID":(!timing?"ACCEL_TIMING_INVALID":"ACCEL_INVALID");
    state.stationary=state.stationaryConfirmed=state.gyroStationary=state.accelStationary=false;
    if(!state.imuValid){_stationaryWaiting=false;tick(now);return;}
    state.bodyX=s.accel.x;state.bodyY=s.accel.y;state.bodyZ=s.accel.z;
    state.accelRaw=s.accel.getRotated(q).z-MotionEstimator::GRAVITY;
    if(!std::isfinite(state.accelRaw)||fabsf(state.accelRaw)>40){state.imuValid=false;_stationaryWaiting=false;tick(now);return;}
    const float magnitude=sqrtf(s.accel.x*s.accel.x+s.accel.y*s.accel.y+s.accel.z*s.accel.z);
    state.accelStationary=fabsf(magnitude-MotionEstimator::GRAVITY)<.35f;
    state.gyroStationary=fabsf(s.gyro.x)<.15f&&fabsf(s.gyro.y)<.15f&&fabsf(s.gyro.z)<.15f;
    state.stationary=!_armed&&state.accelStationary&&state.gyroStationary;
    if(!state.stationary){_stationaryWaiting=false;if(!state.baseline){ground.clear("IMU_MOVING");_biasCount=0;_biasSum=0;}}
    else {
      if(!_stationaryWaiting){_stationaryWaiting=true;_stationarySince=now;}
      state.stationaryConfirmed=uint32_t(now-_stationarySince)>=500000;
    }
    const float dt=elapsed*1e-6f;
    if(state.stationary&&!state.baseline&&ground.status.samples&&_biasCount<4000){_biasSum+=state.accelRaw;++_biasCount;}
    // Stationary constraint and bias adaptation are disarmed-only, never a flight ZUPT.
    if(state.baseline&&state.stationaryConfirmed)state.accelBias+=dt/(10.f+dt)*(state.accelRaw-state.accelBias);
    state.accelAfter=state.accelRaw-state.accelBias;
    state.accelFiltered+=alpha(config.accelLpf,dt)*(state.accelAfter-state.accelFiltered);
    if(state.baseline&&_primed&&_accepted&&!_diverged&&!_fallback&&!state.stationaryConfirmed&&uint32_t(now-state.baroUs)<uint32_t(config.lossMs)*1000u) {
      const float h=state.height,v=state.velocity;
      state.height+=v*dt+.5f*state.accelFiltered*dt*dt;state.velocity+=state.accelFiltered*dt;
      _deltaH+=state.height-h;_deltaV+=state.velocity-v;
    }
    tick(now);
  }
  // Returns true exactly once per new native pressure sequence, even if rejected.
  bool pressure(const HeightPressureSample& s,uint32_t now) {
    if(_havePressure&&s.sequence==_pressureSeq)return false;
    const float frameDt=_havePressure?uint32_t(s.timestampUs-_pressureUs)*1e-6f:0;
    _havePressure=true;_pressureSeq=s.sequence;_pressureUs=s.timestampUs;
    trace=HeightObserverTrace();trace.timestamp=s.timestampUs;trace.dt=frameDt;
    trace.previousH=_previousH;trace.previousV=_previousV;trace.deltaH=_deltaH;trace.deltaV=_deltaV;
    trace.predictedH=state.height;trace.predictedV=state.velocity;
    state.pressure=std::isfinite(s.pressure)?s.pressure:0;state.temperature=std::isfinite(s.temperature)?s.temperature:0;
    if(!s.valid||!std::isfinite(s.pressure)||s.pressure<30000||s.pressure>120000||uint32_t(now-s.timestampUs)>150000) {
      ++state.outliers;if(!state.baseline){ground.clear("BARO_INVALID");_biasSum=0;_biasCount=0;}trace.event="BARO_REJECTED";return finish(now);
    }
    if(!state.baseline) {
      if(_armed){ground.status.reason="ARMED_WAIT";return finish(now);}
      if(!state.stationary||uint32_t(now-_imuUs)>=50000){ground.clear("IMU_MOVING");_biasSum=0;_biasCount=0;return finish(now);}
      if(ground.status.samples&&uint32_t(s.timestampUs-_groundLastUs)>150000){ground.clear("BARO_GAP");_biasCount=0;_biasSum=0;}
      _groundLastUs=s.timestampUs;
      const bool ready=ground.add(s.pressure,s.timestampUs,state.stationary);
      state.groundSamples=ground.status.samples;state.groundMean=ground.status.mean;state.groundStd=ground.status.sd;state.groundResult=ground.status.reason;
      if(ready&&_biasCount) {
        state.groundPressure=ground.status.candidate;state.accelBias=_biasSum/_biasCount;state.baseline=true;++counters.baselineAcquired;
        // Baseline transition is an explicit zero origin, not one last noisy sample.
        state.raw=relative(s.pressure,state.groundPressure);state.median=state.filtered=state.height=state.velocity=state.accelFiltered=0;
        _medianCount=_medianIndex=_noiseCount=_noiseIndex=0;_accepted=_primed=true;_diverged=_fallback=false;state.baroUs=s.timestampUs;
        ++counters.initialized;clearPrediction();trace=HeightObserverTrace();trace.timestamp=s.timestampUs;trace.dt=frameDt;trace.event="BASELINE_INITIALIZED";
      } else if(ground.status.elapsedUs>=5000000u||ground.status.enough){ground.reject();ground.clear();_biasSum=0;_biasCount=0;}
      return finish(now);
    }
    const float raw=relative(s.pressure,state.groundPressure);
    if(!std::isfinite(raw)||fabsf(raw)>100){++state.outliers;trace.event="BARO_REJECTED";return finish(now);}
    state.raw=raw;
    const uint32_t elapsed=s.timestampUs-state.baroUs;const float dt=_accepted?elapsed*1e-6f:1.f/30;
    if(_accepted&&elapsed<5000){++state.outliers;trace.event="BARO_TIMING_REJECTED";return finish(now);}
    if(_accepted&&fabsf(raw-state.filtered)>config.outlier+5*fminf(dt,.2f)) {
      if(_candidateCount&&fabsf(raw-_candidate)<config.outlier*.5f)++_candidateCount;else _candidateCount=1;
      _candidate=raw;if(_candidateCount<3){++state.outliers;trace.event="BARO_OUTLIER";return finish(now);}
    }
    _candidateCount=0;_median[_medianIndex++%5]=raw;if(_medianCount<5)++_medianCount;
    float sorted[5];for(unsigned i=0;i<_medianCount;++i)sorted[i]=_median[i];std::sort(sorted,sorted+_medianCount);state.median=sorted[_medianCount/2];
    const bool reacquire=!_accepted||elapsed>=uint32_t(config.lossMs)*1000u;
    const float previousBaro=state.filtered;
    if(reacquire)state.filtered=state.median;else state.filtered+=alpha(config.baroLpf,dt)*(state.median-state.filtered);
    state.baroVelocity=reacquire?0:(state.filtered-previousBaro)/dt;
    state.innovation=state.filtered-state.height;
    _noise[_noiseIndex%32]=raw;_innov[_noiseIndex%32]=state.innovation;++_noiseIndex;if(_noiseCount<32)++_noiseCount;
    HeightStats ns,is;for(unsigned i=0;i<_noiseCount;++i){ns.add(_noise[i]);is.add(_innov[i]);}state.noiseMean=ns.mean;state.noiseStd=ns.sd();state.innovationRms=is.rms();
    // Trust depends on measurement noise, NOT disagreement caused by observer drift.
    const float target=fmaxf(.25f,fminf(1,config.noiseThreshold/fmaxf(state.noiseStd,.001f)));
    state.trust+=alpha(1,fminf(dt,.2f))*(target-state.trust);
    state.baroUs=s.timestampUs;_accepted=true;
    checkDivergence();
    if(_diverged&&_armed){trace.event="DIVERGENCE_LATCHED";return finish(now);}
    if(_diverged||reacquire||!_primed){
      if(_diverged){++counters.recovery;trace.event="DIVERGENCE_RECOVERY";}else trace.event="BARO_REINITIALIZED";
      apply(state.filtered,0);_diverged=false;_primed=true;++counters.initialized;
    } else if(!state.imuValid){apply(state.filtered,0);trace.event="BARO_FALLBACK";}
    else if(_fallback){apply(state.filtered,0);trace.event="FUSED_REINITIALIZED";++counters.initialized;}
    else if(state.stationaryConfirmed){apply(state.filtered,0);trace.event="STATIONARY_ANCHOR";}
    else {
      trace.kh=1-expf(-config.posGain*state.trust*dt);trace.kv=config.velGain*state.trust*dt;
      // Full innovation is essential: never cap corrective authority below bias.
      apply(state.height+trace.kh*state.innovation,state.velocity+trace.kv*state.innovation);trace.event="FUSION";
    }
    _fallback=!state.imuValid;
    return finish(now);
  }
  void tick(uint32_t now) {
    const bool oldValid=state.valid;
    state.timestampUs=now;if(!_haveImu||uint32_t(now-_imuUs)>=50000){state.imuValid=false;state.stationary=state.stationaryConfirmed=false;}
    state.baroValid=state.baseline&&_accepted&&uint32_t(now-state.baroUs)<150000;
    checkDivergence();
    const bool within=_accepted&&uint32_t(now-state.baroUs)<uint32_t(config.lossMs)*1000u;
    state.fusionValid=config.valid()&&state.baseline&&_primed&&!_diverged&&within&&state.imuValid&&!_fallback;
    const bool fallback=config.valid()&&state.baseline&&_primed&&!_diverged&&state.baroValid&&_fallback;
    state.valid=state.fusionValid||fallback;state.source=state.fusionValid?2:fallback?3:0;
    state.reason=!state.baseline?"NO_BASELINE":(_diverged?_divergenceReason:(!within?"INERTIAL_TIMEOUT":(!state.imuValid?_imuReason:(!_primed?"INITIALIZING":(fallback?"BARO_FALLBACK":(!state.baroValid?"BOUNDED_INERTIAL":"NONE"))))));
    if(oldValid&&!state.valid)++counters.invalid;
    if(_lastSource==2&&state.source==3)++counters.toFallback;
    if(_lastSource==3&&state.source==2)++counters.toFused;
    if(state.source)_lastSource=state.source;
  }
  HeightSample flowHeight(uint32_t now) const {
    const bool safe=state.valid&&std::isfinite(state.height)&&std::isfinite(state.velocity)&&fabsf(state.height)<=MAX_HEIGHT&&fabsf(state.velocity)<=MAX_VELOCITY&&fabsf(state.filtered-state.height)<=MAX_INNOVATION&&uint32_t(now-state.timestampUs)<50000;
    return {safe?state.height+config.cameraOffset:0,now,safe,safe?state.source:uint8_t(0)};
  }
  static float relative(float p,float p0){return float(44330.0*(1.0-std::pow(double(p)/double(p0),0.19029495)));}
private:
  static float alpha(float hz,float dt){return dt/(dt+1/(6.28318530718f*hz));}
  void clearPrediction(){_previousH=state.height;_previousV=state.velocity;_deltaH=_deltaV=0;}
  void checkDivergence() {
    if(!state.baseline||!_primed||_diverged)return;
    const char* why=nullptr;
    if(!std::isfinite(state.height)||fabsf(state.height)>MAX_HEIGHT)why="HEIGHT_DIVERGED";
    else if(!std::isfinite(state.velocity)||fabsf(state.velocity)>MAX_VELOCITY)why="VELOCITY_DIVERGED";
    else if(_accepted&&fabsf(state.filtered-state.height)>MAX_INNOVATION)why="INNOVATION_TOO_LARGE";
    else if(state.stationaryConfirmed&&fabsf(state.velocity)>.25f)why="STATIONARY_VELOCITY_DIVERGED";
    if(why){_diverged=true;_divergenceReason=why;++counters.divergence;}
  }
  void apply(float height,float velocity){trace.correctionH=height-trace.predictedH;trace.correctionV=velocity-trace.predictedV;state.height=height;state.velocity=velocity;}
  bool finish(uint32_t now) {
    state.groundSamples=ground.status.samples;state.groundResult=ground.status.reason;
    tick(now);trace.baseline=state.baseline;trace.baselinePressure=state.groundPressure;trace.pressure=state.pressure;
    trace.raw=state.raw;trace.median=state.median;trace.filtered=state.filtered;trace.accelBefore=state.accelRaw;trace.bias=state.accelBias;trace.accelAfter=state.accelAfter;
    trace.innovation=state.filtered-trace.predictedH;trace.trust=state.trust;trace.finalH=state.height;trace.finalV=state.velocity;trace.valid=state.valid;trace.reason=state.reason;trace.source=state.source;
    if(std::isfinite(trace.predictedH)&&std::isfinite(trace.finalH)&&fabsf(trace.finalH-(trace.predictedH+trace.correctionH))>1e-5f*(1+fabsf(trace.finalH)))++counters.heightMath;
    if(std::isfinite(trace.predictedV)&&std::isfinite(trace.finalV)&&fabsf(trace.finalV-(trace.predictedV+trace.correctionV))>1e-5f*(1+fabsf(trace.finalV)))++counters.velocityMath;
    clearPrediction();return true;
  }
  bool _armed=false,_haveImu=false,_havePressure=false,_accepted=false,_primed=false,_diverged=false,_fallback=false,_stationaryWaiting=false;
  uint8_t _lastSource=0;
  uint32_t _imuSeq=0,_imuUs=0,_pressureSeq=0,_pressureUs=0,_groundLastUs=0,_biasCount=0,_stationarySince=0;
  const char* _divergenceReason="NONE";const char* _imuReason="ACCEL_INVALID";
  double _biasSum=0;float _previousH=0,_previousV=0,_deltaH=0,_deltaV=0;
  float _median[5]={},_noise[32]={},_innov[32]={};unsigned _medianCount=0,_medianIndex=0,_noiseCount=0,_noiseIndex=0,_candidateCount=0;float _candidate=0;
};
}}
