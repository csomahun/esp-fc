// Frozen pre-fix observer for deterministic runaway reproduction only. Never built into firmware.
#pragma once
#include "HeightSettings.h"
#include "MotionEstimator.h"
#include <algorithm>
namespace Espfc { namespace Diagnostic {
// Uses HeightPressureSample from the production header.
// Serial-task owned; only coherent sensor snapshots cross task boundaries.
class LegacyHeightEstimator {
public:
  HeightSettings config;
  HeightTelemetry state;
  bool calibrate(bool armed) {
    if(armed)return false;
    state.baseline=state.valid=state.baroValid=false;state.source=0;state.reason="ground_calibrating";
    state.groundSamples=0;state.groundMean=state.groundStd=0;state.groundResult="collecting";
    state.raw=state.median=state.filtered=state.accelFiltered=0;
    state.noiseMean=state.noiseStd=state.innovation=state.innovationRms=0;state.trust=1;
    state.height=state.velocity=0;state.accelBias=0;_groundStart=0;_medianCount=_noiseCount=_medianIndex=_noiseIndex=_candidateCount=0;_accepted=false;_primed=false;_biasSum=0;_biasCount=0;
    return true;
  }
  void context(bool armed,uint32_t now) {
    if(_armed&&!armed)calibrate(false);
    _armed=armed;tick(now);
  }
  void imu(const ImuSample& s,uint32_t now) {
    if(_haveImu&&s.sequence==_imuSeq)return;
    const uint32_t elapsed=s.timestampUs-_imuUs;
    const bool dtGood=_haveImu&&elapsed>0&&elapsed<=50000;
    _haveImu=true;_imuSeq=s.sequence;_imuUs=s.timestampUs;
    const auto& q=s.attitude;
    const float norm=q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
    state.imuValid=s.valid&&MotionEstimator::finite(s.accel)&&MotionEstimator::finite(s.gyro)&&std::isfinite(norm)&&fabsf(norm-1)<.05f&&dtGood&&uint32_t(now-s.timestampUs)<50000;
    state.stationary=false;
    if(!state.imuValid){tick(now);return;}
    state.bodyX=s.accel.x;state.bodyY=s.accel.y;state.bodyZ=s.accel.z;
    state.accelRaw=s.accel.getRotated(q).z-MotionEstimator::GRAVITY;
    if(!std::isfinite(state.accelRaw)||fabsf(state.accelRaw)>40){state.imuValid=false;tick(now);return;}
    const float magnitude=sqrtf(s.accel.x*s.accel.x+s.accel.y*s.accel.y+s.accel.z*s.accel.z);
    state.stationary=!_armed&&fabsf(magnitude-MotionEstimator::GRAVITY)<.35f&&
      fabsf(s.gyro.x)<.15f&&fabsf(s.gyro.y)<.15f&&fabsf(s.gyro.z)<.15f;
    const float dt=elapsed*1e-6f;
    // Bias only from the stationary baseline window; frozen after success.
    if(state.stationary&&!state.baseline&&state.groundSamples>0){if(_biasCount<2000){_biasSum+=state.accelRaw;++_biasCount;}}
    else if(!state.baseline&&!_armed){state.groundSamples=0;_groundStart=0;_biasSum=0;_biasCount=0;}
    const float a=state.accelRaw-state.accelBias;
    state.accelFiltered+=alpha(config.accelLpf,dt)*(a-state.accelFiltered);
    // Never integrate through a barometer outage beyond the configured bound.
    if(state.baseline&&_primed&&_accepted&&uint32_t(now-state.baroUs)<uint32_t(config.lossMs)*1000u) {
      state.height+=state.velocity*dt+.5f*state.accelFiltered*dt*dt;
      state.velocity+=state.accelFiltered*dt;
    }
    tick(now);
  }
  void pressure(const HeightPressureSample& s,uint32_t now) {
    if(_havePressure&&s.sequence==_pressureSeq)return;
    _havePressure=true;_pressureSeq=s.sequence;
    state.pressure=std::isfinite(s.pressure)?s.pressure:0;state.temperature=std::isfinite(s.temperature)?s.temperature:0;
    if(!s.valid||!std::isfinite(s.pressure)||s.pressure<30000||s.pressure>120000||uint32_t(now-s.timestampUs)>150000){++state.outliers;if(!state.baseline){state.groundSamples=0;_biasSum=0;_biasCount=0;state.groundResult="invalid_pressure_retry";}tick(now);return;}
    if(!state.baseline) {
      if(_armed){state.groundResult="armed_wait";tick(now);return;}
      if(!state.stationary||uint32_t(now-_imuUs)>=50000){state.groundSamples=0;_groundStart=0;_biasSum=0;_biasCount=0;state.groundResult="waiting_stationary";return;}
      if(state.groundSamples&&uint32_t(s.timestampUs-_groundLastUs)>150000){state.groundSamples=0;_biasSum=0;_biasCount=0;}
      _groundLastUs=s.timestampUs;
      if(!state.groundSamples){_groundStart=s.timestampUs;_groundSum=_groundSquare=0;}
      if(state.groundSamples<64){_ground[state.groundSamples++]=s.pressure;_groundSum+=s.pressure;_groundSquare+=double(s.pressure)*s.pressure;}
      const double mean=_groundSum/state.groundSamples;
      state.groundMean=mean;state.groundStd=sqrt(fmax(0,_groundSquare/state.groundSamples-mean*mean));
      if(uint32_t(s.timestampUs-_groundStart)>=1800000&&state.groundSamples>=40)finishGround();
      if(!state.baseline){tick(now);return;}
    }
    const float raw=relative(s.pressure,state.groundPressure);
    if(!std::isfinite(raw)||fabsf(raw)>100){++state.outliers;tick(now);return;}
    state.raw=raw;
    const uint32_t elapsed=s.timestampUs-state.baroUs;
    const float dt=_accepted?elapsed*1e-6f:1.f/30;
    if(_accepted&&elapsed<5000){++state.outliers;tick(now);return;}
    // Coherent motion can reacquire after three samples; isolated spikes cannot.
    if(_accepted&&fabsf(raw-state.filtered)>config.outlier+5*fminf(dt,.2f)) {
      if(_candidateCount&&fabsf(raw-_candidate)<config.outlier*.5f)++_candidateCount;
      else _candidateCount=1;
      _candidate=raw;
      if(_candidateCount<3){++state.outliers;tick(now);return;}
    }
    _candidateCount=0;
    _median[_medianIndex++%5]=raw;if(_medianCount<5)++_medianCount;
    float sorted[5];for(unsigned i=0;i<_medianCount;++i)sorted[i]=_median[i];std::sort(sorted,sorted+_medianCount);
    state.median=sorted[_medianCount/2];
    const bool reacquire=!_accepted||elapsed>uint32_t(config.lossMs)*1000u;
    if(reacquire){state.filtered=state.median;state.height=state.filtered;state.velocity=0;_primed=true;}
    else state.filtered+=alpha(config.baroLpf,dt)*(state.median-state.filtered);
    state.innovation=state.filtered-state.height;
    _noise[_noiseIndex%32]=raw;_innov[_noiseIndex%32]=state.innovation;++_noiseIndex;if(_noiseCount<32)++_noiseCount;
    double sum=0,sq=0,iq=0;for(unsigned i=0;i<_noiseCount;++i){sum+=_noise[i];sq+=double(_noise[i])*_noise[i];iq+=double(_innov[i])*_innov[i];}
    state.noiseMean=sum/_noiseCount;state.noiseStd=sqrt(fmax(0,sq/_noiseCount-double(state.noiseMean)*state.noiseMean));state.innovationRms=sqrt(iq/_noiseCount);
    const float quality=fmaxf(state.noiseStd,fabsf(state.innovation));
    const float target=fmaxf(.15f,fminf(1,config.noiseThreshold/fmaxf(quality,.001f)));
    state.trust+=alpha(1, fminf(dt,.2f))*(target-state.trust);
    if(!reacquire&&state.imuValid&&uint32_t(now-_imuUs)<50000) {
      const float correction=fmaxf(-config.outlier,fminf(config.outlier,state.innovation));
      state.height+=(1-expf(-config.posGain*state.trust*dt))*correction;
      state.velocity+=config.velGain*state.trust*state.trust*dt*correction;
    } else if(!state.imuValid||uint32_t(now-_imuUs)>=50000) {state.height=state.filtered;state.velocity=0;}
    state.baroUs=s.timestampUs;_accepted=true;tick(now);
  }
  void tick(uint32_t now) {
    state.timestampUs=now;
    if(!_haveImu||uint32_t(now-_imuUs)>=50000){state.imuValid=false;state.stationary=false;}
    const uint32_t age=now-state.baroUs;
    state.baroValid=state.baseline&&_accepted&&age<150000;
    const bool finite=std::isfinite(state.height)&&std::isfinite(state.velocity)&&fabsf(state.height)<=100&&fabsf(state.velocity)<=20;
    state.valid=config.valid()&&state.baseline&&_accepted&&finite&&age<uint32_t(config.lossMs)*1000u&&(state.imuValid||state.baroValid);
    state.source=state.valid?(state.imuValid?2:3):0;
    state.reason=!state.baseline?"ground_calibrating":(!finite?"state_invalid":(!state.valid?"sensor_stale":(state.source==3?"baro_fallback":(!state.baroValid?"bounded_inertial":"none"))));
    if(!finite){state.height=std::isfinite(state.filtered)?state.filtered:0;_accepted=false;_primed=false;}
    if(!state.valid)state.velocity=0;
    if(state.valid&&!state.imuValid){state.height=state.filtered;state.velocity=0;}
  }
  HeightSample flowHeight(uint32_t now) const {return {state.height+config.cameraOffset,now,state.valid,state.source};}
  static float relative(float p,float p0){return float(44330.0*(1.0-std::pow(double(p)/double(p0),0.19029495)));}
private:
  static float alpha(float hz,float dt){return dt/(dt+1/(6.28318530718f*hz));}
  void finishGround() {
    const unsigned n=state.groundSamples;double sum=0,sq=0;
    for(unsigned i=0;i<n;++i){sum+=_ground[i];sq+=double(_ground[i])*_ground[i];}
    state.groundMean=sum/n;state.groundStd=sqrt(fmax(0,sq/n-(sum/n)*(sum/n)));
    double first=0,last=0;const unsigned quarter=n/4;
    for(unsigned i=0;i<quarter;++i){first+=_ground[i];last+=_ground[n-1-i];}
    if(state.groundStd>6||fabs(first-last)/quarter>2||!_biasCount){state.groundResult="pressure_unstable_retry";state.groundSamples=0;_groundStart=0;_biasSum=0;_biasCount=0;return;}
    std::sort(_ground,_ground+n);const unsigned trim=n/5;sum=0;for(unsigned i=trim;i<n-trim;++i)sum+=_ground[i];
    state.groundPressure=sum/(n-2*trim);state.accelBias=_biasSum/_biasCount;
    state.baseline=true;state.groundResult="success";state.height=state.velocity=state.accelFiltered=0;
  }
  bool _armed=false,_haveImu=false,_havePressure=false,_accepted=false,_primed=false;
  uint32_t _imuSeq=0,_imuUs=0,_pressureSeq=0,_groundStart=0,_groundLastUs=0,_biasCount=0;
  double _biasSum=0,_groundSum=0,_groundSquare=0;
  float _ground[64]={},_median[5]={},_noise[32]={},_innov[32]={};
  unsigned _medianCount=0,_medianIndex=0,_noiseCount=0,_noiseIndex=0,_candidateCount=0;
  float _candidate=0;
};
}}
