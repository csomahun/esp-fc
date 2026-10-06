#pragma once
#include "HeightEstimator.h"
#include <cstring>
namespace Espfc { namespace Diagnostic {
// Versioned little-endian scalar codec; never serialize object padding or pointers.
struct ReplayBytes {
 uint8_t* data;size_t capacity,pos=0;bool read=false,ok=true;
 ReplayBytes(uint8_t* p,size_t n,bool input=false):data(p),capacity(n),read(input){}
 template<class T> void value(T& v){static_assert(sizeof(T)==1||sizeof(T)==4||sizeof(T)==8,"Unsupported wire scalar");if(pos+sizeof(T)>capacity){ok=false;return;}if(read)std::memcpy(&v,data+pos,sizeof(T));else std::memcpy(data+pos,&v,sizeof(T));pos+=sizeof(T);}
 void value(bool& v){uint8_t x=v?1:0;value(x);if(x>1)ok=false;if(read)v=x!=0;}
 void reason(const char*& p){
   static const char* const names[]={"NONE","NO_BASELINE","COLLECTING","ACCEPTED","MANUAL_RESET","INITIALIZING","INERTIAL_TIMEOUT","ACCEL_INVALID","ACCEL_TIMING_INVALID","ATTITUDE_INVALID","BARO_FALLBACK","BOUNDED_INERTIAL","HEIGHT_DIVERGED","VELOCITY_DIVERGED","INNOVATION_TOO_LARGE","STATIONARY_VELOCITY_DIVERGED","PRESSURE_NOISE","WINDOW_MEANS_DRIFTING","IMU_MOVING","IMU_INVALID","BARO_INVALID","BARO_GAP","ARMED_WAIT","TIMEOUT_RETRY","INSUFFICIENT_DATA","BUFFER_FULL"};
   uint8_t id=255;if(!read)for(unsigned i=0;i<sizeof(names)/sizeof(names[0]);++i)if(!std::strcmp(p,names[i]))id=i;
   value(id);if(id>=sizeof(names)/sizeof(names[0])){ok=false;return;}if(read)p=names[id];
 }
};
struct HeightReplayCodec {
 static void checkpoint(ReplayBytes& b,HeightEstimator& e){
  uint32_t schema=2;b.value(schema);if(schema!=1&&schema!=2){b.ok=false;return;}
  b.value(e.config.baroLpf);
  b.value(e.config.accelLpf);
  b.value(e.config.posGain);
  b.value(e.config.velGain);
  b.value(e.config.outlier);
  b.value(e.config.noiseThreshold);
  b.value(e.config.activate);
  b.value(e.config.deactivate);
  b.value(e.config.activateMs);
  b.value(e.config.lossMs);
  b.value(e.config.cameraOffset);
  b.value(e.flowFilterTau);
  b.value(e.stationaryVelocityTau);
  b.value(e.stationaryPositionTau);
  b.value(e.state.timestampUs);
  b.value(e.state.baroUs);
  b.value(e.state.outliers);
  b.value(e.state.pressure);
  b.value(e.state.temperature);
  b.value(e.state.raw);
  b.value(e.state.median);
  b.value(e.state.filtered);
  b.value(e.state.baroVelocity);
  b.value(e.state.noiseMean);
  b.value(e.state.noiseStd);
  b.value(e.state.innovation);
  b.value(e.state.innovationRms);
  b.value(e.state.trust);
  b.value(e.state.bodyX);
  b.value(e.state.bodyY);
  b.value(e.state.bodyZ);
  b.value(e.state.accelRaw);
  b.value(e.state.accelFiltered);
  b.value(e.state.accelBias);
  b.value(e.state.flowFiltered);
  b.value(e.state.flowMedian);
  b.value(e.state.groundConfirmed);
  b.value(e.state.accelAfter);
  b.value(e.state.stationaryConfirmed);
  b.value(e.state.fusionValid);
  b.value(e.state.gyroStationary);
  b.value(e.state.accelStationary);
  b.value(e.state.height);
  b.value(e.state.velocity);
  b.value(e.state.groundPressure);
  b.value(e.state.groundMean);
  b.value(e.state.groundStd);
  b.value(e.state.groundSamples);
  b.value(e.state.valid);
  b.value(e.state.baroValid);
  b.value(e.state.baseline);
  b.value(e.state.imuValid);
  b.value(e.state.stationary);
  b.value(e.state.source);
  b.value(e.counters.baselineAcquired);
  b.value(e.counters.initialized);
  b.value(e.counters.toFallback);
  b.value(e.counters.toFused);
  b.value(e.counters.invalid);
  b.value(e.counters.recovery);
  b.value(e.counters.divergence);
  b.value(e.counters.heightMath);
  b.value(e.counters.velocityMath);
  b.value(e._flowPrimed);
  b.value(e._flowUs);
  b.value(e._flowIndex);
  b.value(e._armed);
  b.value(e._haveImu);
  b.value(e._havePressure);
  b.value(e._accepted);
  b.value(e._primed);
  b.value(e._diverged);
  b.value(e._fallback);
  b.value(e._stationaryWaiting);
  b.value(e._lastSource);
  b.value(e._imuSeq);
  b.value(e._imuUs);
  b.value(e._pressureSeq);
  b.value(e._pressureUs);
  b.value(e._groundLastUs);
  b.value(e._biasCount);
  b.value(e._stationarySince);
  b.value(e._groundAttempt);
  b.value(e._biasSum);
  b.value(e._previousH);
  b.value(e._previousV);
  b.value(e._deltaH);
  b.value(e._deltaV);
  b.value(e._medianCount);
  b.value(e._medianIndex);
  b.value(e._noiseCount);
  b.value(e._noiseIndex);
  b.value(e._candidateCount);
  b.value(e._candidate);
  for(auto& v:e._flowHistory)b.value(v);
  for(auto& v:e._median)b.value(v);
  for(auto& v:e._noise)b.value(v);
  for(auto& v:e._innov)b.value(v);
  b.reason(e.state.reason);
  b.reason(e.state.groundResult);
  b.reason(e._divergenceReason);
  b.reason(e._imuReason);
  b.reason(e.ground.status.reason);
  b.value(e.ground.status.samples);b.value(e.ground.status.mean);b.value(e.ground.status.sd);b.value(e.ground.status.candidate);
  if(schema>=2){b.value(e._trackingPressure);b.value(e.startupGroundCalibrationDone);b.value(e.groundReferenceTrackingActive);}
  else if(b.read){e._trackingPressure=e.state.groundPressure;e.startupGroundCalibrationDone=e.state.baseline;e.groundReferenceTrackingActive=false;}
  // Acquisition internals are inactive: capture requires a valid baseline and
  // aborts if it is lost. No baseline-reset/arming/config events may enter a log.
  if(!e.state.baseline||e._armed)b.ok=false;
 }
 static void imu(ReplayBytes& b,uint32_t& now,ImuSample& s){b.value(now);b.value(s.timestampUs);b.value(s.sequence);b.value(s.valid);b.value(s.accel.x);b.value(s.accel.y);b.value(s.accel.z);b.value(s.gyro.x);b.value(s.gyro.y);b.value(s.gyro.z);b.value(s.attitude.w);b.value(s.attitude.x);b.value(s.attitude.y);b.value(s.attitude.z);}
 static void pressure(ReplayBytes& b,uint32_t& now,HeightPressureSample& s){b.value(now);b.value(s.timestampUs);b.value(s.sequence);b.value(s.valid);b.value(s.pressure);b.value(s.temperature);}
};
}}
