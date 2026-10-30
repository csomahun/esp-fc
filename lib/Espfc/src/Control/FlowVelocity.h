#pragma once
#include "Filter.h"
#include "Control/Hover.h"
#include "Control/FlowYawSettings.h"
#include "Control/FlowAttitudeValidity.h"
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
namespace Espfc {
// Append-only v3 EEPROM block, independent of the unchanged v2 56-byte block.
struct FlowVelocitySettings {
  int32_t mode=0, rotEnable=0; // DIRECT=0, VELOCITY_PI=1, FLOW_PI=2 (radians/second)
  float kpX=0, kiX=0, kpY=0, kiY=0, iLimitX=0.25f, iLimitY=0.25f;
  float maxRoll=1, maxPitch=1;
  float scaleX=0, scaleY=0; // calibrated radians/count, positive magnitudes
  float rotXRoll=0, rotXPitch=0, rotYRoll=0, rotYPitch=0; // signed raw counts/radian
  float minHeight=0.1f, maxHeight=3, heightOverride=0;
  float lpfHz=3, maxSpeed=2;
  bool valid() const {
    const auto r=[](float v,float a,float b){return std::isfinite(v)&&v>=a&&v<=b;};
    return (mode==0||mode==1||mode==2)&&(rotEnable==0||rotEnable==1)&&r(kpX,0,5)&&r(kpY,0,5)&&r(kiX,0,2)&&r(kiY,0,2)&&
      r(iLimitX,0,1)&&r(iLimitY,0,1)&&r(maxRoll,0,5)&&r(maxPitch,0,5)&&r(scaleX,0,0.1f)&&r(scaleY,0,0.1f)&&
      r(rotXRoll,-100000,100000)&&r(rotXPitch,-100000,100000)&&r(rotYRoll,-100000,100000)&&r(rotYPitch,-100000,100000)&&
      r(minHeight,0.05f,10)&&r(maxHeight,minHeight,10)&&r(heightOverride,0,10)&&r(lpfHz,0.1f,10)&&r(maxSpeed,0.1f,5);
  }
  bool set(const char* name,float value) {
    FlowVelocitySettings c=*this;
    if(!std::isfinite(value))return false;
    if(!std::strcmp(name,"flow_hold_control_mode")) {if(value!=0&&value!=1&&value!=2)return false;if(c.mode!=int(value)&&(c.mode==2||value==2))c.kpX=c.kpY=c.kiX=c.kiY=0;c.mode=int(value);}
    else if(!std::strcmp(name,"flow_rot_comp_enable")) {if(value!=0&&value!=1)return false;c.rotEnable=int(value);}
#define FLOW_SET(n,m) else if(!std::strcmp(name,n))c.m=value
    FLOW_SET("flow_vel_kp_x",kpX); FLOW_SET("flow_vel_ki_x",kiX);
    FLOW_SET("flow_vel_kp_y",kpY); FLOW_SET("flow_vel_ki_y",kiY);
    FLOW_SET("flow_vel_i_limit_x",iLimitX); FLOW_SET("flow_vel_i_limit_y",iLimitY);
    FLOW_SET("flow_vel_max_roll_deg",maxRoll); FLOW_SET("flow_vel_max_pitch_deg",maxPitch);
    FLOW_SET("flow_scale_x",scaleX); FLOW_SET("flow_scale_y",scaleY);
    FLOW_SET("flow_rot_x_roll",rotXRoll); FLOW_SET("flow_rot_x_pitch",rotXPitch);
    FLOW_SET("flow_rot_y_roll",rotYRoll); FLOW_SET("flow_rot_y_pitch",rotYPitch);
    FLOW_SET("flow_min_height",minHeight); FLOW_SET("flow_max_height",maxHeight);
    FLOW_SET("flow_height_override_m",heightOverride); FLOW_SET("flow_vel_lpf_hz",lpfHz); FLOW_SET("flow_vel_max_mps",maxSpeed);
#undef FLOW_SET
    else return false;
    if(!c.valid())return false;
    *this=c;return true;
  }
};
// ToF keeps its own accepted-measurement deadline, independent of velocity age.
template<class H> inline uint32_t heightFreshnessUs(const H& h,uint32_t fallback){return h.source==4?TofState::FRESH_US:fallback;}
// Diagnostic mirror of the existing estimator height predicate; never gates control.
template<class H> inline HeightReject estimatorHeightRejection(const H& h,const FlowVelocitySettings& c,uint32_t now,uint32_t timeout) {
  if(!h.valid)return HeightReject::SOURCE_UNAVAILABLE;
  if(!std::isfinite(h.meters))return HeightReject::NONFINITE;
  if(h.meters<c.minHeight)return HeightReject::ESTIMATOR_BELOW_MIN;
  if(h.meters>c.maxHeight)return HeightReject::ESTIMATOR_ABOVE_MAX;
  if(uint32_t(now-h.timestampUs)>=heightFreshnessUs(h,timeout))return HeightReject::SELECTED_STALE;
  return HeightReject::NONE;
}
struct FlowVelocitySample {
  HeightReject heightGateReason=HeightReject::FRAME_UNAVAILABLE;
  uint32_t heightGateUs=0;
  uint32_t timestampUs=0, sequence=0, revision=0, gyroTimestampUs=0;
  uint32_t intervalStartUs=0,heightTimestampUs=0,heightAgeUs=0,gyroCoveredUs=0,gyroTailUs=0,sourceChanges=0;
  float scaleX=0,scaleY=0,attitudeRoll=0,attitudePitch=0;
  bool outlierX=false,outlierY=false;
  bool retainedTiming=false;FlowAttitudeReason attitudeReason=FlowAttitudeReason::OK;
  bool valid=false, rotationValid=false, heightValid=false, calibrated=false, timingValid=false, gyroTimingValid=false;
  uint8_t heightSource=0; // INVALID=0, OVERRIDE=1, FUSED_BARO_IMU=2, FILTERED_BARO_FALLBACK=3, TOF=4
  const char* reason="not_ready";
  const char* gateReason="not_ready"; // Diagnostic detail; never used for control.
  float dt=0,height=0,rawX=0,rawY=0,biasX=0,biasY=0,correctedX=0,correctedY=0;
  float mappedX=0,mappedY=0,rotX=0,rotY=0,translationX=0,translationY=0;
  float gyroRoll=0,gyroPitch=0,deltaRoll=0,deltaPitch=0,gyroDt=0;
  float lateralRaw=0,longitudinalRaw=0,lateral=0,longitudinal=0;
  // Append-only runtime extension; capture can retain the unchanged legacy prefix.
  float deltaYaw=0,rotYawX=0,rotYawY=0;bool yawTimingValid=false;float attitudeYaw=0;
  int format(char* out,size_t size) const {
    return std::snprintf(out,size,"FLOWVEL,timestamp_us=%lu,sequence=%lu,velocity_valid=%d,reason=%s,calibration_valid=%d,timing_valid=%d,rotation_comp_valid=%d,dt_s=%.7g,height_m=%.7g,height_valid=%d,height_source=%s,raw_x=%.7g,raw_y=%.7g,bias_x=%.7g,bias_y=%.7g,corrected_x=%.7g,corrected_y=%.7g,mapped_lateral=%.7g,mapped_longitudinal=%.7g,rotational_x=%.7g,rotational_y=%.7g,translational_x=%.7g,translational_y=%.7g,gyro_roll_rad_s=%.7g,gyro_pitch_rad_s=%.7g,delta_roll_rad=%.7g,delta_pitch_rad=%.7g,gyro_dt_s=%.7g,velocity_lateral_mps=%.7g,velocity_longitudinal_mps=%.7g\n",
      (unsigned long)timestampUs,(unsigned long)sequence,int(valid),reason,int(calibrated),int(timingValid),int(rotationValid),double(dt),double(height),int(heightValid),heightSource==1?"OVERRIDE":heightSource==2?"FUSED_BARO_IMU":heightSource==3?"FILTERED_BARO_FALLBACK":heightSource==4?"TOF":"INVALID",double(rawX),double(rawY),double(biasX),double(biasY),double(correctedX),double(correctedY),double(mappedX),double(mappedY),double(rotX),double(rotY),double(translationX),double(translationY),double(gyroRoll),double(gyroPitch),double(deltaRoll),double(deltaPitch),double(gyroDt),double(lateral),double(longitudinal));
  }
};
// One axis, output degrees; updates only on a new accepted FLOW measurement.
class FlowVelocityPi {
public:
  float p=0,i=0,output=0,unclamped=0,error=0;
  enum ResetKind : uint8_t { EXPLICIT, DENIED, NONFINITE, DT, GAIN, ACTIVATION };
  uint32_t resets=0; ResetKind lastReset=EXPLICIT;
  bool active=false;
  void reset(uint32_t sequence=0, ResetKind why=EXPLICIT) {++resets;lastReset=why;p=i=output=unclamped=error=0;active=false;_sequence=sequence;}
  void update(float velocity,float dt,uint32_t sequence,float kp,float ki,float iLimit,float limit,bool allowed,float target=0) {
    if(!allowed || !std::isfinite(velocity)||!std::isfinite(dt)||!std::isfinite(kp)||!std::isfinite(ki)||!std::isfinite(iLimit)||!std::isfinite(limit)||!std::isfinite(i)||!std::isfinite(output)||!std::isfinite(target)||dt<0.005f||dt>0.12f||limit<=0||(kp==0&&ki==0)) {reset(sequence,!allowed?DENIED:(!std::isfinite(velocity)||!std::isfinite(dt)||!std::isfinite(kp)||!std::isfinite(ki)||!std::isfinite(iLimit)||!std::isfinite(limit)||!std::isfinite(i)||!std::isfinite(output)||!std::isfinite(target))?NONFINITE:(dt<0.005f||dt>0.12f)?DT:GAIN);return;}
    if(!active){reset(sequence,ACTIVATION);active=true;return;} // activation frame is zero; wait for a subsequent measurement
    if(sequence==_sequence)return;
    _sequence=sequence;error=target==0?-velocity:target-velocity;p=kp*error;
    if(ki==0)i=0; // P-only cannot retain an earlier integral contribution.
    const float candidate=fmaxf(-iLimit,fminf(iLimit,i+ki*error*dt));
    const float sum=p+candidate;
    if(!((sum>limit&&candidate>i)||(sum<-limit&&candidate<i)))i=candidate;
    unclamped=p+i;output=fmaxf(-limit,fminf(limit,unclamped));active=true;
  }
private: uint32_t _sequence=0;
};
}
