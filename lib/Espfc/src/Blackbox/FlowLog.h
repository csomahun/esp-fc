#pragma once
#include "Control/FlowHold.h"
namespace Espfc { namespace Blackbox {
struct FlowLog {
  enum Mode {NONE=0,PITCH=1,LATERAL=2,PI_TERMS=3,HEIGHT=4,ROTATION=5,HEIGHT_ESTIMATOR=6};
  static int16_t q(float value,float scale=1) {
    if(!std::isfinite(value))return 0;
    return int16_t(lrintf(fmaxf(-32768,fminf(32767,value*scale))));
  }
  static uint16_t flags(const FlowHoldTelemetry& t,bool pitch) {
    const auto& v=t.velocity;
    const bool active=pitch?t.pitchActive:t.active;
    const bool centered=pitch?t.pitchInside:t.inside;
    const bool saturated=pitch?(fabsf(t.pitchUnclamped)>t.maxPitch):(fabsf(t.unclamped)>t.maxRoll);
    const uint32_t age=t.flowAgeMs>255?255:t.flowAgeMs;
    return (age<<8)|uint16_t(t.flowValid)|(uint16_t(t.calibrated)<<1)|(uint16_t(v.valid)<<2)|
      (uint16_t(v.rotationValid)<<3)|(uint16_t(v.heightValid)<<4)|(uint16_t(active)<<5)|(uint16_t(saturated)<<6)|(uint16_t(!centered)<<7);
  }
  static uint16_t persistenceFlags(const FlowHoldTelemetry& t,bool pitch) {
    const uint32_t age10=t.cachedVelocityAgeMs/10>15?15:t.cachedVelocityAgeMs/10;
    return (flags(t,pitch)&255)|(uint16_t(t.newVelocitySampleValid)<<8)|(uint16_t(t.cachedVelocityValid)<<9)|
      (uint16_t(t.velocityValidForControl)<<10)|(uint16_t(t.correctionHeld)<<11)|(age10<<12);
  }
  static const char* mapping(int mode) {
    switch(mode) {
      case HEIGHT_ESTIMATOR:return "0=raw_height_mm 1=filtered_height_mm 2=fused_height_mm 3=vertical_velocity_mm_s 4=vertical_accel_mm_s2 5=source_valid_baro_airborne_armed_flags 6=longitudinal_mm_s 7=pitch_correction_millideg";
      case PITCH:return "0=source_raw_counts 1=source_bias_counts 2=source_rotation_counts 3=longitudinal_mm_s 4=pitch_correction_millideg 5=base_pitch_centideg 6=measured_pitch_centideg 7=raw_flags_low8_new8_cache9_control10_held11_cache_age_10ms_high4";
      case LATERAL:return "0=source_raw_counts 1=source_bias_counts 2=source_rotation_counts 3=lateral_mm_s 4=roll_correction_millideg 5=base_roll_centideg 6=measured_roll_centideg 7=raw_flags_low8_new8_cache9_control10_held11_cache_age_10ms_high4";
      case PI_TERMS:return "0=roll_P_millideg 1=roll_I_millideg 2=pitch_P_millideg 3=pitch_I_millideg 4=roll_output_x1000 5=pitch_output_x1000 6=flags_age_roll 7=flags_age_pitch";
      case HEIGHT:return "0=height_cm 1=flow_dt_0.1ms 2=raw_lateral_mm_s 3=raw_longitudinal_mm_s 4=height_source 5=gyro_dt_0.1ms 6=gyro_timing_valid 7=flags_age";
      case ROTATION:return "0=raw_x 1=raw_y 2=corrected_x 3=corrected_y 4=delta_roll_0.1mrad 5=delta_pitch_0.1mrad 6=flow_dt_0.1ms 7=flags_age";
      default:return "no FLOW debug mapping selected";
    }
  }
  static void fill(int mode,const FlowHoldTelemetry& t,float roll,float pitch,float rollOutput,float pitchOutput,int16_t (&out)[8]) {
    const auto& v=t.velocity;
    for(auto& x:out)x=0;
    if(mode==HEIGHT_ESTIMATOR) {
      const auto& h=t.height;
      out[0]=q(h.raw,1000);out[1]=q(h.filtered,1000);out[2]=q(h.height,1000);out[3]=q(h.velocity,1000);out[4]=q(h.accelFiltered,1000);
      out[5]=int16_t(h.source|(int(h.valid)<<2)|(int(h.baroValid)<<3)|(int(t.airborne)<<4)|(int(t.armed)<<5));
      out[6]=q(v.longitudinal,1000);out[7]=q(t.pitchCorrection,1000);
    } else if(mode==PITCH||mode==LATERAL) {
      const bool p=mode==PITCH;
      const bool sourceY=p?!t.swapXY:bool(t.swapXY);
      out[0]=q(sourceY?t.rawY:t.rawX);out[1]=q(sourceY?t.biasY:t.biasX);out[2]=q(sourceY?v.rotY:v.rotX);
      out[3]=q(t.velocityValidForControl?(p?t.cachedLongitudinal:t.cachedLateral):(p?v.longitudinal:v.lateral),1000);out[4]=q(p?t.pitchCorrection:t.correction,1000);
      out[5]=q(p?t.basePitch:t.baseRoll,100);out[6]=q(p?pitch:roll,100);out[7]=int16_t(persistenceFlags(t,p));
    } else if(mode==PI_TERMS) {
      out[0]=q(t.velocityPX,1000);out[1]=q(t.velocityIX,1000);out[2]=q(t.velocityPY,1000);out[3]=q(t.velocityIY,1000);
      out[4]=q(rollOutput,1000);out[5]=q(pitchOutput,1000);out[6]=int16_t(flags(t,false));out[7]=int16_t(flags(t,true));
    } else if(mode==HEIGHT) {
      out[0]=q(v.height,100);out[1]=q(v.dt,10000);out[2]=q(v.lateralRaw,1000);out[3]=q(v.longitudinalRaw,1000);
      out[4]=v.heightSource;out[5]=q(v.gyroDt,10000);out[6]=v.gyroTimingValid;out[7]=int16_t(flags(t,true));
    } else if(mode==ROTATION) {
      out[0]=q(t.rawX);out[1]=q(t.rawY);out[2]=q(t.correctedX);out[3]=q(t.correctedY);
      out[4]=q(v.deltaRoll,10000);out[5]=q(v.deltaPitch,10000);out[6]=q(v.dt,10000);out[7]=int16_t(flags(t,true));
    }
  }
};
struct FlowLogStatus {bool ready=false,debugFieldsEnabled=false;uint32_t rateHz=0,droppedBytes=0,queuedBytes=0;int mode=0,device=0;};
}}
