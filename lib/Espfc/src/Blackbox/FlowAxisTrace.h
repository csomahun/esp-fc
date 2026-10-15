#pragma once
#include "Blackbox/FlowHoldDebug.h"
namespace Espfc { namespace Blackbox {
struct FlowAxisTrace {
  static void encode(const FlowHoldTelemetry& t,bool calibration,int16_t* d){
    const auto& v=t.velocity;
    if(calibration){const float values[]={v.rawX,v.rawY,v.correctedX,v.correctedY,v.rotX,v.rotY,v.translationX,v.translationY};
      for(unsigned i=0;i<8;++i){d[i]=FlowLog::q(values[i],1);}
      return;}
    d[0]=FlowLog::q(v.translationX,1);d[1]=FlowLog::q(v.translationY,1);
    d[2]=FlowLog::q(v.lateral,1000);d[3]=FlowLog::q(v.longitudinal,1000);
    d[4]=FlowLog::q(v.deltaRoll,10000);d[5]=FlowLog::q(v.deltaPitch,10000);d[6]=FlowLog::q(v.height,1000);
    unsigned reason=FlowHoldDebug::reason(v.reason);if(reason>63)reason=63;
    d[7]=int(v.valid)|(int(v.rotationValid)<<1)|(int(v.heightValid)<<2)|(int(v.timingValid)<<3)|
      (int(v.gyroTimingValid)<<4)|(int(v.calibrated)<<5)|(int(t.newFrame)<<6)|(reason<<7);
  }
  static void format(char* out,size_t n,const FlowHoldTelemetry& t,uint32_t now){
    const auto& v=t.velocity;const auto& c=t.velocitySettings;
    v.format(out,n);size_t used=strlen(out);if(used>=n)return;
    std::snprintf(out+used,n-used,
      "FLOWAXIS snapshot_us=%lu snapshot_age_ms=%lu mode=%s filtered_x=%.7g filtered_y=%.7g filtered_units=%s "
      "scale_x_rad_per_count=%.7g scale_y_rad_per_count=%.7g scale_valid=%d frame_dt_ms=%.7g "
      "height_timestamp_us=%lu height_age_at_flow_ms=%.7g height_source_changes=%lu "
      "flow_interval_start_us=%lu flow_interval_end_us=%lu gyro_coverage_start_us=%lu gyro_coverage_end_us=%lu gyro_coverage_duration_us=%lu gyro_tail_extrapolation_us=%lu gyro_flow_time_error_us=%ld gyro_coverage_valid=%d "
      "velocity_right_mps=%.7g velocity_forward_mps=%.7g target_velocity_right=0 target_velocity_forward=0 velocity_error_right=%.7g velocity_error_forward=%.7g "
      "p_right=%.7g i_right=%.7g p_forward=%.7g i_forward=%.7g "
      "roll_requested_correction_deg=%.7g roll_applied_correction_deg=%.7g pitch_requested_correction_deg=%.7g pitch_applied_correction_deg=%.7g "
      "roll_limit_deg=%.7g pitch_limit_deg=%.7g roll_saturated=%d pitch_saturated=%d "
      "x_valid=%d y_valid=%d x_rejection_reason=%s y_rejection_reason=%s estimator_reason=%s "
      "rot_x_roll=%.7g rot_x_pitch=%.7g rot_y_roll=%.7g rot_y_pitch=%.7g "
      "confidence_x=%.3g confidence_y=%.3g confidence_kind=eligibility_only_not_optical_quality\n",
      (unsigned long)t.timestampUs,(unsigned long)(uint32_t(now-t.timestampUs)/1000),t.controlMode?"VELOCITY_PI":"DIRECT",
      double(t.controlMode?v.lateral:t.filteredX),double(t.controlMode?v.longitudinal:t.filteredY),t.controlMode?"body_mps":"mapped_sensor_counts_per_frame",
      double(c.scaleX),double(c.scaleY),int(c.scaleX>0&&c.scaleY>0),double(v.dt*1000),
      (unsigned long)v.heightTimestampUs,double(v.heightAgeUs*.001f),(unsigned long)v.sourceChanges,
      (unsigned long)v.intervalStartUs,(unsigned long)v.timestampUs,(unsigned long)v.intervalStartUs,(unsigned long)(v.intervalStartUs+v.gyroCoveredUs),
      (unsigned long)v.gyroCoveredUs,(unsigned long)v.gyroTailUs,(long)(int32_t(v.gyroCoveredUs)-int32_t(v.timestampUs-v.intervalStartUs)),int(v.gyroTimingValid),
      double(v.lateral),double(v.longitudinal),double(-v.lateral),double(-v.longitudinal),double(t.velocityPX),double(t.velocityIX),double(t.velocityPY),double(t.velocityIY),
      double(t.unclamped),double(t.appliedRoll),double(t.pitchUnclamped),double(t.appliedPitch),double(t.maxRoll),double(t.maxPitch),
      int(t.active&&t.unclamped!=t.correction),int(t.pitchActive&&t.pitchUnclamped!=t.pitchCorrection),int(v.valid),int(v.valid),t.reason,t.pitchReason,v.reason,
      double(c.rotXRoll),double(c.rotXPitch),double(c.rotYRoll),double(c.rotYPitch),double(v.valid?1:0),double(v.valid?1:0));
  }
};
}}
