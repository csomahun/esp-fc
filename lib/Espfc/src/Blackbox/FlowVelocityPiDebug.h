#pragma once
#include "Blackbox/FlowHoldDebug.h"
#include "Control/Hover.h"
namespace Espfc { namespace Blackbox {
struct FlowVelocityPiDebug {
  static bool fresh(const FlowHoldTelemetry& t){return (t.eligibility&(1u<<3))&&uint32_t(t.timestampUs-t.velocity.timestampUs)<std::min(120000u,t.velocityTimeoutUs);}
  static bool valid(const FlowHoldTelemetry& t){return t.velocity.valid&&t.flowValid&&fresh(t);}
  static bool rollLimited(const FlowHoldTelemetry& t){return t.controlMode!=0&&t.active&&t.unclamped!=t.correction;}
  static bool pitchLimited(const FlowHoldTelemetry& t){return t.controlMode!=0&&t.pitchActive&&t.pitchUnclamped!=t.pitchCorrection;}
  static bool iLimited(float i,float limit){return limit>0&&std::fabs(i)>=limit;}
  static int normalizedI(float i,float limit){return limit>0?int(std::lround(std::max(-1.f,std::min(1.f,i/limit))*127)):0;}
  static uint8_t reason(const char* s){
    if(s&&!strcmp(s,"gyro_coverage_invalid"))return 33;
    if(s&&!strcmp(s,"not_velocity_pi"))return 34;
    return uint8_t(FlowHoldDebug::reason(s));
  }
  static void encode(const FlowHoldTelemetry& t,int16_t* out) {
    const auto& v=t.velocity;const bool pi=t.controlMode!=0;
    out[0]=FlowLog::q(v.lateral,1000);out[1]=FlowLog::q(v.longitudinal,1000);
    // Fixed zero target, even while disabled. Actual processed errors are in CLI.
    out[2]=FlowLog::q(-v.lateral,1000);out[3]=FlowLog::q(-v.longitudinal,1000);
    out[4]=FlowLog::q(pi?t.appliedRoll:0,1000);out[5]=FlowLog::q(pi?t.appliedPitch:0,1000);
    uint16_t flags=uint16_t(valid(t)) | (uint16_t(fresh(t))<<1) | (uint16_t(v.heightValid)<<2) |
      (uint16_t(v.timingValid)<<3)|(uint16_t(v.gyroTimingValid)<<4)|(uint16_t(v.rotationValid)<<5)|
      (uint16_t(t.calibrated&&v.calibrated)<<6)|(uint16_t(!fresh(t))<<7)|
      (uint16_t(!t.inside)<<8)|(uint16_t(!t.pitchInside)<<9)|(uint16_t(rollLimited(t))<<10)|
      (uint16_t(pitchLimited(t))<<11)|(uint16_t(pi&&iLimited(t.velocityIX,t.velocitySettings.iLimitX))<<12)|
      (uint16_t(pi&&iLimited(t.velocityIY,t.velocitySettings.iLimitY))<<13)|
      (uint16_t(pi&&t.actualAngle&&(t.active||t.pitchActive))<<14);
    const bool reasons=!pi||!valid(t)||strcmp(t.reason,"none")||strcmp(t.pitchReason,"none");
    if(reasons){
      flags|=0x8000;
      const char* vr=!fresh(t)?"flow_stale":v.reason;
      const char* cr=!pi?"not_velocity_pi":strcmp(t.reason,"none")?t.reason:t.pitchReason;
      out[6]=int16_t((uint16_t(reason(vr))<<8)|reason(cr));
    }else out[6]=int16_t((uint16_t(uint8_t(normalizedI(t.velocityIX,t.velocitySettings.iLimitX)))<<8)|uint8_t(normalizedI(t.velocityIY,t.velocitySettings.iLimitY)));
    out[7]=int16_t(flags);
  }
  template<class StreamT> static void status(StreamT& s,char* b,size_t n,const FlowHoldTelemetry& t,const HoverSettings& tof,uint32_t now) {
    const auto& v=t.velocity;const auto& c=t.velocitySettings;
    if(t.controlMode==2)s.print("FLOW_PI units=rad_per_s height_required=0 position_hold_supported=0 retained_limit_us=120000 shared_gains_mode_specific=1\n");
    std::snprintf(b,n,"flow_hold_control_mode=%s flow_hold_enable=%d velocity_pi_active=%d snapshot_age_us=%lu snapshot_stale=%d\n",
      t.controlMode==2?"FLOW_PI":t.controlMode==1?"VELOCITY_PI":"DIRECT",int(t.enabled),int(t.controlMode!=0&&t.actualAngle&&(t.active||t.pitchActive)),(unsigned long)(now-t.timestampUs),int(uint32_t(now-t.timestampUs)>=50000));s.print(b);
    std::snprintf(b,n,(t.controlMode==2?"right_rad_s=%.7g forward_rad_s=%.7g translation_x=%.7g translation_y=%.7g rotation_x=%.7g rotation_y=%.7g height_m=%.7g height_source=%u dt_s=%.7g flow_age_ms=%lu gyro_covered_us=%lu gyro_tail_us=%lu bias_x=%.7g bias_y=%.7g sample_scale_x=%.7g sample_scale_y=%.7g\n":"right_mps=%.7g forward_mps=%.7g translation_x=%.7g translation_y=%.7g rotation_x=%.7g rotation_y=%.7g height_m=%.7g height_source=%u dt_s=%.7g flow_age_ms=%lu gyro_covered_us=%lu gyro_tail_us=%lu bias_x=%.7g bias_y=%.7g sample_scale_x=%.7g sample_scale_y=%.7g\n"),
      double(v.lateral),double(v.longitudinal),double(v.translationX),double(v.translationY),double(v.rotX),double(v.rotY),double(v.height),unsigned(v.heightSource),double(v.dt),(unsigned long)t.flowAgeMs,(unsigned long)v.gyroCoveredUs,(unsigned long)v.gyroTailUs,double(v.biasX),double(v.biasY),double(v.scaleX),double(v.scaleY));s.print(b);
    std::snprintf(b,n,"velocity_valid=%d frame_velocity_valid=%d rotation_valid=%d height_valid=%d timing_valid=%d gyro_coverage_valid=%d bias_calibrated=%d fresh_flow=%d stale_flow=%d flow_valid=%d imu_valid=%d estimator_reason=%s roll_reason=%s pitch_reason=%s airborne=%d airborne_reason=%s\n",
      int(valid(t)),int(v.valid),int(v.rotationValid),int(v.heightValid),int(v.timingValid),int(v.gyroTimingValid),int(t.calibrated&&v.calibrated),int(fresh(t)),int(!fresh(t)),int(t.flowValid),int(t.imuValid),v.reason,t.reason,t.pitchReason,int(t.airborne),t.airborneReason);s.print(b);
    if(!fresh(t))s.print("invalid_reason=stale_flow\n");
    if(!v.heightValid)s.print("invalid_reason=height_invalid\n");
    if(!v.timingValid)s.print("invalid_reason=timing_invalid\n");
    if(!v.gyroTimingValid)s.print("invalid_reason=gyro_coverage_invalid\n");
    if(!v.rotationValid)s.print(c.rotEnable?"invalid_reason=rotation_invalid\n":"rotation_reason=compensation_disabled\n");
    if(!t.calibrated||!v.calibrated)s.print("invalid_reason=bias_uncalibrated\n");
    if(!t.flowValid)s.print("invalid_reason=flow_invalid\n");
    if(!t.imuValid)s.print("invalid_reason=imu_invalid\n");
    std::snprintf(b,n,"target_right=%.7g target_forward=%.7g error_right=%.7g error_forward=%.7g processed_error_right=%.7g processed_error_forward=%.7g roll_P=%.7g roll_I=%.7g pitch_P=%.7g pitch_I=%.7g roll_integrator=%.7g pitch_integrator=%.7g unclamped_roll=%.7g unclamped_pitch=%.7g requested_roll=%.7g requested_pitch=%.7g applied_roll=%.7g applied_pitch=%.7g\n",
      double(t.targetRightVelocity),double(t.targetForwardVelocity),double(t.targetRightVelocity==0?-v.lateral:t.targetRightVelocity-v.lateral),double(t.targetForwardVelocity==0?-v.longitudinal:t.targetForwardVelocity-v.longitudinal),double(t.errorX),double(t.errorY),double(t.velocityPX),double(t.velocityIX),double(t.velocityPY),double(t.velocityIY),double(t.velocityIX),double(t.velocityIY),double(t.unclamped),double(t.pitchUnclamped),double(t.correction),double(t.pitchCorrection),double(t.appliedRoll),double(t.appliedPitch));s.print(b);
    std::snprintf(b,n,"roll_output_saturated=%d pitch_output_saturated=%d roll_I_limited=%d pitch_I_limited=%d roll_pilot_override=%d pitch_pilot_override=%d\n",
      int(rollLimited(t)),int(pitchLimited(t)),int(t.controlMode!=0&&iLimited(t.velocityIX,c.iLimitX)),int(t.controlMode!=0&&iLimited(t.velocityIY,c.iLimitY)),int(!t.inside),int(!t.pitchInside));s.print(b);
    std::snprintf(b,n,"kp_x=%.7g ki_x=%.7g kp_y=%.7g ki_y=%.7g i_limit_x_deg=%.7g i_limit_y_deg=%.7g max_roll_deg=%.7g max_pitch_deg=%.7g stick_deadband=%.7g sample_timeout_us=%lu scale_x=%.7g scale_y=%.7g min_height_m=%.7g max_height_m=%.7g lpf_hz=%.7g max_speed_mps=%.7g rot_enable=%d\n",
      double(c.kpX),double(c.kiX),double(c.kpY),double(c.kiY),double(c.iLimitX),double(c.iLimitY),double(c.maxRoll),double(c.maxPitch),double(t.velocityStickDeadband),(unsigned long)t.velocityTimeoutUs,double(c.scaleX),double(c.scaleY),double(c.minHeight),double(c.maxHeight),double(c.lpfHz),double(c.maxSpeed),int(c.rotEnable));s.print(b);
    std::snprintf(b,n,"current_tof_min_height_m=%.7g current_tof_max_height_m=%.7g current_tof_max_tilt_deg=%.7g tof_timeout_us=150000 units=velocity_mps_PI_degrees status_values_at_snapshot applied_is_ANGLE_offset_not_motor_attitude\n",double(tof.minHeight),double(tof.maxHeight),double(tof.maxTilt));s.print(b);
    std::snprintf(b,n,"delta_yaw_rad=%.9g yaw_timing_valid=%d rotational_x_roll_pitch=%.9g rotational_y_roll_pitch=%.9g rotational_x_yaw=%.9g rotational_y_yaw=%.9g rotational_x_total=%.9g rotational_y_total=%.9g translation_x=%.9g translation_y=%.9g\n",double(v.deltaYaw),int(v.yawTimingValid),double(v.rotX-v.rotYawX),double(v.rotY-v.rotYawY),double(v.rotYawX),double(v.rotYawY),double(v.rotX),double(v.rotY),double(v.translationX),double(v.translationY));s.print(b);
    if(t.controlMode==0)s.print("PI_state=inactive_DIRECT; requested/applied_angle_fields_above_describe_DIRECT\n");
  }
};
}}
