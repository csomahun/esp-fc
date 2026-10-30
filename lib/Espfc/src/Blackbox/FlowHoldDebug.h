#pragma once
#include "Blackbox/FlowLog.h"

namespace Espfc { namespace Blackbox {
// Diagnostic codes only. Never used to gate control. Append, do not reorder.
struct FlowHoldDebug {
  int16_t fields[8] = {};
  uint32_t timestampUs = 0;
  static int16_t reason(const char* value) {
    static const char* const names[] = {
      "none", "disabled", "disarmed", "not_angle", "receiver_failsafe",
      "low_throttle", "source_stale", "imu_invalid", "bias_uncalibrated",
      "flow_invalid", "flow_stale", "pilot_override", "zero_gain_or_limit",
      "starting", "waiting_new_flow", "velocity_invalid", "velocity_timing_invalid",
      "rotation_invalid", "waiting_velocity_or_gain", "height_invalid",
      "below_deactivate_height", "below_activate_height", "activation_dwell",
      "not_ready", "stale_or_calibration", "height_or_imu_invalid", "scale_unconfigured",
      "flow_timing", "attitude_or_yaw", "rotation_unconfigured_or_timing",
      "rotation_spike", "velocity_outlier", "priming"
    };
    if(value) for(unsigned i=0;i<sizeof(names)/sizeof(*names);++i)
      if(!strcmp(value,names[i])) return i;
    return 255;
  }
  void capture(const FlowHoldTelemetry& t, bool angle, float appliedRoll, float appliedPitch) {
    timestampUs=t.timestampUs;
    // Version 2 layout: mapped controller inputs, not raw UART axes.
    const bool pi=t.controlMode!=0;
    fields[0]=FlowLog::q(pi?t.velocity.lateral:(t.swapXY?t.filteredY:t.filteredX),pi?1000:1);
    fields[1]=FlowLog::q(pi?t.velocity.longitudinal:(t.swapXY?t.filteredX:t.filteredY),pi?1000:1);
    fields[2]=FlowLog::q(appliedRoll,1000);fields[3]=FlowLog::q(appliedPitch,1000);
    fields[4]=int16_t(t.flowAgeMs>32767?32767:t.flowAgeMs);
    fields[5]=int16_t(t.eligibility);
    // Active/initialization flags are separate from eligibility.
    fields[6]=int16_t(int(angle&&t.active)|(int(angle&&t.pitchActive)<<1)|(int(pi)<<2)|
      (int(t.newFrame)<<3)|(int(t.diagnostics.autoZero)<<4)|
      ((t.diagnostics.calibrationState&3)<<5)|(1<<7)|
      (int(t.velocity.valid)<<8)|(int(t.velocity.timingValid)<<9)|
      (int(t.velocity.gyroTimingValid)<<10)|(int(t.velocity.rotationValid)<<11)|
      (int(t.airborne)<<12));
    const unsigned rr=reason(t.reason), pr=reason(t.pitchReason);
    fields[7]=int16_t(int(t.unclamped!=t.correction && t.active)|
      (int(t.pitchUnclamped!=t.pitchCorrection && t.pitchActive)<<1)|
      (int(!std::isfinite(appliedRoll)||!std::isfinite(appliedPitch))<<2)|
      ((rr==255?63:rr)<<3)|((pr==255?63:pr)<<9));
  }
};
}}
