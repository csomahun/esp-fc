#pragma once
#include "Hover.h"
#include <cstdio>
namespace Espfc {
inline const char* tofErrorName(TofError e) {
  switch(e){case TofError::NONE:return "none";case TofError::DISABLED_SENSOR:return "disabled";case TofError::NOT_INITIALIZED:return "not_initialized_reboot_required";
    case TofError::BUS:return "bus_error_reboot_required";case TofError::TIMEOUT:return "measurement_timeout";case TofError::RANGE_STATUS:return "range_status";
    case TofError::RANGE:return "range_bounds";case TofError::IMU:return "imu_invalid";case TofError::TILT:return "tilt";case TofError::STALE:return "stale";}
  return "unknown";
}
inline void formatTof(char* b,size_t n,const HoverInput& in,uint32_t now) {
  const auto& t=in.tof;
  std::snprintf(b,n,"enabled=%d initialized=%d sensor_present=%d address=0x29 distance_mm=%u distance_m=%.6g vertical_height_m=%.6g filtered_height_m=%.6g valid=%d age_ms=%lu rate_hz=%.6g\n"
    "vertical_velocity_mps=%.6g vertical_velocity_valid=%d roll_rad=%.6g pitch_rad=%.6g tilt_factor=%.6g range_status=%u invalid_count=%lu timeout_count=%lu last_error=%s\n"
    "transaction_us=%lu max_transaction_us=%lu average_transaction_us=%.3f transactions=%lu target_period_ms=40 measurement_budget_us=33000\n",
    int(in.config.tofEnable),int(t.initialized),int(t.present),unsigned(t.distanceMm),double(t.distance),double(t.vertical),double(t.filtered),int(t.fresh(now)),
    (unsigned long)(t.sequence?uint32_t(now-t.timestampUs)/1000:UINT32_MAX),double(t.rateHz),double(t.velocity),int(t.velocityValid&&t.fresh(now)),double(t.roll),double(t.pitch),double(t.tiltFactor),unsigned(t.rangeStatus),
    (unsigned long)t.invalidCount,(unsigned long)t.timeoutCount,tofErrorName(t.valid&&!t.fresh(now)?TofError::STALE:t.error),
    (unsigned long)t.transactionUs,(unsigned long)t.maxTransactionUs,t.transactions?double(t.transactionTotalUs)/t.transactions:0.,(unsigned long)t.transactions);
}
inline void formatAlt(char* b,size_t n,const AltState& a,uint32_t now) {
  std::snprintf(b,n,"enabled=%d active=%d eligible=%d reason=%s snapshot_age_us=%lu target_height_m=%.6g measured_height_m=%.6g height_error_m=%.6g\n"
    "vertical_velocity_mps=%.6g target_velocity_mps=%.6g p=%.6g i=%.6g throttle_correction=%.6g correction_limit=%.6g pilot_override=%d\n"
    "throttle_input=%.6g throttle_baseline=%.6g throttle_delta=%.6g stick_deadband=%.6g baseline_valid=%d recapture_pending=%d recapture_elapsed_ms=%lu units=normalized_throttle_minus1_plus1\n",
    int(a.enabled),int(a.active),int(a.eligible),a.reason,(unsigned long)(now-a.timestampUs),double(a.target),double(a.height),double(a.error),double(a.velocity),double(a.targetVelocity),double(a.p),double(a.i),double(a.correction),double(a.limit),int(a.pilotOverride),double(a.throttleInput),double(a.throttleBaseline),double(a.throttleDelta),double(a.stickDeadband),int(a.baselineValid),int(a.recapturePending),(unsigned long)a.recaptureElapsedMs);
}
}
