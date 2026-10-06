#pragma once

#include "Filter.h"
#include "HeightSettings.h"
#include "Control/FlowVelocity.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace Espfc {

// Only user settings belong in EEPROM; no calibration or controller state.
struct FlowHoldSettings
{
  int32_t enable = 0, timeoutMs = 120;
  float kp = 0, deadband = 0, lpfHz = 3, maxRoll = 1, stickDeadband = 0.05f;
  float kpY = 0, deadbandY = 0, lpfHzY = 3, maxPitch = 1;
  int32_t swapXY = 0, invertX = 0, invertY = 0;
  bool valid() const
  {
    const auto range = [](float v, float lo, float hi) { return std::isfinite(v) && v>=lo && v<=hi; };
    return (enable==0 || enable==1) && timeoutMs>=20 && timeoutMs<=150 &&
      range(kp,0,1) && range(kpY,0,1) && range(deadband,0,32768) && range(deadbandY,0,32768) &&
      range(lpfHz,0.1f,10) && range(lpfHzY,0.1f,10) && range(maxRoll,0,5) && range(maxPitch,0,5) &&
      range(stickDeadband,0,0.2f) && (swapXY==0 || swapXY==1) &&
      (invertX==0 || invertX==1) && (invertY==0 || invertY==1);
  }
};

// Serial-task working copy. The revision is deliberately not persisted.
struct FlowHoldConfig: FlowHoldSettings
{
  FlowVelocitySettings velocity;
  HeightSettings heightSettings;
  float heightFallback=.30f,zeroMaxStddev=0,yawMaxRateDps=28.64789f;
  uint32_t revision = 0;
  bool set(const char * name, float v)
  {
    if(!std::isfinite(v)) return false;
    if(!strcmp(name, "flow_hold_enable")) { if(v != 0 && v != 1) return false; enable = int32_t(v); }
    else if(!strcmp(name, "flow_hold_sample_timeout_ms")) { if(v < 20 || v > 150 || floorf(v) != v) return false; timeoutMs = int32_t(v); }
    else if(!strcmp(name, "flow_hold_kp_x")) { if(v < 0 || v > 1) return false; kp = v; }
    else if(!strcmp(name, "flow_hold_deadband_x")) { if(v < 0 || v > 32768) return false; deadband = v; }
    else if(!strcmp(name, "flow_hold_lpf_hz") || !strcmp(name, "flow_hold_lpf_hz_x")) { if(v < 0.1f || v > 10) return false; lpfHz = v; }
    else if(!strcmp(name, "flow_hold_kp_y")) { if(v < 0 || v > 1) return false; kpY = v; }
    else if(!strcmp(name, "flow_hold_deadband_y")) { if(v < 0 || v > 32768) return false; deadbandY = v; }
    else if(!strcmp(name, "flow_hold_lpf_hz_y")) { if(v < 0.1f || v > 10) return false; lpfHzY = v; }
    else if(!strcmp(name, "flow_hold_max_pitch_deg")) { if(v < 0 || v > 5) return false; maxPitch = v; }
    else if(!strcmp(name, "flow_hold_swap_xy")) { if(v != 0 && v != 1) return false; swapXY = int32_t(v); }
    else if(!strcmp(name, "flow_hold_invert_x")) { if(v != 0 && v != 1) return false; invertX = int32_t(v); }
    else if(!strcmp(name, "flow_hold_invert_y")) { if(v != 0 && v != 1) return false; invertY = int32_t(v); }
    else if(!strcmp(name, "flow_hold_max_roll_deg")) { if(v < 0 || v > 5) return false; maxRoll = v; }
    else if(!strcmp(name, "flow_hold_stick_deadband")) { if(v < 0 || v > 0.2f) return false; stickDeadband = v; }
    else if(!strcmp(name,"flow_height_fallback_m")) {if(v<.05f||v>1.f)return false;heightFallback=v;}
    else if(!strcmp(name,"flow_zero_max_stddev")) {if(v<0||v>32768)return false;zeroMaxStddev=v;}
    else if(!strcmp(name,"flow_vel_yaw_max_dps")) {if(v<1||v>360)return false;yawMaxRateDps=v;}
    else if(!heightSettings.set(name,v)&&!velocity.set(name,v)) return false;
    ++revision;
    return true;
  }
};

// Coherent, nonblocking serial-task -> controller-task snapshot.
struct FlowHoldInput
{
  FlowHoldConfig config;
  FlowVelocitySample velocity;
  HeightTelemetry height;
  uint32_t publishedUs = 0, flowUs = 0, imuUs = 0, sequence = 0;
  float rawX = 0, biasX = 0;
  float rawY = 0, biasY = 0;
  bool flowValid = false, imuValid = false, calibrated = false;
};
struct FlowHoldGates
{
  bool airmode = false;
  bool armed = false, angleMode = false, receiver = false, throttle = false, attitude = false;
  float pilotRoll = 0, baseRollDeg = 0;
  float pilotPitch = 0, basePitchDeg = 0;
};
struct FlowHoldOffsets
{
  FlowHoldOffsets(float r = 0, float p = 0): roll(r), pitch(p) {}
  float roll, pitch;
};
struct FlowHoldTelemetry
{
  FlowVelocitySample velocity;
  HeightTelemetry height;
  bool airmodeActive=false, airborneGateBypassed=false, activationAllowed=false;
  bool airborne=false; const char* airborneReason="disarmed";
  bool newVelocitySampleValid=false,cachedVelocityValid=false,velocityValidForControl=false,correctionHeld=false;
  float cachedLateral=0,cachedLongitudinal=0;
  uint32_t cachedVelocityAgeMs=UINT32_MAX;
  bool calibrated=false; int32_t controlMode=0;
  float velocityPX=0, velocityIX=0, velocityPY=0, velocityIY=0;
  uint32_t timestampUs = 0, flowAgeMs = 0;
  bool enabled = false, active = false, flowValid = false, imuValid = false, armed = false, inside = false;
  const char * reason = "disabled";
  float rawX = 0, correctedX = 0, deadbandedX = 0, filteredX = 0, kp = 0;
  float unclamped = 0, correction = 0, maxRoll = 1, pilotRoll = 0, baseRoll = 0, finalRoll = 0;
  float rawY = 0, biasX = 0, biasY = 0, correctedY = 0, deadbandedY = 0, filteredY = 0, kpY = 0;
  float mappedLateral = 0, mappedLongitudinal = 0, pitchUnclamped = 0, pitchCorrection = 0;
  float maxPitch = 1, pilotPitch = 0, basePitch = 0, finalPitch = 0;
  float previewRoll = 0, previewPitch = 0;
  bool pitchActive = false, pitchInside = false, previewValid = false;
  const char * pitchReason = "disabled";
  const char * previewReason = "unavailable";
  int32_t swapXY = 0, invertX = 0, invertY = 0;
  int format(char * out, size_t size, uint32_t now) const
  {
    return std::snprintf(out, size,
      "FLOWHOLD,airmode_active=%d,normal_airborne_gate=%d,airborne_gate_bypassed=%d,flow_activation_allowed=%d,camera_height_used=%.7g,flow_roll_active=%d,flow_pitch_active=%d,control_mode=%s,velocity_valid=%d,P_lateral_deg=%.6g,I_lateral_deg=%.6g,P_longitudinal_deg=%.6g,I_longitudinal_deg=%.6g,timestamp_ms=%lu,snapshot_age_ms=%lu,enabled=%d,active=%d,reason_inactive=%s,flow_valid=%d,flow_age_ms=%lu,raw_x=%.6g,corrected_x=%.6g,deadbanded_x=%.6g,filtered_x=%.6g,kp_x=%.6g,unclamped_roll_correction_deg=%.6g,roll_correction_deg=%.6g,max_roll_deg=%.6g,pilot_roll_input=%.6g,pilot_roll_inside_deadband=%d,base_roll_setpoint_deg=%.6g,final_roll_setpoint_deg=%.6g,imu_valid=%d,armed=%d,"
      "raw_y=%.6g,bias_x=%.6g,bias_y=%.6g,corrected_y=%.6g,deadbanded_y=%.6g,filtered_y=%.6g,kp_y=%.6g,mapped_lateral=%.6g,mapped_longitudinal=%.6g,swap_xy=%d,invert_x=%d,invert_y=%d,"
      "unclamped_pitch_correction_deg=%.6g,pitch_correction_deg=%.6g,max_pitch_deg=%.6g,roll_active=%d,pitch_active=%d,pitch_reason=%s,roll_stick_centered=%d,pitch_stick_centered=%d,pilot_pitch_input=%.6g,base_pitch_setpoint_deg=%.6g,final_pitch_setpoint_deg=%.6g,preview_valid=%d,preview_reason=%s,preview_roll_deg=%.6g,preview_pitch_deg=%.6g\n",
      int(airmodeActive),int(airborne),int(airborneGateBypassed),int(activationAllowed),double(velocity.height),int(active),int(pitchActive),
      controlMode?"VELOCITY_PI":"DIRECT",int(velocity.valid),double(velocityPX),double(velocityIX),double(velocityPY),double(velocityIY),
      (unsigned long)(timestampUs/1000), (unsigned long)(uint32_t(now-timestampUs)/1000), int(enabled), int(active), reason, int(flowValid), (unsigned long)flowAgeMs,
      double(rawX), double(correctedX), double(deadbandedX), double(filteredX), double(kp), double(unclamped), double(correction), double(maxRoll), double(pilotRoll), int(inside), double(baseRoll), double(finalRoll), int(imuValid), int(armed),
      double(rawY), double(biasX), double(biasY), double(correctedY), double(deadbandedY), double(filteredY), double(kpY), double(mappedLateral), double(mappedLongitudinal), int(swapXY), int(invertX), int(invertY),
      double(pitchUnclamped), double(pitchCorrection), double(maxPitch), int(active), int(pitchActive), pitchReason, int(inside), int(pitchInside), double(pilotPitch), double(basePitch), double(finalPitch), int(previewValid), previewReason, double(previewRoll), double(previewPitch));
  }
};

// One sensor component; independent history for control and diagnostic preview.
class FlowHoldAxis
{
public:
  struct Result
  {
    float deadbanded = 0, filtered = 0, unclamped = 0, correction = 0;
    bool active = false;
    const char * reason = "disabled";
  };
  Result update(const FlowHoldInput& in, float signal, float bias, float kp,
                float deadband, float lpfHz, float limit, const char * reason, bool centered)
  {
    Result result;
    if(!reason && !centered) reason = "pilot_override";
    if(!reason && (kp == 0 || limit == 0)) reason = "zero_gain_or_limit";
    const bool changed = !_configured || in.config.revision != _revision || bias != _bias;
    _configured = true; _revision = in.config.revision; _bias = bias;
    if(reason || changed)
    {
      clear(in.sequence);
      result.reason = reason ? reason : "starting";
      return result;
    }
    result.deadbanded = copysignf(fmaxf(fabsf(signal)-deadband, 0.f), signal);
    if(in.sequence != _sequence)
    {
      _sequence = in.sequence;
      const uint32_t dtUs = in.flowUs - _lastUs;
      if(!_primed || !dtUs || dtUs >= uint32_t(in.config.timeoutMs)*1000u)
      { _filter.reset(); _primed = true; _ready = false; }
      else
      {
        _filter.init(1000000.f / dtUs, lpfHz);
        _filter.update(result.deadbanded);
        _ready = true;
      }
      _lastUs = in.flowUs;
    }
    result.filtered = _filter.v;
    result.active = _ready; result.reason = _ready ? "none" : "waiting_new_flow";
    result.unclamped = kp * result.filtered;
    result.correction = fmaxf(-limit, fminf(limit, result.unclamped));
    return result;
  }
private:
  void clear(uint32_t sequence) { _filter.reset(); _primed = _ready = false; _sequence = sequence; _lastUs = 0; }
  FilterStatePt1 _filter = {};
  bool _configured = false, _primed = false, _ready = false;
  uint32_t _sequence = 0, _lastUs = 0, _revision = 0;
  float _bias = 0;
};

// Controller-task owned. Only returned offsets enter the existing angle PID.
class FlowHold
{
public:
  FlowHoldTelemetry telemetry;
  FlowHoldOffsets update(const FlowHoldInput& in, const FlowHoldGates& g, uint32_t now)
  {
    const auto& c = in.config;
    telemetry = FlowHoldTelemetry();
    auto& t = telemetry;
    t.height=in.height;
    t.airmodeActive=g.airmode; t.airborneGateBypassed=g.airmode && c.velocity.mode==1;
    t.airborne=_airborne.update(in.height,c.heightSettings,g.armed,now);t.airborneReason=_airborne.reason;
    t.velocity=in.velocity; t.calibrated=in.calibrated; t.controlMode=c.velocity.mode;
    t.timestampUs = now; t.enabled = c.enable; t.flowAgeMs = uint32_t(now-in.flowUs)/1000;
    t.flowValid = in.flowValid; t.imuValid = in.imuValid && g.attitude && uint32_t(now-in.imuUs) < 50000;
    t.armed = g.armed; t.rawX = in.rawX; t.rawY = in.rawY; t.biasX = in.biasX; t.biasY = in.biasY;
    t.correctedX = preprocess(in.rawX-in.biasX); t.correctedY = preprocess(in.rawY-in.biasY);
    t.kp = c.kp; t.kpY = c.kpY; t.maxRoll = c.maxRoll; t.maxPitch = c.maxPitch;
    t.pilotRoll = g.pilotRoll; t.pilotPitch = g.pilotPitch;
    t.inside = centered(g.pilotRoll, c.stickDeadband); t.pitchInside = centered(g.pilotPitch, c.stickDeadband);
    t.baseRoll = g.baseRollDeg; t.basePitch = g.basePitchDeg;
    t.swapXY = c.swapXY; t.invertX = c.invertX; t.invertY = c.invertY;
    // Invert SENSOR axes first; then route X/Y to lateral/longitudinal.
    // Per-sensor gains/deadbands/LPFs follow the source through the swap.
    const float x = c.invertX ? -t.correctedX : t.correctedX;
    const float y = c.invertY ? -t.correctedY : t.correctedY;
    t.mappedLateral = c.swapXY ? y : x;
    t.mappedLongitudinal = c.swapXY ? x : y;
    const char * sensorReason = nullptr;
    if(uint32_t(now-in.publishedUs) >= 50000) sensorReason = "source_stale";
    else if(!t.imuValid) sensorReason = "imu_invalid";
    else if(!in.calibrated) sensorReason = "bias_uncalibrated";
    else if(!in.flowValid || !std::isfinite(x) || !std::isfinite(y)) sensorReason = "flow_invalid";
    else if(c.velocity.mode==1 ? uint32_t(now-in.flowUs)>uint32_t(c.timeoutMs)*1000u : uint32_t(now-in.flowUs)>=uint32_t(c.timeoutMs)*1000u) sensorReason = "flow_stale";
    const char * reason = sensorReason;
    if(!c.enable) reason = "disabled";
    else if(!g.armed) reason = "disarmed";
    else if(!g.angleMode) reason = "not_angle";
    else if(!g.receiver) reason = "receiver_failsafe";
    else if(!g.throttle && !(g.airmode && c.velocity.mode==1)) reason = "low_throttle";
    if(c.velocity.mode==1) {
      const auto& incoming=in.velocity; const auto& vc=c.velocity;
      const bool changed=_velocityRevision!=c.revision;
      if(changed) { _piX.reset(incoming.sequence); _piY.reset(incoming.sequence); _velocityRevision=c.revision;_haveCachedVelocity=false; }
      const char* velocityReason=sensorReason;
      if(!velocityReason && (!incoming.valid || !incoming.heightValid || incoming.revision!=c.revision || uint32_t(now-incoming.timestampUs)>uint32_t(c.timeoutMs)*1000u)) velocityReason="velocity_invalid";
      if(!velocityReason && (!incoming.timingValid||!incoming.gyroTimingValid)) velocityReason="velocity_timing_invalid";
      if(!velocityReason && vc.rotEnable&&!incoming.rotationValid) velocityReason="rotation_invalid";
      if(!velocityReason && (!std::isfinite(incoming.height)||incoming.height<=0||!std::isfinite(incoming.lateral)||!std::isfinite(incoming.longitudinal)))velocityReason="velocity_invalid";
      const bool newFrame=!_haveVelocityFrame||incoming.sequence!=_lastVelocityFrame;
      _haveVelocityFrame=true;_lastVelocityFrame=incoming.sequence;
      t.newVelocitySampleValid=newFrame&&!velocityReason;
      if(!velocityReason && (!_haveCachedVelocity||incoming.sequence!=_cachedVelocity.sequence)) {
        _cachedVelocity=incoming;_haveCachedVelocity=true;
      }
      t.cachedLateral=_cachedVelocity.lateral;t.cachedLongitudinal=_cachedVelocity.longitudinal;
      t.cachedVelocityAgeMs=_haveCachedVelocity?uint32_t(now-_cachedVelocity.timestampUs)/1000u:UINT32_MAX;
      t.cachedVelocityValid=_haveCachedVelocity&&uint32_t(now-_cachedVelocity.timestampUs)<=uint32_t(c.timeoutMs)*1000u;
      // Preview remains an observation of the incoming frame. Armed control holds
      // only the last accepted frame; bad frames never refresh its timestamp.
      const auto& v=g.armed?_cachedVelocity:incoming;
      if(!reason && (!incoming.heightValid||!std::isfinite(incoming.height)||incoming.height<=0))reason="height_invalid";
      if(!reason && !(g.armed?t.cachedVelocityValid:!velocityReason))reason="velocity_cache_expired";
      if(!reason && (!std::isfinite(v.height)||v.height<=0||(!g.airmode&&v.height<c.velocity.minHeight)))reason="height_invalid";
      if(!reason&&!g.airmode&&!t.airborne)reason=t.airborneReason;
      t.activationAllowed=!reason;t.velocityValidForControl=!reason;
      _piX.update(v.lateral,v.dt,v.sequence,vc.kpX,vc.kiX,vc.iLimitX,vc.maxRoll,!reason&&t.inside&&!changed);
      _piY.update(v.longitudinal,v.dt,v.sequence,vc.kpY,vc.kiY,vc.iLimitY,vc.maxPitch,!reason&&t.pitchInside&&!changed);
      t.correctionHeld=!t.newVelocitySampleValid&&(_piX.active||_piY.active);
      t.active=_piX.active;t.pitchActive=_piY.active;
      t.reason=reason?reason:(!t.inside?"pilot_override":(t.active?"none":"waiting_velocity_or_gain"));
      t.pitchReason=reason?reason:(!t.pitchInside?"pilot_override":(t.pitchActive?"none":"waiting_velocity_or_gain"));
      t.velocityPX=_piX.p;t.velocityIX=_piX.i;t.velocityPY=_piY.p;t.velocityIY=_piY.i;
      t.unclamped=_piX.unclamped;t.pitchUnclamped=_piY.unclamped;
      t.correction=_piX.output;t.pitchCorrection=_piY.output;t.maxRoll=vc.maxRoll;t.maxPitch=vc.maxPitch;
      t.finalRoll=t.baseRoll+t.correction;t.finalPitch=t.basePitch+t.pitchCorrection;
      // Bench preview is proportional-only, separate from live PI integral state.
      t.previewValid=!g.armed&&!velocityReason;
      t.previewReason=t.previewValid?"disarmed_velocity_P_only":(g.armed?"armed_no_preview":(velocityReason?velocityReason:"velocity_preview_unavailable"));
      if(t.previewValid) {if(t.inside)t.previewRoll=fmaxf(-vc.maxRoll,fminf(vc.maxRoll,-vc.kpX*v.lateral));if(t.pitchInside)t.previewPitch=fmaxf(-vc.maxPitch,fminf(vc.maxPitch,-vc.kpY*v.longitudinal));}
      return {t.correction,t.pitchCorrection};
    }
    _haveCachedVelocity=false;_haveVelocityFrame=false;
    t.activationAllowed=!reason;
    _piX.reset(in.velocity.sequence);_piY.reset(in.velocity.sequence);_velocityRevision=~c.revision;
    const float limitX = c.swapXY ? c.maxPitch : c.maxRoll;
    const float limitY = c.swapXY ? c.maxRoll : c.maxPitch;
    const auto rx = _x.update(in, x, in.biasX, c.kp, c.deadband, c.lpfHz, limitX, reason, c.swapXY ? t.pitchInside : t.inside);
    const auto ry = _y.update(in, y, in.biasY, c.kpY, c.deadbandY, c.lpfHzY, limitY, reason, c.swapXY ? t.inside : t.pitchInside);
    const auto& roll = c.swapXY ? ry : rx;
    const auto& pitch = c.swapXY ? rx : ry;
    t.deadbandedX = rx.deadbanded; t.filteredX = rx.filtered;
    t.deadbandedY = ry.deadbanded; t.filteredY = ry.filtered;
    t.active = roll.active; t.pitchActive = pitch.active;
    t.reason = roll.reason; t.pitchReason = pitch.reason;
    t.unclamped = roll.unclamped; t.pitchUnclamped = pitch.unclamped;
    // QUADX: positive roll = right bank, positive pitch = nose down/forward.
    t.correction = roll.correction; t.pitchCorrection = pitch.correction;
    t.finalRoll = t.baseRoll + t.correction; t.finalPitch = t.basePitch + t.pitchCorrection;

    // Disarmed observation only: separate filters, never returned or injected.
    // Deliberately ignores master enable, RX, throttle, mode and stick position,
    // but still requires fresh calibrated flow and valid fresh attitude.
    const char * previewGate = g.armed ? "armed_no_preview" : sensorReason;
    const auto px = _previewX.update(in, x, in.biasX, c.kp, c.deadband, c.lpfHz, limitX, previewGate, true);
    const auto py = _previewY.update(in, y, in.biasY, c.kpY, c.deadbandY, c.lpfHzY, limitY, previewGate, true);
    t.previewValid = !previewGate && (px.active || py.active);
    t.previewReason = previewGate ? previewGate : (t.previewValid ? "disarmed_only" : "waiting_flow_or_gain");
    t.previewRoll = c.swapXY ? py.correction : px.correction;
    t.previewPitch = c.swapXY ? px.correction : py.correction;
    return {t.correction, t.pitchCorrection};
  }
private:
  static bool centered(float input, float deadband) { return std::isfinite(input) && fabsf(input) <= deadband; }
  static float preprocess(float corrected) { return corrected; } // DIRECT intentionally preserves the v2 path.
  FlowHoldAxis _x, _y, _previewX, _previewY;
  FlowVelocitySample _cachedVelocity;
  bool _haveCachedVelocity=false,_haveVelocityFrame=false;uint32_t _lastVelocityFrame=0;
  FlowVelocityPi _piX,_piY;
  HeightAirborneGate _airborne;
  uint32_t _velocityRevision=0xffffffffu;
};
}
