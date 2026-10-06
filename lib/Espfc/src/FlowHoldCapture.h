#pragma once
#include "Control/FlowHold.h"
#include <cstdio>

namespace Espfc { namespace Diagnostic {

// Serial-task-only diagnostic storage. No references to control or motor state.
class FlowHoldCapture
{
public:
  static constexpr unsigned CAPACITY = 100;
  enum State { IDLE, CAPTURING, DUMPING, COMPLETE, CANCELLED, ABORTED_ARMED };
  struct Sample
  {
    uint32_t timestampMs, snapshotAgeMs, flowAgeMs;
    float rawX, rawY, biasX, biasY, correctedX, correctedY, filteredX, filteredY;
    float lateral, longitudinal, previewRoll, previewPitch;
    bool valid, previewValid;
    int8_t swapXY, invertX, invertY;
  };
  bool start(uint32_t nowMs, unsigned seconds, bool armed)
  {
    if(armed || busy() || seconds < 1 || seconds > 10) return false;
    _state = CAPTURING; _start = nowMs; _duration = seconds*1000u;
    _last = nowMs-100u; _count = _dumpIndex = 0;
    return true;
  }
  void cancel() { _state = CANCELLED; _count = _dumpIndex = 0; }
  void tick(uint32_t nowMs, uint32_t nowUs, bool armed, const FlowHoldTelemetry& t, uint32_t timeoutMs)
  {
    if(!busy()) return;
    if(armed) { _state = ABORTED_ARMED; _count = _dumpIndex = 0; return; }
    if(_state != CAPTURING) return;
    if(uint32_t(nowMs-_start) >= _duration) { _state = DUMPING; return; }
    if(_count >= CAPACITY || uint32_t(nowMs-_last) < 100u) return;
    _last = nowMs; // No catch-up bursts if the scheduler was delayed.
    Sample& s = _samples[_count++];
    s.timestampMs = nowMs; s.snapshotAgeMs = uint32_t(nowUs-t.timestampUs)/1000u;
    s.flowAgeMs = t.flowAgeMs + s.snapshotAgeMs;
    s.rawX=t.rawX; s.rawY=t.rawY; s.biasX=t.biasX; s.biasY=t.biasY;
    s.correctedX=t.correctedX; s.correctedY=t.correctedY;
    s.filteredX=t.filteredX; s.filteredY=t.filteredY;
    s.lateral=t.mappedLateral; s.longitudinal=t.mappedLongitudinal;
    s.previewRoll=t.previewRoll; s.previewPitch=t.previewPitch;
    s.valid=t.flowValid && !t.armed && s.snapshotAgeMs<50 && s.flowAgeMs<timeoutMs;
    s.previewValid=t.previewValid && s.valid;
    s.swapXY=t.swapXY; s.invertX=t.invertX; s.invertY=t.invertY;
  }
  State state() const { return _state; }
  bool busy() const { return _state==CAPTURING || _state==DUMPING; }
  unsigned count() const { return _count; }
  const Sample& sample(unsigned index) const { return _samples[index]; }
  const char * name() const
  {
    switch(_state) {
      case CAPTURING: return "capturing"; case DUMPING: return "dumping";
      case COMPLETE: return "complete"; case CANCELLED: return "cancelled";
      case ABORTED_ARMED: return "aborted_armed"; default: return "idle";
    }
  }
  void status(char * row, size_t size, uint32_t now) const
  {
    const uint32_t elapsed = now-_start;
    std::snprintf(row,size,"FLOW capture state=%s samples=%u capacity=100 rate_hz=10 remaining_ms=%lu",
      name(),_count,(unsigned long)(_state==CAPTURING && elapsed<_duration ? _duration-elapsed:0));
  }
  // Formatting/output is called ONLY after capture, never while sampling.
  bool nextRow(char * row, size_t size)
  {
    if(_state != DUMPING) return false;
    if(_dumpIndex == _count) {
      std::snprintf(row,size,"FLOW capture COMPLETE, samples=%u\n",_count);
      _state=COMPLETE; return true;
    }
    const auto& s=_samples[_dumpIndex++];
    std::snprintf(row,size,
      "FLOWCAP,timestamp_ms=%lu,snapshot_age_ms=%lu,raw_x=%.6g,raw_y=%.6g,bias_x=%.6g,bias_y=%.6g,corrected_x=%.6g,corrected_y=%.6g,filtered_x=%.6g,filtered_y=%.6g,mapped_lateral=%.6g,mapped_longitudinal=%.6g,preview_roll_deg=%.6g,preview_pitch_deg=%.6g,flow_valid=%d,flow_age_ms=%lu,preview_valid=%d,flow_hold_swap_xy=%d,flow_hold_invert_x=%d,flow_hold_invert_y=%d\n",
      (unsigned long)s.timestampMs,(unsigned long)s.snapshotAgeMs,
      double(s.rawX),double(s.rawY),double(s.biasX),double(s.biasY),double(s.correctedX),double(s.correctedY),
      double(s.filteredX),double(s.filteredY),double(s.lateral),double(s.longitudinal),double(s.previewRoll),double(s.previewPitch),
      int(s.valid),(unsigned long)s.flowAgeMs,int(s.previewValid),int(s.swapXY),int(s.invertX),int(s.invertY));
    return true;
  }
private:
  Sample _samples[CAPACITY] = {};
  State _state = IDLE;
  uint32_t _start=0, _duration=0, _last=0;
  unsigned _count=0, _dumpIndex=0;
};
} }
