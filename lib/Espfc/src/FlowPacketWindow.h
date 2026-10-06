#pragma once

#include "MotionEstimator.h"
#include <cstdio>
#include <algorithm>

namespace Espfc { namespace Diagnostic {

struct PacketFieldStats
{
  uint32_t count = 0;
  int64_t sum = 0;
  int32_t minimum = 0, maximum = 0;
  double mean = 0, m2 = 0;
  void add(int32_t value)
  {
    if(!count) minimum = maximum = value;
    if(value < minimum) minimum = value;
    if(value > maximum) maximum = value;
    ++count; sum += value;
    const double delta = value - mean;
    mean += delta / count;
    m2 += delta * (value - mean);
  }
  double stddev() const { return count ? std::sqrt(std::max(0.0, m2 / count)) : 0; }
};

// Independent capture window. Receives every parser-accepted frame, not the
// downsampled serial rows. No references to mutable estimator/control state.
class FlowPacketWindow
{
public:
  enum Field { X, Y, REPEAT_X, REPEAT_Y, FIELD6, FIELD11, FIELD12, FIELD_COUNT };
  static constexpr unsigned SUMMARY_LINES = 11;
  PacketFieldStats fields[FIELD_COUNT];
  uint32_t xMismatch = 0, yMismatch = 0, fieldMismatch = 0, unique11 = 0;
  uint32_t invalidFrames = 0, headerErrors = 0, footerErrors = 0, timeoutErrors = 0;
  uint32_t correctedSamples = 0, id = 0;
  double correctedX = 0, correctedY = 0;
  float biasStartX = 0, biasStartY = 0;
  bool biasChanged = false, biasAtStart = false;
  float frameDt = 0;
  bool timingReliable = false;

  bool active() const { return _active; }
  uint32_t samples() const { return fields[X].count; }
  uint32_t durationUs(uint32_t now) const { return _active ? uint32_t(now - _windowStart) : _elapsed; }
  void start(uint32_t now, uint32_t seconds, const Device::FlowState& flow, const MotionEstimator& m)
  {
    _started = now; _duration = seconds * 1000000u; _active = true;
    reset(now, flow, m);
  }
  void cancel() { _active = false; }
  void reset(uint32_t now, const Device::FlowState& flow, const MotionEstimator& m)
  {
    for(auto& field: fields) field = PacketFieldStats();
    xMismatch = yMismatch = fieldMismatch = unique11 = 0;
    invalidFrames = headerErrors = footerErrors = timeoutErrors = correctedSamples = 0;
    correctedX = correctedY = 0; biasChanged = false;
    frameDt = 0; timingReliable = false; _haveFrameTime = _previousReliable = false;
    biasStartX = m.biasX; biasStartY = m.biasY; biasAtStart = m.biasCalibrated;
    for(auto& byte: _seen11) byte = 0;
    _windowStart = now; _elapsed = 0; ++id;
    _invalidStart = flow.invalidFrames; _headerStart = flow.headerErrors;
    _footerStart = flow.footerErrors; _timeoutStart = flow.timeoutErrors;
    _lastSequence = flow.validFrames;
  }
  void expire(uint32_t now)
  {
    if(_active && uint32_t(now - _started) >= _duration)
    { _active = false; _elapsed = uint32_t(_started + _duration - _windowStart); }
  }
  void observe(uint32_t now, const Device::FlowState& flow)
  {
    if(!_active) return;
    // Host-observed counter deltas, never lifetime totals. Freeze before a new
    // post-deadline frame can contribute to this capture.
    expire(now);
    if(!_active) return;
    invalidFrames = flow.invalidFrames - _invalidStart;
    headerErrors = flow.headerErrors - _headerStart;
    footerErrors = flow.footerErrors - _footerStart;
    timeoutErrors = flow.timeoutErrors - _timeoutStart;
  }
  void add(uint32_t now, const Device::FlowState& flow, const MotionEstimator& m, bool reliable = true)
  {
    observe(now, flow);
    if(!_active || flow.validFrames == _lastSequence) return;
    _lastSequence = flow.validFrames;
    const auto& s = flow.sample;
    if(!s.valid) return;
    frameDt = _haveFrameTime ? uint32_t(s.timestampUs - _frameTime) * 1e-6f : 0;
    timingReliable = reliable && _previousReliable && _haveFrameTime && frameDt > 0;
    _previousReliable = reliable;
    _frameTime = s.timestampUs; _haveFrameTime = true;
    const int32_t values[] = {s.rawX, s.rawY, s.repeatX, s.repeatY, s.field6, s.field11, s.field12};
    for(unsigned i=0;i<FIELD_COUNT;++i) fields[i].add(values[i]);
    if(s.rawX != s.repeatX) ++xMismatch;
    if(s.rawY != s.repeatY) ++yMismatch;
    if(s.field6 != s.field12) ++fieldMismatch;
    const uint8_t bit = 1u << (s.field11 & 7);
    if(!(_seen11[s.field11 >> 3] & bit)) { _seen11[s.field11 >> 3] |= bit; ++unique11; }
    if(m.biasCalibrated != biasAtStart || m.biasX != biasStartX || m.biasY != biasStartY) biasChanged = true;
    if(m.biasCalibrated && std::isfinite(m.biasX) && std::isfinite(m.biasY))
    { correctedX += double(s.rawX) - m.biasX; correctedY += double(s.rawY) - m.biasY; ++correctedSamples; }
  }
  bool correctedValid() const { return correctedSamples == samples() && (samples() || biasAtStart); }
  int summary(unsigned part, char * out, size_t size) const
  {
    if(part == 0) return std::snprintf(out,size,"FLOW PACKET WINDOW SUMMARY\n");
    if(part == 1) return std::snprintf(out,size,
      "FLOWPKTSUM,window_id=%lu,valid_frames=%lu,invalid_frames=%lu,header_errors=%lu,footer_errors=%lu,timeout_errors=%lu,window_ms=%.3f,packet_rate_hz=%.6g,header=770E,footer=99\n",
      ul(id),ul(samples()),ul(invalidFrames),ul(headerErrors),ul(footerErrors),ul(timeoutErrors),
      _elapsed / 1000.0, _elapsed ? samples() * 1e6 / _elapsed : 0.0);
    if(part >= 2 && part < 9)
    {
      static const char * names[] = {"raw_x","raw_y","repeat_x","repeat_y","field6","field11","field12"};
      const auto& s = fields[part-2];
      if(!s.count) return std::snprintf(out,size,"FLOWPKTSTAT,field=%s,samples=0,sum=0,mean=NA,min=NA,max=NA,stddev=NA\n",names[part-2]);
      return std::snprintf(out,size,"FLOWPKTSTAT,field=%s,samples=%lu,sum=%lld,mean=%.9g,min=%ld,max=%ld,stddev=%.9g\n",
        names[part-2],ul(s.count),static_cast<long long>(s.sum),s.mean,static_cast<long>(s.minimum),static_cast<long>(s.maximum),s.stddev());
    }
    if(part == 9) return std::snprintf(out,size,
      "FLOWPKTSUM,x_repeat_mismatches=%lu,y_repeat_mismatches=%lu,field6_field12_mismatches=%lu,field11_unique=%lu,bias_changed=%d,corrected_samples=%lu\n",
      ul(xMismatch),ul(yMismatch),ul(fieldMismatch),ul(unique11),int(biasChanged),ul(correctedSamples));
    char cx[32],cy[32];
    correctedText(cx,correctedX); correctedText(cy,correctedY);
    return std::snprintf(out,size,
      "FLOWPKTSUM,delta_sum_raw_x=%lld,delta_sum_raw_y=%lld,delta_sum_corrected_x=%s,delta_sum_corrected_y=%s,bias_start_x=%.9g,bias_start_y=%.9g\n",
      static_cast<long long>(fields[X].sum),static_cast<long long>(fields[Y].sum),cx,cy,double(biasStartX),double(biasStartY));
  }
  void correctedText(char (&text)[32], double value) const
  {
    if(correctedValid()) std::snprintf(text,sizeof(text),"%.12g",value);
    else std::snprintf(text,sizeof(text),"NA");
  }
private:
  static unsigned long ul(uint32_t value) { return static_cast<unsigned long>(value); }
  bool _active = false;
  bool _haveFrameTime = false;
  bool _previousReliable = false;
  uint32_t _frameTime = 0;
  uint8_t _seen11[32] = {};
  uint32_t _started = 0, _duration = 0, _windowStart = 0, _elapsed = 0, _lastSequence = 0;
  uint32_t _invalidStart = 0, _headerStart = 0, _footerStart = 0, _timeoutStart = 0;
};

} }
