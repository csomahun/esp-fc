#pragma once

#include "MotionEstimator.h"
#include "FlowPacketWindow.h"
#include "Control/FlowHold.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>

namespace Espfc { namespace Diagnostic {

// Strict parsing for the two new runtime CLI settings; reject trailing junk.
inline bool parseMotionNumber(const char * text, float& value)
{
  if(!text || !*text) return false;
  char * end = nullptr;
  value = std::strtof(text, &end);
  return end != text && !*end && std::isfinite(value);
}

// One bounded row, no allocation, catch-up bursts, flush, delay or TX wait.
class MotionStream
{
public:
  FlowPacketWindow packetWindow;
  bool packetMode() const { return _packetMode; }
  void observe(uint32_t now, const Device::FlowState& flow) { packetWindow.observe(now, flow); }
  void onFrame(uint32_t now, const Device::FlowState& flow, const MotionEstimator& m, bool reliable)
  { packetWindow.add(now, flow, m, reliable); }

  void resetDiagnostics(uint32_t now, Device::FlowState& flow, const MotionEstimator& m)
  {
    flow.accumulation.reset(now);
    packetWindow.reset(now, flow, m);
    _summaryPart = 0;
    // A command on another CLI port could otherwise leave a cached pre-reset
    // snapshot queued. Do not alter stream timer/mode or estimator state.
    const bool partial = pending() && _offset > 0;
    _size = partial ? 1 : 0; _offset = 0;
    if(partial) _buffer[0] = '\n';
  }
  static constexpr uint32_t MAX_DURATION_S = 3600;
  static bool parseDuration(const char * text, uint32_t& seconds)
  {
    if(!text || !*text) return false;
    uint32_t value = 0;
    for(const char * p = text; *p; ++p)
    {
      if(*p < '0' || *p > '9') return false;
      value = value * 10 + (*p - '0');
      if(value > MAX_DURATION_S) return false;
    }
    if(!value) return false;
    seconds = value;
    return true;
  }

  void start(uint32_t now)
  {
    _holdMode = false;
    _packetMode = false; packetWindow.cancel();
    _timed = false; _duration = 0; _autoNotice = false;
    if(_enabled) return;
    _enabled = true; _last = now;
  }
  bool startTimed(uint32_t now, uint32_t seconds)
  {
    if(!seconds || seconds > MAX_DURATION_S) return false;
    _holdMode = false;
    _packetMode = false; packetWindow.cancel();
    _enabled = _timed = true; _autoNotice = false;
    _started = now; _duration = seconds;
    _last = now - 1000000u; // First timed snapshot on the next scheduler visit.
    return true;
  }
  bool startPacket(uint32_t now, uint32_t seconds, const Device::FlowState& flow, const MotionEstimator& m)
  {
    if(!startTimed(now, seconds)) return false;
    _packetMode = true; _summaryPart = 0;
    packetWindow.start(now, seconds, flow, m);
    return true;
  }
  bool startHold(uint32_t now, uint32_t seconds)
  {
    if(!startTimed(now, seconds)) return false;
    _holdMode = true;
    return true;
  }
  void stop() { _enabled = _timed = _autoNotice = false; _duration = 0; _size = _offset = 0; packetWindow.cancel(); }
  bool enabled() const { return _enabled; }
  bool pending() const { return _offset < _size; }
  bool busy() const { return _enabled || pending() || _autoNotice; }
  uint32_t remainingMs(uint32_t now) const
  {
    if(!_enabled || !_timed) return 0;
    const uint32_t elapsed = now - _started, durationUs = _duration * 1000000u;
    return elapsed >= durationUs ? 0 : (durationUs - elapsed + 999u) / 1000u;
  }
  void status(char * out, size_t size, uint32_t now, int rate) const
  {
    if(!_enabled) std::snprintf(out, size, "enabled=0");
    else if(_timed) std::snprintf(out, size,
      "enabled=1 rate_hz=%d mode=timed duration_s=%lu remaining_ms=%lu", rate,
      static_cast<unsigned long>(_duration), static_cast<unsigned long>(remainingMs(now)));
    else std::snprintf(out, size, "enabled=1 rate_hz=%d mode=manual", rate);
  }
  void tick(uint32_t now)
  {
    packetWindow.expire(now);
    if(_enabled && _timed && uint32_t(now - _started) >= _duration * 1000000u)
    { _enabled = false; _autoNotice = true; }
    // Finish an already queued row, then send the notice through the same
    // capacity-limited pump. Expiry never waits for serial transmission.
    if(_autoNotice && !pending())
    {
      if(_packetMode && _summaryPart < FlowPacketWindow::SUMMARY_LINES)
      {
        _size = packetWindow.summary(_summaryPart++, _buffer, sizeof(_buffer));
        _offset = 0;
        return;
      }
      _size = std::snprintf(_buffer, sizeof(_buffer),
        "FLOW %s stream AUTO STOP, duration=%lu s\n", _holdMode ? "hold" : (_packetMode ? "packet" : "estimator"), static_cast<unsigned long>(_duration));
      _offset = 0; _autoNotice = false;
    }
  }

  bool schedule(uint32_t now, uint32_t timestampMs, const MotionEstimator& m, const Device::FlowState& f, const FlowHoldTelemetry * hold = nullptr)
  {
    tick(now);
    if(!_enabled || pending() || m.config.streamHz < 1 || m.config.streamHz > 20) return false;
    const uint32_t interval = (1000000u + m.config.streamHz - 1) / m.config.streamHz;
    if(uint32_t(now - _last) < interval) return false;
    _last = now; // Skip missed deadlines, never burst to catch up.
    if(_holdMode)
    {
      const int length = hold ? hold->format(_buffer, sizeof(_buffer), now) : 0;
      _offset = 0;
      _size = length > 0 && size_t(length) < sizeof(_buffer) ? size_t(length) : 0;
      return pending();
    }
    if(_packetMode) return formatPacket(now, timestampMs, m, f);
    char vx[24], vy[24], cx[24], cy[24], sx[24], sy[24];
    const bool fresh = f.active && f.sample.valid && uint32_t(now - f.sample.timestampUs) < MotionEstimator::FRESH_US;
    const bool velocityValid = fresh && m.velocityValid && std::isfinite(m.vxFlow) && std::isfinite(m.vyFlow);
    number(vx, m.vxFlow, velocityValid); number(vy, m.vyFlow, velocityValid);
    number(cx, m.correctedX, m.biasCalibrated); number(cy, m.correctedY, m.biasCalibrated);
    number(sx, m.correctedSumX(f.accumulation), m.biasCalibrated);
    number(sy, m.correctedSumY(f.accumulation), m.biasCalibrated);
    const int length = std::snprintf(_buffer, sizeof(_buffer),
      "FLOWEST,timestamp_ms=%lu,raw_x=%d,raw_y=%d,corrected_x=%s,corrected_y=%s,"
      "linear_ax_world=%.6g,linear_ay_world=%.6g,vx_imu=%.6g,vy_imu=%.6g,"
      "vx_flow=%s,vy_flow=%s,vx_est=%.6g,vy_est=%.6g,height_m=%.6g,height_source=%s,"
      "height_valid=%d,flow_measurement_valid=%d,flow_velocity_valid=%d,imu_valid=%d,"
      "field6=%u,field12=%u,frame_dt_s=%.6g,samples=%lu,sum_corrected_x=%s,sum_corrected_y=%s,window_ms=%lu,window_id=%lu,delta_sum_raw_x=%lld,delta_sum_raw_y=%lld,delta_sum_corrected_x=%s,delta_sum_corrected_y=%s\n",
      static_cast<unsigned long>(timestampMs), int(f.sample.rawX), int(f.sample.rawY), cx, cy,
      double(m.linearAccelWorld.x), double(m.linearAccelWorld.y), double(m.vxImu), double(m.vyImu),
      vx, vy, double(m.vxEst), double(m.vyEst), double(m.selectedHeight(now).meters), m.heightSource(),
      int(m.heightValid), int(fresh && m.measurementValid), int(velocityValid), int(m.imuValid),
      unsigned(f.sample.field6), unsigned(f.sample.field12), double(m.frameDt),
      static_cast<unsigned long>(f.accumulation.accumulatedSamples), sx, sy,
      static_cast<unsigned long>(f.accumulation.windowMs(now)), static_cast<unsigned long>(f.accumulation.windowId),
      static_cast<long long>(f.accumulation.sumRawX), static_cast<long long>(f.accumulation.sumRawY), sx, sy);
    _offset = 0;
    _size = length > 0 && size_t(length) < sizeof(_buffer) ? size_t(length) : 0;
    return pending();
  }

  template<typename Port> void pump(Port& port)
  { pump(port, port.availableForWrite()); }

  template<typename Port> void pump(Port& port, int room)
  {
    if(!pending()) return;
    if(room <= 0) return;
    const size_t count = std::min(size_t(64), std::min(size_t(room), _size - _offset));
    _offset += std::min(count, port.write(reinterpret_cast<const uint8_t *>(_buffer + _offset), count));
  }

private:
  bool formatPacket(uint32_t now, uint32_t timestampMs, const MotionEstimator& m, const Device::FlowState& f)
  {
    const auto& s = f.sample;
    char cx[24], cy[24], dx[32], dy[32], hex[29];
    number(cx, double(s.rawX)-m.biasX, m.biasCalibrated);
    number(cy, double(s.rawY)-m.biasY, m.biasCalibrated);
    packetWindow.correctedText(dx, packetWindow.correctedX);
    packetWindow.correctedText(dy, packetWindow.correctedY);
    for(unsigned i=0;i<14;++i) std::snprintf(hex+i*2,3,"%02X",unsigned(s.packet[i]));
    const int length = std::snprintf(_buffer,sizeof(_buffer),
      "FLOWPKT,timestamp_ms=%lu,frame_index=%lu,frame_timestamp_us=%lu,frame_dt_s=%.9g,frame_timing_reliable=%d,"
      "raw_x=%d,raw_y=%d,repeat_x=%d,repeat_y=%d,field6=%u,field11=%u,field12=%u,x_match=%d,y_match=%d,field6_field12_match=%d,"
      "corrected_x=%s,corrected_y=%s,bias_x=%.9g,bias_y=%.9g,bias_calibrated=%d,height_m=%.9g,height_source=%s,"
      "gyro_x=%.9g,gyro_y=%.9g,gyro_z=%.9g,roll=%.9g,pitch=%.9g,yaw=%.9g,imu_valid=%d,sample_valid=%d,"
      "packet=%s,window_id=%lu,samples=%lu,window_ms=%lu,delta_sum_raw_x=%lld,delta_sum_raw_y=%lld,delta_sum_corrected_x=%s,delta_sum_corrected_y=%s\n",
      static_cast<unsigned long>(timestampMs),static_cast<unsigned long>(f.validFrames),static_cast<unsigned long>(s.timestampUs),
      double(packetWindow.frameDt),int(packetWindow.timingReliable),int(s.rawX),int(s.rawY),int(s.repeatX),int(s.repeatY),
      unsigned(s.field6),unsigned(s.field11),unsigned(s.field12),int(s.rawX==s.repeatX),int(s.rawY==s.repeatY),int(s.field6==s.field12),
      cx,cy,double(m.biasX),double(m.biasY),int(m.biasCalibrated),double(m.selectedHeight(now).meters),m.heightSource(),
      double(m.imu.gyro.x),double(m.imu.gyro.y),double(m.imu.gyro.z),
      double(m.imu.euler.x)*57.29577951308232,double(m.imu.euler.y)*57.29577951308232,double(m.imu.euler.z)*57.29577951308232,
      int(m.imuValid),int(f.active && s.valid && uint32_t(now-s.timestampUs)<MotionEstimator::FRESH_US),hex,
      static_cast<unsigned long>(packetWindow.id),static_cast<unsigned long>(packetWindow.samples()),
      static_cast<unsigned long>(packetWindow.durationUs(now)/1000u),
      static_cast<long long>(packetWindow.fields[FlowPacketWindow::X].sum),static_cast<long long>(packetWindow.fields[FlowPacketWindow::Y].sum),dx,dy);
    _offset = 0; _size = length > 0 && size_t(length) < sizeof(_buffer) ? size_t(length) : 0;
    return pending();
  }
  static void number(char (&out)[24], double value, bool valid)
  {
    if(valid && std::isfinite(value)) std::snprintf(out, sizeof(out), "%.9g", value);
    else std::snprintf(out, sizeof(out), "NA");
  }
  bool _enabled = false;
  bool _packetMode = false;
  bool _holdMode = false;
  unsigned _summaryPart = 0;
  bool _timed = false, _autoNotice = false;
  uint32_t _started = 0, _duration = 0;
  uint32_t _last = 0;
  char _buffer[2048] = {};
  size_t _size = 0, _offset = 0;
};

} }
