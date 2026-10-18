#pragma once

#include <cstdint>
#include <cstddef>
#include <cstring>

namespace Espfc {
namespace Device {

struct FlowSample
{
  int16_t rawX = 0, rawY = 0, repeatX = 0, repeatY = 0;
  uint8_t field6 = 0, field11 = 0, field12 = 0;
  uint32_t timestampUs = 0, assemblyUs = 0;
  bool valid = false;
  uint8_t packet[14] = {};
};

struct FlowAccumulation
{
  int64_t sumRawX = 0, sumRawY = 0, sumRepeatX = 0, sumRepeatY = 0;
  uint64_t sumField6 = 0, sumField12 = 0;
  uint32_t accumulatedSamples = 0, accumulatedMismatchFrames = 0;
  uint32_t equalFields = 0, unequalFields = 0;
  uint8_t minField6 = 255, maxField6 = 0, minField12 = 255, maxField12 = 0;
  uint32_t flowResetTimestampUs = 0;
  uint32_t windowId = 0;

  void reset(uint32_t now)
  {
    const uint32_t nextWindow = windowId + 1;
    *this = FlowAccumulation();
    flowResetTimestampUs = now;
    windowId = nextWindow;
  }

  void add(const FlowSample& sample)
  {
    ++accumulatedSamples;
    sumRawX += sample.rawX; sumRawY += sample.rawY;
    sumRepeatX += sample.repeatX; sumRepeatY += sample.repeatY;
    sumField6 += sample.field6; sumField12 += sample.field12;
    if(sample.field6 < minField6) minField6 = sample.field6;
    if(sample.field6 > maxField6) maxField6 = sample.field6;
    if(sample.field12 < minField12) minField12 = sample.field12;
    if(sample.field12 > maxField12) maxField12 = sample.field12;
    if(sample.field6 == sample.field12) ++equalFields; else ++unequalFields;
    if(sample.rawX != sample.repeatX || sample.rawY != sample.repeatY) ++accumulatedMismatchFrames;
  }

  double average(double sum) const { return accumulatedSamples ? sum / accumulatedSamples : 0.0; }
  uint32_t windowMs(uint32_t now) const { return static_cast<uint32_t>(now - flowResetTimestampUs) / 1000u; }
};

struct FlowState
{
  FlowSample sample;
  FlowAccumulation accumulation;
  bool active = false;
  int serialIndex = -1;
  uint32_t rateHz = 0;
  uint32_t validFrames = 0, invalidFrames = 0;
  uint32_t headerErrors = 0, footerErrors = 0, timeoutErrors = 0;
  uint32_t mismatchFrames = 0,bufferedBatchFrames=0,delayedAssemblyFrames=0;
  uint32_t errorBoundaryFrames=0,unreliableFrames=0,lastUnreliableUs=0;
  uint8_t lastTimingFlags=0,lastUnreliableFlags=0;
};

// Experimental 77 0E ... 99 framing. No checksum/quality semantics are known.
class FlowUart
{
  public:
    explicit FlowUart(FlowState& state): _state(state) {}

    void begin(uint32_t now)
    {
      _state = FlowState();
      _state.accumulation.reset(now);
      _size = 0;
      _lastByte = _rateStart = now;
      _rateFrames = 0;
      _drainingBacklog = false;
      _consumerErrors = 0;
    }

    void tick(uint32_t now)
    {
      if(_size && static_cast<uint32_t>(now - _lastByte) >= 100000u)
      {
        ++_state.invalidFrames;
        _state.sample.valid = false; // Do not keep a previous control sample valid after a malformed frame.
        ++_state.timeoutErrors;
        _size = 0;
      }
      if(static_cast<uint32_t>(now - _state.sample.timestampUs) >= 250000u)
        _state.sample.valid = false;
      const uint32_t elapsed = now - _rateStart;
      if(elapsed >= 1000000u)
      {
        _state.rateHz = (static_cast<uint64_t>(_rateFrames) * 1000000u + elapsed / 2) / elapsed;
        _rateFrames = 0;
        _rateStart = now;
      }
    }

    bool push(uint8_t byte, uint32_t now)
    {
      tick(now);
      _lastByte = now;
      if(!_size && byte != 0x77)
      {
        ++_state.headerErrors; // noise discarded while seeking a header
        return false;
      }
      if(!_size)_frameStartUs=now;
      _buffer[_size++] = byte;
      if(_size == 2 && _buffer[1] != 0x0E)
      {
        ++_state.headerErrors;
        ++_state.invalidFrames;
        _state.sample.valid = false; // Do not keep a previous control sample valid after a malformed frame.
        recover();
        return false;
      }
      if(_size < sizeof(_buffer)) return false;
      if(_buffer[13] != 0x99)
      {
        ++_state.footerErrors;
        ++_state.invalidFrames;
        _state.sample.valid = false; // Do not keep a previous control sample valid after a malformed frame.
        recover();
        return false;
      }
      FlowSample sample;
      sample.rawX = signedLE(_buffer + 2);
      sample.rawY = signedLE(_buffer + 4);
      sample.repeatX = signedLE(_buffer + 7);
      sample.repeatY = signedLE(_buffer + 9);
      sample.field6 = _buffer[6]; sample.field11 = _buffer[11]; sample.field12 = _buffer[12];
      sample.timestampUs = now; // host decode time, not an unknown sensor timestamp
      sample.assemblyUs=uint32_t(now-_frameStartUs);
      sample.valid = true;
      std::memcpy(sample.packet, _buffer, sizeof(_buffer));
      _state.sample = sample;
      _state.accumulation.add(sample);
      ++_state.validFrames;
      ++_rateFrames;
      if(sample.rawX != sample.repeatX || sample.rawY != sample.repeatY) ++_state.mismatchFrames;
      _size = 0;
      return true;
    }

    // Consume only bytes already available, with bounded work per scheduler call.
    template<typename Serial>
    void update(Serial& serial, uint32_t now)
    {
      update(serial, now, [](const FlowSample&, uint32_t, bool) {});
    }

    template<typename Serial, typename Consumer>
    void update(Serial& serial, uint32_t now, Consumer consume)
    {
      int count = serial.available();
      if(count > 14) _drainingBacklog = true;
      const bool isolated = !_drainingBacklog;
      if(count > 64) count = 64;
      for(int i = 0; i < count; ++i)
      {
        const int byte = serial.read();
        if(byte < 0) break;
        if(push(static_cast<uint8_t>(byte), now))
        {
          const uint32_t errors = _state.invalidFrames + _state.headerErrors;
          if(!isolated)++_state.bufferedBatchFrames;
          if(_state.sample.assemblyUs>5000)++_state.delayedAssemblyFrames;
          // Diagnostics only; preserve the existing parser eligibility predicate.
          _state.lastTimingFlags=uint8_t(!isolated)|(uint8_t(errors!=_consumerErrors)<<1)|(uint8_t(_state.sample.assemblyUs>5000)<<2);
          if(errors!=_consumerErrors)++_state.errorBoundaryFrames;
          if(_state.lastTimingFlags){++_state.unreliableFrames;_state.lastUnreliableFlags=_state.lastTimingFlags;_state.lastUnreliableUs=now;}
          consume(_state.sample, _state.validFrames,
                  isolated && errors == _consumerErrors && _state.sample.assemblyUs<=5000);
          _consumerErrors = errors;
        }
      }
      tick(now);
      if(!serial.available()) _drainingBacklog = false;
    }

  private:
    uint32_t _frameStartUs=0;
    static int16_t signedLE(const uint8_t * p)
    {
      const uint16_t value = p[0] | (static_cast<uint16_t>(p[1]) << 8);
      return value & 0x8000 ? static_cast<int32_t>(value) - 65536 : value;
    }

    void recover()
    {
      // Retain an overlapping header, including a lone trailing 77. Never
      // restart merely because 77 occurs inside an otherwise valid payload.
      for(size_t i = 1; i < _size; ++i)
      {
        if(_buffer[i] == 0x77 && (i + 1 == _size || _buffer[i + 1] == 0x0E))
        {
          _size -= i;
          std::memmove(_buffer, _buffer + i, _size);
          return;
        }
      }
      _size = 0;
    }

    FlowState& _state;
    uint8_t _buffer[14] = {};
    size_t _size = 0;
    uint32_t _lastByte = 0, _rateStart = 0, _rateFrames = 0;
    uint32_t _consumerErrors = 0;
    bool _drainingBacklog = false;
};

}
}
