#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace Espfc { namespace Output {

struct MotorAllocation {
  float thrust = 0.f;
  float span = 0.f; // Requested span, before scaling.
  float scale = 1.f;
};

// Preserve relative corrections; move collective only as far as necessary.
inline MotorAllocation allocateMotors(float* correction, size_t count,
                                     float requested, float lower, float upper)
{
  MotorAllocation result;
  if(!count) return result;
  float lo = correction[0], hi = correction[0];
  for(size_t i = 1; i < count; ++i) {
    lo = std::min(lo, correction[i]);
    hi = std::max(hi, correction[i]);
  }
  result.span = hi - lo;
  if(result.span > upper - lower) {
    result.scale = (upper - lower) / result.span;
    for(size_t i = 0; i < count; ++i) correction[i] *= result.scale;
    lo *= result.scale;
    hi *= result.scale;
  }
  const float minimum = lower - lo, maximum = upper - hi;
  // Midpoint handles the tiny inverted interval possible through float rounding.
  result.thrust = minimum > maximum ? (minimum + maximum) * 0.5f :
      std::max(minimum, std::min(maximum, requested));
  return result;
}

inline int16_t allocationDebug(float value)
{
  if(!std::isfinite(value)) return 0;
  return static_cast<int16_t>(std::lround(std::max(-32768.f, std::min(32767.f, value * 1000.f))));
}

}}
