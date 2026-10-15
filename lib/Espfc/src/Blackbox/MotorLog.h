#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace Espfc { namespace Blackbox {
struct MotorLog {
  // One policy shared by the header bridge and sample writer. Keep the digital
  // path exactly as before. No change to mixer or driver command limits.
  static int16_t high(bool digital, float maximum) {
    if(digital || !std::isfinite(maximum)) return 2000;
    return int16_t(std::max(2000.f,std::min(32767.f,maximum)));
  }
  static int16_t command(int16_t value, bool digital, float maximum) {
    return std::max<int16_t>(1000,std::min(value,high(digital,maximum)));
  }
};
}}
