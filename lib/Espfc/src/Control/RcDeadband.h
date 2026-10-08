#pragma once
#include "ModelConfig.h"
#include "Math/Utils.h"
#include "Msp/Msp.h"

namespace Espfc { namespace Control {
struct RcDeadband {
  // Called on centered/range-adjusted receiver commands, never raw channels.
  static int16_t apply(const ModelConfig& c, unsigned axis, int16_t value) {
    if(axis > AXIS_YAW) return value;
    const int band = axis == AXIS_YAW ? c.inputYawDeadband : (c.input.deadband > 0 ? c.input.deadband : 0);
    return Math::deadband(int(value)-1500, band)+1500;
  }
  static void writeMsp(const ModelConfig& c, Msp::MspResponse& r) {
    r.writeU8(c.input.deadband);
    r.writeU8(c.inputYawDeadband);
    r.writeU8(0); // altitude hold (unsupported)
    r.writeU16(0); // 3D throttle (unsupported)
  }
  static bool readMsp(ModelConfig& c, Msp::MspMessage& m) {
    if(m.remain() < 5 || m.buffer[m.read] > 127) return false;
    c.input.deadband = m.readU8();
    c.inputYawDeadband = m.readU8();
    m.readU8(); m.readU16();
    return true;
  }
};
} }
