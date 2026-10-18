#pragma once
#include "Hover.h"
#include "MotionEstimator.h"
namespace Espfc {
inline Diagnostic::HeightSample selectHoverHeight(const HoverSettings& c,const TofState& tof,const Diagnostic::HeightSample& baro,uint32_t now) {
  if(c.heightSource==3)return {}; // MotionEstimator applies explicit override separately.
  if(c.valid()&&c.heightSource!=2&&c.tofEnable&&tof.acceptedPolicy==c.heightSource&&tof.fresh(now)&&std::isfinite(tof.filtered)&&tof.filtered>0&&tof.filtered>=c.minHeight&&tof.filtered<=c.maxHeight)return {tof.filtered,tof.controlTimestampUs(),true,4};
  if(c.heightSource==1)return {0,now,false,0}; // Required ToF: NEVER fall back to barometer.
  return baro;
}
}
