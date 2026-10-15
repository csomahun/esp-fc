#pragma once
#include "Hover.h"
#include "MotionEstimator.h"
namespace Espfc {
inline Diagnostic::HeightSample selectHoverHeight(const HoverSettings& c,const TofState& tof,const Diagnostic::HeightSample& baro,uint32_t now) {
  if(c.heightSource==3)return {}; // MotionEstimator applies explicit override separately.
  if(c.heightSource!=2&&c.tofEnable&&tof.fresh(now))return {tof.filtered,tof.timestampUs,true,4};
  if(c.heightSource==1)return {0,now,false,0}; // Required ToF: NEVER fall back to barometer.
  return baro;
}
}
