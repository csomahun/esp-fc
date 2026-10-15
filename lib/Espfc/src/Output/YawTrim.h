#pragma once
#include <cmath>
#include <cstdint>
#include "MotorAllocation.h"
namespace Espfc { namespace Output {
struct YawTrim {
  static bool valid(float v){return std::isfinite(v)&&std::fabs(v)<=0.10f;}
  static bool set(float& target,float value,bool armed){if(armed||!valid(value))return false;target=value;return true;}
  static float request(float pid,float trim,bool armed){
    // Preserve even the signed-zero bit pattern on the default/disabled path.
    return armed&&valid(trim)&&trim!=0.f ? pid+trim : pid;
  }
};
struct YawTrimStatus {
  enum Flag { ARMED=1, STOPPED=2, PRIORITY=4, SATURATED=8, SHIFTED=16,
    LOWER=32, UPPER=64, APPLIED_KNOWN=128, SAMPLED=256, INVALID_TRIM=512, CLIPPED=1024 };
  uint32_t timestampUs=0;
  float configured=0,p=0,i=0,d=0,pid=0,requested=0,applied=0,setpoint=0,gyro=0;
  int16_t motors[4]={};uint16_t flags=0;
  void encode(int16_t* out)const {
    out[0]=allocationDebug(configured);out[1]=allocationDebug(p);out[2]=allocationDebug(i);out[3]=allocationDebug(d);
    out[4]=allocationDebug(pid);out[5]=allocationDebug(requested);
    out[6]=(flags&APPLIED_KNOWN)?allocationDebug(applied):INT16_MIN;out[7]=flags;
  }
};
}}
