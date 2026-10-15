#pragma once
#include "MotionEstimator.h"
#include <cmath>
#include <algorithm>
#include <cstdio>
namespace Espfc { namespace Diagnostic {
// Serial-task-owned observer; no writes to estimator, sensors or settings.
class GyroAngleTest {
public:
  bool active=false,have=false,started=false;
  uint32_t startUs=0,endUs=0,firstUs=0,lastUs=0,lastSequence=0;
  uint32_t samples=0,invalid=0,gaps=0,maxGap=0,coveredUs=0;
  double angle[3]={};float previous[3]={};
  const char* reason="not_started";
  bool start(uint32_t now,bool armed,bool calibrated) {
    if(active||armed||!calibrated)return false;
    *this=GyroAngleTest();active=started=true;startUs=endUs=now;reason="none";return true;
  }
  void fail(uint32_t now,const char* why,bool gap=false){
    if(!active)return;
    if(gap)++gaps;else ++invalid;
    reason=why;active=false;endUs=now;
  }
  void tick(uint32_t now,bool armed,bool calibrated){
    if(!active)return;
    if(armed){fail(now,"armed_or_arm_request");return;}
    if(!calibrated){fail(now,"gyro_calibration_active");return;}
    if(uint32_t(now-startUs)>60000000u){fail(now,"timeout");return;}
    const uint32_t gap=now-(have?lastUs:startUs);
    if(gap>10000u){maxGap=std::max(maxGap,gap);fail(now,"observation_gap",true);}
  }
  void observe(const ImuSample& s,uint32_t now,bool armed,bool calibrated){
    if(!active)return;
    if(armed||!calibrated){tick(now,armed,calibrated);return;}
    if(have&&s.sequence==lastSequence){tick(now,false,true);return;}
    if(!s.valid||!s.gyroTimestampValid||!std::isfinite(s.gyro.x)||!std::isfinite(s.gyro.y)||!std::isfinite(s.gyro.z)) {fail(now,"invalid_gyro");return;}
    const uint32_t t=s.gyroTimestampUs;
    if(int32_t(t-startUs)<0){tick(now,false,true);return;} // never integrate pre-start observations
    if(int32_t(now-t)<0||uint32_t(now-t)>10000u){fail(now,"stale_or_future_gyro");return;}
    if(have){
      const int32_t dt=int32_t(t-lastUs);
      if(dt<=0){fail(now,"nonmonotonic_gyro");return;}
      maxGap=std::max(maxGap,uint32_t(dt));
      if(dt>10000){fail(now,"sample_gap",true);return;}
      for(unsigned i=0;i<3;++i)angle[i]+=double(previous[i])*double(dt)*1e-6;
      coveredUs+=uint32_t(dt);
    }else{
      if(uint32_t(t-startUs)>10000u){fail(now,"first_sample_gap",true);return;}
      firstUs=t;have=true;
    }
    previous[0]=s.gyro.x;previous[1]=s.gyro.y;previous[2]=s.gyro.z;
    lastUs=t;lastSequence=s.sequence;++samples;endUs=now;
    tick(now,false,true);
  }
  void stop(uint32_t now,bool armed,bool calibrated){
    tick(now,armed,calibrated);
    if(active){active=false;endUs=now;}
  }
  void format(char* out,size_t n,uint32_t now)const{
    const uint32_t end=active?now:endUs;
    std::snprintf(out,n,"GYROANGLE active=%d quality=%s reason=%s elapsed_us=%lu integrated_roll_rad=%.9g integrated_pitch_rad=%.9g integrated_yaw_rad=%.9g samples=%lu invalid_count=%lu gap_count=%lu max_sample_gap_us=%lu covered_us=%lu leading_us=%lu trailing_us=%lu clock=GYRO_COPY_TIME integration=CAUSAL_ZOH no_tail_extrapolation=1\n",int(active),!started?"NOT_STARTED":invalid||gaps?"INVALID":samples<2?"INSUFFICIENT":"VALID",reason,(unsigned long)(started?end-startUs:0),angle[0],angle[1],angle[2],(unsigned long)samples,(unsigned long)invalid,(unsigned long)gaps,(unsigned long)maxGap,(unsigned long)coveredUs,(unsigned long)(have?firstUs-startUs:0),(unsigned long)(have?end-lastUs:0));
  }
};
}}
