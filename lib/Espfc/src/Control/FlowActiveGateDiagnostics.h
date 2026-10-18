#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include "Control/FlowVelocity.h"
namespace Espfc {
// Controller-owned observations only. No diagnostic value feeds a control decision.
struct FlowActiveGateDiagnostics {
  enum Reason : uint8_t { OK, MASTER_DISABLED, DISARMED, ANGLE, RECEIVER, THROTTLE,
    SOURCE_STALE, IMU, BIAS, FLOW_INVALID, FLOW_STALE, HEIGHT, GYRO, TIMING,
    ATTITUDE, PRIMING, ROTATION, SCALE, SPIKE, OUTLIER, HEIGHT_SOURCE,
    VELOCITY_STALE, REVISION, VELOCITY_INVALID, BELOW_DEACTIVATE, BELOW_ACTIVATE,
    DWELL, OVERRIDE, GAIN, NONFINITE, PI_DT, ACTIVATION, CONFIG_RESET, DIRECT,
    UNKNOWN, COUNT };
  static const char* name(unsigned r) {
    static const char* const names[]={"none","disabled","disarmed","not_angle","receiver_failsafe","low_throttle",
      "source_stale","imu_invalid","bias_uncalibrated","flow_invalid","flow_stale","height_invalid",
      "gyro_coverage_invalid","flow_timing","attitude_or_yaw","priming","rotation_invalid","scale_unconfigured",
      "rotation_spike","velocity_outlier","height_source_change","velocity_stale","revision_mismatch","velocity_invalid",
      "below_deactivate_height","below_activate_height","activation_dwell","pilot_override","zero_gain_or_limit",
      "nonfinite_PI_input","PI_dt_invalid","activation_zero","configuration_reset","not_velocity_pi","unknown"};
    return names[r<COUNT?r:UNKNOWN];
  }
  static Reason code(const char* s) {
    if(s)for(unsigned i=0;i<COUNT;++i)if(!std::strcmp(s,name(i)))return Reason(i);
    if(s&&!std::strcmp(s,"rotation_unconfigured_or_timing"))return ROTATION;
    if(s&&!std::strcmp(s,"velocity_timing_invalid"))return TIMING;
    if(s&&!std::strcmp(s,"not_ready"))return PRIMING;
    return UNKNOWN;
  }
  struct Stats { uint64_t blockedUs=0; uint32_t updates=0, episodes=0, resets=0, deactivations=0; } stats[COUNT];
  uint32_t flags=0, timestampUs=0, sequence=0, updates=0, flowUpdates=0;
  uint32_t timingRecoveredWithoutPiReset=0,controllerAttitudeNonfinite=0;
  uint32_t activations=0,deactivations=0,lastActivationUs=0,lastDeactivationUs=0;
  uint64_t activeUs=0,longestActiveUs=0,totalActiveUs=0;
  uint32_t overrideRoll=0,overridePitch=0,overrideRollUpdates=0,overridePitchUpdates=0;
  uint32_t rollResets=0,pitchResets=0;
  Reason block=PRIMING,rollBlock=PRIMING,pitchBlock=PRIMING,estimator=PRIMING;
  Reason resetRoll=OK,resetPitch=OK,lastDeactivation=OK,airborneReason=DISARMED;
  bool observed=false, active=false, rollOverride=false,pitchOverride=false;
  static Reason piReset(const FlowVelocityPi& p,Reason blocked) {
    switch(p.lastReset){
      case FlowVelocityPi::DENIED:return blocked==OK?UNKNOWN:blocked;
      case FlowVelocityPi::NONFINITE:return NONFINITE;
      case FlowVelocityPi::DT:return PI_DT;
      case FlowVelocityPi::GAIN:return GAIN;
      case FlowVelocityPi::ACTIVATION:return ACTIVATION;
      default:return CONFIG_RESET;
    }
  }
  template<class T,class I> static Reason detail(const T& t,const I& in,const char* reason,uint32_t now) {
    if(!std::strcmp(reason,"velocity_invalid")) {
      if(in.velocity.revision!=in.config.revision)return REVISION;
      if(uint32_t(now-in.velocity.timestampUs)>=std::min(uint32_t(in.config.timeoutMs)*1000u,120000u))return VELOCITY_STALE;
      if(!in.velocity.valid){
        auto r=code(in.velocity.gateReason);
        // Legacy/test producers can supply only the pre-existing reason.
        if(!std::strcmp(in.velocity.gateReason,"not_ready")||r==UNKNOWN||r==OK)r=code(in.velocity.reason);
        if(r!=UNKNOWN&&r!=OK)return r;
      }
      if(!in.velocity.heightValid)return HEIGHT;
      return VELOCITY_INVALID;
    }
    if(!std::strcmp(reason,"velocity_timing_invalid"))return !in.velocity.timingValid?TIMING:GYRO;
    (void)t; return code(reason);
  }
  template<class T,class I,class G> void observe(const T& t,const I& in,const G& g,uint32_t now,
      const FlowVelocityPi& x,const FlowVelocityPi& y,uint32_t beforeX,uint32_t beforeY,bool changed) {
    const bool pi=in.config.velocity.mode==1;
    const bool nextActive=pi&&g.angleMode&&(t.active||t.pitchActive);
    const bool ro=!t.inside,po=!t.pitchInside;
    Reason rb=pi?detail(t,in,t.reason,now):DIRECT,pb=pi?detail(t,in,t.pitchReason,now):DIRECT;
    if(pi&&!t.active&&!std::strcmp(t.reason,"waiting_velocity_or_gain"))rb=piReset(x,UNKNOWN);
    if(pi&&!t.pitchActive&&!std::strcmp(t.pitchReason,"waiting_velocity_or_gain"))pb=piReset(y,UNKNOWN);
    const Reason nextBlock=rb!=OK?rb:pb;
    if(observed){
      const uint32_t dt=now-timestampUs;
      if(block!=OK)stats[block].blockedUs+=dt;
      if(active){activeUs+=dt;totalActiveUs+=dt;longestActiveUs=std::max(longestActiveUs,activeUs);}
    }
    if(nextActive&&!active){++activations;lastActivationUs=now;activeUs=0;}
    if(active&&!nextActive){++deactivations;lastDeactivationUs=now;lastDeactivation=nextBlock;++stats[nextBlock].deactivations;}
    if(!nextActive)activeUs=0;
    if(nextBlock!=OK){++stats[nextBlock].updates;if(!observed||block!=nextBlock)++stats[nextBlock].episodes;}
    resetRoll=resetPitch=OK;
    const auto record=[&](const FlowVelocityPi& p,uint32_t n,Reason b,Reason& out,uint32_t& total){
      if(!n)return;
      total+=n;out=pi?piReset(p,b):DIRECT;
      // A configuration reset may precede update's denial or activation reset.
      if(pi&&changed){++stats[CONFIG_RESET].resets;--n;}
      stats[out].resets+=n;
    };
    record(x,x.resets-beforeX,rb,resetRoll,rollResets);
    record(y,y.resets-beforeY,pb,resetPitch,pitchResets);
    if(ro){++overrideRollUpdates;if(!rollOverride)++overrideRoll;}
    if(po){++overridePitchUpdates;if(!pitchOverride)++overridePitch;}
    if(!observed||sequence!=in.sequence)++flowUpdates;
    ++updates;sequence=in.sequence;timestampUs=now;observed=true;active=nextActive;
    block=nextBlock;rollBlock=rb;pitchBlock=pb;rollOverride=ro;pitchOverride=po;
    airborneReason=t.airborne?OK:code(t.airborneReason);
    estimator=code(in.velocity.gateReason);
    if(!std::strcmp(in.velocity.gateReason,"not_ready")||estimator==UNKNOWN)estimator=code(in.velocity.reason);
    flags=0;
    const auto setFlag=[&](unsigned b,bool v){if(v)flags|=uint32_t(1)<<b;};
    setFlag(0,g.armed);setFlag(1,g.angleMode);setFlag(2,g.rxValid);setFlag(3,g.noFailsafe);setFlag(4,g.receiver);setFlag(5,g.throttle);
    setFlag(6,t.airborne);setFlag(7,!std::strcmp(t.airborneReason,"activation_dwell"));
    setFlag(8,t.eligibility&(1<<3));setFlag(9,in.velocity.timingValid);setFlag(10,in.calibrated);setFlag(11,t.imuValid);
    setFlag(12,in.velocity.heightValid);setFlag(13,in.velocity.gyroTimingValid);setFlag(14,in.velocity.rotationValid);setFlag(15,in.velocity.valid);
    setFlag(16,ro);setFlag(17,po);setFlag(18,nextActive);setFlag(19,x.resets!=beforeX||y.resets!=beforeY);
    setFlag(20,pi&&t.active);setFlag(21,pi&&t.pitchActive);setFlag(22,pi);setFlag(23,in.config.enable);
    setFlag(24,uint32_t(now-in.publishedUs)<50000);setFlag(25,in.flowValid);setFlag(26,in.velocity.revision==in.config.revision);
    setFlag(27,uint32_t(now-in.velocity.timestampUs)<(in.config.velocity.mode==1?std::min(uint32_t(in.config.timeoutMs)*1000u,120000u):uint32_t(in.config.timeoutMs)*1000u));
    setFlag(28,t.newFrame);setFlag(29,changed);setFlag(30,g.attitude);
  }
  void encode(int16_t* out,uint32_t now) const {
    const uint32_t f=flags|((!observed||uint32_t(now-timestampUs)>=50000)?0x80000000u:0);
    out[0]=int16_t(f);out[1]=int16_t(f>>16);
    out[2]=int16_t(unsigned(rollBlock)|(unsigned(pitchBlock)<<8));
    out[3]=int16_t(unsigned(resetRoll)|(unsigned(resetPitch)<<8));
    out[4]=int16_t(unsigned(estimator)|(unsigned(airborneReason)<<8));out[5]=int16_t(sequence&0xffff);
    out[6]=int16_t(updates&0xffff);out[7]=int16_t(std::min(uint64_t(32767),activeUs/1000));
  }
  template<class S> void print(S& s,char* b,size_t n,uint32_t now) const {
    std::snprintf(b,n,"FLOW_ACTIVE_GATE observed=%u snapshot_age_us=%lu stale=%u sequence=%lu control_updates=%lu observed_flow_changes=%lu flags=0x%08lx active=%u roll_reason=%s pitch_reason=%s estimator_reason=%s reset_roll=%s reset_pitch=%s airborne_reason=%s\n",
      unsigned(observed),(unsigned long)(now-timestampUs),unsigned(!observed||uint32_t(now-timestampUs)>=50000),(unsigned long)sequence,(unsigned long)updates,(unsigned long)flowUpdates,(unsigned long)flags,unsigned(active),name(rollBlock),name(pitchBlock),name(estimator),name(resetRoll),name(resetPitch),name(airborneReason));s.print(b);
    std::snprintf(b,n,"timing_glitch_recovered_without_PI_reset=%lu controller_attitude_nonfinite=%lu\n",(unsigned long)timingRecoveredWithoutPiReset,(unsigned long)controllerAttitudeNonfinite);s.print(b);
    static const char* const gates[]={"armed","angle_mode","rx_valid","no_failsafe","receiver_gate","throttle_above_minCheck","airborne","activation_dwell","flow_fresh","flow_timing_valid","bias_calibrated","imu_valid","height_valid","gyro_coverage_valid","rotation_valid","velocity_valid","roll_pilot_override","pitch_pilot_override","controller_active","PI_reset_this_update","roll_active","pitch_active","velocity_PI_mode","enabled","source_fresh","flow_measurement_valid","revision_matches","velocity_fresh","new_flow_frame","config_reset","attitude_finite"};
    for(unsigned i=0;i<31;++i){std::snprintf(b,n,"%s=%u\n",gates[i],unsigned((flags>>i)&1));s.print(b);}
    std::snprintf(b,n,"inactive_to_active=%lu active_to_inactive=%lu last_activation_us=%lu last_deactivation_us=%lu last_deactivation_reason=%s active_duration_us=%llu longest_active_us=%llu total_active_us=%llu\n",
      (unsigned long)activations,(unsigned long)deactivations,(unsigned long)lastActivationUs,(unsigned long)lastDeactivationUs,name(lastDeactivation),(unsigned long long)activeUs,(unsigned long long)longestActiveUs,(unsigned long long)totalActiveUs);s.print(b);
    std::snprintf(b,n,"roll_override_entries=%lu pitch_override_entries=%lu roll_override_updates=%lu pitch_override_updates=%lu roll_reset_calls=%lu pitch_reset_calls=%lu times_at_snapshot=1 counters_since_boot=1\n",
      (unsigned long)overrideRoll,(unsigned long)overridePitch,(unsigned long)overrideRollUpdates,(unsigned long)overridePitchUpdates,(unsigned long)rollResets,(unsigned long)pitchResets);s.print(b);
    for(unsigned i=0;i<COUNT;++i){std::snprintf(b,n,"reason=%s blocked_updates=%lu blocked_episodes=%lu blocked_us=%llu PI_reset_calls=%lu active_to_inactive=%lu\n",name(i),(unsigned long)stats[i].updates,(unsigned long)stats[i].episodes,(unsigned long long)stats[i].blockedUs,(unsigned long)stats[i].resets,(unsigned long)stats[i].deactivations);s.print(b);}
  }
};
}
