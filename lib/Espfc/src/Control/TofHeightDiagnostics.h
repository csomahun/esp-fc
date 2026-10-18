#pragma once
#include "Hover.h"
#include "FlowVelocity.h"
#include <cstdio>
namespace Espfc {
inline const char* heightRejectName(HeightReject r) {
  static const char* const names[]={"none","no_sample","tof_stale","sensor_status_invalid","raw_below_min","raw_above_max",
    "excessive_tilt","imu_invalid","source_unavailable","source_selection_failure","i2c_update_failure","update_timeout",
    "tof_disabled","not_initialized","config_invalid","vertical_below_min","vertical_above_max","estimator_below_min",
    "estimator_above_max","selected_height_stale","selected_height_nonfinite","frame_unavailable","source_changed"};
  const unsigned i=unsigned(r);return i<sizeof(names)/sizeof(*names)?names[i]:"unknown";
}
// Serial-owned observation, passed through existing FLOW mailboxes. Never gates control.
struct TofHeightDiagnostics {
  TofState tof;
  uint32_t timestampUs=0,selectedUs=0,frameUs=0;
  float selected=0,estimatorMin=0,estimatorMax=0;
  uint16_t flags=0;
  uint8_t source=0,estimatorSource=0,policy=0;
  HeightReject tofReason=HeightReject::NO_SAMPLE,reason=HeightReject::SOURCE_UNAVAILABLE,frameReason=HeightReject::FRAME_UNAVAILABLE;
  static HeightReject tofRejection(const HoverInput& in,uint32_t now,const HoverSettings* selectionConfig=nullptr) {
    const auto& t=in.tof;
    const auto& config=selectionConfig?*selectionConfig:in.config;
    if(!config.tofEnable)return HeightReject::SENSOR_DISABLED;
    if(!config.valid())return HeightReject::CONFIG;
    if(t.error==TofError::BUS)return HeightReject::BUS;
    if(t.error==TofError::TIMEOUT)return HeightReject::UPDATE_TIMEOUT;
    if(!t.sequence)return HeightReject::NO_SAMPLE;
    if(uint32_t(now-t.timestampUs)>=TofState::FRESH_US)return HeightReject::STALE;
    if(!t.initialized)return HeightReject::NOT_INITIALIZED;
    return t.valid?HeightReject::NONE:t.reject;
  }
  template<class Height> static HeightReject selectionReason(const HoverInput& in,const Height& h,const FlowVelocitySettings& c,uint32_t now,const HoverSettings* selectionConfig=nullptr) {
    const auto& config=selectionConfig?*selectionConfig:in.config;
    if(config.heightSource<0||config.heightSource>3)return HeightReject::SELECTION_FAILURE;
    if(!h.valid){
      if(config.heightSource==1)return tofRejection(in,now,selectionConfig)==HeightReject::NONE?HeightReject::SELECTION_FAILURE:tofRejection(in,now,selectionConfig);
      return HeightReject::SOURCE_UNAVAILABLE;
    }
    if(!h.source||h.source>4||(config.heightSource==1&&h.source!=4)||
      (config.heightSource==2&&h.source!=2&&h.source!=3)||(config.heightSource==3&&h.source!=1))return HeightReject::SELECTION_FAILURE;
    if(!std::isfinite(h.meters))return HeightReject::NONFINITE;
    if(h.meters<c.minHeight)return HeightReject::ESTIMATOR_BELOW_MIN;
    if(h.meters>c.maxHeight)return HeightReject::ESTIMATOR_ABOVE_MAX;
    if(uint32_t(now-h.timestampUs)>=heightFreshnessUs(h,250000))return HeightReject::SELECTED_STALE;
    return HeightReject::NONE;
  }
  template<class Height> void capture(const HoverInput& in,const Height& h,const FlowVelocitySettings& c,const FlowVelocitySample& v,uint32_t now,HeightReject lastFrameReason,const HoverSettings* selectionConfig=nullptr) {
    const auto& config=selectionConfig?*selectionConfig:in.config;
    tof=in.tof;timestampUs=now;selectedUs=h.timestampUs;selected=h.meters;source=h.source;
    estimatorSource=v.heightSource;policy=uint8_t(config.heightSource);estimatorMin=c.minHeight;estimatorMax=c.maxHeight;
    frameUs=v.timestampUs;frameReason=lastFrameReason;tofReason=tofRejection(in,now,selectionConfig);reason=selectionReason(in,h,c,now,selectionConfig);
    const bool present=tof.sequence!=0;
    flags=uint16_t(present)|(uint16_t(present&&uint32_t(now-tof.timestampUs)<TofState::FRESH_US)<<1)|
      (uint16_t(present&&(tof.sampleFlags&1))<<2)|(uint16_t(present&&(tof.sampleFlags&2))<<3)|
      (uint16_t(present&&(tof.sampleFlags&4))<<4)|(uint16_t(present&&(tof.sampleFlags&8))<<5)|
      (uint16_t(h.valid)<<6)|(uint16_t(v.heightValid)<<7)|(uint16_t(tof.initialized)<<8)|
      (uint16_t(reason==HeightReject::NONE)<<9)|(uint16_t(tof.valid)<<10)|(uint16_t(config.tofEnable!=0)<<11)|
      (uint16_t(tofReason!=HeightReject::NONE)<<12)|(uint16_t(tof.updateCalls&&(uint32_t(now-tof.lastUpdateUs)>=50000||tof.lastUpdateGapUs>=50000))<<13)|
      (uint16_t(tof.error==TofError::BUS)<<14);
  }
  void encode(int16_t* d,uint32_t now) const {
    static_assert(unsigned(HeightReject::FRAME_UNAVAILABLE)<32,"Height diagnostic reason packing");
    d[0]=hoverLogValue(tof.distanceMm,1);d[1]=hoverLogValue(selected);
    d[2]=tof.sequence?int16_t(std::min(32767u,uint32_t(timestampUs-tof.timestampUs)/1000)):-1;
    d[3]=tof.sequence?int16_t(tof.rangeStatus):-1;
    d[4]=(tof.sequence&&std::isfinite(tof.roll)&&std::isfinite(tof.pitch))?hoverLogValue(std::max(std::fabs(tof.roll),std::fabs(tof.pitch))*57.2957795f,100):-1;
    d[5]=int16_t(source);d[6]=int16_t((uint16_t(frameReason)<<10)|(uint16_t(tofReason)<<5)|uint8_t(reason));
    d[7]=int16_t(flags|(uint16_t(uint32_t(now-timestampUs)>=50000)<<15));
  }
  template<class Stream> void print(Stream& s,char* b,size_t n,uint32_t now)const {
    std::snprintf(b,n,"controller_height_data=%s last_valid_tof_age_us=%lu tof_grace_uses=%lu tof_grace_expirations=%lu tof_imu_retained=%d tof_imu_grace_uses=%lu tof_imu_grace_expirations=%lu\n",
      source==4?(tof.fresh(now)?(tof.retained?"retained_last_valid":"live_current"):"unavailable"):source?"other_source":"unavailable",(unsigned long)(now-tof.controlTimestampUs()),(unsigned long)tof.graceUses,(unsigned long)tof.graceExpirations,int(tof.imuRetained),(unsigned long)tof.imuGraceUses,(unsigned long)tof.imuGraceExpirations);s.print(b);
    std::snprintf(b,n,"estimator_height_data=%s\n",reason==HeightReject::NONE&&source==4&&tof.fresh(now)?(tof.retained?"RETAINED_TOF":"LIVE_TOF"):reason==HeightReject::NONE&&source?"OTHER_SOURCE":"INVALID");s.print(b);
    int16_t d[8];encode(d,now);
    std::snprintf(b,n,"TOF_HEIGHT_DIAG raw_mm=%u selected_mm=%.7g tof_age_ms=%ld raw_range_status=%d max_abs_roll_pitch_deg=%.7g source=%u estimator_source=%u policy=%u reason=%s reason_code=%u frame_reason=%s frame_reason_code=%u flags=%u snapshot_age_us=%lu frame_age_us=%lu\n",
      unsigned(tof.distanceMm),double(selected*1000),long(d[2]),int(d[3]),double(d[4])*.01,unsigned(source),unsigned(estimatorSource),unsigned(policy),heightRejectName(reason),unsigned(reason),heightRejectName(frameReason),unsigned(frameReason),unsigned(uint16_t(d[7])),(unsigned long)(now-timestampUs),(unsigned long)(timestampUs-frameUs));s.print(b);
    std::snprintf(b,n,"sample_present=%d tof_fresh_age=%d raw_status_valid=%d within_tof_raw_range=%d sample_imu_valid=%d tilt_valid=%d selected_valid=%d estimator_height_valid=%d selected_bounded_fresh=%d initialized=%d tof_valid=%d tof_enabled=%d snapshot_stale=%d tof_reason=%s tof_error_code=%u sensor_present=%d\n",
      !!(flags&1),!!(flags&2),!!(flags&4),!!(flags&8),!!(flags&16),!!(flags&32),!!(flags&64),!!(flags&128),!!(flags&512),int(tof.initialized),int(tof.valid),!!(flags&2048),!!(uint16_t(d[7])&32768),heightRejectName(tofReason),unsigned(tof.error),int(tof.present));s.print(b);
    std::snprintf(b,n,"sample_roll_rad=%.7g sample_pitch_rad=%.7g last_computed_vertical_m=%.7g filtered_m=%.7g last_computed_tilt_factor=%.7g sample_tof_min_m=%.7g sample_tof_max_m=%.7g sample_max_tilt_deg=%.7g estimator_min_m=%.7g estimator_max_m=%.7g selected_age_us=%lu tof_timeout_us=150000 estimator_tof_timeout_us=150000 estimator_other_height_timeout_us=250000 last_update_imu_age_us=%lu\n",
      double(tof.roll),double(tof.pitch),double(tof.vertical),double(tof.filtered),double(tof.tiltFactor),double(tof.sampleMin),double(tof.sampleMax),double(tof.sampleMaxTilt),double(estimatorMin),double(estimatorMax),(unsigned long)(timestampUs-selectedUs),(unsigned long)tof.imuAgeUs);s.print(b);
    std::snprintf(b,n,"sequence=%lu invalid_count=%lu timeout_count=%lu update_calls=%lu update_age_us=%lu last_update_gap_us=%lu max_update_gap_us=%lu max_sample_gap_us=%lu not_ready_count=%lu phase=%u bus_failures=%lu last_failure_phase=%u ready_us=%lu result_read_us=%lu ready_to_clear_us=%lu transaction_us=%lu max_transaction_us=%lu transactions=%lu\n",
      (unsigned long)tof.sequence,(unsigned long)tof.invalidCount,(unsigned long)tof.timeoutCount,(unsigned long)tof.updateCalls,(unsigned long)(timestampUs-tof.lastUpdateUs),(unsigned long)tof.lastUpdateGapUs,(unsigned long)tof.maxUpdateGapUs,(unsigned long)tof.maxSampleGapUs,(unsigned long)tof.notReadyCount,unsigned(tof.phase),(unsigned long)tof.busFailures,unsigned(tof.lastFailurePhase),(unsigned long)tof.readyUs,(unsigned long)tof.resultReadUs,(unsigned long)tof.completionLatencyUs,(unsigned long)tof.transactionUs,(unsigned long)tof.maxTransactionUs,(unsigned long)tof.transactions);s.print(b);
    s.print("values_at_snapshot; raw_status_is_device_nibble_not_PAL; last_update_imu_age_unknown=4294967295; physical_exposure_latency=UNKNOWN; I2C_electrical_cause=UNKNOWN\n");
  }
};
}
