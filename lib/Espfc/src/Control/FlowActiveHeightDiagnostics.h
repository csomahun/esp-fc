#pragma once
#include "Control/TofHeightDiagnostics.h"
namespace Espfc {
// Compact causal context: selected/ToF values from one serial-owned observation.
struct FlowHeightContext {
  uint32_t observedUs=0,selectedAgeUs=0,tofAgeUs=0,sequence=0;
  float selected=0,filtered=0,minHeight=0,maxHeight=0;
  uint16_t rawMm=0,flags=0,causes=0;
  uint8_t source=0,policy=0,status=0;
  HeightReject selectedReason=HeightReject::FRAME_UNAVAILABLE,tofReason=HeightReject::NO_SAMPLE,estimatorReason=HeightReject::FRAME_UNAVAILABLE;
  bool known=false;
  enum Cause { NO_SOURCE, BELOW_MIN, ABOVE_MAX, STALE_120, TOF_INVALID, SOURCE_CHANGE,
    RAW_BELOW, RAW_ABOVE, STATUS_INVALID, TILT_INVALID, IMU_DEPENDENCY, CAUSE_COUNT };
  static const char* causeName(unsigned i){static const char* const names[]={"no_selected_source","below_estimator_min","above_estimator_max","selected_age_ge_120ms","tof_invalid","source_change","tof_raw_below_range","tof_raw_above_range","tof_status_invalid","tilt_invalid","imu_invalid_dependency"};return names[i];}
  void capture(const TofHeightDiagnostics& d,const FlowVelocitySample& v) {
    known=true;observedUs=d.timestampUs;sequence=v.sequence;
    selected=d.selected;filtered=d.tof.filtered;minHeight=d.estimatorMin;maxHeight=d.estimatorMax;
    selectedAgeUs=d.timestampUs-d.selectedUs;tofAgeUs=d.timestampUs-d.tof.timestampUs;
    source=d.source;policy=d.policy;status=d.tof.rangeStatus;rawMm=d.tof.distanceMm;flags=d.flags;
    selectedReason=d.reason;tofReason=d.tofReason;estimatorReason=v.heightGateReason;
    causes=0;const auto mark=[&](Cause c,bool b){if(b)causes|=uint16_t(1u<<c);};
    const bool present=flags&1,selectedPresent=source!=0;
    mark(NO_SOURCE,!selectedPresent);
    mark(BELOW_MIN,selectedPresent&&std::isfinite(selected)&&selected<minHeight);
    mark(ABOVE_MAX,selectedPresent&&std::isfinite(selected)&&selected>maxHeight);
    mark(STALE_120,selectedPresent&&selectedAgeUs>=120000);
    mark(TOF_INVALID,(flags&(1<<11))&&tofReason!=HeightReject::NONE);
    mark(SOURCE_CHANGE,v.heightGateReason==HeightReject::SOURCE_CHANGED);
    mark(RAW_BELOW,present&&d.tof.distance<d.tof.sampleMin);
    mark(RAW_ABOVE,present&&d.tof.distance>d.tof.sampleMax);
    mark(STATUS_INVALID,present&&!(d.tof.sampleFlags&1));
    mark(TILT_INVALID,present&&(d.tof.sampleFlags&4)&&!(d.tof.sampleFlags&8));
    mark(IMU_DEPENDENCY,present&&!(d.tof.sampleFlags&4));
  }
  HeightReject detailedReason()const {
    if(estimatorReason==HeightReject::SOURCE_CHANGED)return HeightReject::SOURCE_CHANGED;
    return selectedReason;
  }
};
struct FlowActiveHeightDiagnostics {
  FlowHeightContext context;
  uint32_t timestampUs=0,flowSequence=0;
  uint32_t observations=0,heightInvalidObservations=0;
  uint32_t counts[FlowHeightContext::CAUSE_COUNT]={},duringInvalid[FlowHeightContext::CAUSE_COUNT]={},armedInvalid[FlowHeightContext::CAUSE_COUNT]={};
  uint16_t flags=0,blocks=0;
  uint8_t estimator=0;
  bool latched=false;
  template<class I,class A> void observe(const I& in,const A& active,uint32_t now) {
    const bool heightFault=active.estimator==A::HEIGHT||active.estimator==A::HEIGHT_SOURCE;
    latched=heightFault&&in.heightFailure.known&&in.heightFailure.sequence==in.velocity.sequence;
    if(latched)context=in.heightFailure;else context.capture(in.tofDiag,in.velocity);
    // Keep the latched source-change invalidation visible even if a later height check also fails.
    if(active.estimator==A::HEIGHT_SOURCE)context.causes|=1u<<FlowHeightContext::SOURCE_CHANGE;
    timestampUs=now;flowSequence=in.velocity.sequence;estimator=active.estimator;
    blocks=unsigned(active.rollBlock)|(unsigned(active.pitchBlock)<<8);
    ++observations;if(heightFault)++heightInvalidObservations;
    for(unsigned i=0;i<FlowHeightContext::CAUSE_COUNT;++i)if(context.causes&(1u<<i)){
      ++counts[i];if(heightFault){++duringInvalid[i];if(active.flags&1)++armedInvalid[i];}
    }
    // ToF sample bits remain those of the selected causal context, not a newer sensor sample.
    flags=(context.flags&0x7f); // present, fresh, raw status/range, sample IMU/tilt, selected valid
    if(context.flags&(1<<10))flags|=1<<7; // filtered height valid
    if(in.velocity.heightValid)flags|=1<<8;
    if(in.velocity.valid)flags|=1<<9;
    if(active.active)flags|=1<<10;
    if(active.flags&1)flags|=1<<11;
    if(context.source&&context.selectedAgeUs>=120000)flags|=1<<12;
    if(active.flags&(1u<<24))flags|=1<<13;
    if(latched)flags|=1<<14;
  }
  void encode(int16_t* out,uint32_t now)const {
    out[0]=std::isfinite(context.selected)&&context.source?hoverLogValue(context.selected):INT16_MIN;
    out[1]=context.flags&1?int16_t(std::min(32767u,unsigned(context.rawMm))):-1;
    out[2]=context.source?int16_t(std::min(32767u,context.selectedAgeUs/1000)):-1;
    // Three source bits, five reason bits, eight ToF-age bits; 255 unavailable, 254 saturated.
    const unsigned age=context.flags&1?std::min(254u,context.tofAgeUs/1000):255;
    out[3]=int16_t((context.source&7)|(unsigned(context.detailedReason())<<3)|(age<<8));
    out[4]=int16_t(flags|((!context.known||uint32_t(now-timestampUs)>=50000)?0x8000:0));
    static_assert(unsigned(HeightReject::SOURCE_CHANGED)<32,"height reasons fit five bits");
    out[5]=int16_t((estimator&63)|(unsigned(context.estimatorReason)<<6)|(unsigned(context.tofReason)<<11));
    out[6]=int16_t(blocks);out[7]=int16_t(flowSequence&65535);
  }
  template<class S>void print(S& s,char* b,size_t n,uint32_t now)const {
    std::snprintf(b,n,"FLOW_ACTIVE_HEIGHT known=%u snapshot_age_us=%lu causal_context_age_us=%lu latched_height_failure=%u source=%u policy=%u selected_mm=%.7g selected_age_us=%lu raw_tof_mm=%u filtered_tof_mm=%.7g tof_age_us=%lu tof_status=%u selected_reason=%s tof_reason=%s estimator_height_reason=%s flags=%u estimator_min_m=%.7g estimator_max_m=%.7g\n",
      unsigned(context.known),(unsigned long)(now-timestampUs),(unsigned long)(timestampUs-context.observedUs),unsigned(latched),unsigned(context.source),unsigned(context.policy),double(context.selected*1000),(unsigned long)context.selectedAgeUs,unsigned(context.rawMm),double(context.filtered*1000),(unsigned long)context.tofAgeUs,unsigned(context.status),heightRejectName(context.selectedReason),heightRejectName(context.tofReason),heightRejectName(context.estimatorReason),unsigned(flags),double(context.minHeight),double(context.maxHeight));s.print(b);
    std::snprintf(b,n,"height_observations=%lu height_fault_observations=%lu units=controller_observations independent_conditions=1 diagnostic_age_boundary_us=120000 actual_estimator_age_boundary_us=250000\n",(unsigned long)observations,(unsigned long)heightInvalidObservations);s.print(b);
    for(unsigned i=0;i<FlowHeightContext::CAUSE_COUNT;++i){std::snprintf(b,n,"height_condition=%s observations=%lu during_height_fault=%lu armed_height_fault=%lu\n",FlowHeightContext::causeName(i),(unsigned long)counts[i],(unsigned long)duringInvalid[i],(unsigned long)armedInvalid[i]);s.print(b);}
  }
};
}
