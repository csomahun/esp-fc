#pragma once
#include "Control/FlowVelocity.h"
#include "Control/FlowYawDiagnostics.h"
#include <cstring>
#include "FlowRotationSettle.h"
#include <type_traits>
#include <cstddef>
namespace Espfc { namespace Diagnostic {
class FlowRotationCapture {
public:
  enum State {IDLE,CAPTURING,DUMPING,COMPLETE,CANCELLED,ABORTED_ARMED};
  static constexpr unsigned CAPACITY=256, SEGMENTED_CAPACITY=384;
  State state=IDLE;
  unsigned count=0,dropped=0;
  bool translation=false, configurationChanged=false, segmented=false;
  const char* abortReason="none";
  bool settlePassed=false;
  FlowRotationSettle settle;
  FlowVelocitySettings settings;
  FlowYawSettings yawSettings;
  uint32_t revision=0,biasEpoch=0;
  int swapXY=0,invertX=0,invertY=0;
  struct Summary {
    unsigned valid=0, unknownTime=0;
    double validTime=0,invalidTime=0,sumX=0,sumY=0,squareX=0,squareY=0;
    double sumVx=0,sumVy=0,squareVx=0,squareVy=0,maxVx=0,maxVy=0,dx=0,dy=0;
  };
  Summary summary() const {
    Summary a;
    for(unsigned i=0;i<count;++i) {
      const auto& v=this->sample(i);
      a.sumX+=v.translationX;a.sumY+=v.translationY;
      a.squareX+=double(v.translationX)*v.translationX;a.squareY+=double(v.translationY)*v.translationY;
      const bool dt=std::isfinite(v.dt)&&v.dt>0&&v.dt<=0.12f;
      if(!dt)++a.unknownTime;
      if(!v.valid||!dt) {if(dt)a.invalidTime+=v.dt;continue;}
      ++a.valid;a.validTime+=v.dt;a.sumVx+=v.lateral;a.sumVy+=v.longitudinal;
      a.squareVx+=double(v.lateral)*v.lateral;a.squareVy+=double(v.longitudinal)*v.longitudinal;
      a.maxVx=fmax(a.maxVx,fabs(v.lateral));a.maxVy=fmax(a.maxVy,fabs(v.longitudinal));
      a.dx+=double(v.lateral)*v.dt;a.dy+=double(v.longitudinal)*v.dt;
    }
    return a;
  }
  const char* analyze(char axis,float actual,float& oldScale,float& measured,float& proposed) const {
    const auto f=translationFit();if(strcmp(f.reason,"ready"))return f.reason;
    if(axis!='X'&&axis!='Y')return "axis_must_be_X_or_Y";
    if(!std::isfinite(actual)||fabsf(actual)<.05f||fabsf(actual)>10)return "actual_distance_out_of_range";
    const unsigned k=axis=='Y';const int invert=k?invertY:invertX;
    const double signedIntegral=(invert?1:-1)*f.weighted[k];
    if(fabs(signedIntegral)<1e-6||actual*signedIntegral<=0)return "direction_mismatch_or_no_motion";
    if(fabs(f.weighted[1-k])>.25*fabs(f.weighted[k]))return "excess_cross_axis_motion";
    oldScale=k?settings.scaleY:settings.scaleX;measured=oldScale*signedIntegral;proposed=actual/signedIntegral;
    return std::isfinite(proposed)&&proposed>0&&proposed<=.1f?"PROPOSAL_ONLY_not_applied":"scale_out_of_range";
  }

  uint32_t captureId() const {return _start;}
  enum Segment { STILL, ROLL_FIT, TRANSFER_IGNORED, SETTLE_IGNORED, PITCH_FIT };
  Segment phase(uint32_t timestamp) const {
    const uint32_t t=timestamp-_start;
    if(t>=1000000&&t<4000000)return ROLL_FIT;
    if(t>=4000000&&t<7000000)return TRANSFER_IGNORED;
    if(t>=7000000&&t<8000000)return SETTLE_IGNORED;
    if(t>=8000000&&t<11000000)return PITCH_FIT;
    return STILL;
  }
  static const char* phaseName(Segment p){switch(p){case ROLL_FIT:return "ROLL_FIT";case PITCH_FIT:return "PITCH_FIT";case TRANSFER_IGNORED:return "TRANSFER_IGNORED";case SETTLE_IGNORED:return "SETTLE_IGNORED";default:return "STILL";}}
  bool activeRow(const FlowVelocitySample& v) const {
    if(!segmented)return true;
    const auto p=phase(v.timestampUs);
    return (p==ROLL_FIT||p==PITCH_FIT)&&phase(v.intervalStartUs)==p&&
      uint32_t(v.timestampUs-v.intervalStartUs)>0&&uint32_t(v.timestampUs-v.intervalStartUs)<=120000;
  }
  // Called on existing serial service, including gaps between FLOW frames.
  // Stationary is MotionEstimator::stationary: fresh finite IMU, gyro norm <=.05,
  // acceleration magnitude within gravity +/-.5. Attitude excursion uses .035 rad.
  void service(uint32_t now,bool arm,bool validBias,uint32_t epoch,uint32_t rev,float bx,float by,
               const FlowRotationSettle::Imu& imu) {
    if(!segmented||state!=CAPTURING)return;
    settle.begin(now-_start);
    if(arm){abortReason="armed";state=ABORTED_ARMED;return;}
    if(!validBias||epoch!=biasEpoch||(_configured&&rev!=revision)||
       (count&&(bx!=this->sample(0).biasX||by!=this->sample(0).biasY))){
      settle.latch(!validBias?"bias_invalid":"context_changed",now,_start);
      configurationChanged=true;fail("configuration_or_bias_changed");return;
    }
    settle.observeImu(now,_start,imu);
    checkSettle(now);
  }
  struct SegmentStats {unsigned total=0,used=0,rejected=0;double excitation[2]={};bool timing=true,bias=true,attitude=true;};
  SegmentStats segmentStats(Segment p) const {
    SegmentStats f;
    for(unsigned i=0;i<count;++i){const auto& v=this->sample(i);if(phase(v.timestampUs)!=p)continue;++f.total;
      f.timing &= v.timingValid&&v.gyroTimingValid&&std::isfinite(v.dt)&&v.dt>=.005f&&v.dt<=.12f;
      f.bias &= v.calibrated;
      f.attitude &= std::isfinite(v.attitudeRoll)&&std::isfinite(v.attitudePitch)&&fabsf(v.attitudeRoll)<=.349066f&&fabsf(v.attitudePitch)<=.349066f;
      if(!activeRow(v)||!rotationRowUsable(v)){++f.rejected;continue;}
      ++f.used;f.excitation[0]+=double(v.deltaRoll)*v.deltaRoll;f.excitation[1]+=double(v.deltaPitch)*v.deltaPitch;
    }
    if(f.used)for(auto& x:f.excitation)x=sqrt(x/f.used);
    return f;
  }
  void segmentsReport(char* out,size_t n) const {
    const auto r=segmentStats(ROLL_FIT),p=segmentStats(PITCH_FIT);
    unsigned transfer=0,settle=0,ignored=0;for(unsigned i=0;i<count;++i){transfer+=phase(this->sample(i).timestampUs)==TRANSFER_IGNORED;settle+=phase(this->sample(i).timestampUs)==SETTLE_IGNORED;ignored+=!activeRow(this->sample(i));}
    size_t used=std::snprintf(out,n,"FLOWROT SEGMENTS mode=SEGMENTED stored_rows=%u ignored_rows=%u transfer_rows_ignored=%u settle_rows_ignored=%u final_rows_used=%u settle_passed=%d reason=%s\n",count,ignored,transfer,settle,r.used+p.used,int(settlePassed),abortReason);
    for(unsigned j=0;j<2&&used<n;++j){const auto& f=j?p:r;used+=std::snprintf(out+used,n-used,"FLOWROT PHASE name=%s rows_total=%u rows_used=%u rows_rejected=%u roll_excitation_rms=%.9g pitch_excitation_rms=%.9g leakage_ratio=%.9g timing_ok=%d bias_valid=%d attitude_ok=%d leakage_limit=NONE\n",j?"PITCH_PHASE":"ROLL_PHASE",f.total,f.used,f.rejected,f.excitation[0],f.excitation[1],f.excitation[j]?f.excitation[1-j]/f.excitation[j]:NAN,int(f.timing&&f.total),int(f.bias&&f.total),int(f.attitude&&f.total));}
  }
  static bool rotationRowUsable(const FlowVelocitySample& v) {
    return std::isfinite(v.dt)&&std::isfinite(v.deltaRoll)&&std::isfinite(v.deltaPitch)&&v.calibrated&&v.timingValid&&v.gyroTimingValid
      &&std::isfinite(v.correctedX)&&std::isfinite(v.correctedY)&&std::isfinite(v.attitudeRoll)&&std::isfinite(v.attitudePitch)
      &&fabsf(v.attitudeRoll)<=.349066f&&fabsf(v.attitudePitch)<=.349066f&&v.dt>=.005f&&v.dt<=.12f;
  }
  struct RotationFit {
    unsigned accepted=0,rejected=0;double k[4]={},r2[2]={},rms[2]={},condition=INFINITY,jitter=INFINITY,excitation[2]={},cross[2]={};
    bool countOk=false,rollOk=false,pitchOk=false,conditionOk=false,timingOk=false,biasValid=false,coefficientsOk=false,r2Ok[2]={},residualFinite[2]={};
    bool eligible=false,incomplete=false;const char* reason="too_few_samples";
  };
  RotationFit fitRotation(const double* fixed=nullptr) const {
    RotationFit f;
    if(segmented&&(!settlePassed||strcmp(abortReason,"none"))){f.incomplete=true;f.reason=strcmp(abortReason,"none")?abortReason:"pitch_settle_failed";return f;}
    double aa=0,ab=0,bb=0,ax[2]={},bx[2]={},sum[2]={},square[2]={},ds=0,dss=0;
    f.biasValid=count>0;
    for(unsigned i=0;i<count;++i){const auto& v=this->sample(i);
      if(!activeRow(v))continue;
      if(!v.calibrated)f.biasValid=false;
      if(!rotationRowUsable(v)){++f.rejected;continue;}
      ++f.accepted;const double a=v.deltaRoll,b=v.deltaPitch;aa+=a*a;ab+=a*b;bb+=b*b;ds+=v.dt;dss+=double(v.dt)*v.dt;
      for(unsigned j=0;j<2;++j){double y=j?v.correctedY:v.correctedX;ax[j]+=a*y;bx[j]+=b*y;sum[j]+=y;square[j]+=y*y;}
    }
    f.countOk=f.accepted>=25&&f.rejected<=f.accepted/4;
    if(f.accepted){f.excitation[0]=sqrt(aa/f.accepted);f.excitation[1]=sqrt(bb/f.accepted);
      f.jitter=sqrt(fmax(0,dss/f.accepted-(ds/f.accepted)*(ds/f.accepted)))/(ds/f.accepted);}
    f.rollOk=f.excitation[0]>=.002;f.pitchOk=f.excitation[1]>=.002;f.timingOk=f.jitter<=.3;
    const double root=sqrt((aa-bb)*(aa-bb)+4*ab*ab),lo=(aa+bb-root)*.5,hi=(aa+bb+root)*.5,det=aa*bb-ab*ab;
    f.condition=lo>0?hi/lo:INFINITY;f.conditionOk=det>0&&f.condition<=100;
    if(det>0&&f.accepted){f.coefficientsOk=true;
      for(unsigned j=0;j<2;++j){const double a=fixed?fixed[j*2]:(ax[j]*bb-bx[j]*ab)/det,b=fixed?fixed[j*2+1]:(bx[j]*aa-ax[j]*ab)/det;
        f.k[j*2]=a;f.k[j*2+1]=b;
        if(!std::isfinite(a)||!std::isfinite(b)||fabs(a)>100000||fabs(b)>100000)f.coefficientsOk=false;
        // Direct residual accumulation avoids cancellation and works identically
        // for a fitted or frozen hold-out matrix.
        double sse=0;for(unsigned i=0;i<count;++i){const auto& v=this->sample(i);if(!activeRow(v)||!rotationRowUsable(v))continue;
          const double e=(j?v.correctedY:v.correctedX)-a*v.deltaRoll-b*v.deltaPitch;sse+=e*e;}
        const double total=square[j]-sum[j]*sum[j]/f.accepted;f.rms[j]=sqrt(sse/f.accepted);f.r2[j]=total>1e-12?1-sse/total:0;
        f.r2Ok[j]=std::isfinite(f.r2[j])&&f.r2[j]>=.8;f.residualFinite[j]=std::isfinite(f.rms[j]);
        const double norm=fabs(a)+fabs(b);f.cross[j]=norm?100*fabs(j?a:b)/norm:0;
      }
    }
    if(segmented&&strcmp(abortReason,"none"))f.reason=abortReason;
    else if(segmented&&!settlePassed)f.reason="pitch_settle_failed";
    else if(configurationChanged||dropped)f.reason="configuration_changed_or_dropped";
    else if(segmented&&(!segmentStats(ROLL_FIT).used||!segmentStats(PITCH_FIT).used))f.reason="missing_active_window";
    else if(!f.countOk)f.reason="too_few_samples";
    else if(!f.biasValid)f.reason="bias_invalid_during_capture";
    else if(!f.rollOk)f.reason="single_capture_needs_Roll_then_Pitch_motion";
    else if(!f.pitchOk)f.reason="single_capture_needs_Pitch_then_Roll_motion";
    else if(!f.conditionOk)f.reason="single_capture_needs_independent_Roll_then_Pitch_segments";
    else if(!f.timingOk)f.reason="excessive_frame_timing_jitter";
    else if(!f.coefficientsOk)f.reason="coefficients_out_of_range";
    else if(!f.r2Ok[0]||!f.r2Ok[1]||!f.residualFinite[0]||!f.residualFinite[1])f.reason="poor_fit_possible_translation_or_noise";
    else {f.reason="PROPOSAL_ONLY_NOT_APPLIED";f.eligible=true;}
    return f;
  }
  static void fitReport(char* out,size_t n,const RotationFit& f,uint32_t id,uint32_t rev,float biasX,float biasY,uint32_t biasEpoch=0,bool segmented=false,unsigned stored=0) {
    if(f.incomplete){std::snprintf(out,n,"FLOWROT FIT status=INCOMPLETE mode=%s stored_rows=%u capture_id=%lu revision=%lu bias_epoch=%lu bias_x=%.9g bias_y=%.9g quality=%s candidate_eligible=0\n",segmented?"SEGMENTED":"NORMAL",stored,(unsigned long)id,(unsigned long)rev,(unsigned long)biasEpoch,double(biasX),double(biasY),f.reason);return;}
    std::snprintf(out,n,"FLOWROT FIT mode=%s stored_rows=%u capture_id=%lu revision=%lu bias_epoch=%lu bias_x=%.9g bias_y=%.9g accepted_samples=%u rejected_samples=%u k_x_roll=%.9g k_x_pitch=%.9g k_y_roll=%.9g k_y_pitch=%.9g R2_x=%.7g R2_y=%.7g residual_RMS_x=%.7g residual_RMS_y=%.7g condition=%.7g timing_CV=%.7g cross_x_pitch_percent=%.7g cross_y_roll_percent=%.7g quality=%s\n"
      "FLOWROT GATES accepted_count_ok=%d excitation_roll_ok=%d excitation_pitch_ok=%d condition_ok=%d r2_x_ok=%d r2_y_ok=%d residual_x_finite=%d residual_y_finite=%d residual_limit=NONE cross_limit=NONE timing_ok=%d bias_valid=%d coefficients_ok=%d candidate_eligible=%d excitation_roll_rms_rad=%.7g excitation_pitch_rms_rad=%.7g mounting_angle=UNIDENTIFIABLE_WITHOUT_GEOMETRY\n",
      segmented?"SEGMENTED":"NORMAL",stored,(unsigned long)id,(unsigned long)rev,(unsigned long)biasEpoch,double(biasX),double(biasY),f.accepted,f.rejected,f.k[0],f.k[1],f.k[2],f.k[3],f.r2[0],f.r2[1],f.rms[0],f.rms[1],f.condition,f.jitter,f.cross[0],f.cross[1],f.reason,
      int(f.countOk),int(f.rollOk),int(f.pitchOk),int(f.conditionOk),int(f.r2Ok[0]),int(f.r2Ok[1]),int(f.residualFinite[0]),int(f.residualFinite[1]),int(f.timingOk),int(f.biasValid),int(f.coefficientsOk),int(f.eligible),f.excitation[0],f.excitation[1]);
  }
  void rotationReport(char* out,size_t n) const {
    const auto f=fitRotation();fitReport(out,n,f,_start,revision,count?this->sample(0).biasX:0,count?this->sample(0).biasY:0,biasEpoch,segmented,count);
    // Single captures remain measurements. Only repeatable, held-out consensus
    // may print application commands through the explicit recommend command.
    const size_t used=strlen(out);if(used<n)std::snprintf(out+used,n-used,"NOT APPLIED; collect history and independent hold-out before requesting a recommendation\n");
    const size_t tail=strlen(out);if(tail<n)std::snprintf(out+tail,n-tail,"FLOWROT YAW_COVERAGE captured_rows=%u dropped=%u duration_us=%lu yaw_source=production_shared_causal_ZOH enabled=%d\n",count,dropped,(unsigned long)_duration,int(_compact));
  }
  static const char* prerequisite(bool biasValid,bool calibrating,bool imuValid,uint32_t imuAge,bool armed) {
    if(armed)return "armed";
    if(!biasValid||calibrating)return "bias_uncalibrated";
    if(!imuValid||imuAge>=50000)return "imu_invalid_or_stale";
    return "none";
  }
  struct Phase {unsigned count=0;double rms[2]={},r2[2]={},excitation[2]={};};
  Phase phaseResidual(const double* k,unsigned startPercent,unsigned endPercent,bool seconds=false) const {
    Phase f;double sum[2]={},square[2]={},sse[2]={};
    for(unsigned i=0;i<count;++i){const auto& v=this->sample(i);const uint32_t t=v.timestampUs-_start;
      if(!activeRow(v)||!rotationRowUsable(v)||t<(seconds?1000000u:_duration/100)*startPercent||t>=(seconds?1000000u:_duration/100)*endPercent)continue;
      ++f.count;f.excitation[0]+=double(v.deltaRoll)*v.deltaRoll;f.excitation[1]+=double(v.deltaPitch)*v.deltaPitch;
      for(unsigned j=0;j<2;++j){double y=j?v.correctedY:v.correctedX,e=y-k[j*2]*v.deltaRoll-k[j*2+1]*v.deltaPitch;sum[j]+=y;square[j]+=y*y;sse[j]+=e*e;}
    }
    if(f.count)for(unsigned j=0;j<2;++j){f.rms[j]=sqrt(sse[j]/f.count);double total=square[j]-sum[j]*sum[j]/f.count;f.r2[j]=total>1e-12?1-sse[j]/total:NAN;f.excitation[j]=sqrt(f.excitation[j]/f.count);}
    return f;
  }
  struct TranslationFit {unsigned valid=0;double counts[2]={},weighted[2]={},height=0,heightStd=0,validTime=0;const char* reason="capture_incomplete";};
  TranslationFit translationFit() const {
    TranslationFit f;if(!translation||state!=COMPLETE||configurationChanged||dropped)return f;
    double hs=0,hss=0;unsigned invalid=0;
    for(unsigned i=0;i<count;++i){const auto& v=this->sample(i);
      const bool quiet=fabsf(v.deltaRoll)<.003f&&fabsf(v.deltaPitch)<.003f;
      if(!std::isfinite(v.dt)||!std::isfinite(v.translationX)||!std::isfinite(v.translationY)||!v.calibrated||!v.timingValid||!v.gyroTimingValid||!v.heightValid||!std::isfinite(v.height)||v.height<=0||(!v.rotationValid&&!quiet)||v.dt<.005f||v.dt>.12f){++invalid;continue;}
      ++f.valid;f.validTime+=v.dt;hs+=v.height;hss+=double(v.height)*v.height;
      f.counts[0]+=v.translationX;f.counts[1]+=v.translationY;f.weighted[0]+=double(v.translationX)*v.height;f.weighted[1]+=double(v.translationY)*v.height;
    }
    if(f.valid<20||invalid>1){f.reason="insufficient_coverage_or_rotation_compensation";return f;}
    f.height=hs/f.valid;f.heightStd=sqrt(fmax(0,hss/f.valid-f.height*f.height));
    f.reason=f.heightStd>f.height*.1?"height_not_constant":"ready";return f;
  }
  void calibrationMode(const FlowVelocitySettings& c,uint32_t rev,int swap,int ix,int iy){settings=c;revision=rev;swapXY=swap;invertX=ix;invertY=iy;_configured=true;_compact=true;}
  void translationMode(const FlowVelocitySettings& c,uint32_t rev,int swap,int ix,int iy) {
    translation=true;_compact=false;_configured=true;settings=c;revision=rev;swapXY=swap;invertX=ix;invertY=iy;
  }
  bool busy() const {return state==CAPTURING||state==DUMPING;}
  const char* startRotation(uint32_t now,uint32_t seconds,bool armed,bool biasValid,bool calibrating,bool imuValid,uint32_t imuAge,bool segments=false) {
    const char* reason=prerequisite(biasValid,calibrating,imuValid,imuAge,armed);
    if(strcmp(reason,"none"))return reason;
    return start(now,seconds,armed,segments)?"none":"capture_busy_or_duration_invalid";
  }
  bool start(uint32_t now,uint32_t seconds,bool armed,bool segments=false) {
    if(armed||busy()||(segments?seconds!=14:(seconds<1||seconds>10)))return false;
    segmented=segments;_compact=segments;abortReason="none";settlePassed=false;settle.reset();_segmentsDumped=_settleDumped=false;
    yawSettings=FlowYawSettings();
    translation=false;biasEpoch=0;_configured=false;configurationChanged=false;state=CAPTURING;_start=now;_duration=seconds*1000000u;count=dropped=_dump=0;_haveSequence=false;return true;
  }
  void cancel() {state=CANCELLED;count=0;}
  void tick(uint32_t now,bool armed) {
    if(!busy())return;
    if(armed){state=ABORTED_ARMED;count=0;return;}
    if(state==CAPTURING){checkSettle(now);if(state==CAPTURING&&uint32_t(now-_start)>=_duration)state=DUMPING;}
  }
  void observe(const FlowVelocitySample& sample,uint32_t now,bool armed,const FlowYawDiagnostics::Sample* yaw=nullptr) {
    tick(now,armed);if(state!=CAPTURING)return;
    if(_haveSequence&&_sequence==sample.sequence)return;
    _sequence=sample.sequence;_haveSequence=true;
    if(count==(segmented?SEGMENTED_CAPACITY:CAPACITY)){++dropped;return;}
    if(_configured && sample.revision!=revision) {configurationChanged=true;if(segmented){settle.latch("context_changed",now,_start);fail("configuration_or_bias_changed");}else {state=CANCELLED;count=0;}return;}
    if(count && (sample.biasX!=this->sample(0).biasX || sample.biasY!=this->sample(0).biasY ||
        (translation && sample.heightSource!=this->sample(0).heightSource))){configurationChanged=true;if(segmented){settle.latch("context_changed",now,_start);fail("configuration_or_bias_changed");}else {state=CANCELLED;count=0;}return;}
    if(!_configured){revision=sample.revision;_configured=true;}
    if(segmented&&!sample.calibrated){settle.latch("bias_invalid",now,_start);configurationChanged=true;fail("configuration_or_bias_changed");return;}
    if(segmented)settle.observeFlow(sample.timestampUs,_start,sample.intervalStartUs,sample.dt,sample.timingValid&&sample.gyroTimingValid,sample.calibrated);
    store(count++,sample,yaw);
  }
  FlowVelocitySample sample(unsigned n) const {
    FlowVelocitySample v;
    if(!_compact){std::memcpy(static_cast<void*>(&v),_storage+n*FULL_ROW_BYTES,FULL_ROW_BYTES);return v;}
    RotationRow r;std::memcpy(&r,_storage+n*sizeof(r),sizeof(r));
    v.timestampUs=r.timestampUs;
    v.sequence=r.sequence;
    v.revision=r.revision;
    v.gyroTimestampUs=r.gyroTimestampUs;
    v.intervalStartUs=r.intervalStartUs;
    v.dt=r.dt;
    v.deltaRoll=r.deltaRoll;
    v.deltaPitch=r.deltaPitch;
    v.gyroDt=r.gyroDt;
    v.attitudeRoll=r.attitudeRoll;
    v.attitudePitch=r.attitudePitch;
    v.rawX=r.rawX;
    v.rawY=r.rawY;
    v.biasX=r.biasX;
    v.biasY=r.biasY;
    v.correctedX=r.correctedX;
    v.correctedY=r.correctedY;
    v.gyroRoll=r.gyroRoll;
    v.gyroPitch=r.gyroPitch;
    v.calibrated=r.calibrated;
    v.timingValid=r.timingValid;
    v.gyroTimingValid=r.gyroTimingValid;
    return v;
  }
  bool row(char* out,size_t size) {
    if(state!=DUMPING)return false;
    if(_dump<count) {
      const auto& s=this->sample(_dump++);
      if(translation) {
        std::snprintf(out,size,"FLOWTRANS,timestamp_us=%lu,sequence=%lu,raw_x=%.7g,raw_y=%.7g,bias_x=%.7g,bias_y=%.7g,corrected_x=%.7g,corrected_y=%.7g,delta_roll_rad=%.7g,delta_pitch_rad=%.7g,rotational_x=%.7g,rotational_y=%.7g,translational_x=%.7g,translational_y=%.7g,flow_dt_s=%.7g,height_m=%.7g,height_valid=%d,height_source=%u,flow_scale_x=%.7g,flow_scale_y=%.7g,velocity_lateral_mps=%.7g,velocity_longitudinal_mps=%.7g,velocity_valid=%d,flow_timing_valid=%d,gyro_timing_valid=%d,rotation_comp_valid=%d,calibration_valid=%d\n",
          (unsigned long)s.timestampUs,(unsigned long)s.sequence,double(s.rawX),double(s.rawY),double(s.biasX),double(s.biasY),double(s.correctedX),double(s.correctedY),double(s.deltaRoll),double(s.deltaPitch),double(s.rotX),double(s.rotY),double(s.translationX),double(s.translationY),double(s.dt),double(s.height),int(s.heightValid),unsigned(s.heightSource),double(settings.scaleX),double(settings.scaleY),double(s.lateral),double(s.longitudinal),int(s.valid),int(s.timingValid),int(s.gyroTimingValid),int(s.rotationValid),int(s.calibrated));
        return true;
      }
      std::snprintf(out,size,"FLOWROT,timestamp_us=%lu,sequence=%lu,gyro_timestamp_us=%lu,gyro_age_us=%lu,raw_x=%.9g,raw_y=%.9g,bias_x=%.9g,bias_y=%.9g,corrected_x=%.9g,corrected_y=%.9g,gyro_roll_rad_s=%.9g,gyro_pitch_rad_s=%.9g,flow_dt_s=%.9g,gyro_dt_s=%.9g,delta_roll_rad=%.9g,delta_pitch_rad=%.9g,flow_timing_valid=%d,gyro_timing_valid=%d,calibration_valid=%d,attitude_roll_rad=%.7g,attitude_pitch_rad=%.7g\n",(unsigned long)s.timestampUs,(unsigned long)s.sequence,(unsigned long)s.gyroTimestampUs,(unsigned long)(s.timestampUs-s.gyroTimestampUs),double(s.rawX),double(s.rawY),double(s.biasX),double(s.biasY),double(s.correctedX),double(s.correctedY),double(s.gyroRoll),double(s.gyroPitch),double(s.dt),double(s.gyroDt),double(s.deltaRoll),double(s.deltaPitch),int(s.timingValid),int(s.gyroTimingValid),int(s.calibrated),double(s.attitudeRoll),double(s.attitudePitch));
      if(_compact){RotationRow r;std::memcpy(&r,_storage+(_dump-1)*sizeof(r),sizeof(r));
        const size_t used=strlen(out);
        if(used&&used<size)std::snprintf(out+used-1,size-used+1,",gyro_yaw_rad_s=%.9g,delta_yaw_rad=%.9g,yaw_integration_valid=%d,yaw_tail_us=%lu,guard_gyro_yaw_rad_s=%.9g,rotation_comp_enabled=%d,diag_translational_x=%.9g,diag_translational_y=%.9g,diag_rotation_valid=%d,interval_start_us=%lu\n",
          double(r.yaw.rate),double(r.yaw.delta),int(r.yaw.valid),(unsigned long)r.yaw.tail,double(r.yaw.guardRate),int(settings.rotEnable),
          double(s.correctedX-(settings.rotEnable?settings.rotXRoll*s.deltaRoll+settings.rotXPitch*s.deltaPitch:0)),
          double(s.correctedY-(settings.rotEnable?settings.rotYRoll*s.deltaRoll+settings.rotYPitch*s.deltaPitch:0)),
          int(s.gyroTimingValid&&(!settings.rotEnable||((fabsf(settings.rotXRoll)+fabsf(settings.rotXPitch)>0)&&(fabsf(settings.rotYRoll)+fabsf(settings.rotYPitch)>0)))),(unsigned long)s.intervalStartUs);
      }
      if(_compact){RotationRow r;std::memcpy(&r,_storage+(_dump-1)*sizeof(r),sizeof(r));
        const bool valid=s.gyroTimingValid&&yawSettings.valid()&&(!settings.rotEnable||!yawSettings.required()||r.yaw.valid);
        const float rx=settings.rotEnable?settings.rotXRoll*s.deltaRoll+settings.rotXPitch*s.deltaPitch:0;
        const float ry=settings.rotEnable?settings.rotYRoll*s.deltaRoll+settings.rotYPitch*s.deltaPitch:0;
        const float yx=settings.rotEnable&&r.yaw.valid?yawSettings.x*r.yaw.delta:0;
        const float yy=settings.rotEnable&&r.yaw.valid?yawSettings.y*r.yaw.delta:0;
        const size_t used=strlen(out);if(used&&used<size)std::snprintf(out+used-1,size-used+1,",rotational_x_roll_pitch=%.9g,rotational_y_roll_pitch=%.9g,rotational_x_yaw=%.9g,rotational_y_yaw=%.9g,rotational_x_total=%.9g,rotational_y_total=%.9g,translation_x=%.9g,translation_y=%.9g,yaw_compensation_valid=%d,flow_rot_x_yaw=%.9g,flow_rot_y_yaw=%.9g\n",double(rx),double(ry),double(yx),double(yy),double(rx+yx),double(ry+yy),double(s.correctedX-(rx+yx)),double(s.correctedY-(ry+yy)),int(valid&&(!settings.rotEnable||((fabsf(settings.rotXRoll)+fabsf(settings.rotXPitch)>0)&&(fabsf(settings.rotYRoll)+fabsf(settings.rotYPitch)>0)))),double(yawSettings.x),double(yawSettings.y));
      }
      if(segmented){const size_t used=strlen(out);if(used&&used<size)std::snprintf(out+used-1,size-used+1,",mode=SEGMENTED,elapsed_us=%lu,interval_start_us=%lu,phase=%s,fit_window=%d\n",(unsigned long)(s.timestampUs-_start),(unsigned long)s.intervalStartUs,phaseName(phase(s.timestampUs)),int(activeRow(s)));}
    } else if(translation) {
      const auto a=summary();const double n=count?count:1,k=a.valid?a.valid:1;
      std::snprintf(out,size,"FLOWTRANS SUMMARY samples=%u dropped=%u valid_velocity_samples=%u capture_duration_s=%.6g valid_time_s=%.7g invalid_time_s=%.7g unknown_time_samples=%u uncovered_time_s=%.7g configuration_changed=%d sum_translational_x=%.7g sum_translational_y=%.7g mean_translational_x=%.7g mean_translational_y=%.7g RMS_translational_x=%.7g RMS_translational_y=%.7g mean_velocity_lateral_mps=%.7g mean_velocity_longitudinal_mps=%.7g RMS_velocity_lateral=%.7g RMS_velocity_longitudinal=%.7g stddev_lateral=%.7g stddev_longitudinal=%.7g max_abs_lateral=%.7g max_abs_longitudinal=%.7g integrated_lateral_distance_m=%.7g integrated_longitudinal_distance_m=%.7g\n",
        count,dropped,a.valid,double(_duration)*1e-6,a.validTime,a.invalidTime,a.unknownTime,fmax(0,double(_duration)*1e-6-a.validTime-a.invalidTime),int(configurationChanged),a.sumX,a.sumY,a.sumX/n,a.sumY/n,sqrt(a.squareX/n),sqrt(a.squareY/n),a.sumVx/k,a.sumVy/k,sqrt(a.squareVx/k),sqrt(a.squareVy/k),sqrt(fmax(0,a.squareVx/k-(a.sumVx/k)*(a.sumVx/k))),sqrt(fmax(0,a.squareVy/k-(a.sumVy/k)*(a.sumVy/k))),a.maxVx,a.maxVy,a.dx,a.dy);
      state=COMPLETE;
    } else if(segmented&&!_segmentsDumped){segmentsReport(out,size);_segmentsDumped=true;}
    else if(segmented&&!_settleDumped){settle.report(out,size,settlePassed);_settleDumped=true;}
    else {rotationReport(out,size);state=COMPLETE;}
    return true;
  }
private:
  // Reuse the original full-sample buffer. Segmented rotation needs no velocity,
  // height or translation-estimator fields; retaining raw diagnostic rows costs
  // no second buffer. memcpy avoids alignment/union-lifetime assumptions.
  struct RotationRow {
    uint32_t timestampUs,sequence,revision,gyroTimestampUs,intervalStartUs;
    float dt,deltaRoll,deltaPitch,gyroDt,attitudeRoll,attitudePitch;
    float rawX,rawY,biasX,biasY,correctedX,correctedY,gyroRoll,gyroPitch;
    bool calibrated,timingValid,gyroTimingValid;
    FlowYawDiagnostics::Sample yaw;
  };
  static constexpr size_t FULL_ROW_BYTES=offsetof(FlowVelocitySample,deltaYaw);
  static_assert(std::is_trivially_copyable<FlowVelocitySample>::value,"capture storage requires trivial samples");
  static_assert(SEGMENTED_CAPACITY*sizeof(RotationRow)<=CAPACITY*FULL_ROW_BYTES,"segmented rows must fit original buffer");
  unsigned char _storage[CAPACITY*FULL_ROW_BYTES];
  bool _compact=false;
  void store(unsigned n,const FlowVelocitySample& v,const FlowYawDiagnostics::Sample* yaw){
    if(!_compact){std::memcpy(_storage+n*FULL_ROW_BYTES,&v,FULL_ROW_BYTES);return;}
    RotationRow r{};r.yaw=yaw?*yaw:FlowYawDiagnostics::Sample{};
    r.timestampUs=v.timestampUs;
    r.sequence=v.sequence;
    r.revision=v.revision;
    r.gyroTimestampUs=v.gyroTimestampUs;
    r.intervalStartUs=v.intervalStartUs;
    r.dt=v.dt;
    r.deltaRoll=v.deltaRoll;
    r.deltaPitch=v.deltaPitch;
    r.gyroDt=v.gyroDt;
    r.attitudeRoll=v.attitudeRoll;
    r.attitudePitch=v.attitudePitch;
    r.rawX=v.rawX;
    r.rawY=v.rawY;
    r.biasX=v.biasX;
    r.biasY=v.biasY;
    r.correctedX=v.correctedX;
    r.correctedY=v.correctedY;
    r.gyroRoll=v.gyroRoll;
    r.gyroPitch=v.gyroPitch;
    r.calibrated=v.calibrated;
    r.timingValid=v.timingValid;
    r.gyroTimingValid=v.gyroTimingValid;
    std::memcpy(_storage+n*sizeof(r),&r,sizeof(r));
  }
  bool _segmentsDumped=false,_settleDumped=false;
  void fail(const char* reason){abortReason=reason;state=DUMPING;}
  void checkSettle(uint32_t now){
    if(!segmented||state!=CAPTURING||uint32_t(now-_start)<8000000||settlePassed)return;
    settlePassed=settle.finish(now,_start);
    if(!settlePassed)fail("pitch_settle_failed");
  }
  uint32_t _start=0,_duration=0,_sequence=0;
  unsigned _dump=0;bool _haveSequence=false,_configured=false;
};
}}
