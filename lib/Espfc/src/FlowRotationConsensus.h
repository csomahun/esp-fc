#pragma once
#include "FlowRotationCapture.h"
#include <algorithm>

namespace Espfc { namespace Diagnostic {
// Measurement only: no ModelConfig, EEPROM, controller or actuator references.
class FlowRotationConsensus {
public:
  static constexpr unsigned CAPACITY=8;
  struct Entry {bool segmented=false;unsigned stored=0;uint32_t id=0,first=0,last=0,revision=0,biasEpoch=0;float biasX=0,biasY=0;FlowRotationCapture::RotationFit fit;};
  struct Dispersion {double center=0,min=0,max=0,mad=0,relativeSpread=0;};
  struct Result {
    Dispersion coefficient[4];unsigned eligible=0,used=0,outliers=0;
    double k[4]={},matrixCondition=INFINITY,conditionMin=INFINITY,conditionMax=0,r2Min[2]={1,1},r2Max[2]={},rmsMin[2]={INFINITY,INFINITY},rmsMax[2]={};
    bool signs=false,dominance=false,crossTerms=false,valid=false;const char* reason="insufficient_independent_captures";
  };
private:
  Entry entries[CAPACITY];unsigned size=0,head=0;uint32_t generation=0,rev=0,epoch=0;
  float bx=0,by=0;bool context=false,changed=false,holding=false,validated=false;
  double frozen[4]={};uint32_t frozenGeneration=0,holdId=0;
  FlowRotationCapture::RotationFit holdFit;
  FlowRotationCapture::Phase phases[2];
  const char* holdReason="not_run";bool holdSegmented=false;
  static double median(double* x,unsigned n){std::sort(x,x+n);return (x[(n-1)/2]+x[n/2])*.5;}
  static int sign(double x){return (x>0)-(x<0);}
public:
  unsigned count() const {return size;}
  const Entry& entry(unsigned n)const{return entries[(head+CAPACITY-size+n)%CAPACITY];}
  bool holdoutActive()const{return holding;}
  bool validationPassed()const{return validated&&!changed&&frozenGeneration==generation;}
  void reset(){size=head=0;++generation;context=changed=holding=validated=false;holdReason="not_run";holdFit={};phases[0]={};phases[1]={};holdId=0;for(auto& k:frozen)k=0;}
  bool sync(uint32_t revision,float biasX,float biasY,bool validBias,uint32_t biasEpoch=0){
    if(!context){if(!validBias)return false;rev=revision;epoch=biasEpoch;bx=biasX;by=biasY;context=true;}
    if(!validBias||epoch!=biasEpoch||rev!=revision||bx!=biasX||by!=biasY){changed=true;validated=false;holdReason="context_changed_reset_history";}
    return !changed;
  }
  const char* record(const FlowRotationCapture& c){
    if(c.translation||c.state!=FlowRotationCapture::COMPLETE||!c.count)return "capture_incomplete";
    if(!sync(c.revision,c.sample(0).biasX,c.sample(0).biasY,c.sample(0).calibrated,c.biasEpoch))return "context_changed_reset_history";
    for(unsigned i=0;i<size;++i){const auto& e=entry(i);
      if(e.id==c.captureId()||int32_t(c.sample(0).timestampUs-e.last)<=0)return "duplicate_or_overlapping_capture";}
    auto& e=entries[head];e.id=c.captureId();e.first=c.sample(0).timestampUs;e.last=c.sample(c.count-1).timestampUs;
    e.segmented=c.segmented;e.stored=c.count;e.revision=c.revision;e.biasEpoch=c.biasEpoch;e.biasX=c.sample(0).biasX;e.biasY=c.sample(0).biasY;e.fit=c.fitRotation();
    head=(head+1)%CAPACITY;if(size<CAPACITY)++size;++generation;validated=false;holdReason="history_changed_holdout_required";
    return e.fit.eligible?"eligible_candidate_recorded":"rejected_fit_recorded";
  }
  Result analyze() const {
    Result r;if(changed){r.reason="context_changed_reset_history";return r;}
    const Entry* rows[CAPACITY]={};for(unsigned i=0;i<size;++i)if(entry(i).fit.eligible)rows[r.eligible++]=&entry(i);
    if(r.eligible<5)return r;
    double work[CAPACITY],center[4],mad[4];
    for(unsigned j=0;j<4;++j){for(unsigned i=0;i<r.eligible;++i)work[i]=rows[i]->fit.k[j];center[j]=median(work,r.eligible);
      r.k[j]=r.coefficient[j].center=center[j];r.coefficient[j].min=work[0];r.coefficient[j].max=work[r.eligible-1];
      for(unsigned i=0;i<r.eligible;++i){work[i]=fabs(rows[i]->fit.k[j]-center[j]);}mad[j]=median(work,r.eligible);r.coefficient[j].mad=mad[j];}
    r.signs=r.dominance=true;
    const unsigned dom0=fabs(center[1])>fabs(center[0]),dom1=fabs(center[3])>fabs(center[2]);
    if(dom0==dom1)r.dominance=false;
    for(unsigned i=0;i<r.eligible;++i){const auto& f=rows[i]->fit;
      for(unsigned j=0;j<4;++j)if(sign(f.k[j])!=sign(center[j]))r.signs=false;
      if(unsigned(fabs(f.k[1])>fabs(f.k[0]))!=dom0||unsigned(fabs(f.k[3])>fabs(f.k[2]))!=dom1)r.dominance=false;
    }
    if(!r.signs){r.reason="coefficient_sign_inconsistent";return r;}
    if(!r.dominance){r.reason="dominant_axes_inconsistent";return r;}
    bool use[CAPACITY]={};
    for(unsigned i=0;i<r.eligible;++i){use[i]=true;
      for(unsigned j=0;j<4;++j){const unsigned row=j/2;const double norm=fmax(fabs(center[row*2]),fabs(center[row*2+1]));
        if(fabs(rows[i]->fit.k[j]-center[j])>fmax(3*1.4826*mad[j],.15*norm))use[i]=false;}
      if(use[i])++r.used;else ++r.outliers;
    }
    if(r.used<4||r.outliers*5>r.eligible){r.reason="too_many_coefficient_outliers";return r;}
    for(unsigned j=0;j<4;++j){unsigned n=0;for(unsigned i=0;i<r.eligible;++i)if(use[i])work[n++]=rows[i]->fit.k[j];
      auto& d=r.coefficient[j];r.k[j]=d.center=median(work,n);d.min=work[0];d.max=work[n-1];
      for(unsigned i=0;i<n;++i){work[i]=fabs(work[i]-d.center);}d.mad=median(work,n);
    }
    r.crossTerms=true;
    for(unsigned j=0;j<4;++j){const unsigned row=j/2;const double norm=fmax(fabs(r.k[row*2]),fabs(r.k[row*2+1]));
      auto& d=r.coefficient[j];d.relativeSpread=norm?(d.max-d.min)/norm:INFINITY;
      if(d.relativeSpread>.15)r.crossTerms=false;
    }
    for(unsigned i=0;i<r.eligible;++i)if(use[i]){const auto& f=rows[i]->fit;r.conditionMin=fmin(r.conditionMin,f.condition);r.conditionMax=fmax(r.conditionMax,f.condition);
      for(unsigned j=0;j<2;++j){r.r2Min[j]=fmin(r.r2Min[j],f.r2[j]);r.r2Max[j]=fmax(r.r2Max[j],f.r2[j]);r.rmsMin[j]=fmin(r.rmsMin[j],f.rms[j]);r.rmsMax[j]=fmax(r.rmsMax[j],f.rms[j]);}}
    const double a=r.k[0]*r.k[0]+r.k[2]*r.k[2],b=r.k[0]*r.k[1]+r.k[2]*r.k[3],d=r.k[1]*r.k[1]+r.k[3]*r.k[3];
    const double root=sqrt((a-d)*(a-d)+4*b*b),lo=(a+d-root)*.5;r.matrixCondition=lo>0?(a+d+root)*.5/lo:INFINITY;
    if(!r.crossTerms)r.reason="coefficient_spread_exceeds_15_percent_of_row_dominant";
    else if(!std::isfinite(r.matrixCondition)||r.matrixCondition>100)r.reason="consensus_matrix_ill_conditioned";
    else {r.valid=true;r.reason="repeatable_candidate_holdout_required";}
    return r;
  }
  const char* beginHoldout(uint32_t id){
    const auto r=analyze();if(!r.valid)return r.reason;if(holding)return "holdout_busy";
    for(unsigned i=0;i<size;++i)if(entry(i).id==id)return "capture_not_independent";
    for(unsigned j=0;j<4;++j){frozen[j]=r.k[j];}frozenGeneration=generation;holdId=id;holding=true;validated=false;holdReason="capturing";holdFit={};phases[0]={};phases[1]={};return "none";
  }
  void cancelHoldout(){if(holding){holding=false;validated=false;holdReason="capture_cancelled";}}
  void finishHoldout(const FlowRotationCapture& c){
    if(!holding){return;}holding=false;validated=false;
    if(changed||generation!=frozenGeneration||c.configurationChanged||c.revision!=rev||c.biasEpoch!=epoch||!c.count||c.sample(0).biasX!=bx||c.sample(0).biasY!=by){holdReason="context_changed";return;}
    if(c.captureId()!=holdId||c.state!=FlowRotationCapture::COMPLETE||c.translation){holdReason="capture_incomplete";return;}
    for(unsigned i=0;i<size;++i)if(int32_t(c.sample(0).timestampUs-entry(i).last)<=0){holdReason="capture_not_independent";return;}
    holdSegmented=c.segmented;holdFit=c.fitRotation(frozen);phases[0]=c.segmented?c.phaseResidual(frozen,1,4,true):c.phaseResidual(frozen,10,40);phases[1]=c.segmented?c.phaseResidual(frozen,8,11,true):c.phaseResidual(frozen,50,80);
    validated=holdFit.eligible;holdReason=validated?"PASS":holdFit.reason;
  }
  void format(char* out,size_t n,bool recommend=false)const {
    const auto r=analyze();size_t used=std::snprintf(out,n,"FLOWROT CONSENSUS generation=%lu history=%u eligible=%u used=%u outliers=%u signs_consistent=%d dominance_consistent=%d coefficient_spread_ok=%d matrix_condition=%.7g candidate_eligible=%d quality=%s holdout=%s recommendation_ready=%d NOT_APPLIED NOT_SAVED\n",
      (unsigned long)generation,size,r.eligible,r.used,r.outliers,int(r.signs),int(r.dominance),int(r.crossTerms),r.matrixCondition,int(r.valid),r.reason,holdReason,int(r.valid&&validationPassed()));
    for(unsigned j=0;j<4&&used<n;++j){const auto& d=r.coefficient[j];used+=std::snprintf(out+used,n-used,"coefficient=%u median=%.9g min=%.9g max=%.9g spread=%.9g MAD=%.9g spread_over_row_dominant=%.7g\n",j,d.center,d.min,d.max,d.max-d.min,d.mad,d.relativeSpread);}
    if(used<n)used+=std::snprintf(out+used,n-used,"condition_min=%.7g condition_max=%.7g R2_x_min=%.7g R2_x_max=%.7g R2_y_min=%.7g R2_y_max=%.7g RMS_x_min=%.7g RMS_x_max=%.7g RMS_y_min=%.7g RMS_y_max=%.7g\n",r.conditionMin,r.conditionMax,r.r2Min[0],r.r2Max[0],r.r2Min[1],r.r2Max[1],r.rmsMin[0],r.rmsMax[0],r.rmsMin[1],r.rmsMax[1]);
    if(recommend&&r.valid&&validationPassed()&&used<n)std::snprintf(out+used,n-used,"RECOMMENDED ONLY - NOT APPLIED - NOT SAVED\nset flow_rot_x_roll %.9g\nset flow_rot_x_pitch %.9g\nset flow_rot_y_roll %.9g\nset flow_rot_y_pitch %.9g\n",frozen[0],frozen[1],frozen[2],frozen[3]);
  }
  void holdoutReport(char* out,size_t n)const {
    if(holdFit.incomplete){std::snprintf(out,n,"FLOWROT HOLDOUT status=INCOMPLETE result=%s NOT_APPLIED NOT_SAVED\n",holdReason);return;}
    size_t used=std::snprintf(out,n,"FLOWROT HOLDOUT capture_id=%lu training_generation=%lu result=%s accepted=%u rejected=%u R2_x=%.7g R2_y=%.7g residual_RMS_x=%.7g residual_RMS_y=%.7g k_x_roll=%.9g k_x_pitch=%.9g k_y_roll=%.9g k_y_pitch=%.9g NOT_APPLIED NOT_SAVED\n",
      (unsigned long)holdId,(unsigned long)frozenGeneration,holdReason,holdFit.accepted,holdFit.rejected,holdFit.r2[0],holdFit.r2[1],holdFit.rms[0],holdFit.rms[1],frozen[0],frozen[1],frozen[2],frozen[3]);
    for(unsigned j=0;j<2&&used<n;++j){const auto& p=phases[j];used+=std::snprintf(out+used,n-used,"operator_phase=%s segmentation=SCHEDULE_NOT_INFERRED samples=%u residual_RMS_x=%.7g residual_RMS_y=%.7g R2_x=%.7g R2_y=%.7g excitation_roll_rms_rad=%.7g excitation_pitch_rms_rad=%.7g\n",j?(holdSegmented?"PITCH_8_TO_11_SECONDS":"PITCH_5_TO_8_SECONDS"):"ROLL_1_TO_4_SECONDS",p.count,p.rms[0],p.rms[1],p.r2[0],p.r2[1],p.excitation[0],p.excitation[1]);}
  }
};
}}
