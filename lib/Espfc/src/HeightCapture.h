#pragma once
#include "HeightSettings.h"
#include "HeightStatistics.h"
#include <cstdio>
namespace Espfc { namespace Diagnostic {
class HeightCapture {
public:
  static constexpr unsigned CAPACITY=100;
  enum State {IDLE,CAPTURING,DUMPING,COMPLETE,CANCELLED,ABORTED};
  State state=IDLE;unsigned count=0,dropped=0;
  struct Sample {uint32_t time;float pressure,raw,median,filtered,accel,height,velocity,flowFiltered;bool baroValid,valid;};
  bool busy()const{return state==CAPTURING||state==DUMPING;}
  bool start(uint32_t now,unsigned seconds,bool armed) {
    if(armed||busy()||seconds<1||seconds>10)return false;
    state=CAPTURING;count=dropped=_read=0;_start=now;_duration=seconds*1000000u;_next=now;return true;
  }
  void cancel(){state=CANCELLED;count=0;}
  void tick(uint32_t now,bool armed,const HeightTelemetry& h) {
    if(!busy())return;
    if(armed){state=ABORTED;count=0;return;}
    if(state!=CAPTURING)return;
    if(uint32_t(now-_start)>=_duration){state=DUMPING;return;}
    if(int32_t(now-_next)<0)return;
    const unsigned skipped=(now-_next)/100000;dropped+=skipped;_next+=(skipped+1)*100000;
    if(count==CAPACITY){++dropped;return;}
    _samples[count++]={now,h.pressure,h.raw,h.median,h.filtered,h.accelFiltered,h.height,h.velocity,h.flowFiltered,h.baroValid,h.valid};
  }
  bool row(char* out,size_t size) {
    if(state!=DUMPING)return false;
    if(_read<count){const auto& s=_samples[_read++];std::snprintf(out,size,"HEIGHT,timestamp_us=%lu,pressure_pa=%.7g,raw_m=%.7g,median_m=%.7g,filtered_m=%.7g,vertical_accel_mps2=%.7g,height_m=%.7g,vertical_velocity_mps=%.7g,flow_filtered_relative_m=%.7g,baro_valid=%d,valid=%d\n",(unsigned long)s.time,double(s.pressure),double(s.raw),double(s.median),double(s.filtered),double(s.accel),double(s.height),double(s.velocity),double(s.flowFiltered),int(s.baroValid),int(s.valid));}
    else {
      double sh=0,qh=0,sb=0,qb=0,sv=0,qv=0;float lo=0,hi=0;unsigned n=0,nb=0;
      for(unsigned i=0;i<count;++i){const auto& s=_samples[i];if(s.valid){if(!n)lo=hi=s.height;lo=fminf(lo,s.height);hi=fmaxf(hi,s.height);++n;sh+=s.height;qh+=double(s.height)*s.height;sv+=s.velocity;qv+=double(s.velocity)*s.velocity;}if(s.baroValid){++nb;sb+=s.filtered;qb+=double(s.filtered)*s.filtered;}}
      const double k=n?n:1,b=nb?nb:1;
      std::snprintf(out,size,"HEIGHT SUMMARY samples=%u dropped=%u valid_samples=%u valid_baro_samples=%u mean_height=%.7g stddev_height=%.7g min_height=%.7g max_height=%.7g peak_to_peak=%.7g mean_baro_height=%.7g baro_stddev=%.7g mean_vertical_velocity=%.7g vertical_velocity_stddev=%.7g\n",count,dropped,n,nb,sh/k,sqrt(fmax(0,qh/k-sh*sh/(k*k))),double(lo),double(hi),double(hi-lo),sb/b,sqrt(fmax(0,qb/b-sb*sb/(b*b))),sv/k,sqrt(fmax(0,qv/k-sv*sv/(k*k))));state=COMPLETE;
    }return true;
  }
  void analyze(float actual,char* out,size_t size) const {
    if(state!=COMPLETE||!std::isfinite(actual)||fabsf(actual)>10){std::snprintf(out,size,"HEIGHTANALYZE quality=INSUFFICIENT_VALID_DATA reason=completed_capture_and_finite_height_required\n");return;}
    HeightStats h,b,v;for(unsigned i=0;i<count;++i){const auto& s=_samples[i];if(s.valid){h.add(s.height);v.add(s.velocity);}if(s.baroValid)b.add(s.filtered);}
    const double error=h.mean-actual;const char* quality=!h.n?"ESTIMATOR_INVALID":(h.n<20||double(h.n)/count<.9||dropped?"INSUFFICIENT_VALID_DATA":(h.sd()>.1||h.maximum-h.minimum>.3?"NOISY":(fabs(error)>.1?"BIASED":"GOOD")));
    char percent[40];if(fabsf(actual)<.000001f)std::snprintf(percent,sizeof(percent),"NA_ZERO_REFERENCE");else std::snprintf(percent,sizeof(percent),"%.9g",100*error/fabs(actual));
    std::snprintf(out,size,"HEIGHTANALYZE actual_height=%.9g mean_estimated_height=%.9g mean_filtered_baro_height=%.9g bias_error_m=%.9g absolute_error_m=%.9g percent_error=%s stddev_estimated_height=%.9g peak_to_peak_estimated_height=%.9g mean_vertical_velocity=%.9g vertical_velocity_stddev=%.9g valid_sample_fraction=%.9g quality=%s no_settings_applied=1\n",double(actual),h.mean,b.mean,error,fabs(error),percent,h.sd(),h.maximum-h.minimum,v.mean,v.sd(),count?double(h.n)/count:0,quality);
  }
  void stepAnalyze(float low,float high,bool baro,char* out,size_t size) const {
    const char* path=baro?"BARO":"FUSED";const float amplitude=high-low;
    if(state!=COMPLETE||dropped||count<40||!std::isfinite(low)||!std::isfinite(high)||amplitude<.05f||fabsf(low)>10||fabsf(high)>10){std::snprintf(out,size,"HEIGHTSTEP path=%s result=INSUFFICIENT_VALID_DATA\n",path);return;}
    int up10=-1,up90=-1,down90=-1,down10=-1;HeightStats initial,top,returned;float peak=low,bottom=high,maxV=0;
    for(unsigned i=0;i<count;++i){const auto& s=_samples[i];if(!(baro?s.baroValid:s.valid)){std::snprintf(out,size,"HEIGHTSTEP path=%s result=INVALID_SAMPLES\n",path);return;}
      const float x=baro?s.filtered:s.height;if(i<10)initial.add(x);if(i>=count-10)returned.add(x);peak=fmaxf(peak,x);bottom=fminf(bottom,x);maxV=fmaxf(maxV,fabsf(s.velocity));
      if(up10<0&&x>=low+.1f*amplitude)up10=i;
      if(up10>=0&&up90<0&&x>=low+.9f*amplitude)up90=i;
      if(up90>=0&&down90<0&&x>=low+.9f*amplitude)top.add(x);
      if(up90>=0&&int(i)>up90&&down90<0&&x<=low+.9f*amplitude)down90=i;
      if(down90>=0&&down10<0&&x<=low+.1f*amplitude)down10=i;
    }
    const float band=fmaxf(.03f,.1f*amplitude);
    if(up10<5||up90<0||down90-up90<5||down10<0||unsigned(down10)>count-5||fabs(initial.mean-low)>band||fabs(returned.mean-low)>band||initial.sd()>band||returned.sd()>band||top.sd()>band){std::snprintf(out,size,"HEIGHTSTEP path=%s result=UNRELIABLE_TRANSITIONS_OR_PLATEAUS\n",path);return;}
    int settleUp=up90,settleDown=down10;
    for(int i=up90;i<down90;++i)if(fabsf((baro?_samples[i].filtered:_samples[i].height)-high)>band)settleUp=i+1;
    for(unsigned i=down10;i<count;++i)if(fabsf((baro?_samples[i].filtered:_samples[i].height)-low)>band)settleDown=i+1;
    if(settleUp>=down90||settleDown>=int(count)){std::snprintf(out,size,"HEIGHTSTEP path=%s result=NOT_SETTLED\n",path);return;}
    const double rise=uint32_t(_samples[up90].time-_samples[up10].time)*1e-6,fall=uint32_t(_samples[down10].time-_samples[down90].time)*1e-6;
    std::snprintf(out,size,"HEIGHTSTEP path=%s result=ESTIMATED_10HZ initial_level=%.7g high_level=%.7g returned_level=%.7g rise_time_s=%.7g fall_time_s=%.7g rise_10_90_s=%.7g fall_90_10_s=%.7g overshoot_m=%.7g undershoot_m=%.7g settling_from_up10_s=%.7g settling_from_down90_s=%.7g initial_error=%.7g high_error=%.7g returned_error=%.7g max_fused_vertical_velocity=%.7g\n",path,initial.mean,top.mean,returned.mean,rise,fall,rise,fall,double(fmaxf(0,peak-high)),double(fmaxf(0,low-bottom)),uint32_t(_samples[settleUp].time-_samples[up10].time)*1e-6,uint32_t(_samples[settleDown].time-_samples[down90].time)*1e-6,initial.mean-low,top.mean-high,returned.mean-low,double(maxV));
  }
private:Sample _samples[CAPACITY];uint32_t _start=0,_duration=0,_next=0;unsigned _read=0;
};
}}
