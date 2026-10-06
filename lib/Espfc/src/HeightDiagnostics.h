#pragma once
#include "HeightEstimator.h"
#include <cstdio>
namespace Espfc { namespace Diagnostic {
// Disarmed, fixed storage, no I/O while sampling. Only SerialManager's unique
// sensor snapshots feed this recorder; rates are observed, never synthesized.
class HeightDiagnostics {
public:
  enum Mode {BARO,ACCEL,OBSERVER,SOAK};enum Phase {IDLE,CAPTURING,DUMPING,COMPLETE,CANCELLED,ABORTED};
  static constexpr unsigned PRESSURE_CAPACITY=1200,TRACE_CAPACITY=320,BUCKETS=60;
  Phase phase=IDLE;Mode mode=BARO;unsigned count=0,dropped=0,invalid=0,moving=0;
  bool busy()const{return phase==CAPTURING||phase==DUMPING;}
  bool start(Mode m,unsigned seconds,uint32_t now,bool armed,const HeightEstimator& e) {
    if(armed||busy()||seconds<(m==BARO||m==ACCEL?5:1)||seconds>(m==BARO||m==ACCEL?30:m==SOAK?60:10))return false;
    mode=m;phase=CAPTURING;_start=now;_duration=seconds*1000000u;count=dropped=invalid=moving=_read=_stage=0;
    _haveImu=false;_total=0;_valid=0;_height=HeightStats();_velocity=HeightStats();_difference=HeightStats();
    _startH=_endH=e.state.height;_startV=_endV=e.state.velocity;
    _elapsed=_validTime=0;_wasValid=e.state.valid;
    _counterStart=e.counters;_outlierStart=e.state.outliers;_counterEnd=e.counters;_outlierEnd=_outlierStart;
    for(auto& x:_accel)x=HeightStats();
    for(auto& b:_buckets)b=Bucket();
    return true;
  }
  void cancel(){phase=CANCELLED;count=0;}
  void tick(uint32_t now,bool armed,const HeightEstimator* e=nullptr) {
    if(!busy())return;
    if(armed){phase=ABORTED;count=0;return;}
    if(phase!=CAPTURING)return;
    const uint32_t elapsed=std::min(uint32_t(now-_start),_duration);
    if(_wasValid)_validTime+=elapsed-_elapsed;
    _elapsed=elapsed;
    if(e){_wasValid=e->state.valid;_endH=e->state.height;_endV=e->state.velocity;_counterEnd=e->counters;_outlierEnd=e->state.outliers;}
    if(elapsed>=_duration)phase=DUMPING;
  }
  void pressure(const HeightPressureSample& p,const HeightEstimator& e,uint32_t now,bool armed) {
    tick(now,armed,&e);if(phase!=CAPTURING||mode==ACCEL)return;
    ++_total;const auto& h=e.state;_counterEnd=e.counters;_outlierEnd=h.outliers;
    if(h.valid)++_valid;
    _endH=h.height;_endV=h.velocity;
    _height.add(h.height);_velocity.add(h.velocity);_difference.add(h.filtered-h.height);
    const unsigned second=(now-_start)/1000000u;
    if(second<BUCKETS){auto& b=_buckets[second];++b.n;b.valid+=h.valid;b.baro+=h.filtered;b.height+=h.height;b.velocity+=h.velocity;b.accel+=h.accelAfter;b.innovation+=h.filtered-h.height;b.noise+=h.noiseStd;}
    if(mode==SOAK){++count;return;}
    if(mode==BARO){
      if(!p.valid||!std::isfinite(p.pressure)||p.pressure<30000||p.pressure>120000||!std::isfinite(p.temperature)){++invalid;return;}
      if(count==PRESSURE_CAPACITY){++dropped;return;}_pressures[count++]={p.timestampUs,p.pressure,p.temperature};
    } else {if(count==TRACE_CAPACITY){++dropped;return;}_traces[count++]=e.trace;}
  }
  void imu(const ImuSample& s,const HeightEstimator& e,uint32_t now,bool armed) {
    tick(now,armed,&e);if(phase!=CAPTURING||mode!=ACCEL||(_haveImu&&s.sequence==_imuSequence))return;
    _haveImu=true;_imuSequence=s.sequence;if(!e.state.imuValid){++invalid;return;}
    const auto& h=e.state;if(!h.stationary)++moving;
    const double values[]={s.accel.x,s.accel.y,s.accel.z,sqrt(double(s.accel.x)*s.accel.x+double(s.accel.y)*s.accel.y+double(s.accel.z)*s.accel.z),s.euler.x,s.euler.y,h.accelRaw,h.accelBias,h.accelAfter,h.accelFiltered,s.gyro.x,s.gyro.y,s.gyro.z};
    for(unsigned i=0;i<13;++i)_accel[i].add(values[i]);
    ++count;
  }
  bool row(char* out,size_t size) {
    if(phase!=DUMPING)return false;
    if(mode==BARO)return baroRow(out,size);
    if(mode==ACCEL){
      static const char* names[]={"body_x_mps2","body_y_mps2","body_z_mps2","magnitude_mps2","roll_rad","pitch_rad","vertical_before_bias_mps2","bias_mps2","vertical_after_bias_mps2","filtered_mps2","gyro_roll_rad_s","gyro_pitch_rad_s","gyro_yaw_rad_s"};
      if(_read<13){const unsigned i=_read++;const auto& a=_accel[i];std::snprintf(out,size,"HEIGHTACCEL field=%s samples=%lu mean=%.9g stddev=%.9g RMS=%.9g min=%.9g max=%.9g\n",names[i],(unsigned long)a.n,a.mean,a.sd(),a.rms(),a.minimum,a.maximum);}
      else {std::snprintf(out,size,"HEIGHTACCEL COMPLETE samples=%u invalid=%u moving=%u predicted_velocity_drift_10s=%.9g predicted_height_drift_10s=%.9g quality=%s diagnostic_only=1\n",count,invalid,moving,_accel[8].mean*10,_accel[8].mean*50,moving?"NON_STATIONARY":(!count?"NO_VALID_DATA":"RECORDED"));phase=COMPLETE;}return true;
    }
    if(mode==OBSERVER&&_read<count){const auto& t=_traces[_read++];
      std::snprintf(out,size,"HEIGHTOBS timestamp_us=%lu dt_since_previous_baro_s=%.9g baseline_valid=%d baseline_pressure=%.9g raw_pressure=%.9g raw_baro_height=%.9g median_baro_height=%.9g filtered_baro_height=%.9g vertical_accel_before_bias=%.9g vertical_accel_bias=%.9g vertical_accel_after_bias=%.9g accumulated_accel_delta_h=%.9g accumulated_accel_delta_v=%.9g previous_height=%.9g previous_velocity=%.9g predicted_height=%.9g predicted_velocity=%.9g baro_innovation=%.9g actual_position_gain_used=%.9g actual_velocity_gain_used=%.9g baro_trust=%.9g position_correction=%.9g velocity_correction=%.9g final_height=%.9g final_velocity=%.9g height_valid=%d validity_reason=%s height_source=%u event=%s\n",
        (unsigned long)t.timestamp,double(t.dt),int(t.baseline),double(t.baselinePressure),double(t.pressure),double(t.raw),double(t.median),double(t.filtered),double(t.accelBefore),double(t.bias),double(t.accelAfter),double(t.deltaH),double(t.deltaV),double(t.previousH),double(t.previousV),double(t.predictedH),double(t.predictedV),double(t.innovation),double(t.kh),double(t.kv),double(t.trust),double(t.correctionH),double(t.correctionV),double(t.finalH),double(t.finalV),int(t.valid),t.reason,unsigned(t.source),t.event);return true;}
    const unsigned seconds=_duration/1000000u;
    if(_stage<seconds){const unsigned i=_stage++;const auto& b=_buckets[i];const double n=b.n?b.n:1;
      std::snprintf(out,size,"HEIGHTBUCKET second=%u samples=%u valid_samples=%u mean_baro_height=%.9g mean_fused_height=%.9g mean_vertical_velocity=%.9g mean_vertical_accel_after_bias=%.9g mean_innovation=%.9g baro_noise=%.9g\n",i,b.n,b.valid,b.baro/n,b.height/n,b.velocity/n,b.accel/n,b.innovation/n,b.noise/n);return true;}
    std::snprintf(out,size,"HEIGHTSOAK duration_s=%u samples=%u dropped=%u valid_fraction=%.9g native_sample_valid_fraction=%.9g start_height=%.9g end_height=%.9g height_drift_m=%.9g height_drift_m_per_min=%.9g start_velocity=%.9g end_velocity=%.9g maximum_abs_height=%.9g maximum_abs_velocity=%.9g mean_baro_minus_fused=%.9g number_of_reinitializations=%lu number_of_invalidations=%lu number_of_baro_outliers=%lu recoveries=%lu divergence=%lu\n",seconds,count,dropped,_elapsed?double(_validTime)/_elapsed:0,_total?double(_valid)/_total:0,double(_startH),double(_endH),double(_endH-_startH),double(_endH-_startH)*60/seconds,double(_startV),double(_endV),fmax(fabs(_height.minimum),fabs(_height.maximum)),fmax(fabs(_velocity.minimum),fabs(_velocity.maximum)),_difference.mean,(unsigned long)(_counterEnd.initialized-_counterStart.initialized),(unsigned long)(_counterEnd.invalid-_counterStart.invalid),(unsigned long)(_outlierEnd-_outlierStart),(unsigned long)(_counterEnd.recovery-_counterStart.recovery),(unsigned long)(_counterEnd.divergence-_counterStart.divergence));phase=COMPLETE;return true;
  }
private:
  struct Pressure {uint32_t timestamp;float pressure,temperature;};
  struct Bucket {unsigned n=0,valid=0;double baro=0,height=0,velocity=0,accel=0,innovation=0,noise=0;};
  Pressure _pressures[PRESSURE_CAPACITY];HeightObserverTrace _traces[TRACE_CAPACITY];float _scratch[PRESSURE_CAPACITY];Bucket _buckets[BUCKETS];HeightStats _windowValues[60],_accel[13],_height,_velocity,_difference;
  uint32_t _start=0,_duration=0,_imuSequence=0,_elapsed=0,_validTime=0;bool _wasValid=false;unsigned _read=0,_stage=0,_total=0,_valid=0;bool _haveImu=false;
  float _startH=0,_endH=0,_startV=0,_endV=0;HeightCounters _counterStart,_counterEnd;uint32_t _outlierStart=0,_outlierEnd=0;
  bool baroRow(char* out,size_t size) {
    if(_read<count){const auto& p=_pressures[_read++];std::snprintf(out,size,"HEIGHTBARO timestamp_us=%lu pressure_pa=%.9g temperature_c=%.9g\n",(unsigned long)p.timestamp,double(p.pressure),double(p.temperature));return true;}
    if(!count){std::snprintf(out,size,"HEIGHTBARO NO_VALID_DATA invalid=%u dropped=%u\n",invalid,dropped);phase=COMPLETE;return true;}
    if(_stage==0){++_stage;HeightStats p,t,first,second;double sx=0,sy=0,sxx=0,sxy=0;
      for(unsigned i=0;i<count;++i){const auto& s=_pressures[i];const double x=uint32_t(s.timestamp-_start)*1e-6;p.add(s.pressure);t.add(s.temperature);if(x<double(_duration)*.5e-6)first.add(s.pressure);else second.add(s.pressure);sx+=x;sy+=s.pressure;sxx+=x*x;sxy+=x*s.pressure;_scratch[i]=s.pressure;}
      std::sort(_scratch,_scratch+count);const float med=_scratch[count/2];for(unsigned i=0;i<count;++i)_scratch[i]=fabsf(_pressures[i].pressure-med);std::sort(_scratch,_scratch+count);const float mad=_scratch[count/2];
      const double span=uint32_t(_pressures[count-1].timestamp-_pressures[0].timestamp)*1e-6,den=count*sxx-sx*sx;
      const double metresPerPa=44330*.19029495/p.mean;
      std::snprintf(out,size,"HEIGHTBARO SUMMARY samples=%u invalid=%u dropped=%u actual_sample_rate_hz=%.9g pressure_mean_pa=%.9g pressure_stddev_pa=%.9g pressure_min_pa=%.9g pressure_max_pa=%.9g pressure_peak_to_peak_pa=%.9g pressure_median_pa=%.9g pressure_MAD_pa=%.9g temperature_mean_c=%.9g temperature_stddev_c=%.9g altitude_equivalent_stddev_m=%.9g altitude_equivalent_peak_to_peak_m=%.9g first_half_mean_pressure=%.9g second_half_mean_pressure=%.9g difference_pa=%.9g linear_pressure_drift_pa_per_s=%.9g standard_error_naive_pa=%.9g naive_assumes_independent_samples=1\n",count,invalid,dropped,span>0?(count-1)/span:0,p.mean,p.sd(),p.minimum,p.maximum,p.maximum-p.minimum,double(med),double(mad),t.mean,t.sd(),metresPerPa*p.sd(),metresPerPa*(p.maximum-p.minimum),first.mean,second.mean,second.mean-first.mean,den?double(count*sxy-sx*sy)/den:0,p.sd()/sqrt(double(count)));return true;
    }
    // Emit all complete-window means, then statistics for each width.
    const unsigned widths[]={500000,1000000,2000000};
    if(_stage<=3){const unsigned width=widths[_stage-1],windows=_duration/width;auto& values=_windowValues;for(auto& v:values)v=HeightStats();HeightStats means;double maxDiff=0;
      for(unsigned i=0;i<count;++i){unsigned b=uint32_t(_pressures[i].timestamp-_start)/width;if(b<windows)values[b].add(_pressures[i].pressure);}
      if(_read-count<windows){unsigned b=_read++-count;std::snprintf(out,size,"HEIGHTBARO WINDOW width_s=%.1f index=%u samples=%lu mean_pa=%.9g\n",width*1e-6,b,(unsigned long)values[b].n,values[b].mean);return true;}
      unsigned missing=0;for(unsigned i=0;i<windows;++i){if(!values[i].n){++missing;continue;}means.add(values[i].mean);if(i&&values[i-1].n)maxDiff=fmax(maxDiff,fabs(values[i].mean-values[i-1].mean));}
      std::snprintf(out,size,"HEIGHTBARO WINDOWS width_s=%.1f windows=%lu missing=%u mean=%.9g stddev_of_window_means=%.9g max_difference_between_consecutive_window_means=%.9g\n",width*1e-6,(unsigned long)means.n,missing,means.mean,means.sd(),maxDiff);++_stage;_read=count;return true;
    }
    std::snprintf(out,size,"HEIGHTBARO COMPLETE no_settings_applied=1\n");phase=COMPLETE;return true;
  }
};
}}
