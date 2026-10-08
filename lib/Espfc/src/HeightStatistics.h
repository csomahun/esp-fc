#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>
namespace Espfc { namespace Diagnostic {
struct HeightStats {
  uint32_t n=0;double mean=0,m2=0,squares=0,minimum=0,maximum=0;
  void add(double x){if(!std::isfinite(x))return;if(!n)minimum=maximum=x;minimum=fmin(minimum,x);maximum=fmax(maximum,x);++n;const double d=x-mean;mean+=d/n;m2+=d*(x-mean);squares+=x*x;}
  double sd()const{return n>1?sqrt(fmax(0,m2/(n-1))):0;}
  double rms()const{return n?sqrt(squares/n):0;}
};
struct GroundCalibrationStatus {
  uint32_t elapsedUs=0,samples=0;float mean=0,sd=0,mad=0,naiveSE=0,blockSE=0,candidate=0;
  float halfCurrent=0,halfPrevious=0,secondCurrent=0,secondPrevious=0,halvesDifference=0;
  bool enough=false,noiseOK=false,driftOK=false,imuOK=false;
  const char* reason="COLLECTING";const char* lastRejection="NONE";
};
class GroundPressureWindow {
public:
  static constexpr unsigned CAPACITY=160;
  GroundCalibrationStatus status;
  void clear(const char* reason="COLLECTING") {const char* last=status.lastRejection;status=GroundCalibrationStatus();status.lastRejection=last;status.reason=reason;_stats=HeightStats();for(auto& b:_blocks)b=HeightStats();}
  bool add(float pressure,uint32_t now,bool stationary) {
    if(!status.samples)_start=now;
    status.elapsedUs=now-_start;status.imuOK=stationary;
    if(status.samples<CAPACITY){_values[status.samples++]=pressure;_stats.add(pressure);}
    const unsigned block=(now-_start)/500000u;if(block<8)_blocks[block].add(pressure);
    status.mean=_stats.mean;status.sd=_stats.sd();status.naiveSE=status.samples?status.sd/sqrtf(status.samples):0;
    float sorted[CAPACITY];for(unsigned i=0;i<status.samples;++i)sorted[i]=_values[i];std::sort(sorted,sorted+status.samples);
    const float median=sorted[status.samples/2];double sum=0;const unsigned trim=status.samples/5;
    for(unsigned i=trim;i<status.samples-trim;++i)sum+=sorted[i];
    status.candidate=sum/(status.samples-2*trim);
    for(unsigned i=0;i<status.samples;++i)sorted[i]=fabsf(_values[i]-median);
    std::sort(sorted,sorted+status.samples);status.mad=sorted[status.samples/2];
    unsigned last=block<8?block:7;
    status.halfCurrent=_blocks[last].mean;status.halfPrevious=last?_blocks[last-1].mean:0;
    unsigned pair=last/2;status.secondCurrent=pairMean(pair);status.secondPrevious=pair?pairMean(pair-1):0;
    HeightStats means;bool windows=true;double first=0,second=0;
    for(unsigned i=0;i<4;++i){if(_blocks[2*i].n<8||_blocks[2*i+1].n<8)windows=false;means.add(pairMean(i));if(i<2)first+=pairMean(i);else second+=pairMean(i);}
    status.blockSE=means.sd()/2;status.halvesDifference=(second-first)/2;
    status.enough=status.elapsedUs>=4000000u&&status.samples>=100&&windows;
    status.noiseOK=status.sd<=12&&status.naiveSE<=.75f;
    status.driftOK=windows&&status.blockSE<=.75f&&fabsf(status.halvesDifference)<=2;
    for(unsigned i=1;i<4;++i)if(fabs(pairMean(i)-pairMean(i-1))>3)status.driftOK=false;
    status.reason=!stationary?"IMU_MOVING":(!status.enough?"COLLECTING":(!status.noiseOK?"PRESSURE_MEAN_UNCERTAIN":(!status.driftOK?"WINDOW_MEANS_DRIFTING":"ACCEPTED")));
    return status.enough&&status.noiseOK&&status.driftOK&&stationary;
  }
  void reject(){status.lastRejection=status.reason;}
private:
  double pairMean(unsigned i)const {const auto& a=_blocks[2*i];const auto& b=_blocks[2*i+1];return a.n+b.n?(a.mean*a.n+b.mean*b.n)/(a.n+b.n):0;}
  float _values[CAPACITY]={};HeightStats _stats,_blocks[8];uint32_t _start=0;
};
}}
