#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
namespace Espfc { namespace Diagnostic {
// Diagnostic-only stationarity gate. Limits match MotionEstimator::stationary
// and the existing segmented freshness/coverage contract.
class FlowRotationSettle {
public:
  struct Imu {bool valid=false;uint32_t timestamp=0;float gyroNorm=NAN,accelMagnitude=NAN,roll=NAN,pitch=NAN,yaw=NAN;};
  struct Values {
    float gyro=NAN,accel=NAN,delta[3]={NAN,NAN,NAN};
    uint32_t age=0,imuGap=0,flowDt=0,flowGap=0,frames=0;
  } live, failure;
  const char* reason="none";
  uint32_t failureTimestamp=0,failureElapsed=0,imuFirst=0,imuLast=0,serviceLast=0,flowFirst=0,flowLast=0,frames=0,crossingIgnored=0;
  bool initialized=false,reference=false;
  float attitude[3]={};
  void reset(){*this=FlowRotationSettle();}
  void begin(uint32_t t){if(t>=7000000&&!initialized){reset();initialized=true;}}
  void latch(const char* why,uint32_t now,uint32_t start){
    if(uint32_t(now-start)<7000000||strcmp(reason,"none"))return;
    reason=why;failureTimestamp=now;failureElapsed=now-start;failure=live;
  }
  void observeImu(uint32_t now,uint32_t start,const Imu& imu){
    const uint32_t t=now-start;begin(t);if(t<7000000||t>=8000000)return;
    // A freshly serviced snapshot can still be a pre-window sensor sample.
    // Neither its motion nor attitude may seed the new settle context.
    const uint32_t sampleTime=imu.timestamp-start;
    if(sampleTime<7000000||sampleTime>=8000000)return;
    live.gyro=imu.gyroNorm;live.accel=imu.accelMagnitude;live.age=now-imu.timestamp;
    live.imuGap=serviceLast?t-serviceLast:0;
    const float a[]={imu.roll,imu.pitch,imu.yaw};
    const bool finite=std::isfinite(imu.gyroNorm)&&std::isfinite(imu.accelMagnitude)&&std::isfinite(a[0])&&std::isfinite(a[1])&&std::isfinite(a[2]);
    if(!finite)latch("imu_invalid",now,start);
    else if(live.age>=50000)latch("imu_stale",now,start);
    else if(!imu.valid)latch("imu_invalid",now,start);
    else {
      if(!reference){for(unsigned j=0;j<3;++j)attitude[j]=a[j];reference=true;imuFirst=sampleTime;}
      for(unsigned j=0;j<3;++j)live.delta[j]=std::remainder(a[j]-attitude[j],6.283185307f);
      if(imu.gyroNorm>.05f)latch("gyro_not_stationary",now,start);
      if(std::fabs(imu.accelMagnitude-9.80665f)>.5f)latch("accel_not_stationary",now,start);
      for(unsigned j=0;j<3;++j)if(std::fabs(live.delta[j])>.035f)latch("attitude_changed",now,start);
      imuLast=sampleTime;
    }
    if(serviceLast&&live.imuGap>=50000)latch("imu_service_gap",now,start);
    serviceLast=t;
  }
  void observeFlow(uint32_t now,uint32_t start,uint32_t intervalStart,float dt,bool timing,bool calibrated){
    const uint32_t t=now-start;begin(t);if(t<7000000||t>=8000000)return;
    if(uint32_t(intervalStart-start)<7000000){++crossingIgnored;return;}
    live.flowDt=std::isfinite(dt)&&dt>=0&&dt<10?uint32_t(dt*1000000.f+.5f):0;
    live.flowGap=frames?t-flowLast:0;live.frames=frames+1;
    if(!calibrated)latch("bias_invalid",now,start);
    if(!timing||!std::isfinite(dt)||dt<.005f||dt>.12f)latch("flow_timing_invalid",now,start);
    if(frames&&live.flowGap>=120000)latch("flow_gap",now,start);
    if(!frames)flowFirst=t;
    flowLast=t;++frames;
  }
  bool finish(uint32_t now,uint32_t start){
    begin(now-start);
    if(imuLast)live.age=uint32_t(now-start)-imuLast;
    if(serviceLast)live.imuGap=uint32_t(now-start)-serviceLast;
    if(flowLast)live.flowGap=uint32_t(now-start)-flowLast;
    live.frames=frames;
    if(!reference||imuFirst>=7050000)latch("imu_first_coverage_missing",now,start);
    if(imuLast<=7950000)latch("imu_last_coverage_missing",now,start);
    if(frames<2)latch("insufficient_flow_frames",now,start);
    if(!frames||flowFirst>=7120000)latch("flow_first_coverage_missing",now,start);
    if(flowLast<=7880000)latch("flow_last_coverage_missing",now,start);
    return !strcmp(reason,"none");
  }
  void report(char* out,size_t n,bool passed)const {
    const auto& v=strcmp(reason,"none")?failure:live;
    std::snprintf(out,n,"FLOWROT SETTLE settle_passed=%d settle_failure_reason=%s settle_failure_elapsed_us=%lu settle_failure_timestamp_us=%lu settle_gyro_norm=%.9g settle_gyro_limit=0.05 settle_accel_magnitude=%.9g settle_accel_min=9.30665 settle_accel_max=10.30665 settle_roll_delta=%.9g settle_pitch_delta=%.9g settle_yaw_delta=%.9g settle_attitude_limit=0.035 settle_imu_age_us=%lu settle_imu_gap_us=%lu settle_flow_dt_us=%lu settle_flow_gap_us=%lu settle_flow_frame_count=%lu imu_first_elapsed_us=%lu imu_last_elapsed_us=%lu flow_first_elapsed_us=%lu flow_last_elapsed_us=%lu crossing_flow_ignored=%lu values=%s settle_accel_snapshot_age_us=%lu accel_timestamp_source=ACCEL_MAILBOX_PUBLICATION\n",
      int(passed),reason,(unsigned long)failureElapsed,(unsigned long)failureTimestamp,double(v.gyro),double(v.accel),double(v.delta[0]),double(v.delta[1]),double(v.delta[2]),(unsigned long)v.age,(unsigned long)v.imuGap,(unsigned long)v.flowDt,(unsigned long)v.flowGap,(unsigned long)v.frames,(unsigned long)imuFirst,(unsigned long)imuLast,(unsigned long)flowFirst,(unsigned long)flowLast,(unsigned long)crossingIgnored,strcmp(reason,"none")?"FIRST_FAILURE":"LATEST",(unsigned long)v.age);
  }
};
}}
