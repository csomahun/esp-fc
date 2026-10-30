#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>
#include <helper_3dmath.h>
#include "Device/FlowUart.h"
#include "Control/FlowVelocity.h"
#include "Control/FlowGyroWindow.h"
#include "Control/FlowGyroQueue.h"
#include "Control/FlowGyroCoverageDiagnostics.h"
#include "Control/FlowBias.h"
#include "FlowTimeTrace.h"
#include "FlowSavedBias.h"
#include "Control/ImuPipelineDiagnostics.h"

namespace Espfc {
namespace Diagnostic {

struct MotionConfig
{
  // Runtime only: deliberately outside EEPROM ModelConfig.
  float scaleX = 0, scaleY = 0, minHeight = 0, correctionGain = 0;
  float heightOverride = 0;
  int32_t streamHz = 5;

  bool setHeightOverride(float value)
  {
    if(!std::isfinite(value) || value < 0) return false;
    heightOverride = value;
    return true;
  }
  bool setStreamHz(float value)
  {
    if(!std::isfinite(value) || value < 1 || value > 20 || std::floor(value) != value) return false;
    streamHz = static_cast<int32_t>(value);
    return true;
  }
};

struct HeightSample
{
  HeightSample(float value = 0, uint32_t time = 0, bool ready = false, uint8_t src = 2): meters(value), timestampUs(time), valid(ready), source(src) {}
  float meters = 0;
  uint32_t timestampUs = 0;
  bool valid = false;
  uint8_t source = 2;
};

struct ImuSample
{
  GyroPublicationDiagnostics gyroPublication;
  VectorFloat accel, gyro, euler;
  Quaternion attitude;
  uint32_t timestampUs = 0, sequence = 0;
  // Gyro copy time is distinct from the retained accelerometer publication time.
  uint32_t gyroTimestampUs = 0;
  bool gyroTimestampValid = false;
  bool valid = false;
};

// Shared eligibility policy. Retention never advances the last-good timestamp.
inline bool finiteImu(const ImuSample& s) {
  const float n=s.attitude.getMagnitude();
  return std::isfinite(s.accel.x)&&std::isfinite(s.accel.y)&&std::isfinite(s.accel.z)&&
    std::isfinite(s.gyro.x)&&std::isfinite(s.gyro.y)&&std::isfinite(s.gyro.z)&&
    std::isfinite(s.euler.x)&&std::isfinite(s.euler.y)&&std::isfinite(s.euler.z)&&
    std::isfinite(n)&&n>0.5f&&n<1.5f;
}
enum class ImuEligibility { LIVE, RETAINED, INVALID };
inline ImuEligibility retainImu(const ImuSample& current,ImuSample& last,uint32_t now,bool previousKnown=false) {
  const bool ordered=!(last.valid||previousKnown)||int32_t(current.timestampUs-last.timestampUs)>=0;
  if(!finiteImu(current)||!ordered||int32_t(now-current.timestampUs)<0) {
    last.valid=false;return ImuEligibility::INVALID;
  }
  if(current.valid&&uint32_t(now-current.timestampUs)<50000) {
    last=current;return ImuEligibility::LIVE;
  }
  if(last.valid&&uint32_t(now-last.timestampUs)<50000)return ImuEligibility::RETAINED;
  return ImuEligibility::INVALID;
}

// Bounded, nonblocking snapshots across the sensor/serial and fusion tasks.
// Neither task ever spins or waits for the other. A busy mailbox drops a copy.
template<class T> class Mailbox
{
public:
  bool publish(const T& value)
  {
    if(_lock.test_and_set(std::memory_order_acquire)) return false;
    _value = value;
    _lock.clear(std::memory_order_release);
    return true;
  }
  bool read(T& value)
  {
    if(_lock.test_and_set(std::memory_order_acquire)) return false;
    value = _value;
    _lock.clear(std::memory_order_release);
    return true;
  }
private:
  std::atomic_flag _lock = ATOMIC_FLAG_INIT;
  T _value;
};

class MotionEstimator
{
public:
  FlowTimeTrace timeTrace;
  FlowGyroCoverageDiagnostics gyroCoverage;
  static constexpr uint32_t FRESH_US = 250000, IMU_MAX_DT_US = 50000;
  // 151 frames at a conservative 20 Hz = 7.55 s, plus 4.45 s reset/jitter margin.
  // Startup settling is separate: total first-attempt boot budget is 13.5 s.
  static constexpr uint32_t ZERO_SAMPLES = 100, ZERO_VALIDATION_SAMPLES = 50, ZERO_TIMEOUT_US = 12000000;
  static constexpr uint32_t ZERO_STARTUP_DELAY_US = 1500000, ZERO_RETRY_DELAY_US = 1000000;
  // Raw packet counts, per-axis population standard deviation. This is an
  // empirical rejection bound, not a claimed physical velocity/quality metric.
  static constexpr float ZERO_MAX_STDDEV = FlowBiasWindow::MAX_STDDEV;
  static constexpr float GRAVITY = 9.80665f;
  enum Calibration { IDLE, COLLECTING, COMPLETE, FAILED };

  struct Health {uint32_t valid=0,invalid=0,stale=0,dt=0,height=0,gyro=0,rotation=0,scale=0,outlierX=0,outlierY=0;};
  Health health;
  FlowVelocitySample controlVelocity;
  FlowVelocitySettings velocityConfig;
  FlowYawSettings yawConfig;
  void configureVelocity(const FlowVelocitySettings& settings,uint32_t revision,bool swap,bool invertX,bool invertY,const FlowYawSettings& yaw=FlowYawSettings()) {
    yawConfig=yaw;
    if(revision!=_velocityRevision) { _velocityFilterX.reset();_velocityFilterY.reset();_velocityPrimed=false;controlVelocity.valid=false;controlVelocity.gateReason="revision_mismatch";controlVelocity.retainedTiming=false; }
    velocityConfig=settings;_velocityRevision=revision;_swap=swap;_invertX=invertX;_invertY=invertY;
    config.scaleX=settings.scaleX;config.scaleY=settings.scaleY;config.minHeight=settings.minHeight;config.heightOverride=settings.heightOverride;
    rotationCompensationEnabled=settings.rotEnable;
  }
  MotionConfig config;
  ImuSample imu;
  HeightSample height;
  VectorFloat accelWorld, linearAccelWorld;
  float biasX = 0, biasY = 0, stddevX = 0, stddevY = 0;
  float correctedX = 0, correctedY = 0;
  float vxImu = 0, vyImu = 0, vxFlow = 0, vyFlow = 0, vxEst = 0, vyEst = 0;
  float frameDt = 0;
  bool biasLoadedFromStorage = false;
  const char* biasSource()const{return !biasCalibrated?"NONE":biasLoadedFromStorage?"PERSISTED":"RUNTIME_CALIBRATION";}
  bool biasCalibrated = false, imuValid = false, measurementValid = false;
  bool velocityValid = false, heightValid = false, hasCorrection = false;
  bool frameTimingValid = false;
  // Geometry and module compensation are unknown. These remain OFF/zero.
  bool rotationCompensationEnabled = false;
  float rotCompX = 0, rotCompY = 0;
  uint32_t lastCorrectionUs = 0, corrections = 0, predictions = 0, consumedFrames = 0;
  uint32_t lastFlowUs = 0, zeroCount = 0;
  Calibration calibration = IDLE;
  FlowBiasWindow validation;
  bool validatingBias = false;
  uint32_t zeroWindowResets = 0;
  // Lifetime event counters, not disjoint counts of sensor frames.
  uint32_t gyroRejectionCount=0,timingRejectionCount=0,attitudeRejectionCount=0;
  uint32_t varianceResetCount=0,meanStabilityResetCount=0,validationResetCount=0;
  uint32_t zeroRejected = 0,calibrationAttempts=0,calibrationSuccesses=0,calibrationFailures=0,calibrationRetries=0;
  const char* lastCalibrationFailure="none";
  uint32_t calibrationRetryMs(uint32_t now) const {return calibrationRetryPending()? (uint32_t(now-_startupWaitSince)>=ZERO_RETRY_DELAY_US?0:(ZERO_RETRY_DELAY_US-uint32_t(now-_startupWaitSince))/1000):0;}
  const char * calibrationReason = "not_started";
  const char * lastCalibrationResult = "none";

  static bool finite(const VectorFloat& v)
  { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

  int32_t heightSourcePolicy=0; // AUTO=0 preserves legacy override priority; TOF=1, BARO_IMU=2, OVERRIDE=3

  bool heightOverrideActive() const
  { return (heightSourcePolicy==0||heightSourcePolicy==3) && std::isfinite(config.heightOverride) && config.heightOverride > 0; }

  HeightSample selectedHeight(uint32_t now) const
  {
    if(heightOverrideActive()) return {config.heightOverride, now, true, 1};
    if(heightSourcePolicy==3 || ((heightSourcePolicy==0)&&(!std::isfinite(config.heightOverride) || config.heightOverride < 0))) return {};
    return height;
  }

  const char * heightSource() const
  { return heightOverrideActive() ? "manual_override" : (height.source==4?"TOF":height.source==3?"FILTERED_BARO_FALLBACK":"FUSED_BARO_IMU"); }

  double correctedSumX(const Device::FlowAccumulation& a) const
  { return biasCalibrated ? double(a.sumRawX) - double(a.accumulatedSamples) * biasX : NAN; }
  double correctedSumY(const Device::FlowAccumulation& a) const
  { return biasCalibrated ? double(a.sumRawY) - double(a.accumulatedSamples) * biasY : NAN; }

  double candidateBias(unsigned axis) const { return _candidate.mean[axis<2?axis:0]; }

  bool startCalibration(uint32_t now, bool armed = false, bool automatic = false)
  {
    if(armed || _calibrationArmed) return false;
    if(!automatic) _startupStopped = true; // Explicit manual ownership until reboot.
    if(automatic&&calibration==FAILED)++calibrationRetries;
    ++calibrationAttempts;calibration = COLLECTING;
    _zeroStart = now; zeroCount = zeroRejected = 0;
    _candidate = {}; _firstHalf = {}; _secondHalf = {}; validation = {};
    validatingBias=false; _zeroHaveAttitude=false; _zeroHaveFrame=false; zeroWindowResets=0;
    // Keep old bias numbers for diagnostics only. A failed replacement must
    // never silently reactivate the old calibration.
    biasLoadedFromStorage=false;
    biasCalibrated = false; stddevX = stddevY = 0;
    calibrationReason = "WAIT_SENSOR"; _automaticAttempt = automatic; _retryWaiting = false;
    _zeroEnd = now;
    velocityValid = false; controlVelocity.valid=false;controlVelocity.retainedTiming=false;controlVelocity.gateReason="bias_uncalibrated";_velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();
    return true;
  }

  // Called once by serial initialization each boot; restore only explicit saved bias.
  void beginStartupCalibration(uint32_t now, bool enabled = true, const FlowSavedBias* saved = nullptr)
  {
    resetBias();
    _startupEnabled = enabled; _startupSucceeded = false; _retryWaiting = false;
    _startupStopped = false; _calibrationArmed = false;
    _startupWaitSince = now;
    calibrationReason = enabled ? "startup_settling" : "auto_disabled"; lastCalibrationResult = "none";
    if(saved && saved->valid()) {
      biasX=saved->flow_saved_bias_x;biasY=saved->flow_saved_bias_y;
      biasCalibrated=biasLoadedFromStorage=true;calibration=COMPLETE;
      _startupSucceeded=true;_zeroStart=_zeroEnd=now;
      calibrationReason=lastCalibrationFailure="none";lastCalibrationResult="loaded_saved_bias";
    }
  }

  void serviceStartupCalibration(uint32_t now, bool armed)
  {
    _calibrationArmed = armed;
    if(calibration == COLLECTING) _zeroEnd=now;
    if(armed) {
      _startupStopped = true;
      if(calibration == COLLECTING) failCalibration("armed_during_calibration");
      return;
    }
    if(calibration == COLLECTING && zeroCount) {
      const char* reason=calibrationMotionReason(now);
      if(reason) resetCalibrationWindow(reason);
      else if(_zeroHaveFrame && uint32_t(now-_zeroLastFrame)>=120000u) resetCalibrationWindow("insufficient_contiguous_samples");
    }
    if(!_startupEnabled || _startupSucceeded || _startupStopped) return;
    if(calibration == COLLECTING)
    {
      return;
    }
    if(calibration == FAILED && !_retryWaiting)
    { _retryWaiting = true; _startupWaitSince = now; }
    if(armed) { _startupWaitSince = now; return; }
    const uint32_t delayUs = _retryWaiting ? ZERO_RETRY_DELAY_US : ZERO_STARTUP_DELAY_US;
    if(uint32_t(now-_startupWaitSince) < delayUs) return;
    startCalibration(now, false, true);
    _automaticAttempt = true; _retryWaiting = false;
  }

  bool calibrationRetryPending() const { return _startupEnabled && !_startupSucceeded && !_startupStopped && _retryWaiting; }
  bool autoCalibrationEnabled() const { return _startupEnabled; }
  uint32_t calibrationElapsedUs(uint32_t now) const { return calibration==IDLE ? 0 : uint32_t((calibration==COLLECTING?now:_zeroEnd)-_zeroStart); }
  bool stationary(uint32_t now) const {
    // Same units as the estimator: rad/s and m/s^2. Translation at constant
    // velocity is not detectable by IMU alone; the ground must also be still.
    if(!imuValid || !imu.valid || uint32_t(now-imu.timestampUs)>=IMU_MAX_DT_US || !finite(imu.gyro) || !finite(imu.accel)) return false;
    const float gyro2=imu.gyro.x*imu.gyro.x+imu.gyro.y*imu.gyro.y+imu.gyro.z*imu.gyro.z;
    const float acc2=imu.accel.x*imu.accel.x+imu.accel.y*imu.accel.y+imu.accel.z*imu.accel.z;
    return gyro2 <= 0.05f*0.05f && std::fabs(std::sqrt(acc2)-GRAVITY)<=0.5f;
  }
  bool startupCalibrationComplete() const { return _startupSucceeded; }
  const char * startupCalibrationPhase() const
  {
    if(biasCalibrated) return "READY";
    if(calibration == COLLECTING && validatingBias) return "validating";
    if(calibration == COLLECTING) return zeroCount ? (_automaticAttempt ? "collecting" : "manual_collecting") : calibrationReason;
    if(_startupStopped) return "STOPPED_UNTIL_REBOOT_OR_MANUAL";
    if(!_startupEnabled) return "AUTO_DISABLED";
    return _retryWaiting ? "retry_wait" : "settling";
  }

  void calibrationSample(float x, float y, bool valid, uint32_t now)
  {
    tick(now);
    if(calibration != COLLECTING) return;
    _zeroEnd = now;
    if(_calibrationArmed) { failCalibration("armed_during_calibration"); return; }
    if(!valid || !std::isfinite(x) || !std::isfinite(y)) {
      ++zeroRejected; resetCalibrationWindow("insufficient_contiguous_samples"); return;
    }
    if(validatingBias) {
      validation.add(x,y);
      if(validation.count < ZERO_VALIDATION_SAMPLES)return;
      if(!validation.quiet() || !_candidate.consistent(validation)) { failCalibration("validation_failed"); return; }
      biasX=_candidate.mean[0]; biasY=_candidate.mean[1];
      biasCalibrated=true; ++calibrationSuccesses; calibration=COMPLETE;
      calibrationReason=lastCalibrationResult="success"; validatingBias=false;
      if(_startupEnabled)_startupSucceeded=true;
      return;
    }
    _candidate.add(x,y); zeroCount=_candidate.count;
    if(zeroCount<=ZERO_SAMPLES/2)_firstHalf.add(x,y); else _secondHalf.add(x,y);
    if(zeroCount==ZERO_SAMPLES) {
      stddevX=_candidate.sigma(0); stddevY=_candidate.sigma(1);
      if(!_candidate.quiet()) { failCalibration("flow_variance_too_high"); return; }
      if(!_firstHalf.consistent(_secondHalf)) { failCalibration("flow_mean_unstable"); return; }
      validatingBias=true; validation={}; calibrationReason="validating";
    }
  }

  // Candidate resets never change the applied bias or make calibration valid.
  void countCalibrationRejection(const char* reason) {
    if(!strcmp(reason,"gyro_not_stationary")||!strcmp(reason,"imu_invalid_or_stale"))++gyroRejectionCount;
    if(!strcmp(reason,"uart_startup_settling")||!strcmp(reason,"insufficient_contiguous_samples"))++timingRejectionCount;
    if(!strcmp(reason,"motion_detected"))++attitudeRejectionCount;
    if(!strcmp(reason,"flow_variance_too_high"))++varianceResetCount;
    if(!strcmp(reason,"flow_mean_unstable"))++meanStabilityResetCount;
    if(validatingBias)++validationResetCount;
  }
  void resetCalibrationWindow(const char* reason) {
    countCalibrationRejection(reason);
    zeroCount=0; _candidate={}; _firstHalf={}; _secondHalf={}; validation={};
    validatingBias=false; _zeroHaveAttitude=false; _zeroHaveFrame=false;
    ++zeroWindowResets; calibrationReason=lastCalibrationFailure=reason;
  }
  const char* calibrationMotionReason(uint32_t now) const {
    if(!imuValid || !imu.valid || uint32_t(now-imu.timestampUs)>=IMU_MAX_DT_US || !finite(imu.gyro) || !finite(imu.accel))return "imu_invalid_or_stale";
    const float gyro2=imu.gyro.x*imu.gyro.x+imu.gyro.y*imu.gyro.y+imu.gyro.z*imu.gyro.z;
    if(gyro2>.05f*.05f)return "gyro_not_stationary";
    const float acc2=imu.accel.x*imu.accel.x+imu.accel.y*imu.accel.y+imu.accel.z*imu.accel.z;
    if(std::fabs(std::sqrt(acc2)-GRAVITY)>.5f)return "motion_detected";
    if(!finite(imu.euler))return "motion_detected";
    if(_zeroHaveAttitude) {
      const VectorFloat d(imu.euler.x-_zeroAttitude.x,imu.euler.y-_zeroAttitude.y,imu.euler.z-_zeroAttitude.z);
      if(std::fabs(std::remainder(d.x,6.283185307f))>.035f ||
         std::fabs(std::remainder(d.y,6.283185307f))>.035f ||
         std::fabs(std::remainder(d.z,6.283185307f))>.035f)return "motion_detected";
    }
    return nullptr;
  }

  void resetBias()
  {
    biasLoadedFromStorage=false;
    biasX = biasY = stddevX = stddevY = 0;
    biasCalibrated = false; velocityValid = false;
    controlVelocity.valid=false;controlVelocity.retainedTiming=false;controlVelocity.gateReason="bias_uncalibrated";_velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();
    calibration = IDLE; zeroCount = zeroRejected = 0;
    validatingBias=false;validation={};_candidate={};_firstHalf={};_secondHalf={};_zeroHaveAttitude=_zeroHaveFrame=false;
    calibrationReason = "reset"; _automaticAttempt = false;
    _startupStopped = true; _retryWaiting = false;
  }

  void resetEstimator()
  {
    vxImu = vyImu = vxEst = vyEst = vxFlow = vyFlow = 0;
    predictions = corrections = 0; lastCorrectionUs = 0; hasCorrection = false;
    recordAttitudeFailure(FlowAttitudeReason::EXPLICIT_RESET);_hardAttitudeReason=FlowAttitudeReason::EXPLICIT_RESET;
    controlVelocity.attitudeReason=FlowAttitudeReason::EXPLICIT_RESET;controlVelocity.retainedTiming=false;
    imu.valid=false;gyroCoverage.imuRetained=false;
    _gyroHistory.clear();_haveImuTime = _haveFlowTime = false;
    imuValid = velocityValid = frameTimingValid = false; frameDt = 0;
    controlVelocity.valid=false;controlVelocity.gateReason="priming";_velocityPrimed=false;
    // Sequence guards intentionally survive: reset must not re-use old data.
  }

  void tick(uint32_t now)
  {
    if(controlVelocity.valid && (!biasCalibrated || calibration==COLLECTING || !imuValid || uint32_t(now-controlVelocity.timestampUs)>=120000u)) {
      if(uint32_t(now-controlVelocity.timestampUs)>=120000u){++health.stale;
        if(controlVelocity.retainedTiming&&_publicationDiagnostics)_publicationDiagnostics->skip(ImuPipelineDiagnostics::VELOCITY_RETENTION_EXPIRED);
      }
      controlVelocity.retainedTiming=false;
      controlVelocity.gateReason=!biasCalibrated||calibration==COLLECTING?"bias_uncalibrated":!imuValid?"imu_invalid":"velocity_stale";
      controlVelocity.valid=false;controlVelocity.reason="stale_or_calibration";_velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();
    }
    if(calibration == COLLECTING && uint32_t(now - _zeroStart) >= ZERO_TIMEOUT_US)
    {
      _zeroEnd = now;
      failCalibration(zeroRejected ? "timeout_invalid_samples" : "timeout");
    }
    if(!imu.valid || uint32_t(now - imu.timestampUs) >= IMU_MAX_DT_US)
    { if(gyroCoverage.imuRetained){++gyroCoverage.imuGraceExpirations;gyroCoverage.imuRetained=false;}
      imuValid = false; _haveImuTime = false; velocityValid = false; }
    if(!_haveFlowSequence || uint32_t(now - lastFlowUs) >= FRESH_US)
    { measurementValid = velocityValid = frameTimingValid = false; _haveFlowTime = false; }
    heightValid = heightOverrideActive() || validHeight(selectedHeight(now), now);
    const auto controlHeight=selectedHeight(now);
    const bool boundedHeight=controlHeight.valid && std::isfinite(controlHeight.meters) && controlHeight.meters>=velocityConfig.minHeight && controlHeight.meters<=velocityConfig.maxHeight && uint32_t(now-controlHeight.timestampUs)<heightFreshnessUs(controlHeight,FRESH_US);
    if(!boundedHeight){controlVelocity.heightGateReason=estimatorHeightRejection(controlHeight,velocityConfig,now,FRESH_US);controlVelocity.heightGateUs=now;controlVelocity.heightValid=false;controlVelocity.heightSource=0;}
    const auto attitudeFailure=attitudeEligibility(now);
    controlVelocity.attitudeReason=attitudeFailure;
    if(attitudeFailure!=FlowAttitudeReason::OK&&controlVelocity.valid)recordAttitudeFailure(attitudeFailure);
    if(controlVelocity.valid && ((velocityConfig.mode!=2&&(!boundedHeight || controlVelocity.heightSource!=controlHeight.source)) || attitudeFailure!=FlowAttitudeReason::OK)) {
      if(boundedHeight&&controlVelocity.heightSource!=controlHeight.source){controlVelocity.heightGateReason=HeightReject::SOURCE_CHANGED;controlVelocity.heightGateUs=now;}
      controlVelocity.gateReason=!boundedHeight?"height_invalid":controlVelocity.heightSource!=controlHeight.source?"height_source_change":!imuValid?"imu_invalid":"attitude_or_yaw";
      controlVelocity.valid=false;controlVelocity.retainedTiming=false;controlVelocity.heightValid=boundedHeight;controlVelocity.reason="height_or_imu_invalid";
      if(!boundedHeight)controlVelocity.heightSource=0;
      _velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();
    }
    if(controlVelocity.valid&&controlVelocity.retainedTiming){
      if(!finiteVelocityState())invalidateControlVelocity("nonfinite_PI_input");
      else if(!velocityConfig.valid()||!validConfig())invalidateControlVelocity("configuration_reset");
      else if(!biasCalibrated||calibration==COLLECTING)invalidateControlVelocity("bias_uncalibrated");
      else if(!_gyroHistory.covers(controlVelocity.timestampUs,now)||(velocityConfig.rotEnable&&yawConfig.required()&&!_gyroHistory.integrate(controlVelocity.timestampUs,now).yawValid)){
        controlVelocity.gyroTimingValid=false;invalidateControlVelocity("gyro_coverage_invalid");
      }
    }
    if(!heightValid || !validConfig() || !biasCalibrated || calibration == COLLECTING)
      velocityValid = false;
  }

  // Consumer-side only. Legacy standalone estimators retain predict-fed history.
  void usePublicationDiagnostics(ImuPipelineDiagnostics& d){_publicationDiagnostics=&d;}
  void useProducerGyroHistory(){_producerGyroHistory=true;}
  static bool validGyroPublication(const ImuSample& sample,uint32_t now) {
    const float norm=sample.attitude.getMagnitude();
    return sample.valid&&finite(sample.accel)&&finite(sample.gyro)&&finite(sample.euler)&&
      std::isfinite(norm)&&norm>0.5f&&norm<1.5f&&uint32_t(now-sample.timestampUs)<50000;
  }
  void consumeGyro(FlowGyroQueue& queue,uint32_t endpoint) {
    const uint32_t initialLoss=queue.dropped();
    if(initialLoss!=_gyroLossEpoch){_gyroHistory.clear(FlowGyroWindow::QUEUE_OVERFLOW);_gyroLossEpoch=initialLoss;++gyroCoverage.queue.lossResets;}
    FlowGyroQueue::Sample s;
    for(unsigned i=0;i<FlowGyroQueue::CAPACITY&&queue.popThrough(endpoint,s);++i){
      if(int32_t(s.lossEpoch-_gyroLossEpoch)<0){++gyroCoverage.queue.discarded;continue;}
      if(s.lossEpoch!=_gyroLossEpoch){_gyroHistory.clear(FlowGyroWindow::QUEUE_OVERFLOW);_gyroLossEpoch=s.lossEpoch;++gyroCoverage.queue.lossResets;}
      if(s.valid())_gyroHistory.add(s.timestamp,s.roll,s.pitch,s.yaw);
      else _gyroHistory.clear(FlowGyroWindow::IMU_INVALID);
      gyroCoverage.queue.maxLagUs=std::max(gyroCoverage.queue.maxLagUs,uint32_t(endpoint-s.timestamp));
    }
    // A dropped trailing invalid sample must not leave apparently usable history.
    const uint32_t loss=queue.dropped();
    if(loss!=_gyroLossEpoch){_gyroHistory.clear(FlowGyroWindow::QUEUE_OVERFLOW);_gyroLossEpoch=loss;++gyroCoverage.queue.lossResets;}
    const auto q=queue.snapshot();
    const auto previous=gyroCoverage.queue;
    gyroCoverage.queue=q;
    gyroCoverage.queue.maxLagUs=previous.maxLagUs;
    gyroCoverage.queue.lossResets=previous.lossResets;
    gyroCoverage.queue.discarded=previous.discarded;
  }
  void predict(const ImuSample& sample, uint32_t now)
  {
    gyroCoverage.predictVisit(now,sample.gyroPublication);
    if(_hardAttitudeReason==FlowAttitudeReason::EXPLICIT_RESET&&_haveImuSequence&&sample.sequence==_imuSequence){++gyroCoverage.duplicateSequences;return;}
    if(sample.valid && _haveImuSequence && sample.sequence == _imuSequence && sample.sequence == imu.sequence && imu.valid && finiteImu(sample) && int32_t(now-sample.timestampUs)>=0 && (!imu.valid||int32_t(sample.timestampUs-imu.timestampUs)>=0)) {++gyroCoverage.duplicateSequences;return;}
    _haveImuSequence = true; _imuSequence = sample.sequence;
    const auto incomingReason=imuIntegrityReason(sample,now,_haveAcceptedImu,imu.timestampUs);
    if(incomingReason!=FlowAttitudeReason::OK)recordAttitudeFailure(incomingReason);
    // A finite but explicitly unsafe motion observation is not an availability glitch.
    if(incomingReason==FlowAttitudeReason::UNAVAILABLE&&flowAttitudeLimits(sample)!=FlowAttitudeReason::OK){
      const auto cause=flowAttitudeLimits(sample);recordAttitudeFailure(cause);
      _hardAttitudeReason=cause;imu.valid=false;imuValid=false;_haveImuTime=false;gyroCoverage.imuRetained=false;
      invalidateControlVelocity("attitude_or_yaw");controlVelocity.attitudeReason=cause;return;
    }
    const auto eligibility=retainImu(sample,imu,now,_haveAcceptedImu);
    if(eligibility==ImuEligibility::INVALID&&incomingReason!=FlowAttitudeReason::UNAVAILABLE&&incomingReason!=FlowAttitudeReason::STALE)_hardAttitudeReason=incomingReason;
    if(eligibility==ImuEligibility::LIVE){_hardAttitudeReason=FlowAttitudeReason::OK;_haveAcceptedImu=true;}
    if(eligibility==ImuEligibility::RETAINED){
      ++gyroCoverage.invalidUpdates;++gyroCoverage.imuGraceUses;gyroCoverage.imuRetained=true;imuValid=true;return;
    }
    if(gyroCoverage.imuRetained&&eligibility==ImuEligibility::INVALID&&uint32_t(now-imu.timestampUs)>=IMU_MAX_DT_US)++gyroCoverage.imuGraceExpirations;
    gyroCoverage.imuRetained=false;
    Quaternion q = sample.attitude;
    const float norm = q.getMagnitude();
    imuValid = eligibility==ImuEligibility::LIVE && sample.valid && finite(sample.accel) && finite(sample.gyro) && finite(sample.euler)
      && std::isfinite(norm) && norm > 0.5f && norm < 1.5f
      && uint32_t(now - sample.timestampUs) < IMU_MAX_DT_US;
    if(!imuValid) { ++gyroCoverage.invalidUpdates;if(!_producerGyroHistory)_gyroHistory.clear(FlowGyroWindow::IMU_INVALID);_haveImuTime = false; velocityValid = false;invalidateControlVelocity("imu_invalid");controlVelocity.attitudeReason=incomingReason; return; }
    gyroCoverage.accepted(now);
    if(_publicationDiagnostics)_publicationDiagnostics->event(ImuPipelineDiagnostics::ACCEPTED,now);
    if(!_producerGyroHistory)_gyroHistory.add(sample.gyroTimestampValid?sample.gyroTimestampUs:sample.timestampUs,sample.gyro.x,sample.gyro.y,sample.gyro.z);
    q.w /= norm; q.x /= norm; q.y /= norm; q.z /= norm;
    imu.attitude = q;
    accelWorld = sample.accel.getRotated(q);
    linearAccelWorld = accelWorld;
    linearAccelWorld.z -= GRAVITY;
    if(!finite(linearAccelWorld)) { _hardAttitudeReason=FlowAttitudeReason::INERTIAL_INVALID;recordAttitudeFailure(_hardAttitudeReason);imu.valid=false;imuValid = false; _haveImuTime = false;invalidateControlVelocity("imu_invalid");controlVelocity.attitudeReason=_hardAttitudeReason; return; }
    const uint32_t elapsed = sample.timestampUs - _imuTime;
    const bool integrate = _haveImuTime && elapsed > 0 && elapsed <= IMU_MAX_DT_US;
    _imuTime = sample.timestampUs; _haveImuTime = true;
    if(!integrate)return;
    const float dt = elapsed * 1e-6f;
    const float dx = linearAccelWorld.x * dt, dy = linearAccelWorld.y * dt;
    if(!std::isfinite(vxImu + dx) || !std::isfinite(vyImu + dy) ||
       !std::isfinite(vxEst + dx) || !std::isfinite(vyEst + dy))
    { _hardAttitudeReason=FlowAttitudeReason::INERTIAL_INVALID;recordAttitudeFailure(_hardAttitudeReason);imu.valid=false;imuValid = false; _haveImuTime = false;invalidateControlVelocity("imu_invalid");controlVelocity.attitudeReason=_hardAttitudeReason; return; }
    vxImu += dx; vyImu += dy; vxEst += dx; vyEst += dy;
    ++predictions;
  }

  bool validHeight(const HeightSample& h, uint32_t now) const
  {
    return h.valid && std::isfinite(h.meters) && std::isfinite(config.minHeight)
      && config.minHeight >= 0 && h.meters > 0 && h.meters >= config.minHeight
      && uint32_t(now - h.timestampUs) < heightFreshnessUs(h,FRESH_US);
  }

  bool validConfig() const
  {
    return std::isfinite(config.scaleX) && config.scaleX > 0 &&
      std::isfinite(config.scaleY) && config.scaleY > 0 &&
      std::isfinite(config.correctionGain) && config.correctionGain >= 0 && config.correctionGain <= 1;
  }

  // Host frame timing is usable only for isolated, promptly drained packets.
  // Buffered batches have no recoverable per-frame sensor timestamps.
  void onFlow(const Device::FlowSample& sample, uint32_t sequence,
              const HeightSample& h, uint32_t now, bool timingReliable = true, uint32_t publishObservedUs = 0)
  {
    if(_haveFlowSequence && sequence == _flowSequence) return;
    _haveFlowSequence = true; _flowSequence = sequence; ++consumedFrames;
    lastFlowUs = sample.timestampUs; height = h;
    tick(now);
    measurementValid = sample.valid && uint32_t(now - sample.timestampUs) < FRESH_US;
    const bool usable = measurementValid && timingReliable;
    const bool wasCalibrating = calibration == COLLECTING;
    if(calibration == COLLECTING) {
      _zeroEnd = now;
      const char* motionReason=calibrationMotionReason(now);
      const uint32_t gap=sample.timestampUs-_zeroLastFrame;
      if(_calibrationArmed) failCalibration("armed_during_calibration");
      else if(!usable || sample.assemblyUs>5000 || int32_t(sample.timestampUs-_zeroStart)<=0) {
        ++zeroRejected; resetCalibrationWindow("uart_startup_settling");
      } else if(motionReason) {
        ++zeroRejected; resetCalibrationWindow(motionReason);
      } else if(_zeroHaveFrame && (gap<5000 || gap>=120000)) {
        ++zeroRejected; resetCalibrationWindow("insufficient_contiguous_samples");
      } else {
        // First post-reset frame establishes timing; it is not a calibration row.
        if(_zeroHaveFrame) {
          if(!_zeroHaveAttitude){_zeroAttitude=imu.euler;_zeroHaveAttitude=true;}
          calibrationSample(sample.rawX,sample.rawY,true,now);
        }
        _zeroLastFrame=sample.timestampUs; _zeroHaveFrame=true;
      }
    }

    correctedX = sample.rawX - biasX; correctedY = sample.rawY - biasY;
    const uint32_t previousFlowUs=_flowTime;const bool previousKnown=_haveFlowTime;
    const uint32_t elapsed = sample.timestampUs - _flowTime;
    const bool validDt = _haveFlowTime && elapsed >= 5000u && elapsed < FRESH_US;
    if(usable)_flowTime = sample.timestampUs; // trustworthy observed boundary, separate from accepted velocity
    _haveFlowTime = usable;
    frameDt = validDt ? elapsed * 1e-6f : 0;
    frameTimingValid = usable && validDt;
    const uint8_t timingFailure=uint8_t(!timingReliable)|(uint8_t(!measurementValid)<<1)|(uint8_t(!previousKnown)<<2)|(uint8_t(elapsed<5000u||elapsed>120000u)<<3);
    if(!timingReliable)++gyroCoverage.flowParserUnreliable;
    if(!measurementValid)++gyroCoverage.flowMeasurementInvalid;
    if(!previousKnown)++gyroCoverage.flowPreviousMissing;
    if(elapsed<5000u||elapsed>120000u)++gyroCoverage.flowIntervalInvalid;
    if(timingFailure){gyroCoverage.lastFlowTimingFailureUs=sample.timestampUs;gyroCoverage.lastFlowTimingElapsedUs=elapsed;gyroCoverage.lastFlowTimingFailureFlags=timingFailure;}
    const bool timingRejected=!frameTimingValid||frameDt<.005f||frameDt>.12f;
    const bool retained=timingRejected&&measurementValid&&retainVelocityForTiming(now);
    if(!retained){velocityValid=false;updateControlVelocity(sample,sequence,now,wasCalibrating);}
    else _lastGyroIntegral=FlowGyroWindow::Result{}; // no angular integral for a rejected interval
    gyroCoverage.capture(_lastGyroDiagnostics,_lastGyroIntegral,previousFlowUs,elapsed,previousKnown,measurementValid,timingReliable,frameTimingValid,imuValid,imu.gyroTimestampValid,uint32_t(now-imu.timestampUs),publishObservedUs?uint32_t(publishObservedUs-sample.timestampUs):0);
    FlowTimeTrace::Row trace;
    trace.sequence=sequence;trace.poll=sample.timestampUs;trace.firstPoll=sample.timestampUs-sample.assemblyUs;
    trace.publishedObserved=publishObservedUs;trace.previous=previousFlowUs;trace.previousKnown=previousKnown;
    trace.start=controlVelocity.intervalStartUs;trace.timing=frameTimingValid;trace.gyro=_lastGyroIntegral;
    // Snapshot the same frame used by updateControlVelocity, including its bias.
    trace.rawX=sample.rawX;trace.rawY=sample.rawY;
    trace.biasX=controlVelocity.biasX;trace.biasY=controlVelocity.biasY;
    trace.correctedX=controlVelocity.correctedX;trace.correctedY=controlVelocity.correctedY;
    trace.biasValid=controlVelocity.calibrated;trace.heightValid=controlVelocity.heightValid;
    trace.gyroValid=controlVelocity.gyroTimingValid&&frameTimingValid;trace.rotationValid=controlVelocity.rotationValid&&frameTimingValid;
    trace.rotX=frameTimingValid?controlVelocity.rotX:0;trace.rotY=frameTimingValid?controlVelocity.rotY:0;
    trace.translationX=controlVelocity.translationX;trace.translationY=controlVelocity.translationY;
    timeTrace.add(trace);
    const auto& hv=controlVelocity;
    if(hv.valid)++health.valid;else ++health.invalid;
    if(!hv.timingValid)++health.dt;
    if(!hv.heightValid)++health.height;
    if(!hv.gyroTimingValid)++health.gyro;
    if(velocityConfig.rotEnable&&!hv.rotationValid)++health.rotation;
    if(velocityConfig.scaleX<=0||velocityConfig.scaleY<=0)++health.scale;
    if(hv.outlierX)++health.outlierX;
    if(hv.outlierY)++health.outlierY;
    const HeightSample flowHeight = selectedHeight(now);
    if(!usable || !validDt || wasCalibrating || calibration == COLLECTING || !biasCalibrated ||
       !validConfig() || !heightValid || !validHeight(flowHeight, now) || !imuValid || !std::isfinite(correctedX) || !std::isfinite(correctedY)) return;
    // Verified raw +X = left, raw +Y = forward. AHRS body is forward/left/up.
    // Configured firmware uses the same mapped/compensated velocity as PI.
    if(velocityConfig.scaleX>0 && velocityConfig.scaleY>0 && !controlVelocity.valid)return;
    const VectorFloat body(velocityConfig.scaleX>0 ? controlVelocity.longitudinalRaw : correctedY * config.scaleY * flowHeight.meters / frameDt,
                           velocityConfig.scaleY>0 ? -controlVelocity.lateralRaw : correctedX * config.scaleX * flowHeight.meters / frameDt,0);
    const VectorFloat world = body.getRotated(imu.attitude);
    if(!finite(world)) return;
    const float x = vxEst + config.correctionGain * (world.x - vxEst);
    const float y = vyEst + config.correctionGain * (world.y - vyEst);
    if(!std::isfinite(x) || !std::isfinite(y)) return;
    vxFlow = world.x; vyFlow = world.y; velocityValid = true;
    if(config.correctionGain > 0)
    {
      vxEst = x; vyEst = y;
      lastCorrectionUs = now; hasCorrection = true; ++corrections;
    }
  }

private:
  bool _haveAcceptedImu=false;
  FlowAttitudeReason _hardAttitudeReason=FlowAttitudeReason::OK;
  FlowAttitudeReason attitudeEligibility(uint32_t now)const {
    return !imuValid&&_hardAttitudeReason!=FlowAttitudeReason::OK?_hardAttitudeReason:flowAttitudeEligibility(imu,imuValid,now);
  }
  void recordAttitudeFailure(FlowAttitudeReason r){
    if(_publicationDiagnostics&&r!=FlowAttitudeReason::OK)_publicationDiagnostics->skip(static_cast<ImuPipelineDiagnostics::Reason>(unsigned(ImuPipelineDiagnostics::ATT_UNAVAILABLE)+unsigned(r)-1));
  }
  bool finiteVelocityState()const {
    const auto& v=controlVelocity;
    return std::isfinite(v.lateral)&&std::isfinite(v.longitudinal)&&std::isfinite(v.dt)&&(velocityConfig.mode==2||std::isfinite(v.height))&&
      std::isfinite(v.deltaRoll)&&std::isfinite(v.deltaPitch)&&std::isfinite(biasX)&&std::isfinite(biasY)&&finiteImu(imu);
  }
  void invalidateControlVelocity(const char* reason){
    controlVelocity.valid=false;controlVelocity.retainedTiming=false;controlVelocity.gateReason=controlVelocity.reason=reason;
    velocityValid=false;_velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();
  }
  bool retainVelocityForTiming(uint32_t now){
    auto& v=controlVelocity;
    if((velocityConfig.mode!=1&&velocityConfig.mode!=2)||!v.valid||!_velocityPrimed||!velocityConfig.valid()||!validConfig()||!biasCalibrated||calibration==COLLECTING||
      !finiteVelocityState()||uint32_t(now-v.timestampUs)>=120000||(velocityConfig.mode!=2&&!v.heightValid)||!v.gyroTimingValid||
      (velocityConfig.rotEnable&&!v.rotationValid)||v.revision!=_velocityRevision||attitudeEligibility(now)!=FlowAttitudeReason::OK)return false;
    if(!_gyroHistory.covers(v.timestampUs,now,&_lastGyroDiagnostics)||(velocityConfig.rotEnable&&yawConfig.required()&&!_gyroHistory.integrate(v.timestampUs,now).yawValid)){
      v.gyroTimingValid=false;invalidateControlVelocity("gyro_coverage_invalid");return false;
    }
    v.retainedTiming=true;
    if(_publicationDiagnostics)_publicationDiagnostics->skip(ImuPipelineDiagnostics::VELOCITY_TIMING_RETAINED);
    return true;
  }
  ImuPipelineDiagnostics* _publicationDiagnostics=nullptr;
  FlowGyroWindow::Result _lastGyroIntegral;
  FlowGyroWindow::Diagnostics _lastGyroDiagnostics;
  void updateControlVelocity(const Device::FlowSample& sample,uint32_t sequence,uint32_t now,bool wasCalibrating) {
    auto& v=controlVelocity; const auto& c=velocityConfig;
    v=FlowVelocitySample();v.timestampUs=sample.timestampUs;v.sequence=sequence;v.revision=_velocityRevision;
    v.rawX=sample.rawX;v.rawY=sample.rawY;v.biasX=biasX;v.biasY=biasY;v.correctedX=correctedX;v.correctedY=correctedY;
    v.attitudeReason=attitudeEligibility(now);
    v.gyroTimestampUs=imu.gyroTimestampValid?imu.gyroTimestampUs:imu.timestampUs;
    v.intervalStartUs=sample.timestampUs-uint32_t(std::lround(frameDt*1e6f));
    v.attitudeYaw=imu.euler.z;
    v.scaleX=c.scaleX;v.scaleY=c.scaleY;v.attitudeRoll=imu.euler.x;v.attitudePitch=imu.euler.y;
    v.dt=frameDt;v.calibrated=biasCalibrated&&!wasCalibrating&&calibration!=COLLECTING;v.timingValid=frameTimingValid;
    FlowGyroWindow::Result integral;
    _lastGyroDiagnostics=FlowGyroWindow::Diagnostics{};
    if(frameTimingValid&&v.dt>=.005f&&v.dt<=.12f)integral=_gyroHistory.integrate(v.intervalStartUs,sample.timestampUs,&_lastGyroDiagnostics);
    else _gyroHistory.integrate(v.intervalStartUs,sample.timestampUs,&_lastGyroDiagnostics,false); // coverage metadata only, no rotation
    _lastGyroIntegral=integral;
    v.deltaYaw=integral.yawValid?integral.yaw:0;v.yawTimingValid=integral.valid&&integral.yawValid&&imuValid&&frameTimingValid;
    v.deltaRoll=integral.roll;v.deltaPitch=integral.pitch;v.gyroCoveredUs=integral.covered;v.gyroTailUs=integral.tail;v.gyroDt=integral.covered*1e-6f;
    v.gyroTimingValid=integral.valid&&imuValid&&frameTimingValid;
    v.gyroRoll=v.gyroDt>0?v.deltaRoll/v.gyroDt:0;v.gyroPitch=v.gyroDt>0?v.deltaPitch/v.gyroDt:0;
    const float x=_invertX?-correctedX:correctedX,y=_invertY?-correctedY:correctedY;
    v.mappedX=_swap?y:x;v.mappedY=_swap?x:y;
    const auto h=selectedHeight(sample.timestampUs);v.height=h.meters;v.heightTimestampUs=h.timestampUs;v.heightAgeUs=sample.timestampUs-h.timestampUs;
    v.heightValid=h.valid && std::isfinite(h.meters)&&h.meters>=c.minHeight&&h.meters<=c.maxHeight&&uint32_t(now-h.timestampUs)<heightFreshnessUs(h,FRESH_US);
    v.heightGateReason=estimatorHeightRejection(h,c,now,FRESH_US);v.heightGateUs=now;
    v.heightSource=v.heightValid?(heightOverrideActive()?1:h.source):0;
    if(c.mode!=2&&(v.heightSource!=_previousHeightSource || heightSourcePolicy!=_previousHeightPolicy)){++_sourceChanges;_previousHeightPolicy=heightSourcePolicy;_velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();_previousHeightSource=v.heightSource;}
    v.sourceChanges=_sourceChanges;
    const bool matrixReady=(std::fabs(c.rotXRoll)+std::fabs(c.rotXPitch)>0) && (std::fabs(c.rotYRoll)+std::fabs(c.rotYPitch)>0);
    v.rotationValid=c.rotEnable&&matrixReady&&v.gyroTimingValid&&yawConfig.valid()&&(!yawConfig.required()||v.yawTimingValid);
    if(v.rotationValid) {
      v.rotX=c.rotXRoll*v.deltaRoll+c.rotXPitch*v.deltaPitch;
      v.rotY=c.rotYRoll*v.deltaRoll+c.rotYPitch*v.deltaPitch;
      if(yawConfig.x!=0){v.rotYawX=yawConfig.x*v.deltaYaw;v.rotX+=v.rotYawX;}
      if(yawConfig.y!=0){v.rotYawY=yawConfig.y*v.deltaYaw;v.rotY+=v.rotYawY;}
    }
    rotCompX=v.rotX;rotCompY=v.rotY;
    v.translationX=correctedX-v.rotX;v.translationY=correctedY-v.rotY;
    const char* reason=nullptr;
    if(!c.valid()||!yawConfig.valid()||c.scaleX<=0||c.scaleY<=0)reason="scale_unconfigured";
    else if(!v.calibrated)reason="bias_uncalibrated";
    else if(!measurementValid||!v.timingValid||v.dt<0.005f||v.dt>0.12f)reason="flow_timing";
    else if(c.mode!=2&&!v.heightValid)reason="height_invalid";
    else if(v.attitudeReason!=FlowAttitudeReason::OK){reason="attitude_or_yaw";recordAttitudeFailure(v.attitudeReason);}
    else if(!v.gyroTimingValid)reason="gyro_coverage_invalid";
    else if((c.rotEnable||c.mode==2)&&!v.rotationValid)reason="rotation_unconfigured_or_timing";
    else if(std::fabs(v.deltaRoll)>0.35f||std::fabs(v.deltaPitch)>0.35f)reason="rotation_spike";
    if(!reason) {
      const float sx=(_invertX?-v.translationX:v.translationX)*c.scaleX;
      const float sy=(_invertY?-v.translationY:v.translationY)*c.scaleY;
      // Verified mapped image motion is opposite aircraft right/forward motion.
      v.lateralRaw=-(_swap?sy:sx)*(c.mode==2?1.f:v.height)/v.dt;
      v.longitudinalRaw=-(_swap?sx:sy)*(c.mode==2?1.f:v.height)/v.dt;
      v.outlierX=!std::isfinite(v.lateralRaw)||std::fabs(v.lateralRaw)>c.maxSpeed;
      v.outlierY=!std::isfinite(v.longitudinalRaw)||std::fabs(v.longitudinalRaw)>c.maxSpeed;
      if(!std::isfinite(v.lateralRaw)||!std::isfinite(v.longitudinalRaw)||std::fabs(v.lateralRaw)>c.maxSpeed||std::fabs(v.longitudinalRaw)>c.maxSpeed)reason="velocity_outlier";
    }
    if(reason) {v.gateReason=reason;v.reason=reason;_velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();return;}
    _velocityFilterX.init(1.f/v.dt,c.lpfHz);_velocityFilterY.init(1.f/v.dt,c.lpfHz);
    v.lateral=_velocityFilterX.update(v.lateralRaw);v.longitudinal=_velocityFilterY.update(v.longitudinalRaw);
    v.valid=_velocityPrimed;v.reason=v.valid?"none":"priming";v.gateReason=v.reason;_velocityPrimed=true;
  }
  bool _producerGyroHistory=false;
  uint32_t _gyroLossEpoch=0;
  FlowGyroWindow _gyroHistory;
  uint32_t _sourceChanges=0;int32_t _previousHeightPolicy=-1;
  uint8_t _previousHeightSource=0;
  FilterStatePt1 _velocityFilterX={},_velocityFilterY={};
  bool _velocityPrimed=false,_swap=false,_invertX=false,_invertY=false;
  uint32_t _velocityRevision=0xffffffffu;
  void failCalibration(const char * reason)
  {
    countCalibrationRejection(reason);
    ++calibrationFailures;calibration = FAILED; biasCalibrated = false; velocityValid = false;
    calibrationReason = lastCalibrationResult = lastCalibrationFailure = reason;
    controlVelocity.valid=false;controlVelocity.retainedTiming=false;controlVelocity.gateReason="bias_uncalibrated"; validatingBias=false;
  }
  bool _startupEnabled = false, _startupSucceeded = false, _retryWaiting = false, _automaticAttempt = false;
  bool _startupStopped = false, _calibrationArmed = false;
  uint32_t _zeroEnd = 0;
  uint32_t _startupWaitSince = 0;
  FlowBiasWindow _candidate, _firstHalf, _secondHalf;
  VectorFloat _zeroAttitude;
  uint32_t _zeroLastFrame=0;
  bool _zeroHaveFrame=false, _zeroHaveAttitude=false;
  uint32_t _zeroStart = 0, _imuTime = 0, _flowTime = 0, _imuSequence = 0, _flowSequence = 0;
  bool _haveImuTime = false, _haveFlowTime = false, _haveImuSequence = false, _haveFlowSequence = false;
};

} // Diagnostic
} // Espfc
