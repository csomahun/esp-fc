#include "FlowGyroWindow.h"
#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>
#include <helper_3dmath.h>
#include "Device/FlowUart.h"
#include "Control/FlowVelocity.h"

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
  VectorFloat accel, gyro, euler;
  Quaternion attitude;
  uint32_t timestampUs = 0, sequence = 0;
  bool valid = false;
};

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
  static constexpr uint32_t FRESH_US = 250000, IMU_MAX_DT_US = 50000;
  static constexpr uint32_t ZERO_SAMPLES = 100, ZERO_TIMEOUT_US = 8000000;
  static constexpr uint32_t ZERO_STARTUP_DELAY_US = 1500000, ZERO_RETRY_DELAY_US = 1000000;
  // Raw packet counts, per-axis population standard deviation. This is an
  // diagnostic GOOD/NOISY boundary; rejection uses configurable zeroMaxStddev.
  static constexpr float ZERO_MAX_STDDEV = 100.f;
  static constexpr float GRAVITY = 9.80665f;
  enum Calibration { IDLE, COLLECTING, COMPLETE, FAILED };

  FlowGyroWindow gyroWindow;bool externalGyro=false;
  float yawMaxRateDps=28.64789f;
  FlowReject attitudeRejection() const {
    if(!std::isfinite(imu.euler.x)||!std::isfinite(imu.euler.y)||!std::isfinite(imu.gyro.z))return FlowReject::NONFINITE_RESULT;
    if(std::fabs(imu.euler.x)>.349066f||std::fabs(imu.euler.y)>.349066f)return FlowReject::TILT_EXCEEDED;
    const float limit=std::isfinite(yawMaxRateDps)&&yawMaxRateDps>=1&&yawMaxRateDps<=360?yawMaxRateDps:28.64789f;
    if(std::fabs(imu.gyro.z)>limit*0.01745329252f)return FlowReject::YAW_RATE_EXCEEDED;
    return FlowReject::ACCEPTED;
  }
  uint32_t velocityFramesReceived=0,velocityFramesAccepted=0,velocityFramesRejected=0;
  uint32_t velocityRejections[unsigned(FlowReject::COUNT)]={};FlowVelocitySample lastRejectedVelocity;
  void countVelocityFrame(){++velocityFramesReceived;if(controlVelocity.valid)++velocityFramesAccepted;else{++velocityFramesRejected;++velocityRejections[unsigned(controlVelocity.rejection)];lastRejectedVelocity=controlVelocity;}}
  FlowVelocitySample controlVelocity;
  FlowVelocitySettings velocityConfig;
  void configureVelocity(const FlowVelocitySettings& settings,uint32_t revision,bool swap,bool invertX,bool invertY,bool airmode=false,bool armed=false,float fallback=.30f) {
    if(revision!=_velocityRevision) { _velocityFilterX.reset();_velocityFilterY.reset();_velocityPrimed=false;controlVelocity.valid=false; }
    if(_flowArmed&&!armed)_lastHeight=HeightSample();
    _flowArmed=armed;_heightFallback=fallback;
    _airmode=airmode;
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
  bool biasCalibrated = false, imuValid = false, measurementValid = false;
  bool velocityValid = false, heightValid = false, hasCorrection = false;
  bool frameTimingValid = false;
  // Geometry and module compensation are unknown. These remain OFF/zero.
  bool rotationCompensationEnabled = false;
  float rotCompX = 0, rotCompY = 0;
  uint32_t lastCorrectionUs = 0, corrections = 0, predictions = 0, consumedFrames = 0;
  uint32_t lastFlowUs = 0, zeroCount = 0;
  Calibration calibration = IDLE;
  float zeroMaxStddev=0,zeroMinX=0,zeroMaxX=0,zeroMinY=0,zeroMaxY=0;uint32_t zeroDurationUs=0;
  const char* calibrationQuality() const {return !biasCalibrated?"INVALID":(stddevX>ZERO_MAX_STDDEV||stddevY>ZERO_MAX_STDDEV)?"NOISY":"GOOD";}
  uint32_t zeroRejected = 0;
  const char * calibrationReason = "not_started";
  const char * lastCalibrationResult = "none";

  static bool finite(const VectorFloat& v)
  { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

  bool heightOverrideActive() const
  { return std::isfinite(config.heightOverride) && config.heightOverride > 0; }

  HeightSample selectedHeight(uint32_t now) const
  {
    if(heightOverrideActive()) return {config.heightOverride, now, true, 1};
    if(!std::isfinite(config.heightOverride) || config.heightOverride < 0) return {};
    return height;
  }

  HeightSample selectedControlHeight(uint32_t now,bool armedPreview=false) const {
    if(heightOverrideActive())return {config.heightOverride,now,true,1};
    if(!std::isfinite(config.heightOverride)||config.heightOverride<0)return {};
    if(usableEstimatorHeight(now))return height;
    if((!_flowArmed&&!armedPreview)||velocityConfig.mode!=1||!std::isfinite(_heightFallback)||_heightFallback<.05f||_heightFallback>1.f)return {};
    if(_lastHeight.valid&&uint32_t(now-_lastHeight.timestampUs)<=500000u)
      return {fmaxf(_lastHeight.meters,_heightFallback),now,true,uint8_t(_lastHeight.meters<_heightFallback?5:4)};
    return {_heightFallback,now,true,6};
  }
  bool usableEstimatorHeight(uint32_t now) const {
    return height.valid&&std::isfinite(height.meters)&&height.meters>=(_airmode?.05f:velocityConfig.minHeight)&&height.meters<=velocityConfig.maxHeight&&uint32_t(now-height.timestampUs)<FRESH_US;
  }
  const char * heightSource() const
  { return heightOverrideActive() ? "manual_override" : (height.source==3?"FILTERED_BARO_FALLBACK":"FUSED_BARO_IMU"); }

  double correctedSumX(const Device::FlowAccumulation& a) const
  { return biasCalibrated ? double(a.sumRawX) - double(a.accumulatedSamples) * biasX : NAN; }
  double correctedSumY(const Device::FlowAccumulation& a) const
  { return biasCalibrated ? double(a.sumRawY) - double(a.accumulatedSamples) * biasY : NAN; }

  void startCalibration(uint32_t now)
  {
    calibration = COLLECTING;
    _zeroStart = now; zeroCount = zeroRejected = 0;zeroDurationUs=0;zeroMinX=zeroMaxX=zeroMinY=zeroMaxY=0;
    _meanX = _meanY = _m2X = _m2Y = 0;
    // Keep old bias numbers for diagnostics only. A failed replacement must
    // never silently reactivate the old calibration.
    biasCalibrated = false; stddevX = stddevY = 0;
    calibrationReason = "collecting"; _automaticAttempt = false; _retryWaiting = false;
    velocityValid = false; controlVelocity.valid=false;_velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();
  }

  // Called once by serial initialization each boot; none of this state is saved.
  void beginStartupCalibration(uint32_t now)
  {
    resetBias();
    _startupEnabled = true; _startupSucceeded = false; _retryWaiting = false;
    _startupWaitSince = now;
    calibrationReason = "startup_settling"; lastCalibrationResult = "none";
  }

  void serviceStartupCalibration(uint32_t now, bool armed)
  {
    if(!_startupEnabled || _startupSucceeded) return;
    if(calibration == COLLECTING)
    {
      // Never collect an automatic ground zero while armed. No arming state is
      // changed; the startup attempt simply fails and waits for disarm to retry.
      if(armed && _automaticAttempt) failCalibration("armed_during_startup");
      else return;
    }
    if(calibration == FAILED && !_retryWaiting)
    { _retryWaiting = true; _startupWaitSince = now; }
    if(armed) { _startupWaitSince = now; return; }
    const uint32_t delayUs = _retryWaiting ? ZERO_RETRY_DELAY_US : ZERO_STARTUP_DELAY_US;
    if(uint32_t(now-_startupWaitSince) < delayUs) return;
    startCalibration(now);
    _automaticAttempt = true; _retryWaiting = false;
  }

  bool calibrationRetryPending() const { return _startupEnabled && !_startupSucceeded && _retryWaiting; }
  bool startupCalibrationComplete() const { return _startupSucceeded; }
  const char * startupCalibrationPhase() const
  {
    if(!_startupEnabled) return "not_initialized";
    if(_startupSucceeded) return "done";
    if(calibration == COLLECTING) return _automaticAttempt ? "collecting" : "manual_collecting";
    return _retryWaiting ? "retry_wait" : "settling";
  }

  void calibrationSample(float x, float y, bool valid, uint32_t now)
  {
    tick(now);
    if(calibration != COLLECTING) return;
    zeroDurationUs=now-_zeroStart;
    if(!valid || !std::isfinite(x) || !std::isfinite(y)) { ++zeroRejected; return; }
    if(!zeroCount){zeroMinX=zeroMaxX=x;zeroMinY=zeroMaxY=y;}
    zeroMinX=fminf(zeroMinX,x);zeroMaxX=fmaxf(zeroMaxX,x);zeroMinY=fminf(zeroMinY,y);zeroMaxY=fmaxf(zeroMaxY,y);
    ++zeroCount;
    const double dx = x - _meanX, dy = y - _meanY;
    _meanX += dx / zeroCount; _meanY += dy / zeroCount;
    _m2X += dx * (x - _meanX); _m2Y += dy * (y - _meanY);
    if(zeroCount == ZERO_SAMPLES)
    {
      const float sx = std::sqrt(_m2X / zeroCount), sy = std::sqrt(_m2Y / zeroCount);
      stddevX = sx; stddevY = sy;
      if(!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(_meanX) || !std::isfinite(_meanY))
      { failCalibration("nonfinite_statistics"); return; }
      if(zeroMaxStddev>0&&(sx>zeroMaxStddev||sy>zeroMaxStddev))
      { failCalibration("sample_spread"); return; }
      biasX = _meanX; biasY = _meanY; stddevX = sx; stddevY = sy;
      biasCalibrated = true;
      calibration = COMPLETE;
      calibrationReason = lastCalibrationResult = "success";
      // Latch success here, before another CLI command can start a manual attempt.
      if(_startupEnabled) _startupSucceeded = true;
    }
  }

  void resetBias()
  {
    biasX = biasY = stddevX = stddevY = 0;
    biasCalibrated = false; velocityValid = false;
    controlVelocity.valid=false;_velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();
    calibration = IDLE; zeroCount = zeroRejected = 0;
    calibrationReason = "reset"; _automaticAttempt = false;
  }

  void resetEstimator()
  {
    vxImu = vyImu = vxEst = vyEst = vxFlow = vyFlow = 0;
    predictions = corrections = 0; lastCorrectionUs = 0; hasCorrection = false;
    _haveImuTime = _haveFlowTime = false;
    imuValid = velocityValid = frameTimingValid = false; frameDt = 0;
    controlVelocity.valid=false;_velocityPrimed=false;
    // Sequence guards intentionally survive: reset must not re-use old data.
  }

  void tick(uint32_t now)
  {
    if(controlVelocity.valid && (!biasCalibrated || calibration==COLLECTING || !imuValid || uint32_t(now-controlVelocity.timestampUs)>=120000u)) {
      controlVelocity.valid=false;controlVelocity.reason="stale_or_calibration";_velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();
    }
    if(calibration==COLLECTING)zeroDurationUs=now-_zeroStart;
    if(calibration == COLLECTING && uint32_t(now - _zeroStart) >= ZERO_TIMEOUT_US)
      failCalibration(zeroRejected ? "timeout_invalid_samples" : "timeout");
    if(!imu.valid || uint32_t(now - imu.timestampUs) >= IMU_MAX_DT_US)
    { imuValid = false; _haveImuTime = false; velocityValid = false; }
    if(!_haveFlowSequence || uint32_t(now - lastFlowUs) >= FRESH_US)
    { measurementValid = velocityValid = frameTimingValid = false; _haveFlowTime = false; }
    heightValid = heightOverrideActive() || validHeight(selectedHeight(now), now);
    if(usableEstimatorHeight(now))_lastHeight=height;
    const auto controlHeight=selectedControlHeight(now);
    const bool boundedHeight=controlHeight.valid && std::isfinite(controlHeight.meters) && controlHeight.meters>0 && (_airmode||controlHeight.meters>=velocityConfig.minHeight) && controlHeight.meters<=velocityConfig.maxHeight && uint32_t(now-controlHeight.timestampUs)<FRESH_US;
    if(!boundedHeight){controlVelocity.heightValid=false;controlVelocity.heightSource=0;}
    const FlowReject currentRejection=!boundedHeight?FlowReject::HEIGHT_INVALID:!imuValid?FlowReject::GYRO_SAMPLE_STALE:attitudeRejection();
    if(controlVelocity.valid && currentRejection!=FlowReject::ACCEPTED) {
      controlVelocity.valid=false;controlVelocity.heightValid=boundedHeight;controlVelocity.rejection=currentRejection;controlVelocity.reason=flowRejectName(currentRejection);
      if(!boundedHeight)controlVelocity.heightSource=0;
      // Preserve priming through transient rotation; hard sensor/height faults still reset.
      if(currentRejection!=FlowReject::YAW_RATE_EXCEEDED&&currentRejection!=FlowReject::TILT_EXCEEDED) {
        _velocityPrimed=false;_velocityFilterX.reset();_velocityFilterY.reset();
      }
    }
    if(!heightValid || !validConfig() || !biasCalibrated || calibration == COLLECTING)
      velocityValid = false;
  }

  void predict(const ImuSample& sample, uint32_t now)
  {
    if(_haveImuSequence && sample.sequence == _imuSequence) return;
    if(!externalGyro){FlowGyroPoint p;p.us=sample.timestampUs;p.roll=sample.gyro.x;p.pitch=sample.gyro.y;p.valid=sample.valid;gyroWindow.add(p);}
    _haveImuSequence = true; _imuSequence = sample.sequence;
    imu = sample;
    Quaternion q = sample.attitude;
    const float norm = q.getMagnitude();
    imuValid = sample.valid && finite(sample.accel) && finite(sample.gyro) && finite(sample.euler)
      && std::isfinite(norm) && norm > 0.5f && norm < 1.5f
      && uint32_t(now - sample.timestampUs) < IMU_MAX_DT_US;
    if(!imuValid) { _haveImuTime = false; velocityValid = false;controlVelocity.valid=false; return; }
    q.w /= norm; q.x /= norm; q.y /= norm; q.z /= norm;
    imu.attitude = q;
    accelWorld = sample.accel.getRotated(q);
    linearAccelWorld = accelWorld;
    linearAccelWorld.z -= GRAVITY;
    if(!finite(linearAccelWorld)) { imuValid = false; _haveImuTime = false; return; }
    const uint32_t elapsed = sample.timestampUs - _imuTime;
    const bool integrate = _haveImuTime && elapsed > 0 && elapsed <= IMU_MAX_DT_US;
    _imuTime = sample.timestampUs; _haveImuTime = true;
    if(!integrate) { return; }
    const float dt = elapsed * 1e-6f;
    const float dx = linearAccelWorld.x * dt, dy = linearAccelWorld.y * dt;
    if(!std::isfinite(vxImu + dx) || !std::isfinite(vyImu + dy) ||
       !std::isfinite(vxEst + dx) || !std::isfinite(vyEst + dy))
    { imuValid = false; _haveImuTime = false; return; }
    vxImu += dx; vyImu += dy; vxEst += dx; vyEst += dy;
    ++predictions;
  }

  bool validHeight(const HeightSample& h, uint32_t now) const
  {
    return h.valid && std::isfinite(h.meters) && std::isfinite(config.minHeight)
      && config.minHeight >= 0 && h.meters > 0 && h.meters >= config.minHeight
      && uint32_t(now - h.timestampUs) < FRESH_US;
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
              const HeightSample& h, uint32_t now, bool timingReliable = true)
  {
    if(_haveFlowSequence && sequence == _flowSequence) return;
    _haveFlowSequence = true; _flowSequence = sequence; ++consumedFrames;
    lastFlowUs = sample.timestampUs; height = h;
    tick(now);
    measurementValid = sample.valid && uint32_t(now - sample.timestampUs) < FRESH_US;
    const bool usable = measurementValid && timingReliable;
    const bool wasCalibrating = calibration == COLLECTING;
    calibrationSample(sample.rawX, sample.rawY, usable, now);
    correctedX = sample.rawX - biasX; correctedY = sample.rawY - biasY;
    const uint32_t elapsed = sample.timestampUs - _flowTime;
    const bool validDt = _haveFlowTime && elapsed >= 5000u && elapsed < FRESH_US;
    _flowTime = sample.timestampUs; _haveFlowTime = usable;
    frameDt = validDt ? elapsed * 1e-6f : 0;
    frameTimingValid = usable && validDt;
    velocityValid = false;
    updateControlVelocity(sample,sequence,now,wasCalibrating);countVelocityFrame();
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
  void updateControlVelocity(const Device::FlowSample& sample,uint32_t sequence,uint32_t now,bool wasCalibrating) {
    auto& v=controlVelocity; const auto& c=velocityConfig;
    v=FlowVelocitySample();v.timestampUs=sample.timestampUs;v.sequence=sequence;v.revision=_velocityRevision;
    v.rawX=sample.rawX;v.rawY=sample.rawY;v.biasX=biasX;v.biasY=biasY;v.correctedX=correctedX;v.correctedY=correctedY;
    v.gyroTimestampUs=gyroWindow.newest;v.flowAgeMs=uint32_t(now-sample.timestampUs)/1000;
    v.dt=frameDt;v.calibrated=biasCalibrated&&!wasCalibrating&&calibration!=COLLECTING;v.timingValid=frameTimingValid;
    v.gyroWindowEnd=sample.timestampUs;v.gyroWindowStart=sample.timestampUs-uint32_t(lroundf(frameDt*1e6f));
    uint32_t covered=0;bool gap=false;
    v.gyroTimingValid=frameTimingValid&&gyroWindow.integrate(v.gyroWindowStart,v.gyroWindowEnd,v.deltaRoll,v.deltaPitch,covered,gap);
    v.gyroGap=gap;v.gyroDt=covered*1e-6f;v.gyroAgeUs=int32_t(now-gyroWindow.newest)>0?now-gyroWindow.newest:0;
    v.gyroRoll=v.gyroDt>0?v.deltaRoll/v.gyroDt:0;v.gyroPitch=v.gyroDt>0?v.deltaPitch/v.gyroDt:0;
    const float x=_invertX?-correctedX:correctedX,y=_invertY?-correctedY:correctedY;
    v.mappedX=_swap?y:x;v.mappedY=_swap?x:y;
    if(usableEstimatorHeight(now))_lastHeight=height;
    const auto h=selectedControlHeight(now);v.height=h.meters;
    v.estimatorHeightValid=height.valid;v.estimatorHeightUsable=usableEstimatorHeight(now);v.lastValidHeight=_lastHeight.meters;
    v.lastValidHeightAgeMs=_lastHeight.valid?uint32_t(now-_lastHeight.timestampUs)/1000u:UINT32_MAX;
    v.heightFallback=_heightFallback;v.fallbackActive=h.source>=4;
    v.heightValid=h.valid && std::isfinite(h.meters)&&h.meters>0&&(_airmode||h.meters>=c.minHeight)&&h.meters<=c.maxHeight&&uint32_t(now-h.timestampUs)<FRESH_US;
    v.heightSource=v.heightValid?h.source:0;
    const bool matrixReady=(std::fabs(c.rotXRoll)+std::fabs(c.rotXPitch)>0) && (std::fabs(c.rotYRoll)+std::fabs(c.rotYPitch)>0);
    v.rotationValid=c.rotEnable&&matrixReady&&v.gyroTimingValid;
    if(v.rotationValid) {
      v.rotX=c.rotXRoll*v.deltaRoll+c.rotXPitch*v.deltaPitch;
      v.rotY=c.rotYRoll*v.deltaRoll+c.rotYPitch*v.deltaPitch;
    }
    rotCompX=v.rotX;rotCompY=v.rotY;
    v.translationX=correctedX-v.rotX;v.translationY=correctedY-v.rotY;
    const char* reason=nullptr;
    auto reject=[&](FlowReject code,const char* text){v.rejection=code;reason=text;};
    if(!c.valid()||c.scaleX<=0||c.scaleY<=0)reject(FlowReject::SCALE_UNCONFIGURED,"scale_unconfigured");
    else if(!v.calibrated)reject(FlowReject::CALIBRATION_INVALID,"bias_uncalibrated");
    else if(!sample.valid)reject(FlowReject::FLOW_SAMPLE_INVALID,"flow_timing");
    else if(uint32_t(now-sample.timestampUs)>=FRESH_US)reject(FlowReject::FLOW_SAMPLE_STALE,"flow_timing");
    else if(v.dt<.005f||v.dt>.12f)reject(FlowReject::FLOW_DT_OUT_OF_RANGE,"flow_timing");
    else if(!v.timingValid)reject(FlowReject::FLOW_DT_INVALID,"flow_timing");
    else if(!v.heightValid)reject(FlowReject::HEIGHT_INVALID,"height_invalid");
    else if(v.gyroAgeUs>10000||!imuValid)reject(FlowReject::GYRO_SAMPLE_STALE,"rotation_unconfigured_or_timing");
    else if(v.gyroGap)reject(FlowReject::GYRO_TIMING_INVALID,"rotation_unconfigured_or_timing");
    else if(!v.gyroTimingValid)reject(FlowReject::GYRO_INTERVAL_MISMATCH,"rotation_unconfigured_or_timing");
    else if(attitudeRejection()!=FlowReject::ACCEPTED)reject(attitudeRejection(),flowRejectName(attitudeRejection()));
    else if(c.rotEnable&&!matrixReady)reject(FlowReject::ROTATION_COMP_UNCONFIGURED,"rotation_unconfigured_or_timing");
    else if(c.rotEnable&&!v.rotationValid)reject(FlowReject::ROTATION_COMP_INVALID,"rotation_unconfigured_or_timing");
    else if(std::fabs(v.deltaRoll)>.35f||std::fabs(v.deltaPitch)>.35f)reject(FlowReject::ROTATION_SPIKE,"rotation_spike");
    if(!reason) {
      const float sx=(_invertX?-v.translationX:v.translationX)*c.scaleX;
      const float sy=(_invertY?-v.translationY:v.translationY)*c.scaleY;
      // Verified mapped image motion is opposite aircraft right/forward motion.
      v.lateralRaw=-(_swap?sy:sx)*v.height/v.dt;
      v.longitudinalRaw=-(_swap?sx:sy)*v.height/v.dt;
      if(!std::isfinite(v.lateralRaw)||!std::isfinite(v.longitudinalRaw))reject(FlowReject::NONFINITE_RESULT,"velocity_outlier");
      else if(std::fabs(v.lateralRaw)>c.maxSpeed||std::fabs(v.longitudinalRaw)>c.maxSpeed)reject(FlowReject::VELOCITY_OUT_OF_RANGE,"velocity_outlier");
    }
    if(reason) {v.reason=reason;return;}
    _velocityFilterX.init(1.f/v.dt,c.lpfHz);_velocityFilterY.init(1.f/v.dt,c.lpfHz);
    v.lateral=_velocityFilterX.update(v.lateralRaw);v.longitudinal=_velocityFilterY.update(v.longitudinalRaw);
    v.valid=_velocityPrimed;v.rejection=v.valid?FlowReject::ACCEPTED:FlowReject::FILTER_PRIMING;v.reason=v.valid?"none":"priming";_velocityPrimed=true;
  }
  FilterStatePt1 _velocityFilterX={},_velocityFilterY={};
  bool _flowArmed=false;float _heightFallback=.30f;HeightSample _lastHeight;
  bool _airmode=false;
  bool _velocityPrimed=false,_swap=false,_invertX=false,_invertY=false;
  uint32_t _velocityRevision=0xffffffffu;
  void failCalibration(const char * reason)
  {
    calibration = FAILED; biasCalibrated = false; velocityValid = false;
    calibrationReason = lastCalibrationResult = reason;
  }
  bool _startupEnabled = false, _startupSucceeded = false, _retryWaiting = false, _automaticAttempt = false;
  uint32_t _startupWaitSince = 0;
  double _meanX = 0, _meanY = 0, _m2X = 0, _m2Y = 0;
  uint32_t _zeroStart = 0, _imuTime = 0, _flowTime = 0, _imuSequence = 0, _flowSequence = 0;
  bool _haveImuTime = false, _haveFlowTime = false, _haveImuSequence = false, _haveFlowSequence = false;
};

} // Diagnostic
} // Espfc
