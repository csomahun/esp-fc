#include "SensorManager.h"

namespace Espfc {

SensorManager::SensorManager(Model& model): _model(model), _gyro(model), _accel(model), _mag(model), _baro(model), _voltage(model), _fusion(model), _fusionUpdate(false) {}

int SensorManager::begin()
{
  _gyro.begin();
  _accel.begin();
  _mag.begin();
  _baro.begin();
  _voltage.begin();
  _fusion.begin();
  _tof.begin(_model.config.hover,_model.config.pin,PIN_COUNT);
  
  return 1;
}

int FAST_CODE_ATTR SensorManager::read()
{
  _model.hoverReadTiming.event(micros());
  if(_gyro.read())_model.hoverGyroTiming.event(micros());

  if(_model.state.loopTimer.syncTo(_model.state.gyroTimer))
  {
    if(_model.state.appQueue.isFull())_model.imuPipeline.skip(ImuPipelineDiagnostics::GYRO_QUEUE_FULL);
    _model.state.appQueue.send(Event(EVENT_GYRO_READ));
  }

  if(_model.state.accelTimer.syncTo(_model.state.gyroTimer))
  {
    readMotionAccel(); // successful accel mailbox publication is the persistent notification
    return 1;
  }

  if(_mag.update()) return 1;

  if(_baro.update()) return 1;

  if(updateTof()) return 1;

  if(_voltage.update()) return 1;

  return 0;
}

int FAST_CODE_ATTR SensorManager::preLoop()
{
  _gyro.filter();
  if(_model.state.gyroBiasSamples == 0)
  {
    _model.state.gyroBiasSamples = -1;
    _fusion.restoreGain();
  }
  return 1;
}

int SensorManager::postLoop()
{
  _gyro.postLoop();
  return 1;
}

int FAST_CODE_ATTR SensorManager::fusion()
{
  if(!_model.accelActive()||_model.config.fusion.mode==FUSION_NONE){
    auto& d=_model.imuPipeline;d.event(ImuPipelineDiagnostics::FUSION_SERVICE,micros());
    d.skip(!_model.accelActive()?ImuPipelineDiagnostics::FUSION_DISABLED:ImuPipelineDiagnostics::FUSION_MODE_NONE);return 0;
  }
  const auto misses=_model.imuPipeline.skipped(ImuPipelineDiagnostics::FUSION_INPUT_BUSY);
  const bool worked=_imuPublisher.service(_model.motionAccelMailbox,micros(),_model.imuPipeline,
    [this](Diagnostic::ImuSample& sample){
      _fusion.update(sample.accel);
      sample.attitude=_model.state.angleQ;sample.euler=_model.state.angle;
      sample.gyro=_model.state.gyro;sample.gyroTimestampUs=micros();sample.gyroTimestampValid=true;
      sample.valid=sample.valid&&(_model.config.fusion.mode==FUSION_MAHONY||_model.config.fusion.mode==FUSION_MADGWICK);
      if(!sample.valid)_model.imuPipeline.skip(ImuPipelineDiagnostics::PUBLISH_MODE_UNSUPPORTED);
      _gyroPublication.observe(sample.gyroTimestampUs);sample.gyroPublication=_gyroPublication;
    },[this](const Diagnostic::ImuSample& sample){return publishMotionImu(sample);},[]{return uint32_t(micros());});
  if(_model.imuPipeline.skipped(ImuPipelineDiagnostics::FUSION_INPUT_BUSY)!=misses)++_gyroPublication.accelReadMisses;
  return worked;
}

bool SensorManager::updateTof()
{
  Diagnostic::ImuSample imu;
  const bool imuRead=_model.motionImuMailbox.read(imu);
  const uint32_t now=micros(); // after read: concurrent publications cannot appear future-dated
  auto eligibility=Diagnostic::ImuEligibility::INVALID;
  if(imuRead)eligibility=Diagnostic::retainImu(imu,_tofLastImu,now);
  else if(_tofLastImu.valid&&uint32_t(now-_tofLastImu.timestampUs)<50000)eligibility=Diagnostic::ImuEligibility::RETAINED;
  const bool valid=eligibility!=Diagnostic::ImuEligibility::INVALID;
  auto& state=_tof.filter.state;
  if(eligibility==Diagnostic::ImuEligibility::RETAINED)++state.imuGraceUses;
  if(_tofImuRetained&&!valid&&uint32_t(now-_tofLastImu.timestampUs)>=50000)++state.imuGraceExpirations;
  _tofImuRetained=eligibility==Diagnostic::ImuEligibility::RETAINED;
  state.imuRetained=_tofImuRetained;
  state.imuAgeUs=_tofLastImu.valid?uint32_t(now-_tofLastImu.timestampUs):UINT32_MAX;
  const bool worked=_tof.update(now,_model.config.hover,_tofLastImu.euler.x,_tofLastImu.euler.y,valid);
  _model.hoverInput.config=_model.config.hover;
  _model.hoverInput.tof=_tof.filter.state;
  _model.hoverInput.publishedUs=micros();
  _model.hoverMailbox.publish(_model.hoverInput);
  return worked;
}

void SensorManager::captureMotionAccel()
{
  Diagnostic::ImuSample sample;
  sample.accel = _model.state.accel;
  sample.timestampUs = micros();
  sample.sequence = ++_motionAccelSequence;
  sample.valid = _model.accelActive();
  if(_model.motionAccelMailbox.publish(sample))_model.imuPipeline.event(ImuPipelineDiagnostics::ACCEL_NOTIFY,sample.timestampUs);
  else _model.imuPipeline.skip(ImuPipelineDiagnostics::ACCEL_COPY_BUSY);
}

bool SensorManager::readMotionAccel()
{
  auto& d=_model.imuPipeline;d.event(ImuPipelineDiagnostics::ACCEL_DUE,micros());
  if(!_model.accelActive()){d.skip(ImuPipelineDiagnostics::ACCEL_INACTIVE);return false;}
  if(_accel.update()<=0){d.skip(ImuPipelineDiagnostics::ACCEL_READ_FAILED);return false;}
  d.event(ImuPipelineDiagnostics::ACCEL_READ,micros());captureMotionAccel();return true;
}

bool SensorManager::publishMotionImu(const Diagnostic::ImuSample& sample)
{
  if(!_model.motionImuMailbox.publish(sample)){++_gyroPublication.dropped;return false;}
  return true;
}

// main task
int FAST_CODE_ATTR SensorManager::update()
{
  _model.hoverReadTiming.event(micros());
  if(_gyro.read())_model.hoverGyroTiming.event(micros());
  return preLoop();
}

// sub task
int SensorManager::updateDelayed()
{
  _gyro.postLoop();

  // update at most one sensor besides gyro
  int status = 0;
  if(_model.state.accelTimer.syncTo(_model.state.gyroTimer))
  {
    readMotionAccel();
    status = 1;
  }

  // delay imu update to next cycle
  if(_fusionUpdate)
  {
    _fusionUpdate = false;
    fusion();
  }
  _fusionUpdate = status;

  if(status) return 1;

  if(_mag.update()) return 1;

  if(_baro.update()) return 1;

  if(updateTof()) return 1;

  if(_voltage.update()) return 0;

  return 0;
}

}
