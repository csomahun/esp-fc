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
  _tof.begin(_model.tofBus,_model.config.hover);
  
  return 1;
}

int FAST_CODE_ATTR SensorManager::read()
{
  _model.hoverReadTiming.event(micros());
  if(_gyro.read())_model.hoverGyroTiming.event(micros());

  if(_model.state.loopTimer.syncTo(_model.state.gyroTimer))
  {
    _model.state.appQueue.send(Event(EVENT_GYRO_READ));
  }

  if(_model.state.accelTimer.syncTo(_model.state.gyroTimer))
  {
    if(_accel.update()) captureMotionAccel();
    _model.state.appQueue.send(Event(EVENT_ACCEL_READ));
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
  const int result = _fusion.update();
  publishMotionImu();
  return result;
}

bool SensorManager::updateTof()
{
  Diagnostic::ImuSample imu;
  const uint32_t now=micros();
  const bool valid=_model.motionImuMailbox.read(imu)&&imu.valid&&uint32_t(now-imu.timestampUs)<50000;
  const bool worked=_tof.update(now,_model.config.hover,imu.euler.x,imu.euler.y,valid);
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
  _model.motionAccelMailbox.publish(sample);
}

void SensorManager::publishMotionImu()
{
  Diagnostic::ImuSample sample;
  if(!_model.motionAccelMailbox.read(sample)) return;
  sample.attitude = _model.state.angleQ;
  sample.euler = _model.state.angle;
  sample.gyro = _model.state.gyro;
  sample.gyroTimestampUs = micros();
  sample.gyroTimestampValid = true;
  // Other experimental fusion modes do not all maintain angleQ.
  sample.valid = sample.valid && (_model.config.fusion.mode == FUSION_MAHONY ||
                                  _model.config.fusion.mode == FUSION_MADGWICK);
  _model.motionImuMailbox.publish(sample);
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
    if(_accel.update()) captureMotionAccel();
    status = 1;
  }

  // delay imu update to next cycle
  if(_fusionUpdate)
  {
    _fusionUpdate = false;
    _fusion.update();
    publishMotionImu();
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
