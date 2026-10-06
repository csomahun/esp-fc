#include "SensorManager.h"

namespace Espfc {

SensorManager::SensorManager(Model& model): _model(model), _gyro(model), _accel(model), _mag(model), _baro(model), _voltage(model), _fusion(model), _fusionUpdate(false) {}

int SensorManager::begin()
{
  _model.sensorHealth.monitoring=true;
  _model.sensorHealth.gyro.enabled=_model.gyroActive();
  _model.sensorHealth.accel.enabled=_model.accelActive();
  _model.sensorHealth.baro.enabled=_model.baroActive();
  _model.sensorHealth.mag.enabled=_model.magActive();
  _gyro.begin();
  _accel.begin();
  _mag.begin();
  _baro.begin();
  _voltage.begin();
  _fusion.begin();
  
  return 1;
}

int FAST_CODE_ATTR SensorManager::read()
{
  const bool fresh = _gyro.read() > 0;

  if(_model.state.loopTimer.syncTo(_model.state.gyroTimer) && fresh)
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

  if(_voltage.update()) return 1;

  return 0;
}

int FAST_CODE_ATTR SensorManager::preLoop()
{
  _gyro.filter();
  const uint32_t seq=_model.sensorHealth.filteredGyroSequence.load();
  if(seq&&seq!=_flowGyroSequence){_flowGyroSequence=seq;Diagnostic::FlowGyroPoint p;
    p.us=_model.sensorHealth.filteredGyroUs.load();p.roll=_model.state.gyro.x;p.pitch=_model.state.gyro.y;
    p.valid=_model.sensorHealth.gyroFresh(micros());_model.flowGyroQueue.push(p);}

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
  // Other experimental fusion modes do not all maintain angleQ.
  sample.valid = sample.valid && _model.sensorHealth.gyroFresh(micros()) && _model.sensorHealth.accelFresh(micros()) && (_model.config.fusion.mode == FUSION_MAHONY ||
                                  _model.config.fusion.mode == FUSION_MADGWICK);
  _model.motionImuMailbox.publish(sample);
}

// main task
int FAST_CODE_ATTR SensorManager::update()
{
  _gyro.read();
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

  if(_voltage.update()) return 0;

  return 0;
}

}
