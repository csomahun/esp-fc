#include "Espfc.h"
#include "Debug_Espfc.h"

namespace Espfc {

Espfc::Espfc():
  _hardware(_model), _controller(_model), _input(_model), _actuator(_model), _sensor(_model),
  _mixer(_model), _blackbox(_model), _buzzer(_model), _serial(_model)
  {}

int Espfc::load()
{
  PIN_DEBUG_INIT();
  _model.load();
  _model.state.appQueue.begin();
  return 1;
}

int Espfc::begin()
{
  _serial.begin();      // requires _model.load()
  _model.logStorageResult();
  _hardware.begin();    // requires _model.load()
  _model.begin();       // requires _hardware.begin()
  _mixer.begin();
  _sensor.begin();      // requires _hardware.begin()
  _input.begin();       // requires _serial.begin()
  _actuator.begin();    // requires _model.begin()
  _controller.begin();
  _blackbox.begin();    // requires _serial.begin(), _actuator.begin()
  _buzzer.begin();
  _model.state.buzzer.push(BUZZER_SYSTEM_INIT);
  _ready.store(true); // publish initialized controller/mixer before watchdog can run

  return 1;
}

int FAST_CODE_ATTR Espfc::update(bool externalTrigger)
{
  if(externalTrigger)
  {
    _model.state.gyroTimer.update();
  }
  else
  {
    if(!_model.state.gyroTimer.check()) return 0;
  }
  Stats::Measure measure(_model.state.stats, COUNTER_CPU_0);

#if defined(ESPFC_MULTI_CORE)

  _sensor.read();
  if(_model.state.inputTimer.syncTo(_model.state.gyroTimer, 1u))
  {
    _input.update();
  }
  if(_model.state.actuatorTimer.check())
  {
    _actuator.update();
  }

  _hardware.serviceI2C(micros());
  _serial.update();
  _buzzer.update();
  _model.state.stats.update();

#else

  _sensor.update();
  if(_model.state.loopTimer.syncTo(_model.state.gyroTimer))
  {
    _controller.update();
    if(_model.state.mixerTimer.syncTo(_model.state.loopTimer))
    {
      _mixer.update();
    }
    _blackbox.update();
    if(_model.state.inputTimer.syncTo(_model.state.gyroTimer, 1u))
    {
      _input.update();
    }
    if(_model.state.actuatorTimer.check())
    {
      _actuator.update();
    }
  }
  _sensor.updateDelayed();

  _hardware.serviceI2C(micros());
  _serial.update();
  _buzzer.update();
  _model.state.stats.update();
#endif

  return 1;
}

// other task
int FAST_CODE_ATTR Espfc::updateOther()
{
#if defined(ESPFC_MULTI_CORE)
  if(!_ready.load())return 0;
  if(_model.state.appQueue.isEmpty())
  {
    const uint32_t now=micros();
    if(!_model.sensorHealth.safe(now,_model.isActive(MODE_ANGLE)) && uint32_t(now-_safetyLast)>=2500u) {
      _safetyLast=now;_controller.update();_mixer.update();_blackbox.update();
    }
    return 0;
  }
  // Events refer to shared latest state, not historical samples. Consume a
  // bounded batch and process each sensor once instead of replaying stale ticks.
  SensorEventBatch batch;
  for(unsigned n=0;n<63 && !_model.state.appQueue.isEmpty();++n) {
    const Event pending=_model.state.appQueue.receive();
    batch.add(pending.type);
  }
  Event e(batch.gyro?EVENT_GYRO_READ:(batch.accel?EVENT_ACCEL_READ:EVENT_IDLE));

  Stats::Measure measure(_model.state.stats, COUNTER_CPU_1);

  switch(e.type)
  {
    case EVENT_GYRO_READ:
      _sensor.preLoop();
      _controller.update();
      // skip mixer and bb if earlier than half cycle, possible delay in previous iteration, 
      // to keep space to receive dshot erpm frame, but process rest
      if(_loop_next < micros())
      {
        _loop_next = micros() + _model.state.loopTimer.interval / 2;
        _mixer.update();
        _blackbox.update();
      }
      _sensor.postLoop();
      if(batch.accel) _sensor.fusion();
      break;
    case EVENT_ACCEL_READ:
      _sensor.fusion();
      break;
    default:
      break;
      // nothing
  }
#endif

  return 1;
}

}

