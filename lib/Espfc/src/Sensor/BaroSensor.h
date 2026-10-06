#ifndef _ESPFC_SENSOR_BARO_SENSOR_H_
#define _ESPFC_SENSOR_BARO_SENSOR_H_

#include "BaseSensor.h"
#include "Device/BaroDevice.h"
#include "Filter.h"
#include <cmath>

namespace Espfc {

namespace Sensor {

class BaroSensor: public BaseSensor
{
  public:
    enum BaroState
    {
      BARO_STATE_INIT,
      BARO_STATE_TEMP_GET,
      BARO_STATE_PRESS_GET,
    };

    BaroSensor(Model& model): _model(model), _state(BARO_STATE_INIT), _counter(0) {}

    int begin()
    {
      _model.state.baroRate = 0;
      _model.motionHeight.valid = false;
      if(!_model.baroActive()) return 0;
      _baro = _model.state.baroDev;
      if(!_baro) return 0;

      int delay = _baro->getDelay(BARO_MODE_TEMP) + _baro->getDelay(BARO_MODE_PRESS);
      int toGyroRate = (delay / _model.state.gyroTimer.interval) + 1; // number of gyro readings per cycle
      int interval = _model.state.gyroTimer.interval * toGyroRate;
      const int nominalRate = 1000000 / interval;

      _model.state.baroAltitudeBiasSamples = 2 * nominalRate;

      _temperatureFilter.begin(FilterConfig(FILTER_PT1, nominalRate * 0.1f), nominalRate);
      _pressureFilter.begin(FilterConfig(FILTER_PT1, nominalRate * 0.1f), nominalRate);
      _altitudeFilter.begin(_model.config.baroFilter, nominalRate);

      _model.logger.info().log(F("BARO INIT")).log(FPSTR(Device::BaroDevice::getName(_baro->getType()))).log(_baro->getAddress()).log(toGyroRate).log(nominalRate).logln(_model.config.baroFilter.freq);
      _state = BARO_STATE_INIT;
      _rateStart = micros();
      _rateSamples = 0;

      return 1;
    }

    int update()
    {
      int status = read();
      if(!_baro || !_model.baroActive()) return status;
      const uint32_t now = micros();
      const uint32_t elapsed = now - _rateStart;
      if(elapsed >= 1000000u)
      {
        // Report successful pressure updates, not the conversion-time estimate.
        _model.state.baroRate = static_cast<int32_t>((static_cast<uint64_t>(_rateSamples) * 1000000u + elapsed / 2) / elapsed);
        _rateStart = now;
        _rateSamples = 0;
      }
      return status;
    }

    int read()
    {
      if(!_baro || !_model.baroActive()) return 0;

      const uint32_t now = micros();
      // Signed deadline comparison also works across micros() rollover.
      if(_state != BARO_STATE_INIT && static_cast<int32_t>(now - _wait) < 0) return 0;

      Stats::Measure measure(_model.state.stats, COUNTER_BARO);

      if(_model.config.debugMode == DEBUG_BARO)
      {
        _model.state.debug[0] = _state;
      }

      switch(_state)
      {
        case BARO_STATE_INIT:
          _baro->setMode(BARO_MODE_TEMP);
          _state = BARO_STATE_TEMP_GET;
          _wait = micros() + _baro->getDelay(BARO_MODE_TEMP);
          return 0;
        case BARO_STATE_TEMP_GET:
          readTemperature();
          _baro->setMode(BARO_MODE_PRESS);
          _state = BARO_STATE_PRESS_GET;
          _wait = micros() + _baro->getDelay(BARO_MODE_PRESS);
          _counter = 1;
          return 1;
        case BARO_STATE_PRESS_GET:
          if(readPressure())
          {
            updateAltitude();
            ++_rateSamples;
          }
          if(--_counter > 0)
          {
            _baro->setMode(BARO_MODE_PRESS);
            _state = BARO_STATE_PRESS_GET;
            _wait = micros() + _baro->getDelay(BARO_MODE_PRESS);
          }
          else
          {
            _baro->setMode(BARO_MODE_TEMP);
            _state = BARO_STATE_TEMP_GET;
            _wait = micros() + _baro->getDelay(BARO_MODE_TEMP);
          }
          return 1;
          break;
        default:
          _state = BARO_STATE_INIT;
          break;
      }

      return 0;
    }

  private:
    void readTemperature()
    {
      const float temperature = _baro->readTemperature();
      if(!std::isfinite(temperature)) {_model.sensorHealth.baro.result(0,micros());return;}
      _model.state.baroTemperatureRaw = temperature;
      _model.state.baroTemperature = _temperatureFilter.update(_model.state.baroTemperatureRaw);
    }

    bool readPressure()
    {
      const float pressure = _baro->readPressure();
      Diagnostic::HeightPressureSample sample;
      sample.pressure=pressure;sample.temperature=_model.state.baroTemperatureRaw;
      sample.timestampUs=micros();sample.sequence=++_heightSequence;
      sample.valid=std::isfinite(pressure)&&pressure>0;
      _model.heightPressureMailbox.publish(sample);
      _model.sensorHealth.baro.result(sample.valid?1:0,sample.timestampUs);
      if(!std::isfinite(pressure) || pressure <= 0.f) return false;
      _model.state.baroPressureRaw = pressure;
      _model.state.baroPressure = _pressureFilter.update(_model.state.baroPressureRaw);
      return true;
    }

    void updateAltitude()
    {
      _model.state.baroAltitudeRaw = _altitudeFilter.update(Math::toAltitude(_model.state.baroPressure));
      if(_model.state.baroAltitudeBiasSamples > 0)
      {
        _model.state.baroAltitudeBiasSamples--;
        _model.state.baroAltitudeBias += (_model.state.baroAltitudeRaw - _model.state.baroAltitudeBias) * 0.2f;
      }
      _model.state.baroAltitude = _model.state.baroAltitudeRaw - _model.state.baroAltitudeBias;
      _model.motionHeight = {_model.state.baroAltitude, micros(), _model.state.baroAltitudeBiasSamples == 0};

      if(_model.config.debugMode == DEBUG_BARO)
      {
        _model.state.debug[1] = lrintf(_model.state.baroPressureRaw * 0.1f); // hPa x 10
        _model.state.debug[2] = lrintf(_model.state.baroTemperatureRaw * 100.f); // deg C x 100
        _model.state.debug[3] = lrintf(_model.state.baroAltitudeRaw * 10.f);
      }
    }

    Model& _model;
    Device::BaroDevice * _baro = nullptr;
    BaroState _state;
    Filter _temperatureFilter;
    Filter _pressureFilter;
    Filter _altitudeFilter;
    uint32_t _heightSequence=0;
    uint32_t _wait = 0;
    uint32_t _rateStart = 0;
    uint32_t _rateSamples = 0;
    int32_t _counter;
};

}

}
#endif
