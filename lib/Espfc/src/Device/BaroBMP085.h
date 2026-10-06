#ifndef _ESPFC_DEVICE_BARO_BMP085_H_
#define _ESPFC_DEVICE_BARO_BMP085_H_

#include "BusDevice.h"
#include "BaroDevice.h"
#include "Debug_Espfc.h"

#define BMP085_DEFAULT_ADDRESS 0x77
#define BMP085_WHOAMI_ID       0x55

#define BMP085_CALIB_REG       0xAA
#define BMP085_WHOAMI_REG      0xD0
#define BMP085_RESET_REG       0xE0
#define BMP085_CONTROL_REG     0xF4
#define BMP085_MEASUREMENT_REG 0xF6

#define BMP085_MEASURE_T       0x2E                // temperature measurent
#define BMP085_MEASURE_P0      0x34                // pressure measurement no oversampling
#define BMP085_MEASURE_P1      0x74                // pressure measurement oversampling x2
#define BMP085_MEASURE_P2      0xB4                // pressure measurement oversampling x4
#define BMP085_MEASURE_P3      0xF4                // pressure measurement oversampling x8


namespace Espfc {

namespace Device {

class BaroBMP085: public BaroDevice
{
  public:
    struct CalibrationData {
      int16_t ac1;
      int16_t ac2;
      int16_t ac3;
      uint16_t ac4;
      uint16_t ac5;
      uint16_t ac6;
      int16_t b1;
      int16_t b2;
      int16_t mb;
      int16_t mc;
      int16_t md;
    } __attribute__ ((__packed__));

    int begin(BusDevice * bus) override
    {
      return begin(bus, BMP085_DEFAULT_ADDRESS);
    }

    int begin(BusDevice * bus, uint8_t addr) override
    {
      if(!bus || (bus->getType() != BUS_I2C && bus->getType() != BUS_SLV)) return 0;
      setBus(bus, addr);
      _temperatureValid = false;

      if(!testConnection()) return 0;

      if(!_bus->writeByte(_addr, BMP085_RESET_REG, 0xB6)) return 0;
      delay(10);

      // EEPROM words are MSB first, unlike native ESP32 integer storage.
      uint8_t data[22];
      if(_bus->read(_addr, BMP085_CALIB_REG, sizeof(data), data) != sizeof(data)) return 0;
      uint16_t words[11];
      for(unsigned i = 0; i < 11; ++i)
      {
        words[i] = (static_cast<uint16_t>(data[2 * i]) << 8) | data[2 * i + 1];
        if(words[i] == 0 || words[i] == 0xFFFF) return 0;
      }
      _cal = { signedWord(words[0]), signedWord(words[1]), signedWord(words[2]),
               words[3], words[4], words[5], signedWord(words[6]),
               signedWord(words[7]), signedWord(words[8]), signedWord(words[9]), signedWord(words[10]) };

      return 1;
    }

    BaroDeviceType getType() const override
    {
      return BARO_BMP085;
    }

    virtual float readTemperature() override
    {
      uint8_t buffer[2];
      _temperatureValid = false;
      if(!_conversionValid || _bus->read(_addr, BMP085_MEASUREMENT_REG, 2, buffer) != 2) return NAN;

      // calbrate temp
      int32_t ut = ((uint16_t)buffer[0] << 8) + buffer[1];
      if(ut == 0) return NAN;
      _lastUT = ut;

      int32_t x1 = ((ut - (int32_t)_cal.ac6) * (int32_t)_cal.ac5) >> 15;
      if(x1 + _cal.md == 0) return NAN;
      int32_t x2 = ((int32_t)_cal.mc * 2048) / (x1 + _cal.md);
      _t_fine = x1 + x2;
      _temperatureValid = true;
      //_t_fine = (_t_fine + x1 + x2 + 1) >> 1; // avg of last two samples
      return (float)((_t_fine + 8) >> 4) * 0.1f;
    }

    virtual float readPressure() override
    {
      uint8_t buffer[3];
      if(!_temperatureValid || !_conversionValid
          || _bus->read(_addr, BMP085_MEASUREMENT_REG, 3, buffer) != 3) return NAN;

      uint8_t oss = (_mode & 0xC0) >> 6;

      uint32_t up = ((uint32_t)buffer[0] << 16) + ((uint16_t)buffer[1] << 8) + buffer[2];
      up >>= (8 - oss);

      if(up == 0) return NAN;
      _lastUP = up;

      int32_t b6 = _t_fine - 4000;
      int32_t x1 = ((int32_t)_cal.b2 * ((b6 * b6) >> 12)) >> 11;
      int32_t x2 = ((int32_t)_cal.ac2 * b6) >> 11;
      int32_t x3 = x1 + x2;
      int32_t b3 = ((((int32_t)_cal.ac1 * 4 + x3) * (1 << oss)) + 2) >> 2;
      x1 = ((int32_t)_cal.ac3 * b6) >> 13;
      x2 = ((int32_t)_cal.b1 * ((b6 * b6) >> 12)) >> 16;
      x3 = ((x1 + x2) + 2) >> 2;
      uint32_t b4 = ((uint32_t)_cal.ac4 * (uint32_t)(x3 + 32768)) >> 15;
      if(b4 == 0) return NAN;
      uint32_t b7 = ((uint32_t)up - b3) * (uint32_t)(50000UL >> oss);
      int32_t p = 0;
      if (b7 < 0x80000000) {
        p = (b7 << 1) / b4;
      } else {
        p = (b7 / b4) << 1;
      }
      x1 = (p >> 8) * (p >> 8);
      x1 = (x1 * 3038) >> 16;
      x2 = (-7357 * p) >> 16;

      return p + ((x1 + x2 + (int32_t)3791) >> 4);
    }

    void setMode(BaroDeviceMode mode)
    {
      _mode = mode == BARO_MODE_TEMP ? BMP085_MEASURE_T : BMP085_MEASURE_P3;
      _conversionValid = _bus->writeByte(_addr, BMP085_CONTROL_REG, _mode);
    }

    virtual int getDelay(BaroDeviceMode mode) const override
    {
      switch(mode)
      {
        case BARO_MODE_TEMP:
          return 4550;        // temp
        default:
          // OSS=3: datasheet maximum 25.5 ms, plus 50 us margin.
          return 25550;
      }
    }

    bool testConnection() override
    {
      uint8_t whoami = 0;
      const int count = _bus->readByte(_addr, BMP085_WHOAMI_REG, &whoami);
      // Optional breakpoint/one-shot diagnostic: count must be 1, whoami 0x55.
      return count == 1 && whoami == BMP085_WHOAMI_ID;
    }

    // Last ADC samples for explicit diagnostics; never start another conversion.
    uint32_t getRawPressure() const { return _lastUP; }
    uint32_t getRawTemperature() const { return _lastUT; }
    int32_t getFineTemperature() const { return _t_fine; }

  protected:
    static int16_t signedWord(uint16_t value)
    {
      return value & 0x8000 ? static_cast<int32_t>(value) - 65536 : value;
    }
    uint8_t _mode = BMP085_MEASURE_T;
    int32_t _t_fine = 0;
    CalibrationData _cal = {};
    bool _temperatureValid = false;
    bool _conversionValid = false;
    uint32_t _lastUP = 0;
    uint32_t _lastUT = 0;
};

}

}

#endif
