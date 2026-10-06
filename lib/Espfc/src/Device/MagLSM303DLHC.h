#pragma once

#include <Arduino.h>
#include "MagDevice.h"

namespace Espfc {
namespace Device {

class MagLSM303DLHC: public MagDevice
{
  public:
    int begin(BusDevice * bus) override { return begin(bus, 0x1E); }

    int begin(BusDevice * bus, uint8_t addr) override
    {
      if(!bus || bus->getType() != BUS_I2C || addr != 0x1E) return 0;
      setBus(bus, addr);
      if(!testConnection()) return 0;
      // ST DocID018771: 30 Hz, +/-1.3 gauss, continuous conversion.
      if(!_bus->writeByte(_addr, 0x00, 0x14)
          || !_bus->writeByte(_addr, 0x01, 0x20)
          || !_bus->writeByte(_addr, 0x02, 0x00)) return 0;
      const uint8_t expected[] = {0x14, 0x20, 0x00};
      for(uint8_t reg = 0; reg < 3; ++reg)
      {
        uint8_t value = 0;
        if(_bus->readByte(_addr, reg, &value) != 1 || value != expected[reg]) return 0;
      }
      return 1;
    }

    bool testConnection() override
    {
      // Shared with HMC5883: this validates communication, NOT unique identity.
      // Hardware requires explicit device selection to resolve the ambiguity.
      const uint8_t expected[] = {0x48, 0x34, 0x33};
      for(uint8_t i = 0; i < 3; ++i)
      {
        uint8_t id = 0;
        if(_bus->readByte(_addr, 0x0A + i, &id) != 1 || id != expected[i]) return false;
      }
      return true;
    }

    MagDeviceType getType() const override { return MAG_LSM303DLHC; }
    int getRate() const override { return 30; }

    int readMag(VectorInt16& v) override
    {
      uint8_t data[6];
      if(_bus->readFast(_addr, 0x03, 6, data) != 6) return 0;
      const VectorInt16 sample(decode(data[0], data[1]),
                              decode(data[4], data[5]),
                              decode(data[2], data[3]));
      // -4096 is the overflow sentinel, not a magnetic field measurement.
      if(sample.x == -4096 || sample.y == -4096 || sample.z == -4096) return 0;
      v = sample;
      return 1;
    }

    const VectorFloat convert(const VectorInt16& v) const override
    {
      // API units are gauss. Z has a different sensitivity from X/Y.
      return VectorFloat(v.x / 1100.f, v.y / 1100.f, v.z / 980.f);
    }

  private:
    static int16_t decode(uint8_t high, uint8_t low)
    {
      const uint16_t raw = (static_cast<uint16_t>(high) << 8) | low;
      return raw & 0x8000 ? static_cast<int32_t>(raw) - 65536 : raw;
    }
};

}
}
