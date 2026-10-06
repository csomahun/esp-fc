#pragma once

#include <Arduino.h>
#include "AccelDevice.h"

namespace Espfc {
namespace Device {

class AccelLSM303DLHC: public AccelDevice
{
  public:
    typedef AccelDeviceType DeviceType;

    int begin(BusDevice * bus) { return begin(bus, 0x19); }

    int begin(BusDevice * bus, uint8_t addr)
    {
      if(!bus || bus->getType() != BUS_I2C || addr != 0x19) return 0;
      setBus(bus, addr);
      if(!testConnection()) return 0;

      // ST DocID018771 Rev 2: configure only the accelerometer registers.
      if(!_bus->writeByte(_addr, 0x20, 0x07)) return 0; // power down, XYZ enabled
      if(!_bus->writeByte(_addr, 0x21, 0x00)) return 0; // no HPF: retain gravity
      if(!_bus->writeByte(_addr, 0x22, 0x00)) return 0; // interrupts off
      if(!_bus->writeByte(_addr, 0x23, 0x88)) return 0; // BDU, little endian, +/-2 g, HR
      if(!_bus->writeByte(_addr, 0x24, 0x00)) return 0; // FIFO off
      if(!_bus->writeByte(_addr, 0x25, 0x00)) return 0; // interrupts off
      if(!_bus->writeByte(_addr, 0x2E, 0x00)) return 0; // FIFO bypass
      if(!_bus->writeByte(_addr, 0x20, 0x77)) return 0; // 400 Hz, LPen=0, XYZ enabled
      delay(20); // allow high-resolution output to settle

      uint8_t ctrl1 = 0, ctrl4 = 0;
      return _bus->readByte(_addr, 0x20, &ctrl1) == 1 && ctrl1 == 0x77
          && _bus->readByte(_addr, 0x23, &ctrl4) == 1 && ctrl4 == 0x88;
    }

    DeviceType getType() const { return ACCEL_LSM303DLHC; }
    AccelDeviceType getAccelType() const override { return ACCEL_LSM303DLHC; }
    float getAccelScale() const override { return 0.001f; }
    int getAccelRate() const override { return 400; }

    bool testConnection()
    {
      // DLHC has no documented accelerometer WHO_AM_I. This is a family
      // signature, not a unique chip ID. Never configure/read magnetic data.
      uint8_t ctrl1 = 0;
      if(_bus->readByte(_addr, 0x20, &ctrl1) != 1) return false;
      const uint8_t expected[] = {0x48, 0x34, 0x33};
      for(uint8_t i = 0; i < 3; ++i)
      {
        uint8_t id = 0;
        if(_bus->readByte(0x1E, 0x0A + i, &id) != 1 || id != expected[i]) return false;
      }
      return true;
    }

    int readAccel(VectorInt16& v) override
    {
      uint8_t ready=0;
      if(_bus->readByte(_addr,0x27,&ready)!=1)return 0;
      if(!(ready&0x08))return -1; // no new XYZ sample, not an I2C read failure
      uint8_t data[6];
      if(_bus->readFast(_addr, 0x28 | 0x80, 6, data) != 6) return 0;
      v.x = decode(data[0], data[1]);
      v.y = decode(data[2], data[3]);
      v.z = decode(data[4], data[5]);
      return 1;
    }

  private:
    static int16_t decode(uint8_t low, uint8_t high)
    {
      // Left-justified 12-bit two's complement; explicit sign extension
      // avoids implementation-defined right shifts of negative integers.
      const uint16_t raw = ((static_cast<uint16_t>(high) << 8) | low) >> 4;
      return raw & 0x0800 ? static_cast<int16_t>(static_cast<int32_t>(raw) - 4096) : raw;
    }
};

}
}
