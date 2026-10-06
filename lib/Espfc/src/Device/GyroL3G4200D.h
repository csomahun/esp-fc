#ifndef _ESPFC_DEVICE_GYRO_L3G4200D_H_
#define _ESPFC_DEVICE_GYRO_L3G4200D_H_

#include <Arduino.h>
#include "GyroDevice.h"
#include "Utils/MemoryHelper.h"

namespace Espfc {
namespace Device {

class GyroL3G4200D: public GyroDevice
{
  public:
    int begin(BusDevice * bus) override
    {
      return begin(bus, 0x69);
    }

    int begin(BusDevice * bus, uint8_t addr) override
    {
      if(!bus || bus->getType() != BUS_I2C) return 0;
      setBus(bus, addr);
      if(!testConnection()) return 0;

      // ST L3G4200D, Doc ID 17116 Rev 3, sections 7.2-7.6.
      // Configure while powered down; polling only, no FIFO/HPF/interrupts.
      if(!_bus->writeByte(_addr, 0x20, 0x07)) return 0;
      if(!_bus->writeByte(_addr, 0x21, 0x00)) return 0;
      if(!_bus->writeByte(_addr, 0x22, 0x00)) return 0;
      // BDU=1, BLE=0 (little endian), FS=10 (2000 dps), self-test off.
      if(!_bus->writeByte(_addr, 0x23, 0xA0)) return 0;
      if(!_bus->writeByte(_addr, 0x24, 0x00)) return 0;
      if(!_bus->writeByte(_addr, 0x2E, 0x00)) return 0;
      if(!_bus->writeByte(_addr, 0x30, 0x00)) return 0;
      // DR=11, BW=11, normal mode, all three axes enabled.
      if(!_bus->writeByte(_addr, 0x20, 0xFF)) return 0;
      delay(250); // allow power-down-to-normal startup to settle
      return 1;
    }

    DeviceType getType() const override { return GYRO_L3G4200D; }
    float getGyroScale() const override { return 0.070f; }
    bool hasAccel() const override { return false; }

    int readGyro(VectorInt16& v) override
    {
      uint8_t ready=0;
      if(_bus->readByte(_addr,0x27,&ready)!=1)return 0;
      if(!(ready&0x08))return -1; // no new XYZ sample, not an I2C read failure
      uint8_t buffer[6];
      if(_bus->readFast(_addr, 0x28 | 0x80, 6, buffer) != 6) return 0;
      v.x = static_cast<int16_t>((static_cast<uint16_t>(buffer[1]) << 8) | buffer[0]);
      v.y = static_cast<int16_t>((static_cast<uint16_t>(buffer[3]) << 8) | buffer[2]);
      v.z = static_cast<int16_t>((static_cast<uint16_t>(buffer[5]) << 8) | buffer[4]);
      return 1;
    }

    // This IC has no accelerometer. Never publish a fabricated sample.
    int readAccel(VectorInt16&) override { return 0; }

    // First milestone uses a fixed 800 Hz ODR and DR/BW=11/11.
    // MPU DLPF mode numbers have no direct register equivalent on this chip.
    void setDLPFMode(uint8_t) override {}
    int getRate() const override { return 800; }
    void setRate(int) override {}

    bool testConnection() override
    {
      uint8_t whoami = 0;
      return _bus->readByte(_addr, 0x0F, &whoami) == 1 && whoami == 0xD3;
    }
};

}
}

#endif
