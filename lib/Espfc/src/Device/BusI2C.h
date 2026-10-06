#pragma once

#include "BusDevice.h"
#include "SensorHealth.h"

namespace Espfc {

namespace Device {

class BusI2C: public BusDevice
{
  public:
    BusI2C(WireClass& i2c);
    I2cBusHealth health;
    bool recover();
    BusType getType() const override;

    int begin(int sda, int scl, uint32_t speed);
    int8_t readFast(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t *data) override;
    int8_t read(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t *data) override;
    bool write(uint8_t devAddr, uint8_t regAddr, uint8_t length, const uint8_t* data) override;

  private:
    WireClass& _dev;
    int _sda=-1,_scl=-1;uint32_t _speed=0;
};

}

}
