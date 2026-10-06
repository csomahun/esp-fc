#include "Target/Target.h"

#if defined(ESPFC_I2C_0)

#include "BusI2C.h"
#include "I2cTransaction.h"

namespace Espfc {

namespace Device {

BusI2C::BusI2C(WireClass& i2c): _dev(i2c) {}

BusType BusI2C::getType() const { return BUS_I2C; }

int BusI2C::begin(int sda, int scl, uint32_t speed)
{
  if(sda == -1 || scl == -1) return 0;

  _sda=sda;_scl=scl;_speed=speed;
  targetI2CInit(_dev, sda, scl, speed);

  return 1;
}

int8_t FAST_CODE_ATTR BusI2C::readFast(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t *data)
{
  return read(devAddr, regAddr, length, data);
}

int8_t FAST_CODE_ATTR BusI2C::read(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t *data)
{
  const uint32_t start=micros();uint8_t stage=0;
  uint8_t error=I2cTransaction::read(_dev,devAddr,regAddr,length,data,&stage);
#if defined(ESPFC_I2C_0_SOFT)
  if(error==6 && _dev.lastError())error=_dev.lastError();
#endif
  health.result(error,devAddr,regAddr,micros(),false,stage,uint32_t(micros()-start));
  if(error&&onError)onError();
  return error?-1:length;
}

bool BusI2C::write(uint8_t devAddr, uint8_t regAddr, uint8_t length, const uint8_t* data)
{
  const uint8_t error=I2cTransaction::write(_dev,devAddr,regAddr,length,data);
  health.result(error,devAddr,regAddr,micros(),true);
  if(error&&onError)onError();
  return error==0;
}

bool BusI2C::recover()
{
#if defined(ESPFC_I2C_0_SOFT)
  // Only the bus-owning task calls this, between transactions and disarmed.
  _dev.begin(_sda,_scl,_speed); // reset software buffers, release open-drain lines
  const bool ok=_dev.recover();
  if(!ok)health.lastError=_dev.lastError();
  return ok;
#else
  return false; // no unverified hardware-Wire reset path
#endif
}

}

}

#endif
