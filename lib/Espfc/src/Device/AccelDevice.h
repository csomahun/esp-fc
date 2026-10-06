#pragma once

#include <helper_3dmath.h>
#include "BusAwareDevice.h"

namespace Espfc {

// Keep the existing accel_dev values (previously GyroDeviceType) stable.
enum AccelDeviceType {
  ACCEL_AUTO = 0,
  ACCEL_NONE = 1,
  ACCEL_MPU6000 = 2,
  ACCEL_MPU6050 = 3,
  ACCEL_MPU6500 = 4,
  ACCEL_MPU9250 = 5,
  ACCEL_LSM6DSO = 6,
  ACCEL_ICM20602 = 7,
  ACCEL_BMI160 = 8,
  ACCEL_L3G4200D = 9, // legacy choice; this gyro has no accelerometer
  ACCEL_LSM303DLHC = 10,
  ACCEL_MAX
};

namespace Device {

class AccelDevice: public BusAwareDevice
{
  public:
    virtual AccelDeviceType getAccelType() const = 0;
    // >0 = fresh sample; 0 = read failure; -1 = not ready (leave output unchanged).
    virtual int readAccel(VectorInt16& v) = 0;
    // g per raw count; existing combined IMUs use full-width +/-16 g data.
    virtual float getAccelScale() const { return 16.f / 32768.f; }
    // Zero preserves the legacy scheduler limit for combined IMUs.
    virtual int getAccelRate() const { return 0; }

    static const char ** getNames()
    {
      static const char* names[] = { PSTR("AUTO"), PSTR("NONE"), PSTR("MPU6000"), PSTR("MPU6050"), PSTR("MPU6500"), PSTR("MPU9250"), PSTR("LSM6DSO"), PSTR("ICM20602"), PSTR("BMI160"), PSTR("L3G4200D"), PSTR("LSM303DLHC"), NULL };
      return names;
    }

    static const char * getName(AccelDeviceType type)
    {
      if(type < ACCEL_AUTO || type >= ACCEL_MAX) return PSTR("?");
      return getNames()[type];
    }
};

}
}
