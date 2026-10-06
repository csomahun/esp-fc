#ifndef _ESPFC_HARDWARE_H_
#define _ESPFC_HARDWARE_H_

#include <Arduino.h>
#include "Model.h"
#if defined(ESPFC_WIFI_ALT)
#include <ESP8266WiFi.h>
#elif defined(ESPFC_WIFI)
#include <WiFi.h>
#endif
#include "Device/BusDevice.h"
#if defined(ESPFC_I2C_0)
#include "Device/BusI2C.h"
#endif
#if defined(ESPFC_SPI_0)
#include "Device/BusSPI.h"
#endif
#include "Device/BusSlave.h"
#include "Device/GyroDevice.h"
#include "Device/GyroMPU6050.h"
#include "Device/GyroMPU6500.h"
#include "Device/GyroMPU9250.h"
#include "Device/GyroLSM6DSO.h"
#include "Device/GyroICM20602.h"
#include "Device/GyroBMI160.h"
#include "Device/GyroL3G4200D.h"
#include "Device/AccelLSM303DLHC.h"
#include "Device/MagHMC5338L.h"
#include "Device/MagQMC5338L.h"
#include "Device/MagAK8963.h"
#include "Device/MagLSM303DLHC.h"
#include "Device/BaroDevice.h"
#include "Device/BaroBMP085.h"
#include "Device/BaroBMP280.h"
#include "Device/BaroSPL06.h"


namespace {
#if defined(ESPFC_SPI_0)
  #if defined(ESP32C3) || defined(ESP32S3) || defined(ESP32S2)
    static SPIClass SPI1(HSPI);
  #elif defined(ESP32)
    static SPIClass SPI1(VSPI);
  #endif
  static Espfc::Device::BusSPI spiBus(ESPFC_SPI_0_DEV);
#endif
#if defined(ESPFC_I2C_0)
  static Espfc::Device::BusI2C i2cBus(WireInstance);
#endif
  static Espfc::Device::BusSlave gyroSlaveBus;
  static Espfc::Device::GyroMPU6050 mpu6050;
  static Espfc::Device::GyroMPU6500 mpu6500;
  static Espfc::Device::GyroMPU9250 mpu9250;
  static Espfc::Device::GyroLSM6DSO lsm6dso;
  static Espfc::Device::GyroICM20602 icm20602;
  static Espfc::Device::GyroBMI160 bmi160;
  static Espfc::Device::GyroL3G4200D l3g4200d;
  static Espfc::Device::AccelLSM303DLHC lsm303dlhc;
  static Espfc::Device::MagHMC5338L hmc5883l;
  static Espfc::Device::MagQMC5338L qmc5883l;
  static Espfc::Device::MagAK8963 ak8963;
  static Espfc::Device::MagLSM303DLHC lsm303dlhcMag;
  static Espfc::Device::BaroBMP085 bmp085;
  static Espfc::Device::BaroBMP280 bmp280;
  static Espfc::Device::BaroSPL06 spl06;
}

namespace Espfc {

class Hardware
{
  public:
    Hardware(Model& model): _model(model) {}

    int begin()
    {
      initBus();
      detectGyro();
      detectAccel();
      detectMag();
      detectBaro();
#if defined(ESPFC_I2C_0)
      i2cBus.health.resetRuntime();
#endif
      return 1;
    }

    void serviceI2C(uint32_t now)
    {
      auto& h=_model.sensorHealth;h.observe(now);
#if defined(ESPFC_I2C_0) && defined(ESPFC_I2C_0_SOFT)
      auto& b=i2cBus.health;
      b.rearmRecoveryBudget(h.gyroFresh(now));
      if(!b.recoveryDue(now,_model.isActive(MODE_ARMED)))return;
      b.startRecovery(now);h.event(3,now,b.attempts.load());
      bool ok=i2cBus.recover();
      // Verify the gyro's identity after releasing the lines; do not run its
      // blocking initialization or change sensor/control configuration here.
      if(ok && _model.state.gyroDev && _model.state.gyroDev->getBus()->getType()==BUS_I2C)
      {
        const uint32_t before=b.failures.load();
        ok=_model.state.gyroDev->testConnection();
        if(!ok&&b.failures.load()==before)b.lastError=7; // transport succeeded, identity did not
      }
      b.finishRecovery(ok);h.event(ok?4:5,micros(),ok?0:b.lastError.load());
#endif
    }

    void onI2CError()
    {
      _model.state.i2cErrorCount++;
      _model.state.i2cErrorDelta++;
    }

    void initBus()
    {
#if defined(ESPFC_SPI_0)
      int spiResult = spiBus.begin(_model.config.pin[PIN_SPI_0_SCK], _model.config.pin[PIN_SPI_0_MOSI], _model.config.pin[PIN_SPI_0_MISO]);
      _model.logger.info().log(F("SPI SETUP")).log(_model.config.pin[PIN_SPI_0_SCK]).log(_model.config.pin[PIN_SPI_0_MOSI]).log(_model.config.pin[PIN_SPI_0_MISO]).logln(spiResult);
#endif
#if defined(ESPFC_I2C_0)
      int i2cResult = i2cBus.begin(_model.config.pin[PIN_I2C_0_SDA], _model.config.pin[PIN_I2C_0_SCL], _model.config.i2cSpeed * 1000ul);
      _model.sensorHealth.bus=&i2cBus.health;
      i2cBus.onError = std::bind(&Hardware::onI2CError, this);
      _model.logger.info().log(F("I2C SETUP")).log(_model.config.pin[PIN_I2C_0_SDA]).log(_model.config.pin[PIN_I2C_0_SCL]).log(_model.config.i2cSpeed).logln(i2cResult);
#endif
    }

    void detectGyro()
    {
      if(_model.config.gyroDev == GYRO_NONE) return;

      Device::GyroDevice * detectedGyro = nullptr;
#if defined(ESPFC_SPI_0)
      if(_model.config.pin[PIN_SPI_CS0] != -1)
      {
        digitalWrite(_model.config.pin[PIN_SPI_CS0], HIGH);
        pinMode(_model.config.pin[PIN_SPI_CS0], OUTPUT);
        if(!detectedGyro && detectDevice(mpu9250, spiBus, _model.config.pin[PIN_SPI_CS0])) detectedGyro = &mpu9250;
        if(!detectedGyro && detectDevice(mpu6500, spiBus, _model.config.pin[PIN_SPI_CS0])) detectedGyro = &mpu6500;
        if(!detectedGyro && detectDevice(icm20602, spiBus, _model.config.pin[PIN_SPI_CS0])) detectedGyro = &icm20602;
        if(!detectedGyro && detectDevice(bmi160, spiBus, _model.config.pin[PIN_SPI_CS0])) detectedGyro = &bmi160;
        if(!detectedGyro && detectDevice(lsm6dso, spiBus, _model.config.pin[PIN_SPI_CS0])) detectedGyro = &lsm6dso;
        if(detectedGyro) gyroSlaveBus.begin(&spiBus, detectedGyro->getAddress());
      }
#endif
#if defined(ESPFC_I2C_0)
      if(!detectedGyro && _model.config.pin[PIN_I2C_0_SDA] != -1 && _model.config.pin[PIN_I2C_0_SCL] != -1)
      {
        if(!detectedGyro && detectDevice(l3g4200d, i2cBus)) detectedGyro = &l3g4200d;
        if(!detectedGyro && detectDevice(mpu9250, i2cBus)) detectedGyro = &mpu9250;
        if(!detectedGyro && detectDevice(mpu6500, i2cBus)) detectedGyro = &mpu6500;
        if(!detectedGyro && detectDevice(icm20602, i2cBus)) detectedGyro = &icm20602;
        if(!detectedGyro && detectDevice(bmi160, i2cBus)) detectedGyro = &bmi160;
        if(!detectedGyro && detectDevice(mpu6050, i2cBus)) detectedGyro = &mpu6050;
        if(!detectedGyro && detectDevice(lsm6dso, i2cBus)) detectedGyro = &lsm6dso;
        if(detectedGyro) gyroSlaveBus.begin(&i2cBus, detectedGyro->getAddress());
      }
#endif
      if(!detectedGyro) return;

      detectedGyro->setDLPFMode(_model.config.gyroDlpf);
      _model.state.gyroDev = detectedGyro;
      _model.state.gyroPresent = (bool)detectedGyro;
      _model.state.gyroClock = detectedGyro->getRate();
    }

    void detectAccel()
    {
      _model.state.accelDev = nullptr;
      _model.state.accelPresent = false;
      if(_model.config.accelDev == ACCEL_NONE) return;

      // Preserve the legacy combined-IMU selection unless the external
      // accelerometer was explicitly requested.
      Device::GyroDevice * gyro = _model.state.gyroDev;
      if(_model.config.accelDev != ACCEL_LSM303DLHC && gyro && gyro->hasAccel())
      {
        _model.state.accelDev = gyro;
      }
#if defined(ESPFC_I2C_0)
      if(!_model.state.accelDev
          && (_model.config.accelDev == ACCEL_AUTO || _model.config.accelDev == ACCEL_LSM303DLHC)
          && (_model.config.accelBus == BUS_AUTO || _model.config.accelBus == BUS_I2C)
          && _model.config.pin[PIN_I2C_0_SDA] != -1 && _model.config.pin[PIN_I2C_0_SCL] != -1)
      {
        if(detectDevice(lsm303dlhc, i2cBus)) _model.state.accelDev = &lsm303dlhc;
      }
#endif
      _model.state.accelPresent = _model.state.accelDev != nullptr;
    }

    void detectMag()
    {
      _model.state.magDev = nullptr;
      _model.state.magPresent = false;
      _model.state.magRate = 0;
      if(_model.config.magDev == MAG_NONE) return;

      // H43 is shared with HMC5883. Do not guess from an ACK, the ID, or
      // the presence of a separate accelerometer. Explicit selection wins.
      if(_model.config.magDev == MAG_LSM303DLHC)
      {
#if defined(ESPFC_I2C_0)
        if((_model.config.magBus == BUS_AUTO || _model.config.magBus == BUS_I2C)
            && _model.config.pin[PIN_I2C_0_SDA] != -1 && _model.config.pin[PIN_I2C_0_SCL] != -1
            && detectDevice(lsm303dlhcMag, i2cBus))
        {
          _model.state.magDev = &lsm303dlhcMag;
          _model.state.magPresent = true;
          _model.state.magRate = lsm303dlhcMag.getRate();
        }
#endif
        return;
      }

      Device::MagDevice * detectedMag  = nullptr;
#if defined(ESPFC_I2C_0)
      if(_model.config.pin[PIN_I2C_0_SDA] != -1 && _model.config.pin[PIN_I2C_0_SCL] != -1)
      {
        if(!detectedMag && detectDevice(ak8963, i2cBus)) detectedMag = &ak8963;
        if(!detectedMag && detectDevice(hmc5883l, i2cBus)) detectedMag = &hmc5883l;
        if(!detectedMag && detectDevice(qmc5883l, i2cBus)) detectedMag = &qmc5883l;
      }
#endif
      if(gyroSlaveBus.getBus())
      {
        if(!detectedMag && detectDevice(ak8963, gyroSlaveBus)) detectedMag = &ak8963;
        if(!detectedMag && detectDevice(hmc5883l, gyroSlaveBus)) detectedMag = &hmc5883l;
        if(!detectedMag && detectDevice(qmc5883l, gyroSlaveBus)) detectedMag = &qmc5883l;
        
      }
      _model.state.magDev = detectedMag;
      _model.state.magPresent = (bool)detectedMag;
      _model.state.magRate = detectedMag ? detectedMag->getRate() : 0;
    }

    void detectBaro()
    {
      if(_model.config.baroDev == BARO_NONE)
      {
        _model.logger.info().logln(F("BARO DISABLED: baro_dev NONE"));
        return;
      }

      Device::BaroDevice * detectedBaro = nullptr;
#if defined(ESPFC_SPI_0)
      if(_model.config.pin[PIN_SPI_CS1] != -1)
      {
        digitalWrite(_model.config.pin[PIN_SPI_CS1], HIGH);
        pinMode(_model.config.pin[PIN_SPI_CS1], OUTPUT);
        if(!detectedBaro && detectDevice(bmp280, spiBus, _model.config.pin[PIN_SPI_CS1])) detectedBaro = &bmp280;
        if(!detectedBaro && detectDevice(bmp085, spiBus, _model.config.pin[PIN_SPI_CS1])) detectedBaro = &bmp085;
        if(!detectedBaro && detectDevice(spl06, spiBus, _model.config.pin[PIN_SPI_CS1])) detectedBaro = &spl06;
      }
#endif
#if defined(ESPFC_I2C_0)
      if(_model.config.pin[PIN_I2C_0_SDA] != -1 && _model.config.pin[PIN_I2C_0_SCL] != -1)
      {
        if(!detectedBaro && detectDevice(bmp280, i2cBus)) detectedBaro = &bmp280;
        if(!detectedBaro)
        {
          uint8_t id = 0;
          const int count = i2cBus.readByte(BMP085_DEFAULT_ADDRESS, BMP085_WHOAMI_REG, &id);
          _model.logger.info().log(F("BMP180 ID bytes/value (expected 1/85)")).log(count).logln(id);
          if(detectDevice(bmp085, i2cBus)) detectedBaro = &bmp085;
        }
        if(!detectedBaro && detectDevice(spl06, i2cBus)) detectedBaro = &spl06;
      }
#endif
      if(gyroSlaveBus.getBus())
      {
        if(!detectedBaro && detectDevice(bmp280, gyroSlaveBus)) detectedBaro = &bmp280;
        if(!detectedBaro && detectDevice(bmp085, gyroSlaveBus)) detectedBaro = &bmp085;
        if(!detectedBaro && detectDevice(spl06, gyroSlaveBus)) detectedBaro = &spl06;
      }

      _model.state.baroDev = detectedBaro;
      _model.state.baroPresent = (bool)detectedBaro;
    }

#if defined(ESPFC_SPI_0)
    template<typename Dev>
    bool detectDevice(Dev& dev, Device::BusSPI& bus, int cs)
    {
      typename Dev::DeviceType type = dev.getType();
      bool status = dev.begin(&bus, cs);
      _model.logger.info().log(F("SPI DETECT")).log(FPSTR(Dev::getName(type))).logln(status ? "Y" : "");
      return status;
    }
#endif

#if defined(ESPFC_I2C_0)
    template<typename Dev>
    bool detectDevice(Dev& dev, Device::BusI2C& bus)
    {
      typename Dev::DeviceType type = dev.getType();
      bool status = dev.begin(&bus);
      _model.logger.info().log(F("I2C DETECT")).log(FPSTR(Dev::getName(type))).logln(status ? "Y" : "");
      return status;
    }
#endif

    template<typename Dev>
    bool detectDevice(Dev& dev, Device::BusSlave& bus)
    {
      typename Dev::DeviceType type = dev.getType();
      bool status = dev.begin(&bus);
      _model.logger.info().log(F("SLV DETECT")).log(FPSTR(Dev::getName(type))).logln(status ? "Y" : "");
      return status;
    }

    int update()
    {
      return 1;
    }

    static void restart(const Model& model)
    {
      if(model.state.escMotor) model.state.escMotor->end();
      if(model.state.escServo) model.state.escServo->end();
#ifdef ESPFC_SERIAL_SOFT_0_WIFI
      WiFi.disconnect();
      WiFi.softAPdisconnect();
#endif
      delay(100);
      targetReset();
    }

  private:
    Model& _model;
};

}

#endif
