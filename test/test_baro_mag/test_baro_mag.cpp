#include <unity.h>
#include <ArduinoFake.h>
#include "Device/BaroBMP085.h"
#include "Device/MagLSM303DLHC.h"
#include "Device/MagHMC5338L.h"
#include "Device/BaroBMP280.h"
#include "Device/BaroSPL06.h"
#include "Model.h"
#include "Sensor/BaroSensor.h"
#include <cstring>
#include <cmath>

using namespace Espfc;
using namespace Espfc::Device;
using namespace fakeit;

static uint32_t nowUs;
static Model model;

class SensorBus: public BusDevice
{
  public:
    BusType type = BUS_I2C;
    uint8_t regs[256] = {};
    int shortReg = -1;
    int shortLength = 0;
    int failWrite = -1;
    int writes = 0;
    bool badReadback = false;
    BusType getType() const override { return type; }
    int8_t read(uint8_t addr, uint8_t reg, uint8_t len, uint8_t * data) override
    {
      TEST_ASSERT_TRUE(addr == 0x77 || addr == 0x1E);
      if(reg == shortReg) return shortLength;
      std::memcpy(data, regs + reg, len);
      if(badReadback && writes && reg < 3) data[0] ^= 0x01;
      return len;
    }
    int8_t readFast(uint8_t addr, uint8_t reg, uint8_t len, uint8_t * data) override
    {
      return read(addr, reg, len, data);
    }
    bool write(uint8_t addr, uint8_t reg, uint8_t len, const uint8_t * data) override
    {
      TEST_ASSERT_TRUE(addr == 0x77 || addr == 0x1E);
      ++writes;
      if(reg == failWrite) return false;
      std::memcpy(regs + reg, data, len);
      return true;
    }
    void word(uint8_t reg, int value)
    {
      const uint16_t raw = static_cast<uint16_t>(value);
      regs[reg] = raw >> 8;
      regs[reg + 1] = raw & 0xff;
    }
    void bmp()
    {
      regs[0xD0] = 0x55;
      // Bosch datasheet reference calibration, including signed coefficients.
      const int cal[] = {408, -72, -14383, 32741, 32757, 23153, 6190, 4, -32768, -8711, 2868};
      for(int i = 0; i < 11; ++i) word(0xAA + 2 * i, cal[i]);
    }
    void mag()
    {
      regs[0x0A] = 'H'; regs[0x0B] = '4'; regs[0x0C] = '3';
    }
};

class ReferenceBMP: public BaroBMP085
{
  public:
    void pressureOSS0() { _mode = BMP085_MEASURE_P0; }
};

void setUp()
{
  ArduinoFakeReset();
  When(Method(ArduinoFake(), delay)).AlwaysReturn();
  nowUs = 0;
  When(Method(ArduinoFake(), micros)).AlwaysDo([]() { return static_cast<unsigned long>(nowUs); });
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  model.initialize();
}
void tearDown() {}

void test_bmp_reference_compensation()
{
  SensorBus bus; bus.bmp();
  ReferenceBMP bmp;
  TEST_ASSERT_EQUAL(1, bmp.begin(&bus));
  bmp.setMode(BARO_MODE_TEMP);
  bus.word(0xF6, 27898);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.f, bmp.readTemperature());
  TEST_ASSERT_EQUAL(27898, bmp.getRawTemperature());
  TEST_ASSERT_EQUAL(2400, bmp.getFineTemperature());
  bmp.setMode(BARO_MODE_PRESS);
  TEST_ASSERT_EQUAL_HEX8(0xF4, bus.regs[0xF4]);
  TEST_ASSERT_EQUAL(3, bus.regs[0xF4] >> 6);
  TEST_ASSERT_EQUAL(25550, bmp.getDelay(BARO_MODE_PRESS));
  TEST_ASSERT_EQUAL(4550, bmp.getDelay(BARO_MODE_TEMP));
  // Reference UP is for OSS=0. At OSS=3 the same packed bytes yield
  // UP=190744; Bosch's integer equations give 69963 Pa.
  const uint32_t packed = 23843u << 8;
  bus.regs[0xF6] = packed >> 16;
  bus.regs[0xF7] = (packed >> 8) & 0xFF;
  bus.regs[0xF8] = packed & 0xFF;
  TEST_ASSERT_FLOAT_WITHIN(1.f, 69963.f, bmp.readPressure());
  // Exercise all three extra pressure bits, plus ignored low XLSB bits.
  // 0x5D23FF >> 5 = 190751; independent Bosch-equation result: 69966 Pa.
  bus.regs[0xF8] = 0xFF;
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 69966.f, bmp.readPressure());
  TEST_ASSERT_EQUAL(190751, bmp.getRawPressure());
  bus.regs[0xF8] = 0;
  bmp.pressureOSS0();
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 69964.f, bmp.readPressure());
}

void test_bmp_probe_and_calibration_failures()
{
  for(int reg: {0xD0, 0xAA})
  {
    SensorBus bus; bus.bmp(); bus.shortReg = reg;
    BaroBMP085 bmp;
    TEST_ASSERT_EQUAL(0, bmp.begin(&bus));
  }
  SensorBus bus; bus.bmp();
  BaroBMP085 bmp;
  bus.regs[0xD0] = 0x58;
  TEST_ASSERT_EQUAL(0, bmp.begin(&bus));
  TEST_ASSERT_EQUAL(0, bus.writes);
  bus.bmp(); bus.failWrite = 0xE0;
  TEST_ASSERT_EQUAL(0, bmp.begin(&bus));
  bus.failWrite = -1; bus.word(0xB0, 0);
  TEST_ASSERT_EQUAL(0, bmp.begin(&bus));
  bus.type = BUS_SPI;
  TEST_ASSERT_EQUAL(0, bmp.begin(&bus));
}

void test_bmp_invalid_measurements()
{
  SensorBus bus; bus.bmp();
  BaroBMP085 bmp;
  TEST_ASSERT_EQUAL(1, bmp.begin(&bus));
  TEST_ASSERT_TRUE(std::isnan(bmp.readPressure()));
  bmp.setMode(BARO_MODE_TEMP); bus.word(0xF6, 27898);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.f, bmp.readTemperature());
  bmp.setMode(BARO_MODE_PRESS);
  bus.shortReg = 0xF6;
  for(int len: {-1, 0, 1, 2})
  {
    bus.shortLength = len;
    TEST_ASSERT_TRUE(std::isnan(bmp.readPressure()));
  }
  bus.shortReg = -1; bus.word(0xF6, 0); bus.regs[0xF8] = 0;
  TEST_ASSERT_TRUE(std::isnan(bmp.readPressure()));
  bus.shortReg = 0xF6; bus.shortLength = 0;
  TEST_ASSERT_TRUE(std::isnan(bmp.readTemperature()));
  TEST_ASSERT_TRUE(std::isnan(bmp.readPressure()));
  bus.shortReg = -1; bus.failWrite = 0xF4;
  bmp.setMode(BARO_MODE_TEMP);
  TEST_ASSERT_TRUE(std::isnan(bmp.readTemperature()));
}

class ConvertingBMPBus: public SensorBus
{
  public:
    unsigned pressureReads = 0;
    unsigned temperatureReads = 0;
    bool failPressure = false;
    int8_t read(uint8_t addr, uint8_t reg, uint8_t len, uint8_t * data) override
    {
      if(reg == 0xF6)
      {
        if(regs[0xF4] == 0x2E)
        {
          ++temperatureReads;
          word(0xF6, 27898);
        }
        else
        {
          ++pressureReads;
          if(failPressure) return -1;
          regs[0xF6] = 0x5D; regs[0xF7] = 0x23; regs[0xF8] = 0xE0;
        }
      }
      return SensorBus::read(addr, reg, len, data);
    }
};

void prepareBaro(BaroDevice& baro)
{
  model.config.baroDev = baro.getType();
  model.state.baroDev = &baro;
  model.state.baroPresent = true;
  model.state.gyroTimer.setRate(800);
  model.config.baroFilter = FilterConfig(FILTER_PT1, 3);
}

void checkConversionDeadlines(uint32_t start)
{
  ConvertingBMPBus bus; bus.bmp();
  BaroBMP085 bmp;
  TEST_ASSERT_EQUAL(1, bmp.begin(&bus));
  prepareBaro(bmp);
  nowUs = start;
  Sensor::BaroSensor sensor(model);
  TEST_ASSERT_EQUAL(1, sensor.begin());
  TEST_ASSERT_EQUAL(0, sensor.update()); // starts temperature
  nowUs = start + 4549u;
  TEST_ASSERT_EQUAL(0, sensor.update());
  TEST_ASSERT_EQUAL(0, bus.temperatureReads);
  nowUs = start + 4550u;
  TEST_ASSERT_EQUAL(1, sensor.update()); // starts OSS=3 pressure
  TEST_ASSERT_EQUAL_HEX8(0xF4, bus.regs[0xF4]);
  nowUs = start + 4550u + 25549u;
  TEST_ASSERT_EQUAL(0, sensor.update());
  TEST_ASSERT_EQUAL(0, bus.pressureReads);
  nowUs = start + 4550u + 25550u;
  TEST_ASSERT_EQUAL(1, sensor.update());
  TEST_ASSERT_EQUAL(1, bus.pressureReads);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 69966.f, model.state.baroPressureRaw);
  TEST_ASSERT_TRUE(std::isfinite(model.state.baroAltitude));
  TEST_ASSERT_EQUAL(FILTER_PT1, model.config.baroFilter.type);
  TEST_ASSERT_EQUAL(3, model.config.baroFilter.freq);
  // Only the driver's initialization delay is allowed, never conversion waits.
  Verify(Method(ArduinoFake(), delay)).Once();
}

void test_bmp_nonblocking_conversion_deadlines()
{
  checkConversionDeadlines(0);
}

void test_bmp_conversion_across_clock_rollover()
{
  checkConversionDeadlines(0xFFFFD000u);
}

void test_baro_measured_rate_and_failed_samples()
{
  ConvertingBMPBus bus; bus.bmp();
  BaroBMP085 bmp;
  TEST_ASSERT_EQUAL(1, bmp.begin(&bus));
  prepareBaro(bmp);
  Sensor::BaroSensor sensor(model);
  TEST_ASSERT_EQUAL(1, sensor.begin());
  TEST_ASSERT_EQUAL(0, model.state.baroRate); // no measured window yet
  for(nowUs = 0; nowUs <= 1000000u; nowUs += 1250u) sensor.update();
  TEST_ASSERT_EQUAL(32, bus.pressureReads);
  TEST_ASSERT_EQUAL(32, model.state.baroRate);
  // Model a busier scheduler: fewer opportunities must reduce reported rate.
  const unsigned previous = bus.pressureReads;
  for(nowUs = 1005000u; nowUs <= 2000000u; nowUs += 5000u) sensor.update();
  TEST_ASSERT_EQUAL(bus.pressureReads - previous, model.state.baroRate);
  TEST_ASSERT_TRUE(model.state.baroRate < 32);
  const float pressure = model.state.baroPressure;
  const float altitude = model.state.baroAltitude;
  const auto heightSnapshot = model.motionHeight;
  TEST_ASSERT_EQUAL_FLOAT(altitude, heightSnapshot.meters);
  TEST_ASSERT_TRUE(heightSnapshot.timestampUs > 0);
  bus.failPressure = true;
  for(nowUs = 2001250u; nowUs <= 4000000u; nowUs += 1250u) sensor.update();
  TEST_ASSERT_EQUAL(0, model.state.baroRate);
  TEST_ASSERT_EQUAL_FLOAT(pressure, model.state.baroPressure);
  TEST_ASSERT_EQUAL_FLOAT(altitude, model.state.baroAltitude);
  TEST_ASSERT_EQUAL(heightSnapshot.timestampUs, model.motionHeight.timestampUs);
  TEST_ASSERT_EQUAL_FLOAT(heightSnapshot.meters, model.motionHeight.meters);
}

template<typename Driver>
class ContinuousBaro: public Driver
{
  public:
    int pressureReads = 0;
    void setMode(BaroDeviceMode) override {}
    float readTemperature() override { return 20.f; }
    float readPressure() override { ++pressureReads; return 100000.f; }
};

template<typename Driver>
void checkContinuousBarometer()
{
  ContinuousBaro<Driver> baro;
  TEST_ASSERT_EQUAL(0, baro.getDelay(BARO_MODE_TEMP));
  TEST_ASSERT_EQUAL(11500, baro.getDelay(BARO_MODE_PRESS));
  prepareBaro(baro);
  nowUs = 0;
  Sensor::BaroSensor sensor(model);
  TEST_ASSERT_EQUAL(1, sensor.begin());
  sensor.update(); // start temp
  sensor.update(); // zero temp delay, start pressure interval
  nowUs = 11499;
  TEST_ASSERT_EQUAL(0, sensor.update());
  TEST_ASSERT_EQUAL(0, baro.pressureReads);
  nowUs = 11500;
  TEST_ASSERT_EQUAL(1, sensor.update());
  TEST_ASSERT_EQUAL(1, baro.pressureReads);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 100000.f, model.state.baroPressureRaw);
}

void test_other_barometer_scheduler_delays_unchanged()
{
  checkContinuousBarometer<BaroBMP280>();
  checkContinuousBarometer<BaroSPL06>();
}

class AltitudeBaro: public BaroBMP085
{
  public:
    float pressure = 101325.f;
    void setMode(BaroDeviceMode) override {}
    float readTemperature() override { return 20.f; }
    float readPressure() override { return pressure; }
};

void runBaroFor(Sensor::BaroSensor& sensor, uint32_t duration)
{
  const uint32_t end = nowUs + duration;
  while(nowUs < end)
  {
    sensor.update();
    nowUs += 1250;
  }
}

void test_altitude_constant_height_holds_and_return()
{
  AltitudeBaro baro;
  prepareBaro(baro);
  model.config.baroFilter = FilterConfig(FILTER_BIQUAD, 3);
  Sensor::BaroSensor sensor(model);
  TEST_ASSERT_EQUAL(1, sensor.begin());
  runBaroFor(sensor, 10000000);
  TEST_ASSERT_EQUAL(0, model.state.baroAltitudeBiasSamples);
  const float baseline = model.state.baroAltitudeBias;
  TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.f, model.state.baroAltitude);
  for(float height: {0.5f, 1.f, 0.5f, 0.f, -0.5f, 0.f})
  {
    // Double precision inverse gives an independent pressure input for h meters.
    baro.pressure = 101325.0 * std::pow(1.0 - height / 44330.0, 1.0 / 0.1903);
    runBaroFor(sensor, 2000000);
    const float settled = model.state.baroAltitude;
    TEST_ASSERT_FLOAT_WITHIN(0.03f, height, settled);
    for(int second = 0; second < 60; ++second)
    {
      runBaroFor(sensor, 1000000);
      TEST_ASSERT_EQUAL_FLOAT(baseline, model.state.baroAltitudeBias);
      TEST_ASSERT_FLOAT_WITHIN(0.005f, settled, model.state.baroAltitude);
      TEST_ASSERT_INT_WITHIN(3, static_cast<int>(height * 100), lrintf(model.state.baroAltitude * 100.f));
    }
  }
}

void test_altitude_baseline_only_changes_during_startup()
{
  AltitudeBaro baro;
  prepareBaro(baro);
  model.config.baroFilter = FilterConfig(FILTER_BIQUAD, 3);
  Sensor::BaroSensor sensor(model);
  TEST_ASSERT_EQUAL(1, sensor.begin());
  runBaroFor(sensor, 1000000);
  TEST_ASSERT_TRUE(model.state.baroAltitudeBiasSamples > 0);
  const float previous = model.state.baroAltitudeBias;
  baro.pressure = 101325.0 * std::pow(1.0 - 1.0 / 44330.0, 1.0 / 0.1903);
  runBaroFor(sensor, 1000000);
  TEST_ASSERT_NOT_EQUAL(previous, model.state.baroAltitudeBias);
  runBaroFor(sensor, 10000000);
  const float baseline = model.state.baroAltitudeBias;
  TEST_ASSERT_EQUAL(0, model.state.baroAltitudeBiasSamples);
  runBaroFor(sensor, 10000000);
  TEST_ASSERT_EQUAL_FLOAT(baseline, model.state.baroAltitudeBias);
}

void test_mag_configuration_and_shared_identity()
{
  SensorBus bus; bus.mag();
  MagLSM303DLHC mag;
  TEST_ASSERT_EQUAL(1, mag.begin(&bus));
  TEST_ASSERT_EQUAL_HEX8(0x14, bus.regs[0]);
  TEST_ASSERT_EQUAL_HEX8(0x20, bus.regs[1]);
  TEST_ASSERT_EQUAL_HEX8(0x00, bus.regs[2]);
  TEST_ASSERT_EQUAL(30, mag.getRate());
  TEST_ASSERT_EQUAL(MAG_LSM303DLHC, mag.getType());
  TEST_ASSERT_EQUAL_STRING("LSM303DLHC", MagDevice::getName(mag.getType()));
  // Demonstrates why AUTO cannot claim a unique LSM303DLHC identification.
  MagHMC5338L hmc;
  TEST_ASSERT_EQUAL(1, hmc.begin(&bus));
}

void test_mag_axis_order_and_scaling()
{
  SensorBus bus; bus.mag();
  MagLSM303DLHC mag;
  TEST_ASSERT_EQUAL(1, mag.begin(&bus));
  bus.word(3, 1100); bus.word(5, -980); bus.word(7, -550);
  VectorInt16 v;
  TEST_ASSERT_EQUAL(1, mag.readMag(v));
  TEST_ASSERT_EQUAL(1100, v.x);
  TEST_ASSERT_EQUAL(-550, v.y);
  TEST_ASSERT_EQUAL(-980, v.z);
  const VectorFloat g = mag.convert(v);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.f, g.x);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, -0.5f, g.y);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, -1.f, g.z);
  bus.word(3, -32768); bus.word(5, 32767); bus.word(7, -1);
  TEST_ASSERT_EQUAL(1, mag.readMag(v));
  TEST_ASSERT_EQUAL(-32768, v.x);
  TEST_ASSERT_EQUAL(-1, v.y);
  TEST_ASSERT_EQUAL(32767, v.z);
}

void test_mag_failed_transfers_and_overflow()
{
  for(int reg: {0x0A, 0x0B, 0x0C})
  {
    SensorBus bus; bus.mag(); bus.regs[reg] ^= 1;
    MagLSM303DLHC mag;
    TEST_ASSERT_EQUAL(0, mag.begin(&bus));
    TEST_ASSERT_EQUAL(0, bus.writes);
    bus.mag(); bus.shortReg = reg; bus.shortLength = -1;
    TEST_ASSERT_EQUAL(0, mag.begin(&bus));
    TEST_ASSERT_EQUAL(0, bus.writes);
  }
  for(int reg: {0, 1, 2})
  {
    SensorBus bus; bus.mag(); bus.failWrite = reg;
    MagLSM303DLHC mag;
    TEST_ASSERT_EQUAL(0, mag.begin(&bus));
  }
  SensorBus bus; bus.mag();
  MagLSM303DLHC mag;
  bus.badReadback = true;
  TEST_ASSERT_EQUAL(0, mag.begin(&bus));
  bus.badReadback = false;
  TEST_ASSERT_EQUAL(1, mag.begin(&bus));
  for(int len = -1; len < 6; ++len)
  {
    bus.shortReg = 3; bus.shortLength = len;
    VectorInt16 v(7, 8, 9);
    TEST_ASSERT_EQUAL(0, mag.readMag(v));
    TEST_ASSERT_EQUAL(7, v.x); TEST_ASSERT_EQUAL(8, v.y); TEST_ASSERT_EQUAL(9, v.z);
  }
  bus.shortReg = -1; bus.word(5, -4096);
  VectorInt16 v(7, 8, 9);
  TEST_ASSERT_EQUAL(0, mag.readMag(v));
  TEST_ASSERT_EQUAL(9, v.z);
  bus.type = BUS_SPI;
  TEST_ASSERT_EQUAL(0, mag.begin(&bus));
}

void test_manual_flow_height_preserves_barometer_state()
{
  AltitudeBaro baro; prepareBaro(baro);
  Sensor::BaroSensor sensor(model); sensor.begin();
  runBaroFor(sensor,3000000);
  const float altitude=model.state.baroAltitude, bias=model.state.baroAltitudeBias;
  const auto sample=model.motionHeight;
  model.motion.height=sample;
  TEST_ASSERT_TRUE(model.motion.config.setHeightOverride(0.2f));
  model.motion.tick(nowUs);
  model.motion.resetEstimator();
  TEST_ASSERT_EQUAL_FLOAT(0.2f,model.motion.selectedHeight(nowUs).meters);
  TEST_ASSERT_EQUAL_FLOAT(altitude,model.state.baroAltitude);
  TEST_ASSERT_EQUAL_FLOAT(bias,model.state.baroAltitudeBias);
  TEST_ASSERT_EQUAL_FLOAT(sample.meters,model.motionHeight.meters);
  TEST_ASSERT_EQUAL(sample.timestampUs,model.motionHeight.timestampUs);
  model.motion.config.setHeightOverride(0);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_bmp_reference_compensation);
  RUN_TEST(test_bmp_probe_and_calibration_failures);
  RUN_TEST(test_bmp_invalid_measurements);
  RUN_TEST(test_bmp_nonblocking_conversion_deadlines);
  RUN_TEST(test_bmp_conversion_across_clock_rollover);
  RUN_TEST(test_baro_measured_rate_and_failed_samples);
  RUN_TEST(test_other_barometer_scheduler_delays_unchanged);
  RUN_TEST(test_altitude_constant_height_holds_and_return);
  RUN_TEST(test_altitude_baseline_only_changes_during_startup);
  RUN_TEST(test_mag_configuration_and_shared_identity);
  RUN_TEST(test_mag_axis_order_and_scaling);
  RUN_TEST(test_mag_failed_transfers_and_overflow);
  RUN_TEST(test_manual_flow_height_preserves_barometer_state);
  return UNITY_END();
}
