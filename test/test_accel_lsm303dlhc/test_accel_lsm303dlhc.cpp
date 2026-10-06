#include <unity.h>
#include <ArduinoFake.h>
#include "Model.h"
#include "Hardware.h"
#include "Sensor/AccelSensor.h"
#include "Fusion.h"
#include "Device/AccelLSM303DLHC.h"
#include <cstring>

using namespace Espfc;
using namespace Espfc::Device;
using namespace fakeit;

class AccelBus: public BusDevice
{
  public:
    BusType type = BUS_I2C;
    uint8_t ready=8;
    uint8_t ids[3] = {0x48, 0x34, 0x33};
    uint8_t regs[256] = {};
    uint8_t sample[6] = {};
    int accelLength = 1;
    int idLength = 1;
    int sampleLength = 6;
    int failReg = -1;
    bool corruptReadback = false;
    int writes = 0;
    int reads = 0;
    BusType getType() const override { return type; }

    int8_t read(uint8_t addr, uint8_t reg, uint8_t length, uint8_t * data) override
    {
      ++reads;
      TEST_ASSERT_EQUAL(1, length);
      if(addr == 0x1E)
      {
        TEST_ASSERT_TRUE(reg >= 0x0A && reg <= 0x0C);
        *data = ids[reg - 0x0A];
        return idLength;
      }
      TEST_ASSERT_EQUAL_HEX8(0x19, addr);
      if(reg==0x27){*data=ready;return accelLength;}
      TEST_ASSERT_TRUE(reg == 0x20 || reg == 0x23);
      *data = corruptReadback && writes ? 0 : regs[reg];
      return accelLength;
    }
    bool write(uint8_t addr, uint8_t reg, uint8_t length, const uint8_t * data) override
    {
      TEST_ASSERT_EQUAL_HEX8(0x19, addr); // no writes to gyro, magnetometer or barometer
      TEST_ASSERT_EQUAL(1, length);
      ++writes;
      if(reg == failReg) return false;
      regs[reg] = *data;
      return true;
    }
    int8_t readFast(uint8_t addr, uint8_t reg, uint8_t length, uint8_t * data) override
    {
      TEST_ASSERT_EQUAL_HEX8(0x19, addr);
      TEST_ASSERT_EQUAL_HEX8(0xA8, reg);
      TEST_ASSERT_EQUAL(6, length);
      if(sampleLength > 0) std::memcpy(data, sample, sampleLength);
      return sampleLength;
    }
    void setSample(int16_t x, int16_t y, int16_t z)
    {
      const int16_t values[] = {x, y, z};
      for(int i = 0; i < 3; ++i)
      {
        uint16_t packed = static_cast<uint16_t>(values[i]) << 4;
        sample[2 * i] = packed & 0xFF;
        sample[2 * i + 1] = packed >> 8;
      }
    }
};

static Model model; // zero-initialize legacy state/storage bookkeeping

void setUp()
{
  ArduinoFakeReset();
  When(Method(ArduinoFake(), delay)).AlwaysReturn();
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);
  model.initialize();
}
void tearDown() {}

void test_detection_and_configuration()
{
  AccelBus bus;
  AccelLSM303DLHC accel;
  TEST_ASSERT_EQUAL(1, accel.begin(&bus));
  TEST_ASSERT_EQUAL_HEX8(0x77, bus.regs[0x20]);
  TEST_ASSERT_EQUAL_HEX8(0x88, bus.regs[0x23]);
  for(int reg: {0x21, 0x22, 0x24, 0x25, 0x2E}) TEST_ASSERT_EQUAL(0, bus.regs[reg]);
  TEST_ASSERT_EQUAL(400, accel.getAccelRate());
  TEST_ASSERT_EQUAL_STRING("LSM303DLHC", AccelDevice::getName(accel.getAccelType()));
  TEST_ASSERT_FLOAT_WITHIN(0.000001f, 0.001f, accel.getAccelScale());
}

void test_detection_rejects_missing_or_wrong_devices()
{
  AccelLSM303DLHC accel;
  for(int i = 0; i < 3; ++i)
  {
    AccelBus bus;
    bus.ids[i] ^= 1;
    TEST_ASSERT_EQUAL(0, accel.begin(&bus));
    TEST_ASSERT_EQUAL(0, bus.writes);
  }
  for(int length: {-1, 0})
  {
    AccelBus bus;
    bus.accelLength = length;
    TEST_ASSERT_EQUAL(0, accel.begin(&bus));
    TEST_ASSERT_EQUAL(0, bus.writes);
    bus.accelLength = 1;
    bus.idLength = length;
    TEST_ASSERT_EQUAL(0, accel.begin(&bus));
    TEST_ASSERT_EQUAL(0, bus.writes);
  }
  AccelBus bus;
  bus.type = BUS_SPI;
  TEST_ASSERT_EQUAL(0, accel.begin(&bus));
  TEST_ASSERT_EQUAL(0, accel.begin(nullptr));
  TEST_ASSERT_EQUAL(0, accel.begin(&bus, 0x18));
  TEST_ASSERT_EQUAL(0, bus.reads);
}

void test_init_write_and_readback_failures()
{
  for(int reg: {0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x2E})
  {
    AccelBus bus;
    AccelLSM303DLHC accel;
    bus.failReg = reg;
    TEST_ASSERT_EQUAL(0, accel.begin(&bus));
  }
  AccelBus bus;
  AccelLSM303DLHC accel;
  bus.corruptReadback = true;
  TEST_ASSERT_EQUAL(0, accel.begin(&bus));
}

void test_signed_12_bit_raw_and_short_reads()
{
  AccelBus bus;
  AccelLSM303DLHC accel;
  TEST_ASSERT_EQUAL(1, accel.begin(&bus));
  VectorInt16 raw;
  bus.setSample(1000, -1000, -1);
  bus.sample[4] |= 0x0F; // unused low bits must not leak into the reading
  TEST_ASSERT_EQUAL(1, accel.readAccel(raw));
  TEST_ASSERT_EQUAL(1000, raw.x);
  TEST_ASSERT_EQUAL(-1000, raw.y);
  TEST_ASSERT_EQUAL(-1, raw.z);
  bus.setSample(-2048, 2047, 0);
  TEST_ASSERT_EQUAL(1, accel.readAccel(raw));
  TEST_ASSERT_EQUAL(-2048, raw.x);
  TEST_ASSERT_EQUAL(2047, raw.y);
  TEST_ASSERT_EQUAL(0, raw.z);
  for(int length = -1; length < 6; ++length)
  {
    bus.sampleLength = length;
    raw = VectorInt16(1, 2, 3);
    TEST_ASSERT_EQUAL(0, accel.readAccel(raw));
    TEST_ASSERT_EQUAL(1, raw.x);
    TEST_ASSERT_EQUAL(2, raw.y);
    TEST_ASSERT_EQUAL(3, raw.z);
  }
}

void test_integrated_provider_and_none()
{
  GyroBMI160 gyro;
  model.state.gyroDev = &gyro;
  Hardware hardware(model);
  hardware.detectAccel();
  TEST_ASSERT_TRUE(model.state.accelPresent);
  TEST_ASSERT_EQUAL_PTR(static_cast<AccelDevice*>(&gyro), model.state.accelDev);
  TEST_ASSERT_EQUAL(ACCEL_BMI160, model.state.accelDev->getAccelType());
  TEST_ASSERT_FLOAT_WITHIN(0.000001f, 16.f / 32768.f, model.state.accelDev->getAccelScale());
  model.config.accelDev = ACCEL_NONE;
  hardware.detectAccel();
  TEST_ASSERT_FALSE(model.accelActive());
  TEST_ASSERT_NULL(model.state.accelDev);
  GyroL3G4200D gyroOnly;
  model.state.gyroDev = &gyroOnly;
  model.config.accelDev = ACCEL_AUTO;
  hardware.detectAccel(); // native target has no I2C: absence must stay absent
  TEST_ASSERT_FALSE(model.accelActive());
  TEST_ASSERT_NULL(model.state.accelDev);
}

void prepareSensor(AccelBus& bus, AccelLSM303DLHC& accel, GyroL3G4200D& gyro)
{
  TEST_ASSERT_EQUAL(1, accel.begin(&bus));
  gyro.setBus(&bus, 0x69);
  model.state.gyroDev = &gyro;
  model.state.gyroPresent = true;
  model.state.gyroClock = 800;
  model.state.accelDev = &accel;
  model.state.accelPresent = true;
  model.config.accelDev = ACCEL_LSM303DLHC;
  model.config.accelFilter = FilterConfig(FILTER_NONE, 0);
  model.begin();
  TEST_ASSERT_EQUAL(400, model.state.accelTimer.rate);
  TEST_ASSERT_EQUAL(2500, model.state.accelTimer.interval);
  TEST_ASSERT_NOT_EQUAL(model.state.gyroDev, model.state.accelDev);
}

void test_pipeline_scaling_alignment_and_read_failure()
{
  AccelBus bus;
  AccelLSM303DLHC accel;
  GyroL3G4200D gyro;
  prepareSensor(bus, accel, gyro);
  Sensor::AccelSensor sensor(model);
  TEST_ASSERT_EQUAL(1, sensor.begin());
  bus.setSample(0, 0, 1000);
  for(int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL(1, sensor.update());
  TEST_ASSERT_FLOAT_WITHIN(0.001f, ACCEL_G, model.state.accel.getMagnitude());
  bus.setSample(1000, 0, 0);
  model.config.gyroAlign = ALIGN_CW90_DEG;
  for(int i = 0; i < 4; ++i) sensor.update();
  TEST_ASSERT_FLOAT_WITHIN(0.001f, -ACCEL_G, model.state.accel.y);
  model.config.accelAlign = ALIGN_CW0_DEG;
  for(int i = 0; i < 4; ++i) sensor.update();
  TEST_ASSERT_FLOAT_WITHIN(0.001f, ACCEL_G, model.state.accel.x);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0, model.state.accel.y);
  bus.sampleLength = 2;
  TEST_ASSERT_EQUAL(0, sensor.update());
  TEST_ASSERT_EQUAL(1000, model.state.accelRaw.x);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, ACCEL_G, model.state.accel.x);
}

void test_existing_fusion_receives_external_accel()
{
  for(int mode: {FUSION_MAHONY, FUSION_MADGWICK})
  {
    AccelBus bus;
    AccelLSM303DLHC accel;
    GyroL3G4200D gyro;
    prepareSensor(bus, accel, gyro);
    model.config.fusion.mode = mode;
    model.config.accelAlign = ALIGN_CW0_DEG;
    Sensor::AccelSensor sensor(model);
    sensor.begin();
    Fusion fusion(model);
    fusion.begin();
    // Stationary 30 degree roll, then pitch; real driver -> sensor -> AHRS.
    bus.setSample(0, 500, 866);
    for(int i = 0; i < 4000; ++i) { sensor.update(); fusion.update(); }
    TEST_ASSERT_FLOAT_WITHIN(0.06f, Math::pi() / 6, model.state.angle.x);
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 0, model.state.angle.y);
    bus.setSample(-500, 0, 866);
    for(int i = 0; i < 4000; ++i) { sensor.update(); fusion.update(); }
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 0, model.state.angle.x);
    TEST_ASSERT_FLOAT_WITHIN(0.06f, Math::pi() / 6, model.state.angle.y);
  }
}

// Exercise actual Fusion/AHRS with a known angular velocity and acquisition clock.
static uint32_t fusionNow;
void test_fusion_elapsed_samples_and_recovery()
{
  When(Method(ArduinoFake(), micros)).AlwaysDo([](){ return (unsigned long)fusionNow; });
  for(int mode: {FUSION_MAHONY, FUSION_MADGWICK})
  {
    AccelBus bus;
    AccelLSM303DLHC accel;
    GyroL3G4200D gyro;
    prepareSensor(bus, accel, gyro);
    model.config.fusion.mode = mode;
    model.config.fusion.gain = 0;
    model.config.fusion.gainI = 0;
    model.state.accel = VectorFloat(0.01f, 0, ACCEL_G);
    model.state.gyroImu = VectorFloat(0, 0, 1);
    model.sensorHealth.monitoring = true;
    model.sensorHealth.gyro.enabled = true;
    model.sensorHealth.accel.enabled = true;
    fusionNow = UINT32_MAX - 10000u;
    auto publish = [&](){
      model.sensorHealth.accel.result(1, fusionNow);
      model.sensorHealth.gyro.result(1, fusionNow);
    };
    Fusion fusion(model);
    fusion.begin();
    publish();
    TEST_ASSERT_EQUAL(1, fusion.update());
    float expected = 0.0025f; // first observation: nominal interval
    for(int i = 0; i < 200; ++i)
    {
      const uint32_t dt = (i & 1) ? 7000 : 3000;
      fusionNow += dt; // crosses uint32_t rollover
      publish();
      TEST_ASSERT_EQUAL(1, fusion.update());
      expected += dt * 1e-6f;
      TEST_ASSERT_FLOAT_WITHIN(0.003f, expected, model.state.angle.z);
      const float yaw = model.state.angle.z;
      TEST_ASSERT_EQUAL(0, fusion.update());
      TEST_ASSERT_EQUAL_FLOAT(yaw, model.state.angle.z);
    }
    // Nominal timing still integrates at the same rate.
    for(int i = 0; i < 20; ++i)
    {
      fusionNow += 2500;
      publish();
      TEST_ASSERT_EQUAL(1, fusion.update());
      expected += 0.0025f;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.003f, expected, model.state.angle.z);
    // An unobserved long gap falls back to nominal, not extrapolation.
    fusionNow += 100000;
    publish();
    TEST_ASSERT_EQUAL(1, fusion.update());
    expected += 0.0025f;
    TEST_ASSERT_FLOAT_WITHIN(0.003f, expected, model.state.angle.z);
    // A rejected stale gyro unprimes the clock but does not reuse the accel.
    fusionNow += 30000;
    const float yaw = model.state.angle.z;
    TEST_ASSERT_EQUAL(0, fusion.update());
    TEST_ASSERT_EQUAL_FLOAT(yaw, model.state.angle.z);
    model.sensorHealth.gyro.result(1, fusionNow);
    TEST_ASSERT_EQUAL(0, fusion.update());
    publish();
    TEST_ASSERT_EQUAL(1, fusion.update());
    expected += 0.0025f;
    TEST_ASSERT_FLOAT_WITHIN(0.003f, expected, model.state.angle.z);
    fusionNow += 6000;
    publish();
    TEST_ASSERT_EQUAL(1, fusion.update());
    expected += 0.006f;
    TEST_ASSERT_FLOAT_WITHIN(0.003f, expected, model.state.angle.z);
    // Same timestamp with a new sequence also uses nominal fallback.
    publish();
    TEST_ASSERT_EQUAL(1, fusion.update());
    expected += 0.0025f;
    TEST_ASSERT_FLOAT_WITHIN(0.003f, expected, model.state.angle.z);
    model.sensorHealth.monitoring = false;
  }
}

int main()
{
  model.logger.begin();
  UNITY_BEGIN();
  RUN_TEST(test_detection_and_configuration);
  RUN_TEST(test_detection_rejects_missing_or_wrong_devices);
  RUN_TEST(test_init_write_and_readback_failures);
  RUN_TEST(test_signed_12_bit_raw_and_short_reads);
  RUN_TEST(test_integrated_provider_and_none);
  RUN_TEST(test_pipeline_scaling_alignment_and_read_failure);
  RUN_TEST(test_existing_fusion_receives_external_accel);
  RUN_TEST(test_fusion_elapsed_samples_and_recovery);
  return UNITY_END();
}
