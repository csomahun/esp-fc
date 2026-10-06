#include <unity.h>
#include <ArduinoFake.h>
#include "Device/GyroL3G4200D.h"
#include "Math/Utils.h"
#include <cstring>

using namespace Espfc;
using namespace Espfc::Device;
using namespace fakeit;

class TestBus: public BusDevice
{
  public:
    BusType type = BUS_I2C;
    uint8_t id = 0xD3,ready=8;
    int8_t idLength = 1;
    int8_t sampleLength = 6;
    int failRegister = -1;
    unsigned writes = 0;
    unsigned reads = 0;
    uint8_t registers[256] = {};
    uint8_t sample[6] = {0x34, 0x12, 0x00, 0x80, 0xFF, 0xFF};

    BusType getType() const override { return type; }
    int8_t read(uint8_t addr, uint8_t reg, uint8_t length, uint8_t * data) override
    {
      ++reads;
      TEST_ASSERT_EQUAL_HEX8(0x69, addr);
      if(reg==0x27){*data=ready;return 1;}
      TEST_ASSERT_EQUAL_HEX8(0x0F, reg);
      TEST_ASSERT_EQUAL_UINT8(1, length);
      *data = id;
      return idLength;
    }
    int8_t readFast(uint8_t addr, uint8_t reg, uint8_t length, uint8_t * data) override
    {
      TEST_ASSERT_EQUAL_HEX8(0x69, addr);
      TEST_ASSERT_EQUAL_HEX8(0xA8, reg);
      TEST_ASSERT_EQUAL_UINT8(6, length);
      if(sampleLength > 0) std::memcpy(data, sample, sampleLength);
      return sampleLength;
    }
    bool write(uint8_t addr, uint8_t reg, uint8_t length, const uint8_t * data) override
    {
      TEST_ASSERT_EQUAL_HEX8(0x69, addr);
      TEST_ASSERT_EQUAL_UINT8(1, length);
      ++writes;
      if(reg == failRegister) return false;
      registers[reg] = *data;
      return true;
    }
};

void setUp()
{
  ArduinoFakeReset();
  When(Method(ArduinoFake(), delay)).AlwaysReturn();
}
void tearDown() {}

void test_identity_and_transport()
{
  TestBus bus;
  GyroL3G4200D gyro;
  bus.id = 0xD1; // BMI160 is not an L3G4200D
  TEST_ASSERT_EQUAL(0, gyro.begin(&bus));
  TEST_ASSERT_EQUAL(0, bus.writes);
  bus.id = 0xD3;
  bus.idLength = 0;
  TEST_ASSERT_EQUAL(0, gyro.begin(&bus));
  bus.idLength = -1;
  TEST_ASSERT_EQUAL(0, gyro.begin(&bus));
  TEST_ASSERT_EQUAL(0, bus.writes);
  bus.type = BUS_SPI;
  unsigned reads = bus.reads;
  TEST_ASSERT_EQUAL(0, gyro.begin(&bus));
  TEST_ASSERT_EQUAL(reads, bus.reads);
  TEST_ASSERT_EQUAL(0, gyro.begin(nullptr));
}

void test_configuration_and_capabilities()
{
  TestBus bus;
  GyroL3G4200D gyro;
  TEST_ASSERT_EQUAL(1, gyro.begin(&bus));
  TEST_ASSERT_EQUAL_HEX8(0xFF, bus.registers[0x20]);
  TEST_ASSERT_EQUAL_HEX8(0xA0, bus.registers[0x23]);
  TEST_ASSERT_EQUAL_HEX8(0, bus.registers[0x22]);
  TEST_ASSERT_EQUAL_HEX8(0, bus.registers[0x24]);
  TEST_ASSERT_EQUAL_HEX8(0, bus.registers[0x2E]);
  TEST_ASSERT_EQUAL_HEX8(0, bus.registers[0x30]);
  TEST_ASSERT_EQUAL(GYRO_L3G4200D, gyro.getType());
  TEST_ASSERT_EQUAL_STRING("L3G4200D", GyroDevice::getName(gyro.getType()));
  TEST_ASSERT_FALSE(gyro.hasAccel());
  VectorInt16 accel(7, 8, 9);
  TEST_ASSERT_EQUAL(0, gyro.readAccel(accel));
  TEST_ASSERT_EQUAL(7, accel.x);
  TEST_ASSERT_EQUAL(8, accel.y);
  TEST_ASSERT_EQUAL(9, accel.z);
  gyro.setRate(8000);
  gyro.setDLPFMode(6);
  TEST_ASSERT_EQUAL(800, gyro.getRate());
  TEST_ASSERT_EQUAL_HEX8(0xFF, bus.registers[0x20]);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 70.f, 1000 * gyro.getGyroScale());
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 1.22173048f, 1000 * Math::toRad(gyro.getGyroScale()));
  TEST_ASSERT_FLOAT_WITHIN(0.000001f, 2000.f / 32768.f, gyro.GyroDevice::getGyroScale());
  TEST_ASSERT_TRUE(gyro.GyroDevice::hasAccel());
}

void test_failed_initialization()
{
  const uint8_t regs[] = {0x20, 0x21, 0x22, 0x23, 0x24, 0x2E, 0x30};
  for(uint8_t reg: regs)
  {
    TestBus bus;
    GyroL3G4200D gyro;
    bus.failRegister = reg;
    TEST_ASSERT_EQUAL(0, gyro.begin(&bus));
  }
}

void test_signed_raw_and_short_read()
{
  TestBus bus;
  GyroL3G4200D gyro;
  TEST_ASSERT_EQUAL(1, gyro.begin(&bus));
  VectorInt16 v;
  TEST_ASSERT_EQUAL(1, gyro.readGyro(v));
  TEST_ASSERT_EQUAL_INT16(0x1234, v.x);
  TEST_ASSERT_EQUAL_INT16(-32768, v.y);
  TEST_ASSERT_EQUAL_INT16(-1, v.z);
  for(int len = -1; len < 6; ++len)
  {
    bus.sampleLength = len;
    v = VectorInt16(7, 8, 9);
    TEST_ASSERT_EQUAL(0, gyro.readGyro(v));
    TEST_ASSERT_EQUAL(7, v.x);
    TEST_ASSERT_EQUAL(8, v.y);
    TEST_ASSERT_EQUAL(9, v.z);
  }
}

void test_no_new_sample_does_not_publish(){TestBus bus;GyroL3G4200D gyro;TEST_ASSERT_EQUAL(1,gyro.begin(&bus));bus.ready=0;VectorInt16 v(7,8,9);TEST_ASSERT_EQUAL(-1,gyro.readGyro(v));TEST_ASSERT_EQUAL(7,v.x);}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_identity_and_transport);
  RUN_TEST(test_configuration_and_capabilities);
  RUN_TEST(test_failed_initialization);
  RUN_TEST(test_signed_raw_and_short_read);
  RUN_TEST(test_no_new_sample_does_not_publish);
  return UNITY_END();
}
