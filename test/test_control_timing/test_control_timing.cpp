#include <unity.h>
#include "Control/ControlTiming.h"
#include "Target/Queue.h"
using namespace Espfc::Diagnostic;
void setUp(){} void tearDown(){}
void intervals_and_skips(){
 ControlTiming d;
 d.freshGyro(100,1);d.enter(110);d.updatePid(120,.00125f);d.output(130);
 d.enter(1360); // duplicate gyro, PID deliberately not executed
 TEST_ASSERT_FALSE(d.fresh);TEST_ASSERT_TRUE(d.reused);TEST_ASSERT_FALSE(d.pidExecuted);
 d.enter(2610);
 TEST_ASSERT_EQUAL_UINT32(2,d.maxConsecutive);
 d.freshGyro(3800,2);d.enter(3860);d.updatePid(3870,.00125f);d.output(3880);
 TEST_ASSERT_EQUAL_UINT32(4,d.cycles);TEST_ASSERT_EQUAL_UINT32(2,d.freshSamples);
 TEST_ASSERT_EQUAL_UINT32(2,d.withoutFresh);TEST_ASSERT_EQUAL_UINT32(0,d.pidReused);
 TEST_ASSERT_EQUAL_UINT32(1250,d.loop.dt);TEST_ASSERT_EQUAL_UINT32(3700,d.gyro.dt);
 TEST_ASSERT_EQUAL_UINT32(3750,d.pid.dt);TEST_ASSERT_EQUAL_UINT32(3750,d.motor.dt);
 TEST_ASSERT_FLOAT_WITHIN(.01,1250,d.loop.average());
 TEST_ASSERT_FLOAT_WITHIN(.000001,.00125,d.configuredPidDt);
 d.updatePid(4000,.00125f); // fresh flag describes this iteration
 d.enter(5000);d.updatePid(5010,.00125f);
 TEST_ASSERT_EQUAL_UINT32(1,d.pidReused);
}
void priming_wrap_and_encoding(){
 ControlTiming d;d.enter(0);TEST_ASSERT_EQUAL_UINT32(0,d.loop.count);
 TimingInterval v;v.tick(0xfffffff0u);v.tick(16);v.tick(80);
 TEST_ASSERT_EQUAL_UINT32(32,v.minimum);TEST_ASSERT_EQUAL_UINT32(64,v.maximum);
 TEST_ASSERT_FLOAT_WITHIN(.01,48,v.average());
 d.freshGyro(10,1);d.freshGyro(20,1);TEST_ASSERT_EQUAL_UINT32(1,d.freshSamples);
 d.enter(40000);d.updatePid(40001,.00125f);d.output(40002);
 int16_t fields[8];d.fill(fields);
 TEST_ASSERT_EQUAL_INT16(32767,fields[0]);TEST_ASSERT_TRUE(fields[4]&1);
 TEST_ASSERT_TRUE(fields[4]&4);TEST_ASSERT_TRUE(fields[4]&8);
 TEST_ASSERT_FALSE(fields[4]&16);TEST_ASSERT_EQUAL_UINT32(40000,d.loop.dt);
}
void event_batch_coalesces(){
 Espfc::SensorEventBatch b;
 for(unsigned i=0;i<63;++i)b.add(Espfc::EVENT_GYRO_READ);
 TEST_ASSERT_TRUE(b.gyro);TEST_ASSERT_FALSE(b.accel);
 b.add(Espfc::EVENT_ACCEL_READ);TEST_ASSERT_TRUE(b.accel);
 Espfc::SensorEventBatch empty;empty.add(Espfc::EVENT_DISARM);
 TEST_ASSERT_FALSE(empty.gyro);TEST_ASSERT_FALSE(empty.accel);
}
int main(){UNITY_BEGIN();RUN_TEST(event_batch_coalesces);RUN_TEST(intervals_and_skips);RUN_TEST(priming_wrap_and_encoding);return UNITY_END();}
