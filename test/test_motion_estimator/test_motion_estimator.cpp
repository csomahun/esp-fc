#include <unity.h>
#include "MotionEstimator.h"
#include "MotionStream.h"
#include <string>
#include <limits>
#include <vector>

using namespace Espfc::Diagnostic;
using namespace Espfc::Device;
void setUp() {}
void tearDown() {}

static void calibrate(MotionEstimator& m, float x = -30, float y = 7)
{
  m.startCalibration(0);
  for(unsigned i = 1; i <= 150; ++i) m.calibrationSample(x, y, true, i * 40000);
}

static ImuSample imu(uint32_t time, uint32_t sequence, float ax = 0)
{
  ImuSample s;
  s.valid = true; s.timestampUs = time; s.sequence = sequence;
  s.accel = VectorFloat(ax, 0, MotionEstimator::GRAVITY);
  return s;
}

static FlowSample flow(uint32_t time, int x = 70, int y = -93)
{
  FlowSample s;
  s.valid = true; s.timestampUs = time;
  s.rawX = s.repeatX = x; s.rawY = s.repeatY = y;
  return s;
}

static void setupVelocity(MotionEstimator& m)
{
  calibrate(m);
  m.config.scaleX = 0.001f; m.config.scaleY = 0.002f;
  m.config.minHeight = 0.1f; m.config.correctionGain = 0.25f;
  m.predict(imu(4000000, 1), 4000000);
  m.onFlow(flow(4000000), 101, {0.5f, 4000000, true}, 4000000);
}

static void nextFlow(MotionEstimator& m, uint32_t time = 4040000, uint32_t seq = 102,
                     int x = 70, int y = -93, float height = 0.5f)
{
  m.predict(imu(time, seq), time);
  m.onFlow(flow(time, x, y), seq, {height, time, true}, time);
}

void test_bias_and_raw_preservation()
{
  MotionEstimator m; FlowState state; FlowUart parser(state); parser.begin(0);
  calibrate(m);
  TEST_ASSERT_TRUE(m.biasCalibrated);
  TEST_ASSERT_EQUAL(100, m.zeroCount);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -30, m.biasX);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 7, m.biasY);
  auto s = flow(4040000, -30, 7); const auto original = s;
  m.onFlow(s, 1, {}, s.timestampUs);
  TEST_ASSERT_EQUAL_MEMORY(&original, &s, sizeof(s));
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 0, m.correctedX);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 0, m.correctedY);
  s = flow(4080000);
  m.onFlow(s, 2, {}, s.timestampUs);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 100, m.correctedX);
  calibrate(m, 22, -15);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 22, m.biasX);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -15, m.biasY);
}

void test_calibration_invalid_nonfinite_and_timeout()
{
  MotionEstimator m; m.startCalibration(0);
  for(int i = 0; i < 100; ++i) m.calibrationSample(-30, 7, false, 1000);
  m.calibrationSample(NAN, 7, true, 2000);
  m.calibrationSample(1, INFINITY, true, 3000);
  TEST_ASSERT_EQUAL(0, m.zeroCount);
  m.tick(MotionEstimator::ZERO_TIMEOUT_US);
  TEST_ASSERT_EQUAL(MotionEstimator::FAILED, m.calibration);
  TEST_ASSERT_FALSE(m.biasCalibrated);
  m.startCalibration(MotionEstimator::ZERO_TIMEOUT_US);
  for(unsigned i = 1; i < 100; ++i) m.calibrationSample(10, -20, true, MotionEstimator::ZERO_TIMEOUT_US + i * 40000);
  m.tick(2*MotionEstimator::ZERO_TIMEOUT_US);
  TEST_ASSERT_EQUAL(99, m.zeroCount);
  TEST_ASSERT_EQUAL(MotionEstimator::FAILED, m.calibration);
  TEST_ASSERT_FALSE(m.biasCalibrated);
}

void test_calibration_spread_reset_and_failure_invalidates_bias()
{
  MotionEstimator m; m.startCalibration(0);
  for(unsigned i = 1; i <= 150; ++i)
    m.calibrationSample(i % 2 ? -32 : -28, i % 2 ? 3 : 11, true, i * 40000);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -30, m.biasX);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 7, m.biasY);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 2, m.stddevX);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 4, m.stddevY);
  m.startCalibration(5000000); m.tick(5000000+MotionEstimator::ZERO_TIMEOUT_US);
  TEST_ASSERT_FALSE(m.biasCalibrated);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -30, m.biasX); // Numbers retained only as invalid diagnostics.
  m.resetBias();
  TEST_ASSERT_FALSE(m.biasCalibrated);
  TEST_ASSERT_EQUAL(MotionEstimator::IDLE, m.calibration);
  TEST_ASSERT_EQUAL(0, m.zeroCount);
  TEST_ASSERT_EQUAL_FLOAT(0, m.biasX);
}

void test_gravity_level_roll_pitch_and_combined()
{
  const VectorFloat angles[] = {{0,0,0}, {0.523598776f,0,0}, {0,0.523598776f,0}, {0.3f,-0.4f,0.9f}};
  for(const auto& e: angles)
  {
    MotionEstimator m;
    auto s = imu(10000, 1);
    s.attitude = e.eulerToQuaternion();
    // eulerToQuaternion uses approximate inverse-sqrt normalization. Synthetic
    // gravity must have exactly g magnitude, independently of that approximation.
    const float norm = s.attitude.getMagnitude();
    s.attitude.w /= norm; s.attitude.x /= norm; s.attitude.y /= norm; s.attitude.z /= norm;
    // Physical stationary specific force expressed in the tilted body frame.
    s.accel = VectorFloat(0, 0, MotionEstimator::GRAVITY).getRotated(s.attitude.getConjugate());
    m.predict(s, 10000);
    TEST_ASSERT_TRUE(m.imuValid);
    TEST_ASSERT_FLOAT_WITHIN(0.00001, 0, m.linearAccelWorld.x);
    TEST_ASSERT_FLOAT_WITHIN(0.00001, 0, m.linearAccelWorld.y);
    TEST_ASSERT_FLOAT_WITHIN(0.00001, 0, m.linearAccelWorld.z);
  }
}

void test_known_acceleration_irregular_dt_one_second()
{
  MotionEstimator m;
  m.predict(imu(1000, 1, 1), 1000);
  uint32_t time = 1000, seq = 1;
  for(int i = 0; i < 100; ++i)
  {
    time += i % 2 ? 15000 : 5000;
    m.predict(imu(time, ++seq, 1), time);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 1, m.vxImu);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 1, m.vxEst);
  TEST_ASSERT_EQUAL_FLOAT(0, m.vyImu);
  m.predict(imu(time, seq, 1), time); // Same sensor sample, no integration twice.
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 1, m.vxImu);
  TEST_ASSERT_EQUAL(100, m.predictions);
}

void test_world_acceleration_yaw_transform()
{
  MotionEstimator m; auto s = imu(0, 1, 1);
  s.attitude = VectorFloat(0, 0, 1.570796327f).eulerToQuaternion();
  m.predict(s, 0);
  TEST_ASSERT_FLOAT_WITHIN(0.00001, 0, m.linearAccelWorld.x);
  TEST_ASSERT_FLOAT_WITHIN(0.00001, 1, m.linearAccelWorld.y);
}

void test_dt_stall_nonfinite_and_rollover()
{
  MotionEstimator m;
  m.predict(imu(0xffff0000u, 1, 1), 0xffff0000u);
  m.predict(imu(0xffff2710u, 2, 1), 0xffff2710u);
  TEST_ASSERT_FLOAT_WITHIN(0.00001, 0.01, m.vxImu);
  m.predict(imu(0x2710u, 3, 1), 0x2710u); // 65536 us stall, skipped.
  TEST_ASSERT_FLOAT_WITHIN(0.00001, 0.01, m.vxImu);
  m.predict(imu(0x4e20u, 4, 1), 0x4e20u);
  TEST_ASSERT_FLOAT_WITHIN(0.00001, 0.02, m.vxImu);
  auto bad = imu(30000, 5, NAN); m.predict(bad, 30000);
  TEST_ASSERT_FALSE(m.imuValid);
  TEST_ASSERT_TRUE(std::isfinite(m.vxImu));
  bad = imu(40000, 6); bad.attitude.w = INFINITY; m.predict(bad, 40000);
  TEST_ASSERT_FALSE(m.imuValid);
  bad = imu(50000, 7); bad.gyro.z = NAN; m.predict(bad, 50000);
  TEST_ASSERT_FALSE(m.imuValid);
  m.predict(imu(60000, 8, 1), 200000); // Stale input.
  TEST_ASSERT_FALSE(m.imuValid);
}

void test_flow_signs_scale_gain_and_exactly_once()
{
  MotionEstimator m; setupVelocity(m); nextFlow(m);
  TEST_ASSERT_TRUE(m.velocityValid);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -2.5, m.vxFlow); // backward: verified +Y is forward, so -100 counts moves backward
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 1.25, m.vyFlow); // left: verified +X is left in AHRS body coordinates
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -0.625, m.vxEst);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 0.3125, m.vyEst);
  TEST_ASSERT_EQUAL(1, m.corrections);
  m.onFlow(flow(4040000), 102, {0.5f,4040000,true}, 4040000);
  TEST_ASSERT_EQUAL(1, m.corrections);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -0.625, m.vxEst);
  nextFlow(m, 4080000, 103, -130, 107); // right/forward
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 2.5, m.vxFlow);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -1.25, m.vyFlow);
  m.config.correctionGain = 1;
  nextFlow(m, 4120000, 104);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -2.5, m.vxEst);
  TEST_ASSERT_EQUAL_FLOAT(0, m.vxImu);
  m.config.correctionGain = 0;
  nextFlow(m, 4160000, 105, -130, 107);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -2.5, m.vxEst);
  TEST_ASSERT_EQUAL(3, m.corrections);
}

void test_flow_world_yaw()
{
  MotionEstimator m; setupVelocity(m);
  auto s = imu(4040000, 2); s.attitude = VectorFloat(0,0,1.570796327f).eulerToQuaternion();
  m.predict(s, 4040000);
  m.onFlow(flow(4040000, -30, -93), 102, {0.5f,4040000,true}, 4040000);
  TEST_ASSERT_TRUE(m.velocityValid);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 0, m.vxFlow);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -2.5, m.vyFlow);
}

void test_missing_bias_scales_and_invalid_settings()
{
  MotionEstimator m; setupVelocity(m); m.resetBias(); nextFlow(m);
  TEST_ASSERT_FALSE(m.velocityValid); TEST_ASSERT_EQUAL(0, m.corrections);
  calibrate(m); m.config.scaleX = 0; nextFlow(m,4080000,103);
  TEST_ASSERT_FALSE(m.velocityValid);
  m.config.scaleX = NAN; nextFlow(m,4120000,104); TEST_ASSERT_FALSE(m.velocityValid);
  m.config.scaleX = 0.001f; m.config.scaleY = -0.1f;
  nextFlow(m,4160000,105); TEST_ASSERT_FALSE(m.velocityValid);
  m.config.scaleY = 0.002f; m.config.correctionGain = 1.1f;
  nextFlow(m,4200000,106); TEST_ASSERT_FALSE(m.velocityValid);
  m.config.correctionGain = NAN;
  nextFlow(m,4240000,107); TEST_ASSERT_FALSE(m.velocityValid);
  TEST_ASSERT_EQUAL(0, m.corrections);
}

void test_height_minimum_zero_nan_stale()
{
  MotionEstimator m; setupVelocity(m);
  nextFlow(m,4040000,102,70,-93,0.09f); TEST_ASSERT_FALSE(m.velocityValid);
  nextFlow(m,4080000,103,70,-93,0); TEST_ASSERT_FALSE(m.velocityValid);
  nextFlow(m,4120000,104,70,-93,NAN); TEST_ASSERT_FALSE(m.velocityValid);
  m.predict(imu(4160000,105),4160000);
  m.onFlow(flow(4160000),105,{0.5f,3000000,true},4160000);
  TEST_ASSERT_FALSE(m.velocityValid);
  nextFlow(m,4200000,106,70,-93,0.1f); TEST_ASSERT_TRUE(m.velocityValid);
  TEST_ASSERT_FLOAT_WITHIN(0.0001, -0.5, m.vxFlow);
}

void test_invalid_stale_flow_and_imu_not_fused()
{
  MotionEstimator m; setupVelocity(m);
  auto s = flow(4040000); s.valid = false;
  m.onFlow(s,102,{0.5f,4040000,true},4040000); TEST_ASSERT_FALSE(m.velocityValid);
  m.onFlow(flow(4080000),103,{0.5f,4400000,true},4400000);
  TEST_ASSERT_FALSE(m.measurementValid); TEST_ASSERT_FALSE(m.velocityValid);
  nextFlow(m,4440000,104); TEST_ASSERT_FALSE(m.velocityValid); // re-prime timing
  nextFlow(m,4480000,105); TEST_ASSERT_TRUE(m.velocityValid);
  const uint32_t corrections = m.corrections;
  m.tick(4800000); TEST_ASSERT_FALSE(m.velocityValid); TEST_ASSERT_FALSE(m.measurementValid);
  m.onFlow(flow(4840000),106,{0.5f,4840000,true},4840000);
  TEST_ASSERT_FALSE(m.velocityValid); TEST_ASSERT_EQUAL(corrections,m.corrections);
}

void test_reset_preserves_bias_and_no_decay()
{
  MotionEstimator m; setupVelocity(m); nextFlow(m);
  m.vxImu = 3; m.vyImu = -2;
  m.resetEstimator();
  TEST_ASSERT_TRUE(m.biasCalibrated); TEST_ASSERT_EQUAL_FLOAT(-30,m.biasX);
  TEST_ASSERT_EQUAL_FLOAT(0,m.vxImu); TEST_ASSERT_EQUAL_FLOAT(0,m.vyImu);
  TEST_ASSERT_EQUAL_FLOAT(0,m.vxEst); TEST_ASSERT_EQUAL_FLOAT(0,m.vyEst);
  TEST_ASSERT_FALSE(m.hasCorrection); TEST_ASSERT_EQUAL(0,m.corrections);
  nextFlow(m,4080000,103); TEST_ASSERT_FALSE(m.velocityValid);
  nextFlow(m,4120000,104); TEST_ASSERT_TRUE(m.velocityValid);
  const float v = m.vxEst;
  m.tick(5000000);
  TEST_ASSERT_EQUAL_FLOAT(v,m.vxEst); // No arbitrary return-to-zero.
  m.resetBias(); TEST_ASSERT_EQUAL_FLOAT(v,m.vxEst);
}

struct SerialBuffer
{
  std::vector<uint8_t> bytes; size_t pos = 0;
  int available() { return bytes.size() - pos; }
  int read() { return available() ? bytes[pos++] : -1; }
  void append() { const uint8_t frame[] = {0x77,0x0e,70,0,0xa3,0xff,196,70,0,0xa3,0xff,0,196,0x99}; bytes.insert(bytes.end(),frame,frame+14); }
};

void test_parser_batch_callbacks_and_isolation()
{
  MotionEstimator m; setupVelocity(m);
  FlowState f; FlowUart p(f); p.begin(0);
  SerialBuffer serial; for(int i=0;i<8;++i) serial.append();
  unsigned callbacks = 0;
  const auto consume = [&](const FlowSample& s,uint32_t seq,bool reliable) {
    ++callbacks;
    m.onFlow(s,seq,{0.5f,4040000,true},4040000,reliable);
  };
  while(serial.available()) p.update(serial,4040000,consume);
  p.update(serial,4040000,consume);
  TEST_ASSERT_EQUAL(8,callbacks); TEST_ASSERT_EQUAL(8,f.validFrames);
  TEST_ASSERT_EQUAL(8,f.accumulation.accumulatedSamples);
  TEST_ASSERT_EQUAL(560,f.accumulation.sumRawX);
  TEST_ASSERT_EQUAL(0,m.corrections); TEST_ASSERT_FALSE(m.velocityValid);
  const auto original = f;
  m.startCalibration(4040000); m.resetEstimator(); m.resetBias();
  TEST_ASSERT_EQUAL_MEMORY(&original,&f,sizeof(f));
  f.accumulation.reset(5000000);
  TEST_ASSERT_EQUAL(8,f.validFrames); TEST_ASSERT_EQUAL(70,f.sample.rawX);
}

void test_calibration_ignores_stale_and_batch_and_duplicate()
{
  MotionEstimator m; m.startCalibration(0);
  m.onFlow(flow(1000),1,{},400000); // stale
  m.onFlow(flow(440000),2,{},440000,false); // unknown batch timing
  TEST_ASSERT_EQUAL(0,m.zeroCount);
  m.predict(imu(480000,1),480000);
  m.onFlow(flow(480000),3,{},480000);
  m.onFlow(flow(480000),3,{},480000);
  TEST_ASSERT_EQUAL(0,m.zeroCount); // First reliable frame primes contiguous timing.
}

void test_mailbox_snapshot_and_default()
{
  Mailbox<ImuSample> mailbox; ImuSample s;
  TEST_ASSERT_TRUE(mailbox.read(s)); TEST_ASSERT_FALSE(s.valid);
  const auto input = imu(12345,7,2);
  TEST_ASSERT_TRUE(mailbox.publish(input)); TEST_ASSERT_TRUE(mailbox.read(s));
  TEST_ASSERT_EQUAL(7,s.sequence); TEST_ASSERT_EQUAL_FLOAT(2,s.accel.x);
}

void test_analytic_tilt_gravity_and_valid_clock_wrap()
{
  MotionEstimator m;
  auto s = imu(0xfffff000u, 1);
  s.attitude = VectorFloat(0.523598776f,0,0).eulerToQuaternion();
  s.accel = VectorFloat(0,4.903325f,8.492808f);
  m.predict(s,s.timestampUs);
  TEST_ASSERT_FLOAT_WITHIN(0.00001,0,m.linearAccelWorld.y);
  TEST_ASSERT_FLOAT_WITHIN(0.00001,0,m.linearAccelWorld.z);
  s.attitude = VectorFloat(0,0.523598776f,0).eulerToQuaternion();
  s.accel = VectorFloat(-4.903325f,0,8.492808f);
  s.timestampUs += 10000; ++s.sequence;
  m.predict(s,s.timestampUs);
  TEST_ASSERT_FLOAT_WITHIN(0.00001,0,m.linearAccelWorld.x);
  TEST_ASSERT_FLOAT_WITHIN(0.00001,0,m.linearAccelWorld.z);
  TEST_ASSERT_EQUAL(1,m.predictions);
}

void test_no_fusion_during_calibration_and_overflow_rejected()
{
  MotionEstimator m; setupVelocity(m);
  m.startCalibration(4000000); nextFlow(m);
  TEST_ASSERT_FALSE(m.velocityValid); TEST_ASSERT_EQUAL(0,m.corrections);
  calibrate(m);
  m.config.scaleX = std::numeric_limits<float>::max();
  nextFlow(m,4080000,103);
  TEST_ASSERT_FALSE(m.velocityValid); TEST_ASSERT_TRUE(std::isfinite(m.vxEst));
  m.config.scaleX = 0.001f; m.biasX = NAN;
  nextFlow(m,4120000,104);
  TEST_ASSERT_FALSE(m.velocityValid); TEST_ASSERT_EQUAL(0,m.corrections);
}

void test_parser_error_recovery_excludes_unreliable_frame()
{
  FlowState f; FlowUart p(f); p.begin(0); SerialBuffer serial;
  serial.bytes.push_back(0xaa);
  p.update(serial,0);
  serial.append();
  bool reliable = true; unsigned calls = 0;
  p.update(serial,40000,[&](const FlowSample&,uint32_t,bool good){ reliable=good; ++calls; });
  TEST_ASSERT_FALSE(reliable); TEST_ASSERT_EQUAL(1,calls);
  serial.append();
  p.update(serial,80000,[&](const FlowSample&,uint32_t,bool good){ reliable=good; ++calls; });
  TEST_ASSERT_TRUE(reliable); TEST_ASSERT_EQUAL(2,calls);
}

void test_height_override_selection_validation_and_reset()
{
  MotionEstimator m; setupVelocity(m);
  m.height = {-0.3f,1,false};
  TEST_ASSERT_EQUAL_FLOAT(-0.3f,m.selectedHeight(4040000).meters);
  TEST_ASSERT_FALSE(m.heightOverrideActive());
  TEST_ASSERT_TRUE(m.config.setHeightOverride(0.2f));
  TEST_ASSERT_TRUE(m.heightOverrideActive());
  TEST_ASSERT_EQUAL_STRING("manual_override",m.heightSource());
  m.tick(4040000); TEST_ASSERT_TRUE(m.heightValid);
  TEST_ASSERT_EQUAL_FLOAT(0.2f,m.selectedHeight(4040000).meters);
  TEST_ASSERT_EQUAL_FLOAT(-0.3f,m.height.meters);
  for(float bad: {-0.1f, float(NAN), float(INFINITY), float(-INFINITY)})
  {
    TEST_ASSERT_FALSE(m.config.setHeightOverride(bad));
    TEST_ASSERT_EQUAL_FLOAT(0.2f,m.config.heightOverride);
  }
  m.config.streamHz = 10;
  m.resetEstimator();
  TEST_ASSERT_EQUAL_FLOAT(0.2f,m.config.heightOverride);
  TEST_ASSERT_EQUAL_FLOAT(-30,m.biasX); TEST_ASSERT_TRUE(m.biasCalibrated);
  TEST_ASSERT_EQUAL_FLOAT(0.001f,m.config.scaleX); TEST_ASSERT_EQUAL_FLOAT(0.002f,m.config.scaleY);
  TEST_ASSERT_EQUAL_FLOAT(0.25f,m.config.correctionGain); TEST_ASSERT_EQUAL(10,m.config.streamHz);
  TEST_ASSERT_TRUE(m.config.setHeightOverride(0));
  TEST_ASSERT_EQUAL_STRING("FUSED_BARO_IMU",m.heightSource());
  TEST_ASSERT_EQUAL_FLOAT(-0.3f,m.selectedHeight(4040000).meters);
  m.config.heightOverride = NAN; m.tick(4040000); TEST_ASSERT_FALSE(m.heightValid);
}

void test_override_scales_velocity_without_changing_height_input()
{
  MotionEstimator m; setupVelocity(m);
  m.config.setHeightOverride(0.2f);
  const HeightSample baro(-0.3f,0,false);
  m.predict(imu(4040000,2),4040000);
  m.onFlow(flow(4040000),102,baro,4040000);
  TEST_ASSERT_TRUE(m.velocityValid);
  TEST_ASSERT_FLOAT_WITHIN(0.00001,-1,m.vxFlow);
  TEST_ASSERT_FLOAT_WITHIN(0.00001,0.5,m.vyFlow);
  TEST_ASSERT_EQUAL_FLOAT(-0.3f,baro.meters);
  TEST_ASSERT_EQUAL_FLOAT(-0.3f,m.height.meters);
  TEST_ASSERT_FALSE(m.height.valid);
  m.config.minHeight = 0.3f;
  nextFlow(m,4080000,103);
  TEST_ASSERT_FALSE(m.velocityValid); // Existing minimum still gates scaling.
  TEST_ASSERT_TRUE(m.heightValid); // The manual measurement itself is valid.
}

void test_runtime_setting_strict_validation()
{
  MotionConfig c; float value;
  for(const char * bad: {"", "abc", "nan", "inf", "1.2junk", "0.2 m"})
    TEST_ASSERT_FALSE(parseMotionNumber(bad,value));
  TEST_ASSERT_FALSE(parseMotionNumber(nullptr,value));
  TEST_ASSERT_TRUE(parseMotionNumber("0.20",value));
  TEST_ASSERT_TRUE(c.setHeightOverride(value));
  TEST_ASSERT_EQUAL_FLOAT(0.2f,c.heightOverride);
  TEST_ASSERT_EQUAL(5,c.streamHz);
  for(float bad: {0.f,21.f,-1.f,5.5f,float(NAN),float(INFINITY)})
  { TEST_ASSERT_FALSE(c.setStreamHz(bad)); TEST_ASSERT_EQUAL(5,c.streamHz); }
  TEST_ASSERT_TRUE(c.setStreamHz(1)); TEST_ASSERT_TRUE(c.setStreamHz(20));
}

struct TxPort
{
  int room = 64;
  size_t limit = 64, calls = 0, largest = 0;
  std::string output;
  int availableForWrite() { return room; }
  size_t write(const uint8_t * bytes, size_t length)
  {
    TEST_ASSERT_TRUE(length <= size_t(room));
    TEST_ASSERT_TRUE(length <= 64);
    ++calls; largest = std::max(largest,length);
    const size_t written = std::min(limit,length);
    output.append(reinterpret_cast<const char *>(bytes),written);
    return written;
  }
};

static void drain(MotionStream& stream, TxPort& port)
{
  for(int i=0; i<200 && stream.pending(); ++i) stream.pump(port);
  TEST_ASSERT_FALSE(stream.pending());
}

void test_stream_start_stop_idempotence_and_rate()
{
  MotionStream s; MotionEstimator m; FlowState f; TxPort p;
  TEST_ASSERT_FALSE(s.enabled()); TEST_ASSERT_FALSE(s.schedule(1000000,1000,m,f));
  s.start(1000000); TEST_ASSERT_TRUE(s.enabled());
  s.start(1100000); // Must not postpone the original deadline.
  for(uint32_t t=1000000; t<1200000; t+=1250)
    TEST_ASSERT_FALSE(s.schedule(t,t/1000,m,f));
  TEST_ASSERT_TRUE(s.schedule(1200000,1200,m,f)); drain(s,p);
  TEST_ASSERT_FALSE(s.schedule(1399999,1399,m,f));
  TEST_ASSERT_TRUE(s.schedule(1400000,1400,m,f)); drain(s,p);
  s.stop(); s.stop(); TEST_ASSERT_FALSE(s.enabled());
  TEST_ASSERT_FALSE(s.schedule(5000000,5000,m,f));
  s.start(5000000); m.config.setStreamHz(20);
  TEST_ASSERT_FALSE(s.schedule(5049999,5049,m,f));
  TEST_ASSERT_TRUE(s.schedule(5050000,5050,m,f)); drain(s,p);
}

void test_stream_backpressure_partial_writes_and_no_catchup()
{
  MotionStream s; MotionEstimator m; FlowState f; TxPort p;
  s.start(0); TEST_ASSERT_TRUE(s.schedule(200000,200,m,f));
  p.room=0;
  for(int i=0;i<100;++i) s.pump(p);
  TEST_ASSERT_EQUAL(0,p.calls); TEST_ASSERT_TRUE(s.pending());
  TEST_ASSERT_FALSE(s.schedule(2000000,2000,m,f));
  p.room=7; p.limit=3; drain(s,p);
  TEST_ASSERT_TRUE(p.largest <= 7);
  TEST_ASSERT_TRUE(p.output.back() == '\n');
  TEST_ASSERT_TRUE(s.schedule(2000000,2000,m,f)); drain(s,p);
  TEST_ASSERT_FALSE(s.schedule(2000001,2000,m,f));
  m.config.streamHz = 0; TEST_ASSERT_FALSE(s.schedule(9000000,9000,m,f));
}

void test_stream_output_fields_na_override_and_state_preserved()
{
  MotionStream s; MotionEstimator m; setupVelocity(m); FlowState f; TxPort p;
  m.config.setHeightOverride(0.2f);
  f.active=true; f.sample=flow(4200000); f.sample.field6=196; f.sample.field12=197;
  m.tick(4200000);
  s.start(4000000); TEST_ASSERT_TRUE(s.schedule(4200000,4200,m,f)); drain(s,p);
  for(const char * key: {"FLOWEST,timestamp_ms=4200,", "raw_x=", "raw_y=", "corrected_x=", "corrected_y=",
      "linear_ax_world=", "linear_ay_world=", "vx_imu=", "vy_imu=", "vx_est=", "vy_est=",
      "vx_flow=NA", "vy_flow=NA", "height_m=0.2", "height_source=manual_override", "height_valid=1",
      "flow_measurement_valid=", "flow_velocity_valid=0", "field6=196", "field12=197", "frame_dt_s=",
      "sum_corrected_x=", "sum_corrected_y=", "window_ms="})
    TEST_ASSERT_TRUE_MESSAGE(p.output.find(key) != std::string::npos,key);
  TEST_ASSERT_EQUAL_FLOAT(-30,m.biasX); TEST_ASSERT_TRUE(m.biasCalibrated);
  TEST_ASSERT_EQUAL(1,m.consumedFrames);
  TEST_ASSERT_EQUAL(0,m.corrections); TEST_ASSERT_EQUAL(0,m.predictions);
  m.resetEstimator(); TEST_ASSERT_TRUE(s.enabled());
}

void test_stream_valid_velocity_and_clock_wrap()
{
  MotionStream s; MotionEstimator m; setupVelocity(m); nextFlow(m); FlowState f; TxPort p;
  f.active=true; f.sample=flow(4040000);
  s.start(3800000); TEST_ASSERT_TRUE(s.schedule(4040000,4040,m,f)); drain(s,p);
  TEST_ASSERT_TRUE(p.output.find("vx_flow=-2.5,vy_flow=1.25") != std::string::npos);
  s.stop(); s.start(0xffff0000u);
  TEST_ASSERT_FALSE(s.schedule(uint32_t(0xffff0000u+199999u),0,m,f));
  TEST_ASSERT_TRUE(s.schedule(uint32_t(0xffff0000u+200000u),0,m,f));
}

void test_corrected_accumulation_uses_active_bias_and_reset()
{
  MotionEstimator m; FlowAccumulation a;
  a.add(flow(1000,70,-93)); a.add(flow(2000,-30,7));
  TEST_ASSERT_TRUE(std::isnan(m.correctedSumX(a)));
  TEST_ASSERT_TRUE(std::isnan(m.correctedSumY(a)));
  calibrate(m);
  TEST_ASSERT_TRUE(std::abs(m.correctedSumX(a) - 100.0) < 0.00001);
  TEST_ASSERT_TRUE(std::abs(m.correctedSumY(a) + 100.0) < 0.00001);
  TEST_ASSERT_EQUAL(40,a.sumRawX); TEST_ASSERT_EQUAL(-86,a.sumRawY);
  m.biasX=10; TEST_ASSERT_TRUE(std::abs(m.correctedSumX(a) - 20.0) < 0.00001);
  a.reset(3000);
  TEST_ASSERT_EQUAL(0,a.sumRawX); TEST_ASSERT_EQUAL(0,a.accumulatedSamples);
  TEST_ASSERT_TRUE(std::abs(m.correctedSumX(a)) < 0.00001);
  TEST_ASSERT_TRUE(std::abs(m.correctedSumY(a)) < 0.00001);
  TEST_ASSERT_EQUAL_FLOAT(10,m.biasX);
}

void test_timed_stream_rate_expiry_and_state_preservation()
{
  MotionStream s; MotionEstimator m; setupVelocity(m); FlowState f; TxPort p;
  m.config.heightOverride=0.2f; m.vxEst=3; m.vyImu=-2;
  f.accumulation.add(flow(1));
  const auto before=f;
  TEST_ASSERT_TRUE(s.startTimed(4000000,1));
  TEST_ASSERT_TRUE(s.enabled());
  TEST_ASSERT_TRUE(s.schedule(4000000,4000,m,f)); drain(s,p);
  for(uint32_t t=4001250;t<4200000;t+=1250) TEST_ASSERT_FALSE(s.schedule(t,t/1000,m,f));
  TEST_ASSERT_TRUE(s.schedule(4200000,4200,m,f)); drain(s,p);
  s.tick(4999999); TEST_ASSERT_TRUE(s.enabled());
  s.tick(5000000); TEST_ASSERT_FALSE(s.enabled()); drain(s,p);
  TEST_ASSERT_TRUE(p.output.find("FLOW estimator stream AUTO STOP, duration=1 s\n") != std::string::npos);
  const auto output=p.output;
  s.tick(9000000); s.pump(p); TEST_ASSERT_EQUAL_STRING(output.c_str(),p.output.c_str());
  TEST_ASSERT_FALSE(s.schedule(9000000,9000,m,f));
  TEST_ASSERT_EQUAL_FLOAT(3,m.vxEst); TEST_ASSERT_EQUAL_FLOAT(-2,m.vyImu);
  TEST_ASSERT_TRUE(m.biasCalibrated); TEST_ASSERT_EQUAL_FLOAT(-30,m.biasX);
  TEST_ASSERT_EQUAL_FLOAT(0.2f,m.config.heightOverride);
  TEST_ASSERT_EQUAL_FLOAT(0.001f,m.config.scaleX); TEST_ASSERT_EQUAL_FLOAT(0.002f,m.config.scaleY);
  TEST_ASSERT_EQUAL_FLOAT(0.25f,m.config.correctionGain);
  TEST_ASSERT_EQUAL_MEMORY(&before,&f,sizeof(f));
}

void test_stream_timed_restart_manual_transition_and_status()
{
  MotionStream s; char status[128];
  s.status(status,sizeof(status),0,5); TEST_ASSERT_EQUAL_STRING("enabled=0",status);
  s.start(0); s.tick(4000000000u); TEST_ASSERT_TRUE(s.enabled());
  s.status(status,sizeof(status),0,5); TEST_ASSERT_EQUAL_STRING("enabled=1 rate_hz=5 mode=manual",status);
  TEST_ASSERT_TRUE(s.startTimed(1000,10));
  s.status(status,sizeof(status),3569000,5);
  TEST_ASSERT_EQUAL_STRING("enabled=1 rate_hz=5 mode=timed duration_s=10 remaining_ms=6432",status);
  TEST_ASSERT_TRUE(s.startTimed(4001000,5));
  TEST_ASSERT_EQUAL(5000,s.remainingMs(4001000));
  s.tick(9000999); TEST_ASSERT_TRUE(s.enabled());
  s.tick(9001000); TEST_ASSERT_FALSE(s.enabled());
  s.stop(); TEST_ASSERT_FALSE(s.pending());
  s.startTimed(0,1); s.start(500000); s.tick(10000000);
  TEST_ASSERT_TRUE(s.enabled()); // Manual on removes the timed deadline.
  s.status(status,sizeof(status),10000000,5); TEST_ASSERT_EQUAL_STRING("enabled=1 rate_hz=5 mode=manual",status);
  s.stop(); s.stop(); s.tick(20000000); TEST_ASSERT_FALSE(s.enabled()); TEST_ASSERT_FALSE(s.pending());
}

void test_duration_validation_preserves_active_stream()
{
  uint32_t seconds=7;
  for(const char * bad: {"0","-1","1.5","nan","inf","10x","","3601","4294967296","99999999999999999999"})
  { TEST_ASSERT_FALSE(MotionStream::parseDuration(bad,seconds)); TEST_ASSERT_EQUAL(7,seconds); }
  TEST_ASSERT_FALSE(MotionStream::parseDuration(nullptr,seconds));
  TEST_ASSERT_TRUE(MotionStream::parseDuration("10",seconds)); TEST_ASSERT_EQUAL(10,seconds);
  TEST_ASSERT_TRUE(MotionStream::parseDuration("3600",seconds)); TEST_ASSERT_EQUAL(3600,seconds);
  MotionStream s; s.startTimed(0,10);
  TEST_ASSERT_FALSE(s.startTimed(5000000,0)); TEST_ASSERT_FALSE(s.startTimed(5000000,3601));
  TEST_ASSERT_TRUE(s.enabled()); TEST_ASSERT_EQUAL(5000,s.remainingMs(5000000));
}

void test_timed_expiry_wrap_and_backpressure_notice_order()
{
  MotionStream s; MotionEstimator m; FlowState f; TxPort p;
  const uint32_t start=0xffff0000u;
  s.startTimed(start,1); TEST_ASSERT_TRUE(s.schedule(start,0,m,f));
  s.pump(p); p.room=0;
  s.tick(start+999999u); TEST_ASSERT_TRUE(s.enabled());
  s.tick(start+1000000u); TEST_ASSERT_FALSE(s.enabled());
  const auto output=p.output; s.pump(p); TEST_ASSERT_EQUAL_STRING(output.c_str(),p.output.c_str());
  p.room=64; drain(s,p); // Finish the existing row before queuing AUTO STOP.
  s.tick(start+1001000u); drain(s,p);
  TEST_ASSERT_TRUE(p.output.find("\nFLOW estimator stream AUTO STOP, duration=1 s\n") != std::string::npos);
  s.tick(start+2000000u); TEST_ASSERT_FALSE(s.pending());
}

void test_diagnostic_reset_clears_window_preserves_lifetime_and_estimator()
{
  MotionEstimator m; setupVelocity(m); m.config.heightOverride=0.42f; m.vxEst=9; m.vyImu=-4;
  FlowState f; f.active=true; f.serialIndex=1; f.validFrames=10001; f.invalidFrames=3; f.rateHz=25;
  auto sample=flow(400000000,70,-93); sample.repeatX=1; sample.repeatY=2; sample.field6=100; sample.field12=200;
  f.sample=sample;
  for(unsigned i=0;i<10001;++i) f.accumulation.add(sample);
  MotionStream s; s.startPacket(400000000,8,f,m);
  ++f.validFrames; s.onFrame(400040000,f,m,true);
  const auto before=f; const uint32_t id=f.accumulation.windowId;
  s.resetDiagnostics(400080000,f,m);
  const auto& a=f.accumulation;
  TEST_ASSERT_EQUAL(id+1,a.windowId); TEST_ASSERT_EQUAL(0,a.windowMs(400080000));
  TEST_ASSERT_EQUAL(0,a.accumulatedSamples); TEST_ASSERT_EQUAL_INT64(0,a.sumRawX); TEST_ASSERT_EQUAL_INT64(0,a.sumRawY);
  TEST_ASSERT_EQUAL_INT64(0,a.sumRepeatX); TEST_ASSERT_EQUAL_INT64(0,a.sumRepeatY);
  TEST_ASSERT_EQUAL_UINT64(0,a.sumField6); TEST_ASSERT_EQUAL_UINT64(0,a.sumField12);
  TEST_ASSERT_EQUAL(0,a.accumulatedMismatchFrames); TEST_ASSERT_EQUAL(0,a.equalFields); TEST_ASSERT_EQUAL(0,a.unequalFields);
  TEST_ASSERT_EQUAL(255,a.minField6); TEST_ASSERT_EQUAL(0,a.maxField6);
  TEST_ASSERT_EQUAL(255,a.minField12); TEST_ASSERT_EQUAL(0,a.maxField12);
  TEST_ASSERT_TRUE(m.correctedSumX(a)==0); TEST_ASSERT_TRUE(m.correctedSumY(a)==0);
  TEST_ASSERT_EQUAL(0,s.packetWindow.samples()); TEST_ASSERT_EQUAL(0,s.packetWindow.xMismatch);
  TEST_ASSERT_EQUAL(0,s.packetWindow.unique11); TEST_ASSERT_EQUAL(0,s.packetWindow.invalidFrames);
  for(const auto& stat:s.packetWindow.fields) { TEST_ASSERT_EQUAL(0,stat.count); TEST_ASSERT_TRUE(stat.sum==0 && stat.m2==0); }
  TEST_ASSERT_TRUE(s.packetWindow.correctedX==0 && s.packetWindow.correctedY==0);
  TEST_ASSERT_EQUAL(before.validFrames,f.validFrames); TEST_ASSERT_EQUAL(before.invalidFrames,f.invalidFrames);
  TEST_ASSERT_EQUAL_MEMORY(&before.sample,&f.sample,sizeof(f.sample)); TEST_ASSERT_EQUAL(25,f.rateHz);
  TEST_ASSERT_EQUAL_FLOAT(-30,m.biasX); TEST_ASSERT_EQUAL_FLOAT(7,m.biasY); TEST_ASSERT_TRUE(m.biasCalibrated);
  TEST_ASSERT_EQUAL_FLOAT(0.001f,m.config.scaleX); TEST_ASSERT_EQUAL_FLOAT(0.002f,m.config.scaleY);
  TEST_ASSERT_EQUAL_FLOAT(0.42f,m.config.heightOverride); TEST_ASSERT_EQUAL_FLOAT(0.25f,m.config.correctionGain);
  TEST_ASSERT_EQUAL_FLOAT(9,m.vxEst); TEST_ASSERT_EQUAL_FLOAT(-4,m.vyImu);
  ++f.validFrames; f.accumulation.add(sample); s.onFrame(400120000,f,m,true);
  TEST_ASSERT_EQUAL(1,f.accumulation.accumulatedSamples); TEST_ASSERT_EQUAL(1,s.packetWindow.samples());
  TEST_ASSERT_EQUAL_INT64(70,f.accumulation.sumRawX); TEST_ASSERT_EQUAL(40,a.windowMs(400120000));
  s.tick(408000000); TEST_ASSERT_FALSE(s.enabled()); // Reset retained the capture deadline.
}

void test_reset_start_sequence_drops_pre_reset_cached_snapshot()
{
  MotionEstimator m; setupVelocity(m); FlowState f; MotionStream s; TxPort p;
  for(unsigned i=0;i<12000;++i) f.accumulation.add(flow(0));
  s.startTimed(500000000,8); TEST_ASSERT_TRUE(s.schedule(500000000,500000,m,f));
  // Exact user sequence, with a deliberately cached old row still unsent.
  m.resetEstimator(); s.resetDiagnostics(500000001,f,m); s.startTimed(500000002,8);
  TEST_ASSERT_TRUE(s.schedule(500000002,500000,m,f)); drain(s,p);
  TEST_ASSERT_TRUE(p.output.find("samples=0,")!=std::string::npos);
  TEST_ASSERT_TRUE(p.output.find("window_ms=0,")!=std::string::npos);
  TEST_ASSERT_TRUE(p.output.find("delta_sum_raw_x=0,delta_sum_raw_y=0,delta_sum_corrected_x=0,delta_sum_corrected_y=0")!=std::string::npos);
  TEST_ASSERT_TRUE(p.output.find("12000")==std::string::npos);
  TEST_ASSERT_TRUE(m.biasCalibrated);
}

void test_packet_window_statistics_and_mismatches()
{
  MotionEstimator m; calibrate(m,10,0); FlowState f; FlowPacketWindow w;
  f.invalidFrames=5; f.headerErrors=10;
  w.start(0,1,f,m);
  for(unsigned i=0;i<3;++i)
  {
    f.sample=flow((i+1)*40000,10+10*i,int(i)*4-4);
    f.sample.repeatX=i==1 ? 99:f.sample.rawX;
    f.sample.repeatY=i==1 ? 0:f.sample.rawY+1;
    f.sample.field6=i==1 ? 200:100; f.sample.field12=100; f.sample.field11=i==1 ? 1:0;
    ++f.validFrames; w.add(f.sample.timestampUs,f,m);
    w.add(f.sample.timestampUs,f,m); // Sequence cannot be counted twice.
  }
  f.invalidFrames=7; f.headerErrors=13; w.observe(200000,f);
  w.expire(1000000);
  TEST_ASSERT_EQUAL(3,w.samples()); TEST_ASSERT_EQUAL_INT64(60,w.fields[FlowPacketWindow::X].sum);
  TEST_ASSERT_FLOAT_WITHIN(0.00001,20,w.fields[FlowPacketWindow::X].mean);
  TEST_ASSERT_EQUAL(10,w.fields[FlowPacketWindow::X].minimum); TEST_ASSERT_EQUAL(30,w.fields[FlowPacketWindow::X].maximum);
  TEST_ASSERT_FLOAT_WITHIN(0.00001,std::sqrt(200.0/3),w.fields[FlowPacketWindow::X].stddev());
  TEST_ASSERT_FLOAT_WITHIN(0.00001,std::sqrt(32.0/3),w.fields[FlowPacketWindow::Y].stddev());
  TEST_ASSERT_FLOAT_WITHIN(0.0001,400.0/3,w.fields[FlowPacketWindow::FIELD6].mean);
  TEST_ASSERT_FLOAT_WITHIN(0.0001,std::sqrt(20000.0/9),w.fields[FlowPacketWindow::FIELD6].stddev());
  TEST_ASSERT_EQUAL(100,w.fields[FlowPacketWindow::FIELD12].minimum);
  TEST_ASSERT_EQUAL(1,w.xMismatch); TEST_ASSERT_EQUAL(2,w.yMismatch); TEST_ASSERT_EQUAL(1,w.fieldMismatch);
  TEST_ASSERT_EQUAL(2,w.unique11); TEST_ASSERT_EQUAL(2,w.invalidFrames); TEST_ASSERT_EQUAL(3,w.headerErrors);
  TEST_ASSERT_TRUE(w.correctedX==30 && w.correctedY==0);
  ++f.validFrames; w.add(1040000,f,m); TEST_ASSERT_EQUAL(3,w.samples());
  char text[512]; w.summary(1,text,sizeof(text));
  TEST_ASSERT_NOT_NULL(std::strstr(text,"valid_frames=3,invalid_frames=2"));
  TEST_ASSERT_NOT_NULL(std::strstr(text,"window_ms=1000.000,packet_rate_hz=3"));
}

void test_packet_stream_all_frames_output_timeout_and_frozen_summary()
{
  MotionEstimator m; setupVelocity(m); m.config.heightOverride=0.42f;
  FlowState f; f.active=true; MotionStream s; TxPort p;
  TEST_ASSERT_TRUE(s.startPacket(4000000,1,f,m));
  for(unsigned i=1;i<=5;++i)
  {
    f.sample=flow(4000000+i*40000); f.sample.field6=196; f.sample.field11=3; f.sample.field12=196;
    ++f.validFrames; s.onFrame(f.sample.timestampUs,f,m,true);
  }
  TEST_ASSERT_TRUE(s.schedule(4200000,4200,m,f)); drain(s,p);
  for(const char * key:{"FLOWPKT,timestamp_ms=4200,frame_index=5", "raw_x=70", "repeat_x=70", "repeat_y=-93",
      "field6=196,field11=3,field12=196", "x_match=1,y_match=1,field6_field12_match=1", "corrected_x=100",
      "bias_x=-30", "height_m=", "height_source=manual_override", "gyro_x=", "gyro_y=", "gyro_z=",
      "roll=", "pitch=", "yaw=", "packet=", "samples=5", "delta_sum_raw_x=350", "delta_sum_corrected_x=500"})
    TEST_ASSERT_TRUE_MESSAGE(p.output.find(key)!=std::string::npos,key);
  TEST_ASSERT_FALSE(s.schedule(4201250,4201,m,f));
  s.observe(4999999,f); s.tick(5000000); TEST_ASSERT_FALSE(s.enabled());
  p.room=0; const size_t calls=p.calls; s.pump(p); TEST_ASSERT_EQUAL(calls,p.calls);
  ++f.validFrames; s.onFrame(5040000,f,m,true); TEST_ASSERT_EQUAL(5,s.packetWindow.samples());
  p.room=64;
  for(unsigned i=0;i<FlowPacketWindow::SUMMARY_LINES+2;++i) { s.tick(5040000); drain(s,p); }
  TEST_ASSERT_TRUE(p.output.find("FLOW PACKET WINDOW SUMMARY\n")!=std::string::npos);
  TEST_ASSERT_TRUE(p.output.find("field=repeat_x,samples=5,sum=350")!=std::string::npos);
  TEST_ASSERT_TRUE(p.output.find("FLOW packet stream AUTO STOP, duration=1 s\n")!=std::string::npos);
  const auto output=p.output; s.tick(6000000); s.pump(p); TEST_ASSERT_EQUAL_STRING(output.c_str(),p.output.c_str());
  TEST_ASSERT_EQUAL(0,m.predictions); TEST_ASSERT_EQUAL(0,m.corrections); TEST_ASSERT_EQUAL(1,m.consumedFrames);
  TEST_ASSERT_EQUAL_FLOAT(0.42f,m.config.heightOverride); TEST_ASSERT_EQUAL_FLOAT(-30,m.biasX);
}

void test_packet_stream_batched_parser_frames_not_lost()
{
  MotionEstimator m; FlowState f; FlowUart parser(f); parser.begin(0);
  MotionStream s; s.startPacket(0,1,f,m); SerialBuffer serial;
  for(unsigned i=0;i<8;++i) serial.append();
  while(serial.available()) parser.update(serial,40000,[&](const FlowSample& sample,uint32_t,bool reliable) {
    s.onFrame(sample.timestampUs,f,m,reliable);
  });
  TEST_ASSERT_EQUAL(8,s.packetWindow.samples()); TEST_ASSERT_EQUAL_INT64(560,s.packetWindow.fields[FlowPacketWindow::X].sum);
  TEST_ASSERT_EQUAL(8,f.accumulation.accumulatedSamples); TEST_ASSERT_FALSE(s.packetWindow.timingReliable);
  TEST_ASSERT_FALSE(s.packetWindow.correctedValid()); TEST_ASSERT_EQUAL(0,m.consumedFrames);
  TxPort port;
  TEST_ASSERT_TRUE(s.schedule(40000,40,m,f)); drain(s,port);
  TEST_ASSERT_TRUE(port.output.find("packet=770E4600A3FFC44600A3FF00C499")!=std::string::npos);
  serial.append(); parser.update(serial,80000,[&](const FlowSample& sample,uint32_t,bool reliable) {
    s.onFrame(sample.timestampUs,f,m,reliable);
  });
  TEST_ASSERT_FALSE(s.packetWindow.timingReliable); // Previous frame was buffered.
  serial.append(); parser.update(serial,120000,[&](const FlowSample& sample,uint32_t,bool reliable) {
    s.onFrame(sample.timestampUs,f,m,reliable);
  });
  TEST_ASSERT_TRUE(s.packetWindow.timingReliable);
}

void test_packet_statistics_empty_wide_and_bias_change()
{
  FlowPacketWindow w; FlowState f; MotionEstimator m; char text[512];
  w.start(0,1,f,m); w.expire(1000000);
  w.summary(2,text,sizeof(text)); TEST_ASSERT_NOT_NULL(std::strstr(text,"samples=0,sum=0,mean=NA,min=NA,max=NA,stddev=NA"));
  w.summary(10,text,sizeof(text)); TEST_ASSERT_NOT_NULL(std::strstr(text,"delta_sum_corrected_x=NA"));
  PacketFieldStats field;
  for(unsigned i=0;i<70000;++i) field.add(-32768);
  TEST_ASSERT_EQUAL_INT64(-2293760000LL,field.sum); TEST_ASSERT_FLOAT_WITHIN(0.00001,0,field.stddev());
  calibrate(m,10,0); w.start(2000000,1,f,m);
  f.sample=flow(2040000,20,0); ++f.validFrames; w.add(2040000,f,m);
  m.biasX=15; ++f.validFrames; w.add(2080000,f,m);
  TEST_ASSERT_TRUE(w.biasChanged); TEST_ASSERT_TRUE(w.correctedX==15); // Per-frame active bias, not retroactive.
}

 #include "bias_validation_tests.h"

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_bias_diagnostic_hardware_skips_and_variance);
  RUN_TEST(test_bias_diagnostic_fatal_reasons_progress_and_late_query);
  RUN_TEST(test_bias_timeout_budget_reset_recovery_and_counters);
  RUN_TEST(test_bias_hardware_contamination_then_clean_validation);
  RUN_TEST(test_bias_independent_validation_and_mean_drift);
  RUN_TEST(test_bias_contiguity_motion_timing_and_attitude);
  RUN_TEST(test_bias_validation_diagnostic_no_mutation);
  RUN_TEST(test_bias_and_raw_preservation);
  RUN_TEST(test_calibration_invalid_nonfinite_and_timeout);
  RUN_TEST(test_calibration_spread_reset_and_failure_invalidates_bias);
  RUN_TEST(test_gravity_level_roll_pitch_and_combined);
  RUN_TEST(test_known_acceleration_irregular_dt_one_second);
  RUN_TEST(test_world_acceleration_yaw_transform);
  RUN_TEST(test_dt_stall_nonfinite_and_rollover);
  RUN_TEST(test_flow_signs_scale_gain_and_exactly_once);
  RUN_TEST(test_flow_world_yaw);
  RUN_TEST(test_missing_bias_scales_and_invalid_settings);
  RUN_TEST(test_height_minimum_zero_nan_stale);
  RUN_TEST(test_invalid_stale_flow_and_imu_not_fused);
  RUN_TEST(test_reset_preserves_bias_and_no_decay);
  RUN_TEST(test_parser_batch_callbacks_and_isolation);
  RUN_TEST(test_calibration_ignores_stale_and_batch_and_duplicate);
  RUN_TEST(test_mailbox_snapshot_and_default);
  RUN_TEST(test_analytic_tilt_gravity_and_valid_clock_wrap);
  RUN_TEST(test_no_fusion_during_calibration_and_overflow_rejected);
  RUN_TEST(test_parser_error_recovery_excludes_unreliable_frame);
  RUN_TEST(test_height_override_selection_validation_and_reset);
  RUN_TEST(test_override_scales_velocity_without_changing_height_input);
  RUN_TEST(test_runtime_setting_strict_validation);
  RUN_TEST(test_stream_start_stop_idempotence_and_rate);
  RUN_TEST(test_stream_backpressure_partial_writes_and_no_catchup);
  RUN_TEST(test_stream_output_fields_na_override_and_state_preserved);
  RUN_TEST(test_stream_valid_velocity_and_clock_wrap);
  RUN_TEST(test_corrected_accumulation_uses_active_bias_and_reset);
  RUN_TEST(test_timed_stream_rate_expiry_and_state_preservation);
  RUN_TEST(test_stream_timed_restart_manual_transition_and_status);
  RUN_TEST(test_duration_validation_preserves_active_stream);
  RUN_TEST(test_timed_expiry_wrap_and_backpressure_notice_order);
  RUN_TEST(test_diagnostic_reset_clears_window_preserves_lifetime_and_estimator);
  RUN_TEST(test_reset_start_sequence_drops_pre_reset_cached_snapshot);
  RUN_TEST(test_packet_window_statistics_and_mismatches);
  RUN_TEST(test_packet_stream_all_frames_output_timeout_and_frozen_summary);
  RUN_TEST(test_packet_stream_batched_parser_frames_not_lost);
  RUN_TEST(test_packet_statistics_empty_wide_and_bias_change);
  return UNITY_END();
}
