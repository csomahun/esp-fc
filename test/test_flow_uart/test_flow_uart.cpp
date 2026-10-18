#include <unity.h>
#include "Device/FlowUart.h"
#include "Control/SerialVisitSchedule.h"
#include <vector>

using namespace Espfc::Device;

const uint8_t frames[][14] = {
  {0x77,0x0E,0,0,0,0,0xFF,0,0,0,0,0,0xFF,0x99},
  {0x77,0x0E,0xE8,0xFF,0xF1,0xFF,0xE9,0xE8,0xFF,0xF1,0xFF,0,0xE9,0x99},
  {0x77,0x0E,0xE0,0xFE,0x12,0,0xD4,0xE0,0xFE,0x12,0,0,0xD4,0x99},
  {0x77,0x0E,0x26,1,0xEF,0xFE,0xDB,0x26,1,0xEF,0xFE,0,0xDB,0x99},
};

struct FakeSerial
{
  std::vector<uint8_t> data;
  size_t pos = 0;
  unsigned reads = 0;
  int available() { return data.size() - pos; }
  int read() { ++reads; return available() ? data[pos++] : -1; }
  void append(const uint8_t * bytes, size_t length) { data.insert(data.end(), bytes, bytes + length); }
};

void setUp() {}
void tearDown() {}

void feed(FlowUart& parser, const uint8_t * frame, uint32_t now)
{
  for(size_t i = 0; i < 14; ++i) parser.push(frame[i], now);
}

void test_captured_packets()
{
  FlowState state; FlowUart parser(state); parser.begin(0);
  const int x[] = {0, -24, -288, 294};
  const int y[] = {0, -15, 18, -273};
  for(int i = 0; i < 4; ++i)
  {
    feed(parser, frames[i], 40000u * i);
    TEST_ASSERT_EQUAL(x[i], state.sample.rawX);
    TEST_ASSERT_EQUAL(y[i], state.sample.rawY);
    TEST_ASSERT_EQUAL(x[i], state.sample.repeatX);
    TEST_ASSERT_EQUAL(y[i], state.sample.repeatY);
    TEST_ASSERT_EQUAL(frames[i][6], state.sample.field6);
    TEST_ASSERT_EQUAL(frames[i][11], state.sample.field11);
    TEST_ASSERT_EQUAL(frames[i][12], state.sample.field12);
    TEST_ASSERT_EQUAL_MEMORY(frames[i], state.sample.packet, 14);
    TEST_ASSERT_EQUAL(40000u * i, state.sample.timestampUs);
    TEST_ASSERT_TRUE(state.sample.valid);
  }
  TEST_ASSERT_EQUAL(4, state.validFrames);
  TEST_ASSERT_EQUAL(0, state.mismatchFrames);
  TEST_ASSERT_EQUAL(0, state.invalidFrames);
}

void test_split_batch_and_bounded_reads()
{
  for(size_t split = 1; split < 14; ++split)
  {
    FlowState state; FlowUart parser(state); parser.begin(0); FakeSerial serial;
    serial.append(frames[1], split);
    parser.update(serial, 1000);
    TEST_ASSERT_EQUAL(0, state.validFrames);
    serial.append(frames[1] + split, 14 - split);
    parser.update(serial, 2000);
    TEST_ASSERT_EQUAL(1, state.validFrames);
    for(int n = 0; n < 10; ++n) serial.append(frames[2], 14);
    const unsigned before = serial.reads;
    parser.update(serial, 40000);
    TEST_ASSERT_EQUAL(64, serial.reads - before);
    while(serial.available()) parser.update(serial, 40000);
    TEST_ASSERT_EQUAL(11, state.validFrames);
    const unsigned reads = serial.reads;
    parser.update(serial, 50000);
    TEST_ASSERT_EQUAL(reads, serial.reads);
  }
}

void test_garbage_header_footer_and_recovery()
{
  FlowState state; FlowUart parser(state); parser.begin(0);
  for(uint8_t byte: {0xAA,0x00,0x99,0x77,0x77}) parser.push(byte, 0);
  // The second 77 is retained as the start of this packet.
  for(size_t i = 1; i < 14; ++i) parser.push(frames[1][i], 1000);
  TEST_ASSERT_EQUAL(1, state.validFrames);
  TEST_ASSERT_EQUAL(4, state.headerErrors);
  TEST_ASSERT_EQUAL(1, state.invalidFrames);
  uint8_t bad[14]; std::memcpy(bad, frames[2], 14); bad[13] = 0;
  feed(parser, bad, 2000);
  feed(parser, frames[3], 3000);
  TEST_ASSERT_EQUAL(2, state.validFrames);
  TEST_ASSERT_EQUAL(1, state.footerErrors);
  TEST_ASSERT_EQUAL(2, state.invalidFrames);
  TEST_ASSERT_EQUAL(294, state.sample.rawX);
}

void test_deleted_and_inserted_byte_resynchronization()
{
  for(size_t corrupt = 2; corrupt < 14; ++corrupt)
  {
    for(bool insert: {false, true})
    {
      FlowState state; FlowUart parser(state); parser.begin(0);
      for(size_t i = 0; i < 14; ++i)
      {
        if(i == corrupt && insert) parser.push(0xAA, 0);
        if(i != corrupt || insert) parser.push(frames[1][i], 0);
      }
      feed(parser, frames[2], 40000);
      TEST_ASSERT_EQUAL(1, state.validFrames);
      TEST_ASSERT_EQUAL(-288, state.sample.rawX);
      TEST_ASSERT_TRUE(state.invalidFrames > 0);
    }
  }
}

void test_embedded_header_unknown_fields_and_mismatch()
{
  FlowState state; FlowUart parser(state); parser.begin(0);
  uint8_t frame[14]; std::memcpy(frame, frames[0], 14);
  frame[2] = 0x77; frame[3] = 0x0E; // legitimate payload contains full header
  frame[4] = 0; frame[5] = 0x80;
  frame[7] = 0xFF; frame[8] = 0x7F;
  frame[9] = 0xFF; frame[10] = 0xFF;
  frame[6] = 0x99; frame[11] = 0x77; frame[12] = 0x0E;
  feed(parser, frame, 0);
  TEST_ASSERT_EQUAL(1, state.validFrames);
  TEST_ASSERT_EQUAL(0x0E77, state.sample.rawX);
  TEST_ASSERT_EQUAL(-32768, state.sample.rawY);
  TEST_ASSERT_EQUAL(32767, state.sample.repeatX);
  TEST_ASSERT_EQUAL(-1, state.sample.repeatY);
  TEST_ASSERT_EQUAL(0x99, state.sample.field6);
  TEST_ASSERT_EQUAL(0x77, state.sample.field11);
  TEST_ASSERT_EQUAL(0x0E, state.sample.field12);
  TEST_ASSERT_EQUAL(1, state.mismatchFrames);
  TEST_ASSERT_EQUAL_MEMORY(frame, state.sample.packet, 14);
}

void test_timeout_staleness_rate_and_rollover()
{
  FlowState state; FlowUart parser(state);
  const uint32_t start = 0xFFFF0000u;
  parser.begin(start);
  for(unsigned n = 0; n < 25; ++n) feed(parser, frames[0], start + n * 40000u);
  parser.tick(start + 1000000u);
  TEST_ASSERT_EQUAL(25, state.rateHz);
  TEST_ASSERT_TRUE(state.sample.valid);
  parser.tick(start + 1210000u);
  TEST_ASSERT_FALSE(state.sample.valid);
  parser.push(0x77, start + 1300000u);
  parser.push(0x0E, start + 1300000u);
  parser.tick(start + 1400000u);
  TEST_ASSERT_EQUAL(1, state.timeoutErrors);
  TEST_ASSERT_EQUAL(1, state.invalidFrames);
  TEST_ASSERT_EQUAL(25, state.validFrames);
  parser.tick(start + 2000000u);
  TEST_ASSERT_EQUAL(0, state.rateHz);
  feed(parser, frames[1], start + 2100000u);
  TEST_ASSERT_TRUE(state.sample.valid);
  TEST_ASSERT_EQUAL(26, state.validFrames);
  parser.begin(0);
  TEST_ASSERT_EQUAL(0, state.validFrames);
  TEST_ASSERT_FALSE(state.sample.valid);
  TEST_ASSERT_FALSE(state.active);
}

void motion(uint8_t * frame, int16_t x, int16_t y, int16_t rx, int16_t ry, uint8_t f6, uint8_t f12)
{
  std::memcpy(frame, frames[0], 14);
  const int16_t values[] = {x, y, rx, ry};
  const int offsets[] = {2, 4, 7, 9};
  for(int i = 0; i < 4; ++i)
  {
    const uint16_t v = static_cast<uint16_t>(values[i]);
    frame[offsets[i]] = v & 255;
    frame[offsets[i] + 1] = v >> 8;
  }
  frame[6] = f6; frame[12] = f12;
}

void test_accumulation_example_and_signed_extremes()
{
  FlowState state; FlowUart parser(state); parser.begin(0);
  uint8_t frame[14]; motion(frame, 100, -10, 100, -10, 240, 240);
  for(unsigned i = 0; i < 25; ++i) feed(parser, frame, i * 40000u);
  auto& a = state.accumulation;
  TEST_ASSERT_EQUAL(25, a.accumulatedSamples);
  TEST_ASSERT_EQUAL_INT64(2500, a.sumRawX);
  TEST_ASSERT_EQUAL_INT64(-250, a.sumRawY);
  TEST_ASSERT_EQUAL_INT64(2500, a.sumRepeatX);
  TEST_ASSERT_EQUAL_INT64(-250, a.sumRepeatY);
  TEST_ASSERT_EQUAL_FLOAT(100, a.average(a.sumRawX));
  TEST_ASSERT_EQUAL_FLOAT(-10, a.average(a.sumRawY));
  TEST_ASSERT_EQUAL_FLOAT(240, a.average(a.sumField6));
  TEST_ASSERT_EQUAL_FLOAT(240, a.average(a.sumField12));
  TEST_ASSERT_EQUAL_UINT64(6000, a.sumField6);
  TEST_ASSERT_EQUAL_UINT64(6000, a.sumField12);
  TEST_ASSERT_EQUAL(25, a.equalFields);
  TEST_ASSERT_EQUAL(0, a.accumulatedMismatchFrames);
  a.reset(1000000);
  motion(frame, -32768, 32767, 32767, -32768, 141, 170);
  feed(parser, frame, 1000000);
  TEST_ASSERT_EQUAL_INT64(-32768, a.sumRawX);
  TEST_ASSERT_EQUAL_INT64(32767, a.sumRawY);
  TEST_ASSERT_EQUAL_INT64(32767, a.sumRepeatX);
  TEST_ASSERT_EQUAL_INT64(-32768, a.sumRepeatY);
  TEST_ASSERT_EQUAL(1, a.accumulatedMismatchFrames);
  TEST_ASSERT_EQUAL(1, state.mismatchFrames);
}

void test_field_statistics_and_invalid_exclusion()
{
  FlowState state; FlowUart parser(state); parser.begin(0);
  uint8_t frame[14];
  motion(frame, -100, 10, -99, 11, 141, 170); feed(parser, frame, 0);
  motion(frame, 100, -10, 99, -11, 255, 255); feed(parser, frame, 40000);
  const auto& a = state.accumulation;
  TEST_ASSERT_EQUAL_INT64(0, a.sumRawX);
  TEST_ASSERT_EQUAL_INT64(0, a.sumRawY);
  TEST_ASSERT_EQUAL_INT64(0, a.sumRepeatX);
  TEST_ASSERT_EQUAL_INT64(0, a.sumRepeatY);
  TEST_ASSERT_EQUAL_FLOAT(198, a.average(a.sumField6));
  TEST_ASSERT_EQUAL_FLOAT(212.5, a.average(a.sumField12));
  TEST_ASSERT_EQUAL(141, a.minField6); TEST_ASSERT_EQUAL(255, a.maxField6);
  TEST_ASSERT_EQUAL(170, a.minField12); TEST_ASSERT_EQUAL(255, a.maxField12);
  TEST_ASSERT_EQUAL(1, a.equalFields); TEST_ASSERT_EQUAL(1, a.unequalFields);
  TEST_ASSERT_EQUAL(2, a.accumulatedMismatchFrames);
  frame[13] = 0; feed(parser, frame, 80000);
  parser.push(0x77, 90000); parser.push(0, 90000);
  parser.push(0x77, 100000); parser.tick(200000);
  TEST_ASSERT_EQUAL(3, state.invalidFrames);
  TEST_ASSERT_EQUAL(2, a.accumulatedSamples);
  TEST_ASSERT_EQUAL_UINT64(396, a.sumField6);
  TEST_ASSERT_EQUAL_UINT64(425, a.sumField12);
}

void test_reset_preserves_parser_lifetime_sample_and_rate()
{
  FlowState state; FlowUart parser(state); parser.begin(0);
  state.active = true; state.serialIndex = 1;
  uint8_t frame[14]; motion(frame, 100, -10, -100, 10, 240, 241);
  for(unsigned i = 0; i < 25; ++i) feed(parser, frame, i * 40000u);
  parser.tick(1000000);
  frame[13] = 0; feed(parser, frame, 1000000); frame[13] = 0x99;
  for(size_t i = 0; i < 7; ++i) parser.push(frame[i], 1010000);
  const FlowState before = state;
  state.accumulation.reset(1010000);
  const auto& a = state.accumulation;
  TEST_ASSERT_EQUAL(0, a.accumulatedSamples);
  TEST_ASSERT_EQUAL_INT64(0, a.sumRawX); TEST_ASSERT_EQUAL_INT64(0, a.sumRawY);
  TEST_ASSERT_EQUAL_INT64(0, a.sumRepeatX); TEST_ASSERT_EQUAL_INT64(0, a.sumRepeatY);
  TEST_ASSERT_EQUAL_UINT64(0, a.sumField6); TEST_ASSERT_EQUAL_UINT64(0, a.sumField12);
  TEST_ASSERT_EQUAL(255, a.minField6); TEST_ASSERT_EQUAL(0, a.maxField6);
  TEST_ASSERT_EQUAL(255, a.minField12); TEST_ASSERT_EQUAL(0, a.maxField12);
  TEST_ASSERT_EQUAL(0, a.equalFields); TEST_ASSERT_EQUAL(0, a.unequalFields);
  TEST_ASSERT_EQUAL(0, a.accumulatedMismatchFrames);
  TEST_ASSERT_EQUAL_FLOAT(0, a.average(a.sumRawX));
  TEST_ASSERT_EQUAL_FLOAT(0, a.average(a.sumField6));
  TEST_ASSERT_EQUAL_FLOAT(0, a.average(a.sumField12));
  TEST_ASSERT_EQUAL(0, a.windowMs(1010000));
  TEST_ASSERT_EQUAL(before.validFrames, state.validFrames);
  TEST_ASSERT_EQUAL(before.invalidFrames, state.invalidFrames);
  TEST_ASSERT_EQUAL(before.headerErrors, state.headerErrors);
  TEST_ASSERT_EQUAL(before.footerErrors, state.footerErrors);
  TEST_ASSERT_EQUAL(before.timeoutErrors, state.timeoutErrors);
  TEST_ASSERT_EQUAL(before.mismatchFrames, state.mismatchFrames);
  TEST_ASSERT_EQUAL(25, state.rateHz);
  TEST_ASSERT_EQUAL_MEMORY(before.sample.packet, state.sample.packet, 14);
  TEST_ASSERT_EQUAL(before.sample.timestampUs, state.sample.timestampUs);
  TEST_ASSERT_EQUAL(before.sample.valid, state.sample.valid);
  TEST_ASSERT_TRUE(state.active); TEST_ASSERT_EQUAL(1, state.serialIndex);
  // Reset does not discard a partial packet: it counts when decoding completes.
  for(size_t i = 7; i < 14; ++i) parser.push(frame[i], 1020000);
  TEST_ASSERT_EQUAL(26, state.validFrames);
  TEST_ASSERT_EQUAL(1, a.accumulatedSamples);
  TEST_ASSERT_EQUAL(1, a.accumulatedMismatchFrames);
  TEST_ASSERT_EQUAL(10, a.windowMs(1020000));
  parser.tick(2000000);
  TEST_ASSERT_EQUAL(1, state.rateHz); // original rate window was not reset
}

void test_wide_sums_and_window_clock_rollover()
{
  FlowState state; FlowUart parser(state); parser.begin(0xFFFF0000u);
  uint8_t frame[14]; motion(frame, -32768, 32767, -32768, 32767, 255, 255);
  for(unsigned i = 0; i < 70000; ++i) feed(parser, frame, i);
  const auto& a = state.accumulation;
  TEST_ASSERT_EQUAL_INT64(-2293760000LL, a.sumRawX);
  TEST_ASSERT_EQUAL_INT64(2293690000LL, a.sumRawY);
  TEST_ASSERT_EQUAL_INT64(a.sumRawX, a.sumRepeatX);
  TEST_ASSERT_EQUAL_INT64(a.sumRawY, a.sumRepeatY);
  TEST_ASSERT_EQUAL(70000, a.accumulatedSamples);
  TEST_ASSERT_EQUAL_UINT64(17850000, a.sumField6);
  TEST_ASSERT_EQUAL_FLOAT(-32768, a.average(a.sumRawX));
  TEST_ASSERT_EQUAL(131, a.windowMs(0x00010000u));
}

void test_bad_frame_immediately_invalidates_and_recovers() {
  for(int error=0;error<3;++error) {
    FlowState state; FlowUart parser(state);parser.begin(0);
    feed(parser,frames[1],1000);TEST_ASSERT_TRUE(state.sample.valid);
    if(error==0){parser.push(0x77,2000);parser.push(0,2000);}
    if(error==1){uint8_t bad[14];memcpy(bad,frames[1],14);bad[13]=0;feed(parser,bad,2000);}
    if(error==2){parser.push(0x77,2000);parser.tick(102000);}
    TEST_ASSERT_FALSE(state.sample.valid);
    TEST_ASSERT_EQUAL(1,state.validFrames);
    TEST_ASSERT_EQUAL(1,state.invalidFrames);
    feed(parser,frames[1],150000);TEST_ASSERT_TRUE(state.sample.valid);
    TEST_ASSERT_EQUAL(2,state.validFrames);
  }
}

void test_coherent_axes_and_delayed_fragment_timing() {
 FlowState state;FlowUart parser(state);parser.begin(0);FakeSerial serial;
 unsigned calls=0;bool timing=true;
 auto consume=[&](const FlowSample& f,uint32_t,bool reliable){++calls;timing=reliable;TEST_ASSERT_EQUAL(-24,f.rawX);TEST_ASSERT_EQUAL(-15,f.rawY);};
 serial.append(frames[1],6);parser.update(serial,1000,consume);TEST_ASSERT_EQUAL(0,calls);
 serial.append(frames[1]+6,8);parser.update(serial,8000,consume);TEST_ASSERT_EQUAL(1,calls);TEST_ASSERT_FALSE(timing);TEST_ASSERT_EQUAL(1,state.delayedAssemblyFrames);
 serial.append(frames[1],14);parser.update(serial,48000,consume);TEST_ASSERT_TRUE(timing);
 serial.append(frames[1],14);serial.append(frames[1],14);parser.update(serial,88000,consume);TEST_ASSERT_FALSE(timing);TEST_ASSERT_EQUAL(2,state.bufferedBatchFrames);
}

void test_parser_reports_exact_unreliable_causes_at_normal_frame_intervals(){
 FlowState state;FlowUart parser(state);parser.begin(0);FakeSerial serial;
 bool reliable=false;
 auto cb=[&](const FlowSample&,uint32_t,bool okay){reliable=okay;};
 serial.append(frames[0],14);parser.update(serial,40000,cb);TEST_ASSERT_TRUE(reliable);
 // A single noise byte preceding a complete frame: 15 bytes also marks backlog.
 const uint8_t noise=0;serial.append(&noise,1);serial.append(frames[0],14);
 parser.update(serial,80000,cb);TEST_ASSERT_FALSE(reliable);TEST_ASSERT_EQUAL(3,state.lastTimingFlags);
 TEST_ASSERT_EQUAL_UINT32(1,state.errorBoundaryFrames);
 serial.append(frames[0],7);parser.update(serial,114000,cb);
 serial.append(frames[0]+7,7);parser.update(serial,120000,cb);
 TEST_ASSERT_FALSE(reliable);TEST_ASSERT_EQUAL(4,state.lastTimingFlags);TEST_ASSERT_EQUAL_UINT32(6000,state.sample.assemblyUs);
 serial.append(frames[0],14);parser.update(serial,160000,cb);TEST_ASSERT_TRUE(reliable);
 TEST_ASSERT_EQUAL(0,state.lastTimingFlags);TEST_ASSERT_EQUAL_UINT32(2,state.unreliableFrames);
 TEST_ASSERT_EQUAL_UINT32(120000,state.lastUnreliableUs);
}

void test_priority_flow_polling_and_ordinary_progress(){
 FlowState state;FlowUart parser(state);parser.begin(0);FakeSerial serial;
 unsigned flowVisits=0,ordinary[5]={},callbacks=0;size_t current=0;bool reliable=false;
 for(unsigned visit=0;visit<20;++visit){
  if(visit==2)serial.append(frames[0],7);
  if(visit==3)serial.append(frames[0]+7,7);
  Espfc::SerialVisitSchedule::flow(true,2,5,[&](size_t p){TEST_ASSERT_EQUAL(2,p);++flowVisits;parser.update(serial,visit*1250,[&](const FlowSample&,uint32_t,bool good){++callbacks;reliable=good;});});
  Espfc::SerialVisitSchedule::ordinary(true,2,current,[&]{++ordinary[current];});
  current=Espfc::SerialVisitSchedule::next(current,5);
 }
 TEST_ASSERT_EQUAL_UINT32(20,flowVisits);TEST_ASSERT_EQUAL_UINT32(1,callbacks);
 TEST_ASSERT_EQUAL_UINT32(14,serial.reads);TEST_ASSERT_TRUE(reliable);
 TEST_ASSERT_EQUAL_UINT32(1250,state.sample.assemblyUs);
 TEST_ASSERT_EQUAL_UINT32(0,state.delayedAssemblyFrames);
 for(unsigned p=0;p<5;++p)TEST_ASSERT_EQUAL_UINT32(p==2?0:4,ordinary[p]);
 FlowState oldState;FlowUart oldParser(oldState);oldParser.begin(0);FakeSerial oldSerial;bool oldReliable=true;
 for(unsigned visit=0;visit<20;++visit){
  if(visit==2)oldSerial.append(frames[0],7);
  if(visit==3)oldSerial.append(frames[0]+7,7);
  if(visit%5==2)oldParser.update(oldSerial,visit*1250,[&](const FlowSample&,uint32_t,bool okay){oldReliable=okay;});
 }
 TEST_ASSERT_FALSE(oldReliable);TEST_ASSERT_EQUAL_UINT32(6250,oldState.sample.assemblyUs);
 TEST_ASSERT_EQUAL_UINT32(1,oldState.delayedAssemblyFrames);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_priority_flow_polling_and_ordinary_progress);
  RUN_TEST(test_parser_reports_exact_unreliable_causes_at_normal_frame_intervals);
  RUN_TEST(test_coherent_axes_and_delayed_fragment_timing);
  RUN_TEST(test_bad_frame_immediately_invalidates_and_recovers);
  RUN_TEST(test_captured_packets);
  RUN_TEST(test_split_batch_and_bounded_reads);
  RUN_TEST(test_garbage_header_footer_and_recovery);
  RUN_TEST(test_deleted_and_inserted_byte_resynchronization);
  RUN_TEST(test_embedded_header_unknown_fields_and_mismatch);
  RUN_TEST(test_timeout_staleness_rate_and_rollover);
  RUN_TEST(test_accumulation_example_and_signed_extremes);
  RUN_TEST(test_field_statistics_and_invalid_exclusion);
  RUN_TEST(test_reset_preserves_parser_lifetime_sample_and_rate);
  RUN_TEST(test_wide_sums_and_window_clock_rollover);
  return UNITY_END();
}
