#include <unity.h>
#include "Sensor/IrObstacleInput.h"
#include <string>
using namespace Espfc;
using Diagnostic::IrObstacle;
void setUp() {}
void tearDown() {}
struct Rig {
  IrObstacle ir;
  uint32_t now=100;
  Rig() { ir.begin("NONE",true); ir.edge(now,true); now+=10000; }
  void frame(unsigned mask, unsigned count=4, int bad=-1) {
    for(unsigned i=0;i<count;++i) {
      ir.edge(now,false);
      now+=(int(i)==bad?600:((mask&(1u<<i))?778:390));
      ir.edge(now,true);
      now+=i+1<count?1000:10000;
    }
    ir.tick(now);
  }
};
void test_startup_and_four_slots() {
  Rig r; TEST_ASSERT_FALSE(r.ir.valid);
  r.frame(13); TEST_ASSERT_TRUE(r.ir.valid); TEST_ASSERT_TRUE(r.ir.raw.valid);
  TEST_ASSERT_EQUAL(13,r.ir.raw.longMask); TEST_ASSERT_EQUAL(1,r.ir.validFrames);
  char code[5]; r.ir.code(code); TEST_ASSERT_EQUAL_STRING("LSLL",code);
  TEST_ASSERT_EQUAL(778,r.ir.raw.width[0]); TEST_ASSERT_EQUAL(390,r.ir.raw.width[1]);
  TEST_ASSERT_EQUAL(0,r.ir.filteredMask);
}
void test_thresholds() {
  TEST_ASSERT_EQUAL(0,IrObstacle::classify(250)); TEST_ASSERT_EQUAL(0,IrObstacle::classify(550));
  TEST_ASSERT_EQUAL(1,IrObstacle::classify(650)); TEST_ASSERT_EQUAL(1,IrObstacle::classify(950));
  for(auto n:{0,249,551,600,649,951,10000}) TEST_ASSERT_EQUAL(-1,IrObstacle::classify(n));
}
void test_hysteresis_independent_slots() {
  Rig r; r.frame(5); r.frame(5); TEST_ASSERT_EQUAL(5,r.ir.filteredMask);
  for(unsigned i=0;i<3;++i) r.frame(0);
  TEST_ASSERT_EQUAL(5,r.ir.filteredMask); r.frame(0); TEST_ASSERT_EQUAL(0,r.ir.filteredMask);
  r.frame(10); r.frame(10); TEST_ASSERT_EQUAL(10,r.ir.filteredMask);
}
void test_polarity() {
  Rig r; r.ir.config.obstacleIsLong=0; r.frame(13); r.frame(13);
  TEST_ASSERT_EQUAL(2,r.ir.filteredMask); TEST_ASSERT_EQUAL(13,r.ir.raw.longMask);
}
void test_bad_width_extra_missing_do_not_update_filter() {
  Rig r; r.frame(15); r.frame(15);
  r.frame(0,4,2); TEST_ASSERT_EQUAL(15,r.ir.filteredMask);
  TEST_ASSERT_EQUAL(1,r.ir.invalidFrames); TEST_ASSERT_EQUAL(1,r.ir.invalidPulses);
  r.frame(0,5); TEST_ASSERT_EQUAL(2,r.ir.invalidFrames);
  r.frame(0,3); TEST_ASSERT_EQUAL(3,r.ir.invalidFrames); TEST_ASSERT_EQUAL(2,r.ir.validFrames);
  TEST_ASSERT_EQUAL(15,r.ir.filteredMask);
  r.frame(0);r.frame(0);r.frame(0);r.frame(0); TEST_ASSERT_EQUAL(0,r.ir.filteredMask);
}
void test_invalid_breaks_consecutive_evidence() {
  Rig r; r.frame(15);r.frame(15,4,0);r.frame(15); TEST_ASSERT_EQUAL(0,r.ir.filteredMask);
  r.frame(15); TEST_ASSERT_EQUAL(15,r.ir.filteredMask);
}
void test_gap_required_and_initial_partial_ignored() {
  Rig r;
  // No observed long HIGH gap: these pulses cannot establish slot alignment.
  r.now=500;
  r.frame(15); TEST_ASSERT_EQUAL(0,r.ir.validFrames);
  r.frame(15); TEST_ASSERT_EQUAL(1,r.ir.validFrames);
}
void test_timeout_and_recovery_no_old_evidence() {
  Rig r;r.frame(15);r.frame(15);
  uint32_t t=r.ir.lastValidUs;
  r.ir.tick(t+349999);TEST_ASSERT_TRUE(r.ir.valid);
  r.ir.tick(t+350000);TEST_ASSERT_FALSE(r.ir.valid);TEST_ASSERT_EQUAL(0,r.ir.filteredMask);
  r.ir.tick(t+1u);TEST_ASSERT_FALSE(r.ir.valid); // micros wrap must not resurrect stale state
  r.now=t+360000;r.frame(15);TEST_ASSERT_TRUE(r.ir.valid);TEST_ASSERT_EQUAL(0,r.ir.filteredMask);
  r.frame(15);TEST_ASSERT_EQUAL(15,r.ir.filteredMask);
}
void test_wrap() {
  Rig r;r.ir.reset();r.now=0xffffd000u;r.ir.edge(r.now,true);r.now+=10000;
  r.frame(9);r.frame(9); TEST_ASSERT_TRUE(r.ir.valid);TEST_ASSERT_EQUAL(9,r.ir.filteredMask);
  r.ir.tick(r.ir.lastValidUs+350000u);TEST_ASSERT_FALSE(r.ir.valid);
}
void test_reset_and_overflow() {
  Rig r;r.frame(15);r.frame(15);r.ir.loseEdges(7);
  TEST_ASSERT_FALSE(r.ir.valid);TEST_ASSERT_EQUAL(7,r.ir.droppedEdges);
  r.frame(15);TEST_ASSERT_FALSE(r.ir.valid);r.frame(15);TEST_ASSERT_TRUE(r.ir.valid);
  r.ir.reset();TEST_ASSERT_FALSE(r.ir.valid);TEST_ASSERT_EQUAL(0,r.ir.validFrames);
  TEST_ASSERT_EQUAL(0,r.ir.raw.sequence);TEST_ASSERT_TRUE(r.ir.active);TEST_ASSERT_EQUAL(2,r.ir.config.blockCount);
}
void test_pending_edges_prevent_early_gap_finish() {
  Rig r;
  for(unsigned i=0;i<4;++i) { r.ir.edge(r.now,false);r.now+=390;r.ir.edge(r.now,true);r.now+=1000; }
  r.ir.tick(r.now+20000,false);TEST_ASSERT_EQUAL(0,r.ir.validFrames);
  r.ir.edge(r.now,false);r.now+=390;r.ir.edge(r.now,true);r.now+=10000;
  r.ir.tick(r.now);TEST_ASSERT_EQUAL(0,r.ir.validFrames);TEST_ASSERT_EQUAL(1,r.ir.invalidFrames);
}
void test_config_validation_and_runtime_only() {
  Diagnostic::IrConfig c;
  TEST_ASSERT_TRUE(c.set("ir_enable","0")); TEST_ASSERT_EQUAL(0,c.enable);
  TEST_ASSERT_TRUE(c.set("ir_obstacle_is_long","0"));
  TEST_ASSERT_TRUE(c.set("ir_block_count","100"));TEST_ASSERT_TRUE(c.set("ir_clear_count","1"));
  TEST_ASSERT_TRUE(c.set("ir_timeout_ms","5000"));
  for(auto v:{"", "0", "-1", "1.2", "nan", "999999999999999999", "101", " 2", "2x"})
    TEST_ASSERT_FALSE(c.set("ir_block_count",v));
  TEST_ASSERT_FALSE(c.set("ir_enable","2"));TEST_ASSERT_FALSE(c.set("ir_timeout_ms","49"));
  Diagnostic::IrConfig fresh;TEST_ASSERT_EQUAL(1,fresh.enable);TEST_ASSERT_EQUAL(350,fresh.timeoutMs);
}
void test_every_configured_pin_is_checked_and_reported() {
  ModelConfig config;
  for(unsigned i=0;i<PIN_COUNT;++i) config.pin[i]=-1;
  TEST_ASSERT_EQUAL_STRING("NONE",Sensor::irPinConflict(config));
  for(unsigned i=0;i<PIN_COUNT;++i) {
    config.pin[i]=9;
    TEST_ASSERT_EQUAL_STRING(Sensor::irPinName(i),Sensor::irPinConflict(config));
    IrObstacle ir;ir.begin(Sensor::irPinConflict(config),true);
    TEST_ASSERT_FALSE(ir.active);TEST_ASSERT_FALSE(ir.valid);
    char text[512];ir.status(text,sizeof(text),0);
    TEST_ASSERT_NOT_NULL(std::strstr(text,"reason=PIN_CONFLICT"));
    TEST_ASSERT_NOT_NULL(std::strstr(text,Sensor::irPinName(i)));
    config.pin[i]=-1;
  }
  IrObstacle ir;ir.begin("NONE",true);TEST_ASSERT_TRUE(ir.active);
  ir.begin("NONE",false);TEST_ASSERT_FALSE(ir.active);
}
struct Port {
  std::string output;
  size_t limit=999;
  size_t write(const uint8_t* data,size_t n) { if(n>limit)n=limit;output.append((const char*)data,n);return n; }
};
void test_stream_backpressure_event_rate_and_timeout() {
  Rig r;r.frame(13);Diagnostic::IrStream stream;Port port;
  TEST_ASSERT_TRUE(stream.start(0,1));stream.schedule(0,0,r.ir);
  TEST_ASSERT_TRUE(stream.pending());stream.pump(port,0);TEST_ASSERT_TRUE(port.output.empty());
  port.limit=3;
  while(stream.pending()) stream.pump(port,64);
  TEST_ASSERT_NOT_NULL(std::strstr(port.output.c_str(),"LSLL"));
  stream.schedule(100000,100,r.ir);TEST_ASSERT_FALSE(stream.pending());
  r.frame(13);stream.schedule(199999,199,r.ir);TEST_ASSERT_TRUE(stream.pending());
  while(stream.pending()) stream.pump(port,64);
  stream.tick(999999);TEST_ASSERT_TRUE(stream.enabled);
  stream.tick(1000000);TEST_ASSERT_FALSE(stream.enabled);
  while(stream.pending()) stream.pump(port,64);
  TEST_ASSERT_NOT_NULL(std::strstr(port.output.c_str(),"AUTO STOP"));
  TEST_ASSERT_EQUAL(2,r.ir.validFrames);TEST_ASSERT_EQUAL(13,r.ir.filteredMask);
}
void test_stream_restart_off_wrap_invalid_duration() {
  Diagnostic::IrStream s;
  TEST_ASSERT_FALSE(s.start(0,0));TEST_ASSERT_FALSE(s.start(0,3601));
  s.start(0xffff0000u,3600);TEST_ASSERT_EQUAL(3600000,s.remaining(0xffff0000u));
  s.tick(0xffff0000u+3599999999u);TEST_ASSERT_TRUE(s.enabled);
  s.start(10,1);s.tick(1000009);TEST_ASSERT_TRUE(s.enabled);
  s.tick(1000010);TEST_ASSERT_FALSE(s.enabled);s.stop();TEST_ASSERT_FALSE(s.busy());
}
int main(int,char**) {
 UNITY_BEGIN();
 RUN_TEST(test_startup_and_four_slots);RUN_TEST(test_thresholds);RUN_TEST(test_hysteresis_independent_slots);
 RUN_TEST(test_polarity);RUN_TEST(test_bad_width_extra_missing_do_not_update_filter);
 RUN_TEST(test_invalid_breaks_consecutive_evidence);RUN_TEST(test_gap_required_and_initial_partial_ignored);
 RUN_TEST(test_timeout_and_recovery_no_old_evidence);RUN_TEST(test_wrap);RUN_TEST(test_reset_and_overflow);
 RUN_TEST(test_pending_edges_prevent_early_gap_finish);RUN_TEST(test_config_validation_and_runtime_only);
 RUN_TEST(test_every_configured_pin_is_checked_and_reported);RUN_TEST(test_stream_backpressure_event_rate_and_timeout);
 RUN_TEST(test_stream_restart_off_wrap_invalid_duration);
 return UNITY_END();
}
