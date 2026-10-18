#pragma once
#include "MotionImuPublisher.h"
#include "Target/QueueAtomic.h"
struct PublicationRig {
 Diagnostic::Mailbox<Diagnostic::ImuSample> input,output;
 ImuPipelineDiagnostics diag;MotionImuPublisher publisher;
 uint32_t now=1000,seq=0,fused=0;bool busy=false;
 void accel(){Diagnostic::ImuSample s;s.valid=true;s.sequence=++seq;s.timestampUs=now;s.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);input.publish(s);}
 bool service(){return publisher.service(input,now,diag,[this](Diagnostic::ImuSample& s){++fused;s.attitude=Quaternion(1,0,0,0);s.gyroTimestampUs=now;s.gyroTimestampValid=true;},[this](const Diagnostic::ImuSample& s){return !busy&&output.publish(s);},[this]{return now;});}
};
void publication_survives_full_control_event_queue_and_wrap(){
 PublicationRig r;QueueAtomic<Event,63> events;
 for(unsigned i=0;i<63;++i)TEST_ASSERT_TRUE(events.push(Event(EVENT_GYRO_READ)));
 TEST_ASSERT_FALSE(events.push(Event(EVENT_ACCEL_READ)));
 Diagnostic::MotionEstimator estimator;estimator.usePublicationDiagnostics(r.diag);
 r.now=0xfffff000u;
 for(unsigned i=0;i<100;++i){r.accel();TEST_ASSERT_TRUE(r.service());
  Diagnostic::ImuSample s;TEST_ASSERT_TRUE(r.output.read(s));
  TEST_ASSERT_EQUAL_UINT32(r.now,s.timestampUs);TEST_ASSERT_EQUAL_UINT32(r.seq,s.sequence);
  estimator.predict(s,r.now);TEST_ASSERT_TRUE(estimator.imuValid);
  r.now+=2500;
 }
 TEST_ASSERT_EQUAL_UINT32(100,r.fused);
 TEST_ASSERT_EQUAL_UINT32(2500,r.diag.maxGap(ImuPipelineDiagnostics::PUBLISHED));
 TEST_ASSERT_EQUAL_UINT32(2500,r.diag.maxGap(ImuPipelineDiagnostics::ACCEPTED));
 TEST_ASSERT_TRUE(events.isFull());
}
void publication_retries_busy_output_without_refusion_or_timestamp_refresh(){
 PublicationRig r;r.accel();const auto original=r.now;r.busy=true;
 TEST_ASSERT_FALSE(r.service());r.now+=2500;r.accel();TEST_ASSERT_FALSE(r.service());
 TEST_ASSERT_EQUAL_UINT32(1,r.fused);r.busy=false;r.now+=2500;TEST_ASSERT_TRUE(r.service());
 Diagnostic::ImuSample s;r.output.read(s);TEST_ASSERT_EQUAL_UINT32(original,s.timestampUs);
 TEST_ASSERT_EQUAL_UINT32(1,s.sequence);TEST_ASSERT_EQUAL_UINT32(1,r.fused);
 TEST_ASSERT_TRUE(r.service());r.output.read(s);TEST_ASSERT_EQUAL_UINT32(2,s.sequence);
 TEST_ASSERT_EQUAL_UINT32(2,r.fused);
 TEST_ASSERT_EQUAL_UINT32(2,r.diag.skipped(ImuPipelineDiagnostics::PUBLISH_BUSY));
 TEST_ASSERT_FALSE(r.service());TEST_ASSERT_EQUAL_UINT32(2,r.fused);
}
void publication_stale_input_and_pending_expire_at_existing_50ms(){
 PublicationRig r;TEST_ASSERT_FALSE(r.service());r.accel();r.busy=true;
 TEST_ASSERT_FALSE(r.service());r.now+=49999;TEST_ASSERT_FALSE(r.service());
 r.now+=1;TEST_ASSERT_FALSE(r.service());
 TEST_ASSERT_EQUAL_UINT32(1,r.diag.skipped(ImuPipelineDiagnostics::PUBLISH_EXPIRED));
 TEST_ASSERT_EQUAL_UINT32(1,r.diag.skipped(ImuPipelineDiagnostics::FUSION_STALE));
 TEST_ASSERT_EQUAL_UINT32(1,r.fused);
 r.accel();r.busy=false;TEST_ASSERT_TRUE(r.service());TEST_ASSERT_EQUAL_UINT32(2,r.fused);
 PublicationRig preempted;preempted.accel();bool delivered=false;
 TEST_ASSERT_FALSE(preempted.publisher.service(preempted.input,preempted.now,preempted.diag,
  [&](Diagnostic::ImuSample& s){preempted.now+=50000;s.gyroTimestampUs=preempted.now;},
  [&](const Diagnostic::ImuSample&){delivered=true;return true;},[&]{return preempted.now;}));
 TEST_ASSERT_FALSE(delivered);TEST_ASSERT_EQUAL_UINT32(1,preempted.diag.skipped(ImuPipelineDiagnostics::PUBLISH_EXPIRED));
}
void publication_accounts_coalescing_invalid_accel_and_empty_input(){
 PublicationRig r;r.accel();r.service();
 for(unsigned i=0;i<5;++i){r.now+=2500;r.accel();}
 TEST_ASSERT_TRUE(r.service());TEST_ASSERT_EQUAL_UINT32(4,r.diag.skipped(ImuPipelineDiagnostics::FUSION_COALESCED));
 auto bad=Diagnostic::ImuSample{};bad.sequence=++r.seq;bad.timestampUs=r.now;bad.valid=true;bad.accel.x=NAN;r.input.publish(bad);
 TEST_ASSERT_FALSE(r.service());TEST_ASSERT_EQUAL_UINT32(1,r.diag.skipped(ImuPipelineDiagnostics::FUSION_INVALID));
 r.now+=2500;r.accel();TEST_ASSERT_TRUE(r.service());
 TEST_ASSERT_EQUAL_UINT32(3,r.fused);
}
void flow_timing_isolated_bad_parser_frame_retains_velocity_and_reanchors(){
 Rig r;r.ready();const auto accepted=r.m.controlVelocity;
 r.frame(0,0,0,0,40000,false);
 TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_TRUE(r.m.controlVelocity.retainedTiming);
 TEST_ASSERT_EQUAL_UINT32(accepted.timestampUs,r.m.controlVelocity.timestampUs);
 TEST_ASSERT_EQUAL_UINT32(1,r.m.gyroCoverage.flowParserUnreliable);
 TEST_ASSERT_EQUAL_UINT32(40000,r.m.gyroCoverage.lastFlowTimingElapsedUs);
 r.frame(0,0,0,0,20000);TEST_ASSERT_TRUE(r.m.controlVelocity.retainedTiming);
 TEST_ASSERT_TRUE(r.m.gyroCoverage.lastFlowTimingFailureFlags&4);
 r.frame(0,0,0,0,20000);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 TEST_ASSERT_FALSE(r.m.controlVelocity.retainedTiming);
 TEST_ASSERT_EQUAL_UINT32(20000,r.m.gyroCoverage.integral.covered);
}
