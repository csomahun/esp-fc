#pragma once
void gyro_coverage_window_failure_reasons_and_boundaries(){
 using W=FlowGyroWindow;W w;W::Diagnostics d;
 TEST_ASSERT_FALSE(w.integrate(0,1000,&d).valid);TEST_ASSERT_EQUAL(W::NO_HISTORY,d.reason);
 w.add(1000,1,2);TEST_ASSERT_FALSE(w.integrate(0,2000,&d).valid);TEST_ASSERT_EQUAL(W::HISTORY_LATE,d.reason);TEST_ASSERT_EQUAL(-1000,d.oldestMargin);
 TEST_ASSERT_TRUE(w.integrate(1000,6000,&d).valid);TEST_ASSERT_EQUAL(W::OK,d.reason);TEST_ASSERT_EQUAL(5000,d.tail);TEST_ASSERT_EQUAL(1,d.usedSamples);
 TEST_ASSERT_FALSE(w.integrate(1000,6001,&d).valid);TEST_ASSERT_EQUAL(W::TAIL_GAP,d.reason);TEST_ASSERT_EQUAL(5001,d.tail);TEST_ASSERT_EQUAL(0,d.usedSamples);
 TEST_ASSERT_FALSE(w.integrate(1000,1000,&d).valid);TEST_ASSERT_EQUAL(W::FLOW_DT,d.reason);
 TEST_ASSERT_FALSE(w.integrate(1000,121001,&d).valid);TEST_ASSERT_EQUAL(W::FLOW_DT,d.reason);
 TEST_ASSERT_FALSE(w.integrate(1000,999,&d).valid);TEST_ASSERT_EQUAL(W::FLOW_DT,d.reason);
 w.add(11000,1,2);TEST_ASSERT_TRUE(w.integrate(1000,11000,&d).valid);TEST_ASSERT_EQUAL(10000,d.maxSpacing);
 w.add(21001,1,2);TEST_ASSERT_FALSE(w.integrate(11000,21001,&d).valid);TEST_ASSERT_EQUAL(W::INTERNAL_GAP,d.reason);TEST_ASSERT_EQUAL(10001,d.maxSpacing);
 // Existing check uses the full future bracket, even with a small endpoint tail.
 TEST_ASSERT_FALSE(w.integrate(11000,12000,&d).valid);TEST_ASSERT_EQUAL(W::INTERNAL_GAP,d.reason);TEST_ASSERT_EQUAL(1000,d.tail);
 W bracket;bracket.add(0,1,1);bracket.add(10000,1,1);
 TEST_ASSERT_FALSE(bracket.integrate(0,6000,&d).valid);TEST_ASSERT_EQUAL(W::TAIL_GAP,d.reason);TEST_ASSERT_EQUAL(0,d.usedSamples);
 TEST_ASSERT_TRUE(bracket.integrate(0,5000,&d).valid);TEST_ASSERT_EQUAL(W::OK,d.reason);
}
void gyro_coverage_history_overwrite_order_and_wrap(){
 using W=FlowGyroWindow;W w;W::Diagnostics d;
 for(unsigned i=0;i<=192;++i)w.add(i*1000,1,1);
 TEST_ASSERT_FALSE(w.integrate(0,10000,&d).valid);TEST_ASSERT_EQUAL(W::BUFFER_OVERFLOW,d.reason);TEST_ASSERT_EQUAL(192,d.fill);TEST_ASSERT_EQUAL(1,d.overwrites);
 TEST_ASSERT_TRUE(w.integrate(190000,192000,&d).valid);TEST_ASSERT_EQUAL(W::OK,d.reason);
 TEST_ASSERT_FALSE(w.integrate(uint32_t(-1000),10000,&d).valid);TEST_ASSERT_EQUAL(W::HISTORY_LATE,d.reason); // predates even the original history
 w.add(192000,2,2);w.integrate(190000,192000,&d);TEST_ASSERT_EQUAL(1,d.duplicates);TEST_ASSERT_EQUAL(0,d.orderErrors);
 w.add(500,1,1);TEST_ASSERT_FALSE(w.integrate(0,1000,&d).valid);TEST_ASSERT_EQUAL(W::ORDER_ERROR,d.reason);TEST_ASSERT_EQUAL(1,d.orderErrors);
 w.add(1000,1,1);TEST_ASSERT_TRUE(w.integrate(500,1000,&d).valid);TEST_ASSERT_EQUAL(W::OK,d.reason);
 w.add(2000,NAN,0);TEST_ASSERT_FALSE(w.integrate(1000,2000,&d).valid);TEST_ASSERT_EQUAL(W::IMU_INVALID,d.reason);
 w.clear();TEST_ASSERT_FALSE(w.integrate(0,1000,&d).valid);TEST_ASSERT_EQUAL(W::NO_HISTORY,d.reason);
 W wrap;wrap.add(UINT32_MAX-999,1,2);wrap.add(0,1,2);wrap.add(1000,1,2);
 TEST_ASSERT_TRUE(wrap.integrate(UINT32_MAX-999,1000,&d).valid);TEST_ASSERT_EQUAL(W::OK,d.reason);TEST_ASSERT_EQUAL(0,d.orderErrors);TEST_ASSERT_EQUAL(1000,d.minSpacing);
}
void gyro_coverage_spacing_and_integral_identity(){
 FlowGyroWindow w;FlowGyroWindow::Diagnostics d;
 for(uint32_t t:{0u,1000u,3000u,6000u})w.add(t,1,2);
 const auto plain=w.integrate(0,7000);const auto logged=w.integrate(0,7000,&d);
 TEST_ASSERT_TRUE(logged.valid);TEST_ASSERT_EQUAL(plain.valid,logged.valid);TEST_ASSERT_EQUAL_FLOAT(plain.roll,logged.roll);TEST_ASSERT_EQUAL_FLOAT(plain.pitch,logged.pitch);
 TEST_ASSERT_EQUAL(plain.covered,logged.covered);TEST_ASSERT_EQUAL(plain.tail,logged.tail);TEST_ASSERT_EQUAL(plain.samples,logged.samples);
 TEST_ASSERT_EQUAL(1000,d.minSpacing);TEST_ASSERT_EQUAL(3000,d.maxSpacing);TEST_ASSERT_EQUAL(6000,d.spacingSum);TEST_ASSERT_EQUAL(3,d.spacingCount);TEST_ASSERT_EQUAL(4,d.usedSamples);TEST_ASSERT_EQUAL(1000,d.tail);
 w.add(17000,1,2);w.add(40000,1,2);
 const auto failed=w.integrate(0,40000,&d);TEST_ASSERT_FALSE(failed.valid);TEST_ASSERT_EQUAL(6000,failed.covered);TEST_ASSERT_EQUAL(3,d.usedSamples);
 TEST_ASSERT_EQUAL(23000,d.maxSpacing);TEST_ASSERT_EQUAL(FlowGyroWindow::INTERNAL_GAP,d.reason); // largest, not just first offending gap
}
static void gyroCoverageFlowOnly(Rig& r,uint32_t dt){r.now+=dt;Device::FlowSample sample;sample.valid=true;sample.timestampUs=r.now;r.m.onFlow(sample,++r.seq,{1,r.now,true},r.now);}
void gyro_coverage_estimator_priming_stale_and_counters(){
 using W=FlowGyroWindow;Rig r;r.frame(0,0);TEST_ASSERT_EQUAL(W::PRIMING,r.m.gyroCoverage.reason);r.frame(0,0);TEST_ASSERT_EQUAL(W::OK,r.m.gyroCoverage.reason);
 r.frame(0,0,0,0,40000,false);TEST_ASSERT_EQUAL(W::FLOW_DT,r.m.gyroCoverage.reason);
 r.frame(0,0);TEST_ASSERT_EQUAL(W::PRIMING,r.m.gyroCoverage.reason);r.frame(0,0);TEST_ASSERT_EQUAL(W::OK,r.m.gyroCoverage.reason);
 TEST_ASSERT_EQUAL(2,r.m.gyroCoverage.counts[W::PRIMING]);TEST_ASSERT_EQUAL(W::PRIMING,r.m.gyroCoverage.lastFailure);
 gyroCoverageFlowOnly(r,40000);TEST_ASSERT_EQUAL(W::TAIL_GAP,r.m.gyroCoverage.reason);TEST_ASSERT_EQUAL(40000,r.m.gyroCoverage.window.tail);TEST_ASSERT_FALSE(r.m.controlVelocity.gyroTimingValid);
 gyroCoverageFlowOnly(r,40000);TEST_ASSERT_EQUAL(W::IMU_INVALID,r.m.gyroCoverage.reason);TEST_ASSERT_EQUAL(W::TAIL_GAP,r.m.gyroCoverage.window.reason);
 TEST_ASSERT_EQUAL(1,r.m.gyroCoverage.counts[W::TAIL_GAP]);TEST_ASSERT_EQUAL(1,r.m.gyroCoverage.counts[W::IMU_INVALID]);
 r.ready();r.frame(0,0,0,0,130000);TEST_ASSERT_EQUAL(W::FLOW_DT,r.m.gyroCoverage.reason);TEST_ASSERT_EQUAL(W::FLOW_DT,r.m.gyroCoverage.window.reason);
 r.frame(0,0,0,0,1000);TEST_ASSERT_EQUAL(W::FLOW_DT,r.m.gyroCoverage.reason);
 auto old=r.m.gyroCoverage.counts[W::FLOW_DT];Device::FlowSample duplicate;duplicate.valid=true;duplicate.timestampUs=r.now;r.m.onFlow(duplicate,r.seq,{1,r.now,true},r.now);
 TEST_ASSERT_EQUAL(old,r.m.gyroCoverage.counts[W::FLOW_DT]);
}
void gyro_coverage_publication_consumption_and_update_gaps(){
 GyroPublicationDiagnostics p;p.observe(UINT32_MAX-999);p.observe(0);p.observe(2000);
 TEST_ASSERT_EQUAL(2000,p.lastGapUs);TEST_ASSERT_EQUAL(2000,p.maxGapUs);TEST_ASSERT_EQUAL(3000,p.totalGapUs);TEST_ASSERT_EQUAL(3,p.count);
 Rig r;r.ready();auto sample=r.m.imu;const auto accepted=r.m.gyroCoverage.acceptedUpdates;
 sample.gyroPublication=p;sample.gyroTimestampValid=true;sample.gyroTimestampUs=r.now+1;r.m.predict(sample,r.now+1);
 TEST_ASSERT_EQUAL(1,r.m.gyroCoverage.duplicateSequences);TEST_ASSERT_EQUAL(accepted,r.m.gyroCoverage.acceptedUpdates);TEST_ASSERT_EQUAL(3,r.m.gyroCoverage.publication.count);
 p.observe(4000);p.observe(5000);sample.gyroPublication=p;sample.sequence=++r.imuSeq;sample.timestampUs=sample.gyroTimestampUs=r.now+2000;r.m.predict(sample,r.now+2000);
 TEST_ASSERT_EQUAL(1,r.m.gyroCoverage.skippedPublications);TEST_ASSERT_EQUAL(accepted+1,r.m.gyroCoverage.acceptedUpdates);
 sample.valid=false;sample.euler.x=NAN;sample.sequence=++r.imuSeq;r.m.predict(sample,r.now+3000);TEST_ASSERT_EQUAL(1,r.m.gyroCoverage.invalidUpdates);
 gyroCoverageFlowOnly(r,40000);TEST_ASSERT_EQUAL(FlowGyroWindow::IMU_INVALID,r.m.gyroCoverage.reason);TEST_ASSERT_EQUAL(FlowGyroWindow::IMU_INVALID,r.m.gyroCoverage.window.reason);
 r.m.gyroCoverage.serialVisit(1000,true);r.m.gyroCoverage.serialVisit(9000,false);r.m.gyroCoverage.serialVisit(20000,true);
 TEST_ASSERT_EQUAL(11000,r.m.gyroCoverage.maxSerialGapUs);TEST_ASSERT_EQUAL(1,r.m.gyroCoverage.mailboxReadMisses);
}
struct GyroCoverageText {std::string text;void print(const char* s){text+=s;}};
void gyro_coverage_encoding_cli_and_snapshot(){
 Rig r;r.ready();auto d=r.m.gyroCoverage;FlowGyroCoverageDiagnostics before;memcpy(&before,&d,sizeof(d));int16_t words[8];d.encode(words,r.now);
 TEST_ASSERT_EQUAL_MEMORY(&before,&d,sizeof(d));TEST_ASSERT_EQUAL(400,words[0]);TEST_ASSERT_EQUAL(400,words[1]);TEST_ASSERT_EQUAL(1000,words[2]);TEST_ASSERT_EQUAL(0,words[3]);TEST_ASSERT_EQUAL(40,words[4]);TEST_ASSERT_EQUAL(0,words[6]);TEST_ASSERT_BITS(1,1,uint16_t(words[7]));
 GyroCoverageText s;char b[1600];d.print(s,b,sizeof(b),r.now);TEST_ASSERT_EQUAL_MEMORY(&before,&d,sizeof(d));
 for(const char* key:{"last_failure=first_or_reprime","used_samples=40","min_spacing_us=1000","max_spacing_us=1000","mean_spacing_us=1000.000","history_capacity=192","frames_tail_too_large=0","max_serial_gap_us=","gyro_publication_attempts="})TEST_ASSERT_NOT_NULL(strstr(s.text.c_str(),key));
 auto in=r.input();in.gyroCoverage=d;FlowHold hold;hold.update(in,gates(),r.now);
 GyroCoverageText copied;hold.telemetry.gyroCoverage.print(copied,b,sizeof(b),r.now);TEST_ASSERT_EQUAL_STRING(s.text.c_str(),copied.text.c_str());
 d.reason=FlowGyroWindow::IMU_INVALID;d.window.reason=FlowGyroWindow::TAIL_GAP;d.window.tail=60000;d.encode(words,r.now+120000);
 TEST_ASSERT_EQUAL(32767,words[3]);TEST_ASSERT_EQUAL(9,uint16_t(words[6])&255);TEST_ASSERT_EQUAL(5,uint16_t(words[6])>>8);TEST_ASSERT_BITS(0x8000,0x8000,uint16_t(words[7]));
 FlowGyroCoverageDiagnostics empty;empty.encode(words,0);TEST_ASSERT_EQUAL(-1,words[3]);TEST_ASSERT_EQUAL(-32768,words[5]);TEST_ASSERT_BITS(0x8000,0x8000,uint16_t(words[7]));
}
