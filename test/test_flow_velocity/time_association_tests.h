void flow_gyro_copy_timestamp_not_accel_timestamp(){
 Diagnostic::MotionEstimator m;m.biasCalibrated=true;
 for(uint32_t t=100000;t<=160000;t+=1000){
   Diagnostic::ImuSample imu;imu.valid=true;imu.sequence=t;imu.timestampUs=t-5000;
   imu.gyroTimestampUs=t;imu.gyroTimestampValid=true;imu.gyro=VectorFloat((t-100000)*.001f,1,0);
   imu.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);imu.attitude=Quaternion(1,0,0,0);m.predict(imu,t);
   if(t==120000||t==160000){Device::FlowSample s;s.valid=true;s.timestampUs=t;m.onFlow(s,t,{1,t,true},t,true,t+25);}
 }
 TEST_ASSERT_TRUE(m.controlVelocity.gyroTimingValid);
 TEST_ASSERT_FLOAT_WITHIN(.00001,1.58,m.controlVelocity.deltaRoll);
 TEST_ASSERT_EQUAL_UINT32(160000,m.controlVelocity.gyroTimestampUs);
 const auto& r=m.timeTrace.row(1);TEST_ASSERT_EQUAL_UINT32(120000,r.start);TEST_ASSERT_EQUAL_UINT32(120000,r.previous);
 TEST_ASSERT_EQUAL_UINT32(160025,r.publishedObserved);TEST_ASSERT_EQUAL_UINT32(40,r.gyro.samples);
 TEST_ASSERT_EQUAL_UINT32(120000,r.gyro.first);TEST_ASSERT_EQUAL_UINT32(159000,r.gyro.last);
}
void flow_time_trace_first_irregular_missing_delayed_and_wrap(){
 Rig r;r.frame(0,0,1,2,37000);TEST_ASSERT_FALSE(r.m.timeTrace.row(0).timing);
 r.frame(0,0,1,2,44000);TEST_ASSERT_FLOAT_WITHIN(.000001,.044,r.m.controlVelocity.deltaRoll);
 r.frame(0,0,1,2,80000);TEST_ASSERT_FLOAT_WITHIN(.000001,.080,r.m.controlVelocity.deltaRoll);
 // A missing physical frame is unknowable: host sequence only. An 80 ms gap is integrated as 80 ms.
 r.frame(0,0,1,2,40000,false);TEST_ASSERT_TRUE(r.m.controlVelocity.retainedTiming);TEST_ASSERT_FALSE(r.m.timeTrace.row(r.m.timeTrace.count-1).timing);TEST_ASSERT_FALSE(r.m.gyroCoverage.integral.valid);
 r.frame(0,0,1,2,40000);TEST_ASSERT_TRUE(r.m.controlVelocity.retainedTiming);TEST_ASSERT_FALSE(r.m.timeTrace.row(r.m.timeTrace.count-1).timing);
 r.frame(0,0,1,2,40000);TEST_ASSERT_TRUE(r.m.controlVelocity.gyroTimingValid);
 for(unsigned i=0;i<40;++i)r.frame(0,0,1,2,40000);
 TEST_ASSERT_EQUAL(32,r.m.timeTrace.count);TEST_ASSERT_EQUAL(46,r.m.timeTrace.total);
 char text[1024];r.m.timeTrace.format(31,text,sizeof(text));TEST_ASSERT_NOT_NULL(strstr(text,"physical_rx_us=UNKNOWN"));
 FlowGyroWindow w;w.add(UINT32_MAX-999,1,2);w.add(0,1,2);w.add(1000,1,2);
 const auto v=w.integrate(UINT32_MAX-499,500);TEST_ASSERT_TRUE(v.valid);TEST_ASSERT_EQUAL(2,v.samples);
 TEST_ASSERT_EQUAL_UINT32(UINT32_MAX-999,v.first);TEST_ASSERT_EQUAL_UINT32(0,v.last);
}

void flow_time_trace_optical_frame_identity(){
 static_assert(sizeof(Diagnostic::FlowTimeTrace::Row)==108,"Trace row RAM accounting");
 static_assert(sizeof(Diagnostic::FlowTimeTrace)==3468,"Trace RAM accounting");
 Rig r;r.c.enable=0;r.c.velocity.rotEnable=1;
 r.c.velocity.rotXRoll=-9192.99f;r.c.velocity.rotXPitch=189.87f;
 r.c.velocity.rotYRoll=-233.58f;r.c.velocity.rotYPitch=9369.13f;
 ++r.c.revision;r.sync();
 for(unsigned i=0;i<40;++i){
   r.m.biasX=i*.25f;r.m.biasY=-float(i)*.5f;
   r.frame(100+i,-200-int(i),1,2,40000,i!=20);
   const auto& v=r.m.controlVelocity;
   const auto& row=r.m.timeTrace.row(r.m.timeTrace.count-1);
   TEST_ASSERT_EQUAL_UINT32(v.sequence,row.sequence);
   TEST_ASSERT_EQUAL_UINT32(v.timestampUs,row.poll);
   TEST_ASSERT_EQUAL(v.calibrated,row.biasValid);
   TEST_ASSERT_EQUAL(v.gyroTimingValid,row.gyroValid);
   TEST_ASSERT_EQUAL(v.heightValid,row.heightValid);
   TEST_ASSERT_EQUAL(v.rotationValid,row.rotationValid);
   TEST_ASSERT_EQUAL_FLOAT(v.rotX,row.rotX);TEST_ASSERT_EQUAL_FLOAT(v.rotY,row.rotY);
   TEST_ASSERT_EQUAL_FLOAT(v.translationX,row.translationX);TEST_ASSERT_EQUAL_FLOAT(v.translationY,row.translationY);
   TEST_ASSERT_EQUAL_FLOAT(v.correctedX,row.correctedX);
   TEST_ASSERT_EQUAL_FLOAT(v.correctedY,row.correctedY);
   TEST_ASSERT_EQUAL_FLOAT(v.deltaRoll,row.gyro.roll);
   TEST_ASSERT_EQUAL_FLOAT(v.deltaPitch,row.gyro.pitch);
   if(i==0||i==20||i==21){
     TEST_ASSERT_FALSE(row.timing);TEST_ASSERT_FALSE(v.gyroTimingValid);
   } else {TEST_ASSERT_TRUE(row.timing);TEST_ASSERT_TRUE(row.gyro.valid);}
 }
 r.m.biasX=999;r.m.biasY=999; // Query must not reconstruct old values from current bias.
 TEST_ASSERT_EQUAL(32,r.m.timeTrace.count);TEST_ASSERT_EQUAL(40,r.m.timeTrace.total);
 for(unsigned j=0;j<32;++j){
   unsigned i=j+8;const auto& row=r.m.timeTrace.row(j);
   TEST_ASSERT_EQUAL_UINT32(i+1,row.sequence);
   TEST_ASSERT_EQUAL(100+i,row.rawX);TEST_ASSERT_EQUAL(-200-int(i),row.rawY);
   TEST_ASSERT_EQUAL_FLOAT(i*.25f,row.biasX);TEST_ASSERT_EQUAL_FLOAT(-float(i)*.5f,row.biasY);
   TEST_ASSERT_FLOAT_WITHIN(.00001,100+i-i*.25f,row.correctedX);
   TEST_ASSERT_FLOAT_WITHIN(.00001,-200-int(i)+i*.5f,row.correctedY);
 }
 char text[1024];r.m.timeTrace.format(12,text,sizeof(text));
 TEST_ASSERT_NOT_NULL(strstr(text,"raw_x=120 raw_y=-220 bias_x=5 bias_y=-10 corrected_x=115 corrected_y=-210"));
 TEST_ASSERT_NOT_NULL(strstr(text,"timing_valid=0"));
 TEST_ASSERT_NOT_NULL(strstr(text,"gyro_delta_norm="));
 TEST_ASSERT_NOT_NULL(strstr(text,"flow_corrected_norm="));
 TEST_ASSERT_EQUAL_CHAR('\n',text[strlen(text)-1]);
}
