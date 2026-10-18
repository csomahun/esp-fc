#pragma once
#include "FlowGyroWindow.h"
#include "FlowGyroQueue.h"
#include <cstdio>
namespace Espfc {
struct GyroPublicationDiagnostics {
  uint32_t count=0,firstUs=0,lastUs=0,lastGapUs=0,maxGapUs=0,dropped=0,accelReadMisses=0;
  uint64_t totalGapUs=0;
  void observe(uint32_t now){if(count){lastGapUs=now-lastUs;totalGapUs+=lastGapUs;maxGapUs=std::max(maxGapUs,lastGapUs);}else firstUs=now;lastUs=now;++count;}
};
struct FlowGyroCoverageDiagnostics {
  using Reason=FlowGyroWindow::Reason;
  FlowGyroWindow::Diagnostics window;
  FlowGyroWindow::Result integral;
  GyroPublicationDiagnostics publication;
  FlowGyroQueue::Statistics queue;
  uint32_t counts[FlowGyroWindow::REASON_COUNT]={};
  uint32_t frameUs=0,previousUs=0,rawFlowDt=0,publishDelayUs=0;
  uint32_t serialCalls=0,lastSerialUs=0,maxSerialGapUs=0,mailboxReadMisses=0;
  uint32_t predictCalls=0,lastPredictUs=0,maxPredictGapUs=0,duplicateSequences=0,acceptedUpdates=0,invalidUpdates=0;
  uint32_t lastAcceptedUs=0,maxAcceptedGapUs=0,sensorReadMaxGapUs=0,imuAgeUs=0;
  uint32_t observedPublication=0,skippedPublications=0;
  uint32_t flowParserUnreliable=0,flowMeasurementInvalid=0,flowPreviousMissing=0,flowIntervalInvalid=0;
  uint32_t lastFlowTimingFailureUs=0,lastFlowTimingElapsedUs=0;uint8_t lastFlowTimingFailureFlags=0;
  uint32_t imuGraceUses=0,imuGraceExpirations=0;bool imuRetained=false;
  uint16_t flags=0;Reason reason=FlowGyroWindow::PRIMING;
  Reason lastFailure=FlowGyroWindow::OK;bool frameRecorded=false;
  uint32_t lastFailureUs=0,lastFailureGapUs=0,lastFailureTailUs=0;
  static const char* name(Reason r){static const char* const n[]={"coverage_ok","first_or_reprime","no_history","history_begins_too_late","internal_gap_too_large","tail_too_large","timestamp_order_error","required_history_overwritten","flow_dt_or_timing_invalid","imu_invalid_or_stale","producer_queue_overflow"};return unsigned(r)<FlowGyroWindow::REASON_COUNT?n[r]:"unknown";}
  void serialVisit(uint32_t now,bool read){if(serialCalls)maxSerialGapUs=std::max(maxSerialGapUs,uint32_t(now-lastSerialUs));lastSerialUs=now;++serialCalls;if(!read)++mailboxReadMisses;}
  void predictVisit(uint32_t now,const GyroPublicationDiagnostics& p){
    if(predictCalls)maxPredictGapUs=std::max(maxPredictGapUs,uint32_t(now-lastPredictUs));
    lastPredictUs=now;++predictCalls;publication=p;
    if(p.count&&p.count!=observedPublication){if(observedPublication){const uint32_t gap=p.count-observedPublication;if(gap>1&&gap<0x80000000u)skippedPublications+=gap-1;}observedPublication=p.count;}
  }
  void accepted(uint32_t now){if(acceptedUpdates)maxAcceptedGapUs=std::max(maxAcceptedGapUs,uint32_t(now-lastAcceptedUs));lastAcceptedUs=now;++acceptedUpdates;}
  void capture(const FlowGyroWindow::Diagnostics& d,const FlowGyroWindow::Result& r,uint32_t previous,uint32_t elapsed,bool previousKnown,bool measurement,bool reliable,bool timing,bool imu,bool copyClock,uint32_t imuAge,uint32_t publishDelay){
    window=d;integral=r;frameUs=d.end;previousUs=previous;rawFlowDt=elapsed;imuAgeUs=imuAge;publishDelayUs=publishDelay;
    reason=!measurement||!reliable?FlowGyroWindow::FLOW_DT:!previousKnown?FlowGyroWindow::PRIMING:
      !timing||!uint32_t(d.end-d.start)||uint32_t(d.end-d.start)>120000?FlowGyroWindow::FLOW_DT:!imu?FlowGyroWindow::IMU_INVALID:d.reason;
    ++counts[reason];frameRecorded=true;
    if(reason!=FlowGyroWindow::OK){lastFailure=reason;lastFailureUs=d.end;lastFailureGapUs=d.maxSpacing;lastFailureTailUs=d.tail;}
    flags=uint16_t(r.valid&&imu&&timing)|(uint16_t(timing)<<1)|(uint16_t(imu)<<2)|(uint16_t(previousKnown)<<3)|
      (uint16_t(d.fill!=0)<<4)|(uint16_t(d.fill&&d.oldestMargin>=0)<<5)|(uint16_t(d.tailKnown&&d.tail<=5000)<<6)|
      (uint16_t(d.maxSpacing<=10000)<<7)|(uint16_t(d.fill==d.capacity)<<8)|(uint16_t(d.overwrites!=0)<<9)|
      (uint16_t(d.orderErrors!=0)<<10)|(uint16_t(copyClock)<<11)|(uint16_t(reliable)<<12)|(uint16_t(measurement)<<13)|
      (uint16_t(r.valid)<<14);
  }
  static int16_t bounded(int64_t x){return int16_t(std::max<int64_t>(-32768,std::min<int64_t>(32767,x)));}
  void encode(int16_t* d,uint32_t now)const {
    d[0]=bounded(uint32_t(window.end-window.start)/100);d[1]=bounded(integral.covered/100);
    d[2]=bounded(window.maxSpacing);d[3]=window.tailKnown?bounded(window.tail):-1;d[4]=bounded(window.usedSamples);
    d[5]=window.fill?bounded(window.oldestMargin/100):-32768;
    d[6]=int16_t(((uint16_t(window.reason)|(queue.direct?0x80u:0u))<<8)|uint8_t(reason));
    d[7]=int16_t(flags|(uint16_t(!frameRecorded||uint32_t(now-frameUs)>=120000)<<15));
  }
  template<class Stream> void print(Stream& s,char* b,size_t n,uint32_t now)const {
    std::snprintf(b,n,"imu_retained=%d imu_grace_uses=%lu imu_grace_expirations=%lu attitude_grace_uses=%lu yaw_grace_uses=%lu attitude_yaw_grace_expirations=%lu\n",int(imuRetained),(unsigned long)imuGraceUses,(unsigned long)imuGraceExpirations,(unsigned long)imuGraceUses,(unsigned long)imuGraceUses,(unsigned long)imuGraceExpirations);s.print(b);
    std::snprintf(b,n,"flow_timing_parser_unreliable=%lu measurement_invalid=%lu previous_boundary_missing=%lu interval_outside_5_120ms=%lu last_timing_failure_us=%lu elapsed_us=%lu failure_flags=%u\n",(unsigned long)flowParserUnreliable,(unsigned long)flowMeasurementInvalid,(unsigned long)flowPreviousMissing,(unsigned long)flowIntervalInvalid,(unsigned long)lastFlowTimingFailureUs,(unsigned long)lastFlowTimingElapsedUs,unsigned(lastFlowTimingFailureFlags));s.print(b);
    const auto& d=window;
    const uint16_t currentFlags=flags|(uint16_t(!frameRecorded||uint32_t(now-frameUs)>=120000)<<15);
    std::snprintf(b,n,"frame_present=%d history_allocated=%d last_failure=%s last_failure_code=%u last_failure_us=%lu last_failure_gap_us=%lu last_failure_tail_us=%lu\n",int(frameRecorded),int(window.historyAllocated),name(lastFailure),unsigned(lastFailure),(unsigned long)lastFailureUs,(unsigned long)lastFailureGapUs,(unsigned long)lastFailureTailUs);s.print(b);
    std::snprintf(b,n,"FLOW_GYRO_COVERAGE reason=%s code=%u window_reason=%s window_code=%u frame_age_us=%lu frame_start_us=%lu frame_end_us=%lu previous_endpoint_us=%lu effective_dt_us=%lu raw_dt_us=%lu publish_observation_delay_us=%lu flags=%u\n",
      name(reason),unsigned(reason),name(d.reason),unsigned(d.reason),(unsigned long)(now-frameUs),(unsigned long)d.start,(unsigned long)d.end,(unsigned long)previousUs,(unsigned long)(d.end-d.start),(unsigned long)rawFlowDt,(unsigned long)publishDelayUs,unsigned(currentFlags));s.print(b);
    std::snprintf(b,n,"used_samples=%lu points_inside_window=%lu covered_us=%lu tail_known=%d endpoint_tail_us=%lu integral_tail_us=%lu spacing_pairs=%lu min_spacing_us=%lu max_spacing_us=%lu mean_spacing_us=%.3f oldest_us=%lu newest_us=%lu oldest_margin_us=%ld history_fill=%lu history_capacity=%lu\n",
      (unsigned long)d.usedSamples,(unsigned long)d.windowPoints,(unsigned long)integral.covered,int(d.tailKnown),(unsigned long)d.tail,(unsigned long)integral.tail,(unsigned long)d.spacingCount,(unsigned long)d.minSpacing,(unsigned long)d.maxSpacing,d.spacingCount?double(d.spacingSum)/d.spacingCount:0.,(unsigned long)d.oldest,(unsigned long)d.newest,(long)d.oldestMargin,(unsigned long)d.fill,(unsigned long)d.capacity);s.print(b);
    std::snprintf(b,n,"history_added=%lu duplicate_timestamps=%lu overwritten_points=%lu timestamp_order_errors=%lu history_clears=%lu max_added_gap_us=%lu imu_age_us=%lu serial_calls=%lu max_serial_gap_us=%lu serial_visit_age_us=%lu mailbox_read_misses=%lu predict_calls=%lu max_predict_gap_us=%lu duplicate_sequences=%lu accepted_imu_updates=%lu invalid_imu_updates=%lu max_accepted_update_gap_us=%lu sensor_read_max_gap_us=%lu\n",
      (unsigned long)d.added,(unsigned long)d.duplicates,(unsigned long)d.overwrites,(unsigned long)d.orderErrors,(unsigned long)d.clears,(unsigned long)d.maxAddedGap,(unsigned long)imuAgeUs,(unsigned long)serialCalls,(unsigned long)maxSerialGapUs,(unsigned long)(now-lastSerialUs),(unsigned long)mailboxReadMisses,(unsigned long)predictCalls,(unsigned long)maxPredictGapUs,(unsigned long)duplicateSequences,(unsigned long)acceptedUpdates,(unsigned long)invalidUpdates,(unsigned long)maxAcceptedGapUs,(unsigned long)sensorReadMaxGapUs);s.print(b);
    const auto& p=publication;
    std::snprintf(b,n,"gyro_publication_attempts=%lu publication_first_us=%lu publication_last_us=%lu last_publication_gap_us=%lu max_publication_gap_us=%lu mean_publication_rate_hz=%.3f publication_copy_drops=%lu accel_mailbox_read_misses=%lu unobserved_publications=%lu\n",
      (unsigned long)p.count,(unsigned long)p.firstUs,(unsigned long)p.lastUs,(unsigned long)p.lastGapUs,(unsigned long)p.maxGapUs,p.count>1&&p.totalGapUs?double(p.count-1)*1e6/double(p.totalGapUs):0.,(unsigned long)p.dropped,(unsigned long)p.accelReadMisses,(unsigned long)skippedPublications);s.print(b);
    std::snprintf(b,n,"gyro_fifo_produced=%lu inserted=%lu dropped=%lu consumed=%lu fill=%lu capacity=32 max_consumer_lag_us=%lu loss_resets=%lu discarded_before_loss=%lu\n",
      (unsigned long)(queue.inserted+queue.dropped),(unsigned long)queue.inserted,(unsigned long)queue.dropped,(unsigned long)(queue.inserted-queue.fill),(unsigned long)queue.fill,(unsigned long)queue.maxLagUs,(unsigned long)queue.lossResets,(unsigned long)queue.discarded);s.print(b);
    std::snprintf(b,n,"gyro_history_source=%s driver_samples_observed=%lu producer_invalid_samples=%lu driver_read_failures=%lu producer_skipped_samples=%lu queue_allocated=%u sample_interval_min_us=%lu sample_interval_max_us=%lu sample_interval_mean_us=%lu largest_direct_sample_gap_us=%lu\n",
      queue.direct?"direct_gyro":"legacy_fusion",(unsigned long)queue.observed,(unsigned long)queue.invalid,(unsigned long)queue.readFailures,(unsigned long)queue.readFailures,unsigned(queue.allocated),(unsigned long)queue.minInterval,(unsigned long)queue.maxInterval,(unsigned long)queue.meanInterval,(unsigned long)queue.maxInterval);s.print(b);
    for(unsigned i=0;i<FlowGyroWindow::REASON_COUNT;++i){std::snprintf(b,n,"frames_%s=%lu\n",name(Reason(i)),(unsigned long)counts[i]);s.print(b);}
    s.print("window_max_gap_us=10000 tail_limit_us=5000 max_window_us=120000 imu_stale_us=50000; spacing_includes_endpoint_bracket; values_at_snapshot; physical_conversion_and_exposure_times=UNKNOWN\n");
  }
};
}
