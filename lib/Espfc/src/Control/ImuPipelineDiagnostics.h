#pragma once
#include <atomic>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <new>
namespace Espfc {
// Single writer per stage/counter; CLI reads atomically without task locks.
struct ImuPipelineDiagnostics {
  enum Stage { ACCEL_DUE,ACCEL_READ,ACCEL_NOTIFY,WORKER,FUSION_SERVICE,FUSION_ATTEMPT,FUSION_DONE,PUBLISH_ATTEMPT,PUBLISHED,PUBLISHED_VALID,ACCEPTED,FLOW_POLL,STAGE_COUNT };
  enum Reason { ACCEL_INACTIVE,ACCEL_READ_FAILED,ACCEL_COPY_BUSY,GYRO_QUEUE_FULL,
    FUSION_INPUT_BUSY,FUSION_NO_SAMPLE,FUSION_DUPLICATE,FUSION_STALE,FUSION_INVALID,
    FUSION_COALESCED,PUBLISH_BUSY,PUBLISH_EXPIRED,PUBLISH_INVALID,FUSION_DISABLED,FUSION_MODE_NONE,PUBLISH_MODE_UNSUPPORTED,PUBLISH_STORAGE_UNAVAILABLE,
    ATT_UNAVAILABLE,ATT_STALE,ATT_NONFINITE,YAW_NONFINITE,GYRO_NONFINITE,ACCEL_NONFINITE,QUAT_NONFINITE,QUAT_INVALID,ATT_FUTURE,ATT_ORDER,ROLL_LIMIT,PITCH_LIMIT,YAW_LIMIT,ATT_RESET,ATT_NO_SNAPSHOT,ATT_INERTIAL_INVALID,
    VELOCITY_TIMING_RETAINED,VELOCITY_RETENTION_EXPIRED,REASON_COUNT };
  struct Timing {
    std::atomic<uint32_t> count{0},last{0},maxGap{0};
    void event(uint32_t t){if(count.load(std::memory_order_relaxed))maxGap.store(std::max(maxGap.load(std::memory_order_relaxed),uint32_t(t-last.load(std::memory_order_relaxed))),std::memory_order_relaxed);last.store(t,std::memory_order_relaxed);count.fetch_add(1,std::memory_order_relaxed);}
  };
  struct Data {Timing stages[STAGE_COUNT];std::atomic<uint32_t> reasons[REASON_COUNT]{};};
  // Fixed lifetime diagnostics storage; failure never changes control behavior.
  std::unique_ptr<Data> data{new(std::nothrow) Data};
  void event(Stage stage,uint32_t t){if(data)data->stages[stage].event(t);}
  uint32_t maxGap(Stage stage)const{return data?data->stages[stage].maxGap.load():0;}
  uint32_t count(Stage stage)const{return data?data->stages[stage].count.load():0;}
  uint32_t skipped(Reason reason)const{return data?data->reasons[reason].load():0;}
  void skip(Reason r,uint32_t n=1){if(data)data->reasons[r].fetch_add(n,std::memory_order_relaxed);}
  template<class S>void print(S& s,char* b,size_t n,uint32_t now)const {
    static const char* names[]={"accel_due","accel_read_success","accel_notification","worker_visit","fusion_service","fusion_update_attempt","fusion_update_done","imu_publish_attempt","imu_publish_success","imu_publish_valid_success","imu_accepted","flow_poll"};
    static const char* failures[]={"accel_inactive","accel_read_failed","accel_mailbox_publish_busy","gyro_event_queue_full_observations","fusion_accel_mailbox_busy","fusion_no_accel_sample","fusion_duplicate_accel_sequence","fusion_accel_stale","fusion_accel_invalid","fusion_coalesced_accel_samples","imu_publish_mailbox_busy","imu_publish_pending_expired","imu_publish_invalid_snapshot","fusion_accel_disabled","fusion_mode_none","imu_publish_unsupported_fusion_mode","imu_publish_storage_unavailable","attitude_soft_unavailable","attitude_stale","attitude_nonfinite","yaw_nonfinite","gyro_nonfinite","accel_nonfinite","quaternion_nonfinite","quaternion_invalid","attitude_timestamp_future","attitude_timestamp_order","attitude_roll_limit","attitude_pitch_limit","yaw_rate_limit","attitude_explicit_reset","attitude_no_valid_snapshot","inertial_state_nonfinite","velocity_retained_timing_glitch","velocity_retention_expired"};
    std::snprintf(b,n,"imu_pipeline_diagnostics_allocated=%d\n",int(bool(data)));s.print(b);
    if(!data)return;
    std::snprintf(b,n,"velocity_retained_timing_glitch=%lu velocity_retention_expired=%lu\n",(unsigned long)skipped(VELOCITY_TIMING_RETAINED),(unsigned long)skipped(VELOCITY_RETENTION_EXPIRED));s.print(b);
    for(unsigned i=0;i<STAGE_COUNT;++i){const auto& t=data->stages[i];const auto count=t.count.load();const uint32_t last=t.last.load();const uint32_t age=int32_t(now-last)<0?0:uint32_t(now-last);std::snprintf(b,n,"imu_pipeline_%s_count=%lu max_interval_us=%lu age_us=%lu\n",names[i],(unsigned long)count,(unsigned long)t.maxGap.load(),(unsigned long)(count?age:UINT32_MAX));s.print(b);}
    for(unsigned i=0;i<REASON_COUNT;++i){std::snprintf(b,n,"imu_pipeline_%s=%lu\n",failures[i],(unsigned long)data->reasons[i].load());s.print(b);}
  }
};
}
