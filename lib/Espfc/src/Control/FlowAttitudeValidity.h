#pragma once
#include <cmath>
#include <cstdint>
namespace Espfc {
enum class FlowAttitudeReason:uint8_t { OK,UNAVAILABLE,STALE,ATTITUDE_NONFINITE,YAW_NONFINITE,GYRO_NONFINITE,ACCEL_NONFINITE,QUATERNION_NONFINITE,QUATERNION_INVALID,TIMESTAMP_FUTURE,TIMESTAMP_ORDER,ROLL_LIMIT,PITCH_LIMIT,YAW_RATE_LIMIT,EXPLICIT_RESET,NO_SNAPSHOT,INERTIAL_INVALID };
inline const char* flowAttitudeReasonName(FlowAttitudeReason r){static const char* n[]={"none","soft_imu_unavailable","imu_stale","attitude_nonfinite","yaw_nonfinite","gyro_nonfinite","accel_nonfinite","quaternion_nonfinite","quaternion_invalid","timestamp_future","timestamp_order","roll_over_20deg","pitch_over_20deg","yaw_rate_over_0_5rad_s","explicit_estimator_reset","no_valid_snapshot","inertial_state_nonfinite"};return unsigned(r)<17?n[unsigned(r)]:"unknown";}
template<class S> FlowAttitudeReason imuIntegrityReason(const S& s,uint32_t now,bool previous=false,uint32_t previousUs=0){
 using R=FlowAttitudeReason;
 if(!std::isfinite(s.euler.x)||!std::isfinite(s.euler.y))return R::ATTITUDE_NONFINITE;
 if(!std::isfinite(s.euler.z)||!std::isfinite(s.gyro.z))return R::YAW_NONFINITE;
 if(!std::isfinite(s.gyro.x)||!std::isfinite(s.gyro.y))return R::GYRO_NONFINITE;
 if(!std::isfinite(s.accel.x)||!std::isfinite(s.accel.y)||!std::isfinite(s.accel.z))return R::ACCEL_NONFINITE;
 const float n=s.attitude.getMagnitude();
 if(!std::isfinite(n))return R::QUATERNION_NONFINITE;
 if(n<=.5f||n>=1.5f)return R::QUATERNION_INVALID;
 if(int32_t(now-s.timestampUs)<0)return R::TIMESTAMP_FUTURE;
 if(previous&&int32_t(s.timestampUs-previousUs)<0)return R::TIMESTAMP_ORDER;
 if(!s.valid)return previous?R::UNAVAILABLE:R::NO_SNAPSHOT;
 if(uint32_t(now-s.timestampUs)>=50000)return R::STALE;
 return R::OK;
}
template<class S> FlowAttitudeReason flowAttitudeLimits(const S& s){
 if(std::fabs(s.euler.x)>0.349066f)return FlowAttitudeReason::ROLL_LIMIT;
 if(std::fabs(s.euler.y)>0.349066f)return FlowAttitudeReason::PITCH_LIMIT;
 if(std::fabs(s.gyro.z)>2.0f)return FlowAttitudeReason::YAW_RATE_LIMIT;
 return FlowAttitudeReason::OK;
}
template<class S> FlowAttitudeReason flowAttitudeEligibility(const S& s,bool valid,uint32_t now){
 const auto integrity=imuIntegrityReason(s,now);
 if(integrity!=FlowAttitudeReason::OK)return integrity;
 return valid?flowAttitudeLimits(s):FlowAttitudeReason::UNAVAILABLE;
}
}
