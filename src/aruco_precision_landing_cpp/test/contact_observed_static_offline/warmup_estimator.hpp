// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "sensor_source.hpp"
#include "frozen_baseline_vertical_task.hpp"
#include "aruco_precision_landing_cpp/target_state_estimator.hpp"
#include <algorithm>
#include <limits>

namespace aruco_precision_landing_cpp::observed_static_offline
{
/**
 * @brief 原视觉CV估计器的离线接线；预热和缺图不依赖未来预测或甲板真值。
 * @details 默认九参数与当前YAML完全相同；小测固定原参数。观测接收时间和估计状态
 * 时间独立保存，拒绝离群点后原KF可预测状态但不得刷新measurement age。
 */
class WarmupEstimator
{
public:
  /** @brief 顺序送入原NED相对观测及图像时刻body位置；缺图不调用KF或修改时间。 */
  void observe(const Json & observation)
  {
    fresh_=false;
    if(!observation.at("available").get<bool>()) {return;}
    const double time=observation.at("time_s");Eigen::Vector3d position;
    for(int k=0;k<3;++k) {position[k]=observation.at("relative_position_ned").at(k).get<double>()+
      observation.at("body_position_ned").at(k).get<double>();}
    const auto & a=observation.at("quaternion_wxyz");
    const Eigen::Quaterniond q(a.at(0).get<double>(),a.at(1).get<double>(),a.at(2).get<double>(),a.at(3).get<double>());
    if(!q.coeffs().allFinite()||std::abs(q.squaredNorm()-1.)>1e-8) {return;}
    const auto updated=estimator_.update(position,time);
    fresh_=updated.status==TargetStateUpdateStatus::kInitialized||updated.status==TargetStateUpdateStatus::kUpdated||
      updated.status==TargetStateUpdateStatus::kReinitialized;
    if(fresh_) {measurement_time_=time;raw_position_=position;attitude_=q;}
  }

  /** @brief 以当前body估计生成原任务反馈；秒/m/mps/rad，不推进估计器、不重标旧状态。 */
  FrozenVerticalInput feedback(const NativeExecutionState & body,double now) const
  {
    FrozenVerticalInput out;out.body=body;out.now_s=now;
    auto & tracking=out.horizontal.tracking;tracking.dt_s=.05;
    tracking.uav_position_xy=body.position_ned_m.head<2>();tracking.uav_velocity_xy=body.velocity_ned_mps.head<2>();
    const double age=measurement_time_?now-*measurement_time_:std::numeric_limits<double>::infinity();
    tracking.visual_fresh=fresh_&&age==0.;tracking.estimate_age_s=age;out.attitude_age_s=age;
    out.short_visual_loss=!tracking.visual_fresh&&age>=.5&&age<2.;
    out.land_status.px4_land_status_valid=true;
    if(!long_loss(now)) {tracking.estimated_state=estimator_.estimate();}
    if(tracking.estimated_state) {
      out.estimator_state_age_s=now-tracking.estimated_state->sample_time_s;
      out.deck_vertical_velocity_ned_mps=tracking.estimated_state->velocity_ned.z();
    }
    if(tracking.visual_fresh) {tracking.raw_visual_position_xy=raw_position_.head<2>();}
    if(measurement_time_) {
      const auto q=attitude_*Eigen::Quaterniond(0.,1.,0.,0.);
      out.deck_roll_rad=std::atan2(2.*(q.w()*q.x()+q.y()*q.z()),1.-2.*(q.x()*q.x()+q.y()*q.y()));
      out.deck_pitch_rad=std::asin(std::clamp(2.*(q.w()*q.y()-q.z()*q.x()),-1.,1.));
    } else {out.deck_roll_rad=out.deck_pitch_rad=std::numeric_limits<double>::quiet_NaN();}
    return out;
  }
  /** @brief 原2s长失门；从未见图也为长失，不能授予下降或terminal资格。 */
  bool long_loss(double now) const {return !measurement_time_||now-*measurement_time_>=2.;}
private:
  TargetStateEstimator estimator_{TargetStateEstimatorParameters{}};
  std::optional<double> measurement_time_;
  Eigen::Vector3d raw_position_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond attitude_{Eigen::Quaterniond::Identity()};
  bool fresh_{false};
};
}
