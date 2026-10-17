// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <chrono>
#include "../contact_observed_common_offline/observed_common_source.hpp"
#include "aruco_precision_landing_cpp/deck_motion_estimator.hpp"

namespace aruco_precision_landing_cpp::streamed_observation
{
/** @brief 原development/config2参数，NED/m/s/rad；不拟合新参数或修改原资格球。 */
inline DeckMotionEstimatorParameters parameters()
{
  DeckMotionEstimatorParameters p;
  p.measurement_horizontal_std_m=.01;p.measurement_vertical_std_m=.015;
  p.measurement_orientation_std_rad=.003;p.linear_jerk_std_mps3=.02;
  p.angular_jerk_std_radps3=.02;p.kinematic_fit_window_s=1.5;return p;
}

/**
 * @brief 单episode按当前原观测实际更新6DoF估计、预测和原连续球，不读取旧预测字段。
 * @details 原相对测量加图像时刻原body位置，保持虚拟惯性原点与零UAV速度合同。
 * 本对象只维护估计历史和计时；不读取GT、不控制、不推进实际plant，不代表runtime资格。
 */
class Stream
{
public:
  /**
   * @brief 从已认证Source深复制原身份和21格点球，构造独立估计历史。
   * @param source 原loader已逐SHA核验的development Source；scene仅为episode身份0..4。
   * @throws runtime_error 未登记development proof；非法scene由原Source抛出，无控制副作用。
   */
  Stream(const observed_common::Source & source,int scene)
  : estimator_(parameters()),grid_(source.grid())
  {
    if (source.proof_sha()!=ContactPredictionGuard::kControllerDevelopmentDerivedProofSha256)
    {throw std::runtime_error("stream requires authenticated controller development source");}
    const auto & first=source.episode(scene).front();episode_=first.episode;
    epoch_=first.epoch;seed_=first.seed;
  }
  /**
   * @brief 只消费当前identity和Observation，实际计算新Frame及所有H0/拒绝元数据。
   * @param raw 当前原synthetic帧；旧coarse/dense/H/status/gate完全忽略。
   * @return 同原合同的当前21/201均值与四球；失效不补值、不延长H或改变旧观测时刻。
   * @throws runtime_error 重复/倒退/跳tick或换身份，检查发生在估计器更新前。
   * @note 更新本对象历史、accepted counter及阶段耗时；无命令或实际状态副作用。
   */
  observed_common::Frame next(const observed_common::Frame & raw)
  {
    const auto started=std::chrono::steady_clock::now();
    if (raw.episode!=episode_ || raw.epoch!=epoch_ || raw.seed!=seed_ || raw.tick!=next_tick_ ||
      raw.sequence!=static_cast<std::uint64_t>(raw.tick+1) || raw.tick>600 ||
      raw.origin_time!=1000.+.05*raw.tick)
    {throw std::runtime_error("stream clock or observation identity mismatch");}
    observed_common::Frame f;f.episode=episode_;f.epoch=epoch_;f.seed=seed_;
    f.tick=raw.tick;f.sequence=raw.sequence;f.origin_time=raw.origin_time;
    f.observation=raw.observation;
    if (f.observation.available) {
      Pose3d pose;pose.translation=f.observation.relative_position+f.observation.original_body_position;
      pose.rotation=f.observation.measured_orientation;
      f.update_status=static_cast<int>(estimator_.update(pose,Eigen::Vector3d::Zero(),4,f.origin_time).status);
      if (f.update_status<=2) {last_accepted_=f.origin_time;}
    }
    if (f.update_status==0 || f.update_status==2) {accepted_=1;}
    else if (f.update_status==1) {++accepted_;}
    else if (f.update_status>=3) {accepted_=0;}
    f.accepted_since_initialization=accepted_;
    const auto prediction=estimator_.predict(f.origin_time);f.raw_prediction_valid=bool(prediction);
    if (prediction) {
      f.raw_observation_age=prediction->observation_age_s;f.legacy_horizon=prediction->trusted_horizon_s;
      f.quality_observation_age=f.raw_observation_age;
      for (const auto & point:prediction->points) {
        observed_prediction_offline::Mean m;m.tau=point.relative_time_s;
        m.p=point.position_ned_m;m.v=point.velocity_ned_mps;m.a=point.acceleration_ned_mps2;
        m.q=point.orientation_deck_to_ned;m.w=point.angular_velocity_ned_radps;
        m.alpha=point.angular_acceleration_ned_radps2;f.coarse.push_back(m);
        f.legacy_trusted.push_back(point.trusted);
      }
    } else if (last_accepted_) {f.quality_observation_age=f.origin_time-*last_accepted_;}
    f.current_visual_fresh=f.observation.available && f.raw_prediction_valid &&
      f.update_status>=0 && f.update_status<=2;
    f.supported=f.raw_prediction_valid && f.update_status==1 && f.raw_observation_age<=1e-9 && accepted_>=20;
    // invalid的原age=-1也保持，不能把future observation metadata修饰为fresh。
    f.packet_observation_time=f.origin_time-f.raw_observation_age;
    f.packet_publish_time=f.packet_receive_time=f.origin_time;
    const auto estimated=std::chrono::steady_clock::now();
    observed_prediction_offline::Origin origin;origin.epoch=epoch_;origin.sequence=f.sequence;
    origin.origin_time=origin.publish_time=origin.receive_time=f.origin_time;
    origin.observation_time=f.packet_observation_time;origin.valid=f.raw_prediction_valid;
    origin.supported=f.supported;
    const auto packet=observed_prediction_offline::build(origin,f.coarse,grid_);
    f.continuous_accepted=packet.accepted;f.trusted_horizon=packet.trusted_horizon;
    f.status=packet.reason;f.dense=packet.dense;f.endpoints=packet.endpoints;
    estimator_s_=std::chrono::duration<double>(estimated-started).count();
    packet_s_=std::chrono::duration<double>(std::chrono::steady_clock::now()-estimated).count();
    ++next_tick_;return f;
  }
  double estimator_seconds() const {return estimator_s_;}
  double packet_seconds() const {return packet_s_;}
private:
  DeckMotionEstimator estimator_;std::array<observed_prediction_offline::Bounds,21> grid_;
  std::string episode_;std::uint64_t epoch_{};unsigned seed_{};int next_tick_{0},accepted_{0};
  std::optional<double> last_accepted_;double estimator_s_{0.},packet_s_{0.};
};
}  // namespace aruco_precision_landing_cpp::streamed_observation
