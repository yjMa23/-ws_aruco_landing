// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include "process_noise_filter.hpp"
#include "singer_source.hpp"

namespace aruco_precision_landing_cpp::singer_process_noise_calibration_offline
{
namespace source = singer_source;
namespace observed = observed_prediction_offline;

/**
 * @brief 使用固定开发筛选模型处理当前对齐观测并输出6DoF预测均值。
 * @details 原6DoF estimator与Singer Filter按原接纳状态同步推进；平移仅替换为冻结g=.005模型，姿态流保持原值。
 * @param episode、seed、epoch 当前单条离线episode身份，不含GT或scene语义。
 * @return Frame包含21个因果锚和201个Singer/SO(3)稠密均值；H恒为0且不生成命令。
 * @throws invalid_argument 身份初值非法；runtime_error 时间/序号不连续或估计/预测数值失败。
 * @note 只用于新隔离校准构建；不接生产节点、窗口、controller或plant。
 */
class Producer
{
public:
  Producer(std::string episode, unsigned seed, std::uint64_t epoch)
  : episode_(std::move(episode)), seed_(seed), epoch_(epoch), estimator_(streamed_observation::parameters())
  {
    if (episode_.empty() || seed_ == 0 || epoch_ == 0) {throw std::invalid_argument("invalid process-noise source identity");}
  }

  /**
   * @brief 处理下一帧严格连续的图像时刻观测并生成冻结均值轨迹。
   * @param in 当前对齐观测、机体位置及episode identity；单位m/rad/s，时间为秒。
   * @return 原6DoF有效性/支持状态、21个50ms锚及201个5ms均值；H恒为0。
   * @throws runtime_error identity、tick或时钟不连续，或预测数值无效。
   * @note 更新本episode的原估计器与g=0.005滤波历史；不读取GT/未来/profile，不生成命令或推进plant。
   */
  source::Frame next(const source::Input & in)
  {
    if (in.episode != episode_ || in.seed != seed_ || in.epoch != epoch_ || in.tick != next_tick_ ||
      in.tick > 600 || in.sequence != static_cast<std::uint64_t>(in.tick + 1) || in.origin != 1000. + .05 * in.tick)
    {throw std::runtime_error("process-noise source identity/clock mismatch");}
    source::Frame out;
    if (in.available) {
      auto pose = in.relative_pose;
      pose.translation += in.image_body_position;
      out.status = static_cast<int>(estimator_.update(pose, Eigen::Vector3d::Zero(), 4, in.origin).status);
    }
    if (out.status == 0 || out.status == 2) {accepted_ = 1;}
    else if (out.status == 1) {++accepted_;}
    else if (out.status >= 3) {accepted_ = 0;}
    out.accepted_count = accepted_;
    filter_.observe(in.relative_pose.translation + in.image_body_position, out.status, in.origin);
    const auto prediction = estimator_.predict(in.origin);
    out.valid = bool(prediction);
    if (prediction) {
      out.age = prediction->observation_age_s;
      for (const auto & point : prediction->points) {
        observed::Mean mean;
        mean.tau = point.relative_time_s;
        const auto state = filter_.predict(in.origin + mean.tau);
        mean.p = state.col(0);
        mean.v = state.col(1);
        mean.a = state.col(2);
        mean.q = point.orientation_deck_to_ned;
        mean.w = point.angular_velocity_ned_radps;
        mean.alpha = point.angular_acceleration_ned_radps2;
        out.coarse.push_back(mean);
      }
      out.dense = source::dense(out.coarse);
    }
    out.supported = out.valid && out.status == 1 && out.age <= 1e-9 && accepted_ >= 20;
    ++next_tick_;
    return out;
  }

private:
  std::string episode_;
  unsigned seed_;
  std::uint64_t epoch_;
  int next_tick_{0};
  int accepted_{0};
  DeckMotionEstimator estimator_;
  singer_process_noise_offline::Filter filter_{0.005};
};
}  // namespace aruco_precision_landing_cpp::singer_process_noise_calibration_offline
