// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_observed_prediction_offline/observed_prediction.hpp"
#include <filesystem>
#include <optional>
#include "aruco_precision_landing_cpp/contact_prediction_guard.hpp"

namespace aruco_precision_landing_cpp::observed_common
{
constexpr const char * kDerivedProofSha =
  "bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b";

/** @brief 原模拟观测保持原relative/B数据，仿真惯性输入不冒充实际新B采样。 */
struct Observation
{
  bool available{false};
  Eigen::Vector3d relative_position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d original_body_position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d original_body_velocity{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond measured_orientation{Eigen::Quaterniond::Identity()};
};

/** @brief 同origin全部source，invalid时coarse为空；H0不删观测或20endpoint。 */
struct Frame
{
  std::string episode;
  unsigned seed{0};
  int tick{0}, update_status{-1}, accepted_since_initialization{0};
  std::uint64_t epoch{0}, sequence{0};
  double origin_time{0.}, raw_observation_age{-1.}, legacy_horizon{0.};
  double packet_observation_time{0.}, packet_publish_time{0.}, packet_receive_time{0.};
  std::optional<double> quality_observation_age;
  bool raw_prediction_valid{false}, supported{false}, continuous_accepted{false};
  bool current_visual_fresh{false};
  double trusted_horizon{0.};
  std::string status;
  Observation observation;
  std::vector<observed_prediction_offline::Mean> coarse;
  std::vector<bool> legacy_trusted;
  std::vector<observed_prediction_offline::Point> dense;
  std::array<observed_prediction_offline::Endpoint, 20> endpoints{};
};

/**
 * @brief 深复制完整封存export，核对3005 identity、gate、21/201/20点及source年龄。
 * @param verified_export 已由Python loader逐SHA核验的原目录，reader不读取GT/profile。
 * @param expected_proof_sha 原五test或独立development的已验证proof；未知/混身份/缺数据抛runtime_error。
 * @note 不构造概率、不发布/推进plant；调用方不能绕过独立SHA preflight消费任意CSV。
 */
class Source
{
public:
  explicit Source(const std::filesystem::path & verified_export, const std::string & expected_proof_sha);
  /** @brief 返回固定五身份的只读帧；scene仅标识episode，不能用于GT或bound选择。 */
  const std::vector<Frame> & episode(int identity_index) const;
  /** @brief 原资格全局球，用于显式保留H0/coarse源，不重新拟合。 */
  const std::array<observed_prediction_offline::Bounds, 21> & grid() const {return grid_;}
  /** @brief 构造时固定的已登记proof身份，供forecast透传，不证明runtime资格。 */
  const std::string & proof_sha() const {return proof_sha_;}
private:
  std::string proof_sha_;
  std::array<std::string, 5> identities_;
  std::array<std::vector<Frame>, 5> episodes_;
  std::array<observed_prediction_offline::Bounds, 21> grid_{};
};
}  // namespace aruco_precision_landing_cpp::observed_common
