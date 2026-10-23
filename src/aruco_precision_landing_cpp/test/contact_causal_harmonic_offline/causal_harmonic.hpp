// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace aruco_precision_landing_cpp::causal_harmonic_offline
{
using State = Eigen::Matrix<double, 12, 1>;
using Shape = Eigen::Matrix<double, 12, 12>;

/** @brief 已完成图像时间/坐标对齐的观测；位置轴为NED，旋转为deck-up到NED。 */
struct Observation
{
  double time_s{0.0};
  Eigen::Vector3d relative_position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d body_position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond deck_rotation{Eigen::Quaterniond::Identity()};
};

/** @brief 当前估计的机体参考；米/秒/弧度，角速度为NED空间角速度，不含未来实际状态。 */
struct Anchor
{
  double time_s{0.0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d omega{Eigen::Vector3d::Zero()};
};

enum class UpdateStatus {kAccepted, kRecaptured, kInvalid, kNonMonotonic, kChartOutside};

struct ScalarModel
{
  double frequency{0.0};
  Eigen::Vector4d coefficient{Eigen::Vector4d::Zero()};
  Eigen::Matrix4d unit_covariance{Eigen::Matrix4d::Zero()};
  double rss{0.0};
  double weight{0.0};
};

/** @brief 不可变的因果拟合快照；axis顺序x/y/z/ψ/r/p，shape尚未统计校准，H恒为0。 */
struct Fit
{
  double origin_s{0.0};
  double reference_s{0.0};
  double age_s{0.0};
  std::uint64_t generation{0};
  std::size_t samples{0};
  std::array<std::vector<ScalarModel>, 6> models;
  std::array<std::size_t, 6> best{};
  std::array<double, 6> variance{};
};

/** @brief 相对coasting body的完整运动及联合代理；shape坐标为[p,v,右姿态误差,相对ω]。 */
struct Point
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d omega{Eigen::Vector3d::Zero()};
  Eigen::Vector3d alpha{Eigen::Vector3d::Zero()};
  State chart{State::Zero()};
  Shape shape{Shape::Zero()};
  bool grid_motion_valid{false};
};

/**
 * @brief 由chart状态构造相对参考运动；不修改状态，不承担误差覆盖资格。
 * @param state [世界位置/速度,ZXY角/角导数]，单位m、s、rad。
 * @param second [位置加速度,ZXY角二阶导数]。
 * @param anchor 当前机体估计；tau为[0,1]秒，参考以恒速度/恒空间角速度推进。
 * @return 相对位置/导数和姿态/空间角速度；非法数值抛invalid_argument。
 */
Point relative_from_chart(
  const State & state, const Eigen::Matrix<double, 6, 1> & second,
  const Anchor & anchor, double tau);

/** @brief 上述12维相对状态的一阶Jacobian；右姿态Log约定，输入同上，不作统计保证。 */
Shape relative_jacobian(const State & state, const Anchor & anchor, double tau);

/**
 * @brief 普通C++开发估计器：固定网格/黄金分割变量投影与联合shape，H=0。
 * @details 仅读已接收且时间有序的观测；长失效只重建估计历史，不重置plant或命令。
 */
class Estimator
{
public:
  /** @brief 接纳一帧；receive_s不得早于采样。拒绝不改变历史，yaw歧义时重新捕获。 */
  UpdateStatus update(const Observation & observation, double receive_s);
  /** @brief 至少20帧时拟合当前快照；未来时钟、>1s观测年龄或数值失败返回nullopt。 */
  std::optional<Fit> fit(double now_s) const;
  /** @brief 从快照预测τ及联合代理；锚时间需与origin一致，失败返回nullopt，不写任何控制。 */
  static std::optional<Point> predict(const Fit & fit, double tau, const Anchor & anchor);
  std::size_t size() const {return times_.size();}
  std::uint64_t generation() const {return generation_;}

private:
  std::vector<double> times_;
  std::vector<Eigen::Matrix<double, 6, 1>> values_;
  std::uint64_t generation_{0};
};
}  // namespace aruco_precision_landing_cpp::causal_harmonic_offline
