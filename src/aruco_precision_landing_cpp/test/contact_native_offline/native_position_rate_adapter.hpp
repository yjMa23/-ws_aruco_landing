// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#ifndef CONTACT_NATIVE_OFFLINE__NATIVE_POSITION_RATE_ADAPTER_HPP_
#define CONTACT_NATIVE_OFFLINE__NATIVE_POSITION_RATE_ADAPTER_HPP_

#include <optional>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <PositionControl.hpp>
#include <AttitudeControl.hpp>

namespace aruco_precision_landing_cpp
{
/** @brief 显式synthetic COM当前测量，NED m/m/s/m/s²和Hamilton FRD→NED单位q。 */
struct NativeExecutionState
{
  Eigen::Vector3d position_ned_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity_ned_mps{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acceleration_ned_mps2{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation_body_to_ned{Eigen::Quaterniond::Identity()};
};

/** @brief 原native内部量与physical输出；desired q与actual输入严格分离。 */
struct NativeExecutionOutput
{
  vehicle_local_position_setpoint_s local{};
  vehicle_attitude_setpoint_s attitude{};
  Eigen::Vector3d body_rate_frd_radps{Eigen::Vector3d::Zero()};
  double collective_thrust_n{0.0};
};

/**
 * @brief ROS-free PX4原生位置/姿态内核适配，仅用于显式合成offline执行。
 * @details 参数来自同源码默认YAML；不代表冻结飞行参数、rate-loop或真实采用资格。
 * 保留native NaN控制掩码，Inf非法；失败清积分且不返回旧控制，不推进plant。
 */
class NativePositionRateAdapter
{
public:
  /**
   * @brief 设置原native默认参数与显式physical推力映射。
   * @param thrust_scale_n 正有限N/normalized，实验使用29.43，不表示真实辨识。
   * @throws std::invalid_argument 推力尺度非法。
   */
  explicit NativePositionRateAdapter(double thrust_scale_n);

  /**
   * @brief 根据actual测量产生native body-rate与正物理推力，desired q不反馈成actual。
   * @param state 全部有限且float可表示的NED测量；q范数误差≤1e-8。
   * @param setpoint NED p/v/a及yaw；NaN关闭目标通道，每轴需控制、XY掩码成对。
   * @param dt_s 正有限且≤.05s，本offline适配的资格域。
   * @return 成功optional原内部量及输出；非法输入/native失败/非有限输出为nullopt，清积分。
   * @note 修改native积分；无控制发布/plant推进/clock或所有权副作用，无预期异常。
   */
  std::optional<NativeExecutionOutput> update(
    const NativeExecutionState & state, const trajectory_setpoint_s & setpoint, double dt_s);

  /** @brief 清native速度积分；下一有效输入等价cold，无输出发布或plant副作用。 */
  void reset();

private:
  PositionControl position_;
  AttitudeControl attitude_;
  double thrust_scale_n_;
};
}  // namespace aruco_precision_landing_cpp
#endif
