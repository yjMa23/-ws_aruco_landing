// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "aruco_precision_landing_cpp/coordinate_transform.hpp"
#include "aruco_precision_landing_cpp/terminal_nominal_model.hpp"

namespace aruco_precision_landing_cpp::observed_static_offline
{
/**
 * @brief 用同刻COM状态和实际IMU角速度换算body原点p/v；a保留原warmup模型代理语义。
 * @param state NED COM/FRD姿态；omega为同一sample的实际FRD角速度，不是rate指令。
 * @param control/model 原实际推力与冻结模型，只用于构造warmup代理加速度。
 * @return 原刚体换点值；非法姿态/向量返回nullopt，不推进plant或修改Source。
 */
inline std::optional<RigidPointKinematics> body_measurement(const TerminalNominalState & state,
  const Eigen::Vector3d & omega,const TerminalNominalControl & control,const TerminalNominalParameters & model)
{
  const RigidPointKinematics com{state.position_com_ned_m,state.velocity_com_ned_mps,
    model.gravity_mps2*Eigen::Vector3d::UnitZ()-control.collective_thrust_n/model.mass_kg*
    (state.orientation_body_frd_to_ned*Eigen::Vector3d::UnitZ())};
  return shift_rigid_body_point(com,state.orientation_body_frd_to_ned,omega,
    Eigen::Vector3d::Zero(),-model.r_bg_body_m);
}
}
