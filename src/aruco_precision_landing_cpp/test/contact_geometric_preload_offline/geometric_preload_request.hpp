// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_actual_contact_offline/contact_continuation.hpp"
#include "../contact_physical_contact_offline/physical_contact_contract.hpp"
namespace aruco_precision_landing_cpp::geometric_preload
{
/**
 * @brief 由当前测量四足几何锁存原0.1N预载；触发前完全沿用父固定频率请求。
 * @param measured NED COM位置/速度与FRD姿态，omega为当前IMU角速度rad/s；deck为同刻静态水平预测。
 * @param model 原质量/足端几何，position_confirmed为真实POSITION确认；latched指向本任务锁存状态。
 * @return 有效请求（N/rad/s）；非法、非静态水平、未确认或中间量非有限返回nullopt且不改锁存。
 * @note 只用测量与预测计算四足gap/速度，不读取Fn/接触/驻留评价；调用者仍须执行原box/slew。
 */
inline std::optional<TerminalNominalControl> request(
  const TerminalNominalState & measured,const Eigen::Vector3d & omega,
  const TerminalDeckNode & deck,const TerminalNominalParameters & model,
  bool position_confirmed,bool * latched)
{
  if(!position_confirmed||!latched){return std::nullopt;}
  auto u=actual_contact::normal_feedback_request(
    measured,omega,deck,model,physical_contact::frequency_radps);
  if(!u){return std::nullopt;}
  const auto r=measured.orientation_body_frd_to_ned.toRotationMatrix();
  const auto d=deck.orientation_deck_up_to_ned.toRotationMatrix();bool near=true;
  for(const auto & support:model.support_points_body_m){
    const Eigen::Vector3d arm=support-model.r_bg_body_m;
    const Eigen::Vector3d rho=d.transpose()*(measured.position_com_ned_m+r*arm-deck.position_ned_m);
    const Eigen::Vector3d v=d.transpose()*(measured.velocity_com_ned_mps+r*omega.cross(arm)-deck.velocity_ned_mps);
    if(!rho.allFinite()||!v.allFinite()){return std::nullopt;}
    near=near&&rho.z()>=0.&&rho.z()<=.002&&v.z()<=0.&&
      std::abs(rho.x())<=model.deck_half_length_x_m&&std::abs(rho.y())<=model.deck_half_width_y_m;
  }
  if(*latched||near){
    // 进入测量几何带后取消自由飞行PD；法向补偿仍给原0.1N预载，不作触地确认。
    const double a=d.col(2).dot(r.col(2));
    const double thrust=(model.mass_kg*model.gravity_mps2*d(2,2)+.1)/a;
    if(!std::isfinite(thrust)||thrust<=0.){return std::nullopt;}
    u=TerminalNominalControl{thrust,Eigen::Vector3d::Zero()};*latched=true;
  }
  return u;
}
}  // namespace aruco_precision_landing_cpp::geometric_preload
