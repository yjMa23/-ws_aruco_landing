// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "aruco_precision_landing_cpp/contact_uncertainty_tightening.hpp"
#include <array>
namespace aruco_precision_landing_cpp::native_gap_offline
{
enum class Status {kAccepted,kBaseRejected,kInvalidNative,kNotContained,kNumerical};
/** @brief 同一deck mean的原生位置/ZXY误差；值为m/rad，非资格或统计声明。 */
struct Native
{
  Eigen::Vector3d angles{Eigen::Vector3d::Zero()};
  std::array<std::array<double,2>,6> error{};
};
/** @brief 完整旧/新39/42及四足gap外区间；仅Accepted的margins可消费，不授权COMMIT。 */
struct Result
{
  Status status{Status::kInvalidNative};
  std::string reason;
  ContactUncertaintyResult base{},margins{};
  std::array<std::array<double,2>,4> gap{};
  double total_s{0.};
};
/**
 * @brief 用完整实际mean姿态/位置及原生联合图精化四足gap，保持其它39/42分量。
 * @param input 原同帧同时刻COM/控制/deck、误差球、运动/时间界与冻结几何。
 * @param native 真实deck包含于六原生值区间；需证明其为原球的子集，调用者负责来源。
 * @return 非法/不包含/溢出拒绝且margins无效；成功保留原门与数值判据。
 * @note 不使用GT/未来数据，不重置或推进状态，不承担源/执行/连续窗口资格。
 */
Result evaluate(const ContactUncertaintyInput & input,const Native & native);
}
