// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_square_root_joint_support_offline/witness.hpp"
namespace aruco_precision_landing_cpp::joint_proposal_witness_offline
{
using native_support_offline::Problem;
using joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
/** @brief 固定均值的当前P证明；拒绝与耗时同样保留，不提供控制资格。 */
struct Result
{
  bool valid{false};std::string reason;std::vector<double> point;
  Interval maximum_residual;int maximum_row{-1};double total_s{};
};
/**
 * @brief 按原方向顺序平均已产生的数值提案，在target完整P/box上重新严格认证。
 * @param source 原提案已数值核验的问题。@param target 随后收紧后的当前问题，必须同坐标。
 * @param points harmonic四点或affine两点；缺点/原numeric门失败不补点。
 * @param accepted 原全部请求接受门，不能用新mean洗掉原失败。
 * @param deadline 包含全部校验/均值/当前全行证明的绝对期限。
 * @return 全部有限非正残差才valid；所有失败返回原因，无状态/GT/控制副作用。
 * @note 坐标/key/版本匹配由调用者及独立读者强制；分配返回对象仍可能抛异常。
 */
Result certify_mean(const Problem & source,const Problem & target,
  const std::vector<std::vector<double>> & points,bool accepted,Clock::time_point deadline);
}
