// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <map>
#include <ostream>
#include <string>
#include <vector>
namespace aruco_precision_landing_cpp::static_energy_dwell
{
/** @brief 有限向外舍入区间；数学资格须经独立有理数读者，非法运算不输出PASS。 */
struct Interval {double lo{},hi{};};
/** @brief 同一actual cache的保持段，绝对秒、N和FRD rad/s；不生成或采用控制。 */
struct Hold {double begin{},end{};std::array<double,4> control{};};
/** @brief 原静态离线实际输入；state为NED p/v、wxyz q和body omega，原分量/时钟预算显式给出。 */
struct Input
{
  std::array<double,13> state{};std::array<double,33> physical{};std::array<double,5> contact{};
  std::array<double,3> deck_origin{};int motion_mode{};bool contacted{false};
  double begin{},end{},capture{},state_radius{},time_radius{};std::vector<Hold> holds;
};
/** @brief 原RHS、同一初值球及实际命令包络内的有限连续充分证明；不是全5m ODE或传感误差资格。 */
struct Evidence
{
  bool qualified{false};std::string reason{"NOT_EVALUATED"};std::map<std::string,Interval> bounds;
};
/**
 * @brief 用凸势能和耗散比较式验证固定末段整个连续ODE的原quiet门。
 * @param input 原STATIC共面矩形/对角模型、原实际首触历史和状态、零rate保持；仅独立评价。
 * @return 全部严格支持/闭合和原门成立的充分证据；非法/不支持/未闭合返回false及原因。
 * @note 纯只读，无控制、plant、文件或fenv修改；区间异常在内部转为拒绝，不外抛。
 */
Evidence certify(const Input & input);
/** @brief 保存所有有符号区间和拒绝；仅写流，不改变数学/控制，流错误按调用者配置传播。 */
void write_evidence(std::ostream & out,const std::string & name,const Evidence & evidence);
}  // namespace aruco_precision_landing_cpp::static_energy_dwell
