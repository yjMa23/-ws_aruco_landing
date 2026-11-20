// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_positive_dual_offline/purify.hpp"
#include <cstdint>
namespace aruco_precision_landing_cpp::working_set_native_offline
{
using native_support_offline::Problem;
using Clock=std::chrono::steady_clock;
using I=joint_strip_offline::Interval;
/** @brief 一次实际原生调用及其完整P原行映射；原始失败与费用不省略。 */
struct Step
{
  std::vector<int> rows,added;native_support_offline::Result raw;
  bool full_fallback{false},full_numeric{false};double scan_max{};
};
/** @brief 仅非负支持证书/原numeric点门，不表示严格最优、非空、源或命令资格。 */
struct Result
{
  bool valid{false},used_full_fallback{false};std::string reason;
  double upper{},total_s{};std::size_t scan_row_tests{};int full_scans{},numeric_checks{};std::vector<int> rows;std::vector<double> weights,primal;
  std::vector<I> residual;std::vector<Step> steps;
  positive_dual_offline::Result purification;
};
/** @brief 拥有不可变完整P，工作行只在此P内保留；任何调用失败锁存无效。 */
class Session
{
public:
  /**
   * @brief 复制完整原2/7维P并绑定原版本、正代次和观测秒，不接收外部基/λ/点。
   * @param p 原有限完整Au≤b与单位盒，至多2048原行。
   * @param revision 原RHS版本，可为0；generation本次正代次。
   * @param generation 本次代次，不代表观测或源已获资格。
   * @param observed 原采样秒，不读取GT；复制/校验费用由调用者计入完整链。
   * @throws invalid_argument/runtime_error 形状/数值/浮点环境或代次/时钟非法。
   */
  Session(const Problem & p,std::uint64_t revision,std::uint64_t generation,double observed);
  /**
   * @brief 固定8次少行LP、完整P违反扫描与最多一次全P原配置fallback。
   * @param q 原归一化坐标有限方向，与完整P同维。
   * @param revision 须与构造的RHS版本完全同。
   * @param generation 须与构造的代次完全同，拒绝跨P资格。
   * @param now 原秒调用钟，单调且observed≤now≤observed+50ms。
   * @param deadline steady_clock期限，包含所有准备/LP/扫描/消元/认证。
   * @return 原非负行/完整unitbox残差证书，全部native前缀及全P numeric原生点。
   * 任何输入/内部/原native失败返回valid=false并锁存，后续不再调用solver；不抛出普通异常。
   */
  Result support(const std::vector<double> & q,std::uint64_t revision,std::uint64_t generation,
    double now,Clock::time_point deadline);
  bool healthy() const {return healthy_;}
private:
  Problem problem_;std::uint64_t revision_,generation_;double observed_,last_;
  bool healthy_{true};std::vector<int> selected_;
};
}
