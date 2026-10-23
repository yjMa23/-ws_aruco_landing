// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_primal_stream_offline/joint_support.hpp"

namespace aruco_precision_landing_cpp::exact_support_offline
{
namespace p=primal_stream_offline;
namespace n=p::n;
namespace r=p::r;
using p::Candidate;
using p::PhaseResult;
using p::make_candidate;
using p::phase;
/** @brief 当前实际基的独立精确构造；原数值发现乘子保留在SupportResult中。 */
struct ExactResult
{
  bool attempted{false},valid{false};
  std::string reason;
  std::vector<int> rows;
  std::vector<std::string> lambda_exact;
  std::vector<double> weights;
  std::vector<bool> positive_underflow;
  double bound{std::numeric_limits<double>::quiet_NaN()},total_s{0.};
};
/**
 * @brief 对实际Bᵀλ=q作整数Bareiss构造，严格核符号并以新下舍权重计算Interval U。
 * @param augmented 当前完整A/b及稳定隐式单位盒，binary64代表精确实数。
 * @param q 当前同坐标目标，n=2或7。@param rows 真实互异末基行ID，不搜索替换基。
 * @return 拥有exact λ、新w、正值下溢、U及全部构造耗时；失败保留可得原件。
 * @note 不调用LP、不读旧oracle/点、不修改原数据或提供source/控制资格。
 * @throws 分配异常可上抛，由调用者留失败；输入/奇异/负值/溢出不产生有效证书。
 */
ExactResult construct(const n::Problem & augmented,const std::vector<double> & q,
  const std::vector<int> & rows);
/** @brief 同版本实际数值发现与新精确证书分别保留，绝不覆盖原raw_lambda。 */
struct SupportResult : p::SupportResult
{
  ExactResult exact;
};
/** @brief 不可变完整问题上的数值发现；每个合格非零q统一独立构造exact证书。 */
class Stream
{
public:
  /** @brief 拥有完整物理P；joint控制原Session或连续原始行ID发现，证书合同相同。 */
  explicit Stream(const n::Problem & problem,bool joint=true);
  /**
   * @brief 保留NUMERIC_OPTIMUM/fullnumeric门与唯一完整后端，返回拥有数据的新证书。
   * @param q 当前有限目标。@return 所有raw/exact/新w/回退及实际耗时；valid不等于可采用。
   * @throws 非法方向或分配/后端异常上抛，驱动须留失败且不可采用。
   */
  SupportResult support(const std::vector<double> & q);
private:
  n::Problem problem_,augmented_;
  r::Session session_;
  std::vector<int> carry_;
  bool joint_;
};
}
