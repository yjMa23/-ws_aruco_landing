// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_forest_offline/equilibrated.hpp"
#include "../contact_reoptimized_support_offline/reoptimized_support.hpp"
#include <limits>
#include <string>
#include <vector>

namespace aruco_precision_landing_cpp::primal_stream_offline
{
namespace n=native_support_offline;
namespace r=reoptimized_support_offline;
/** @brief 本节点一次因果归一化QR候选；只含实际数值点，不是可行性结论。 */
struct Candidate
{
  std::vector<double> point;
  int rank{0};
  double total_s{0.};
};
/** @brief 完整行非空/排空证明与所有实际phase尝试；state=1非空，-1排空，0未知。 */
struct PhaseResult
{
  int state{0};
  std::string reason;
  std::vector<double> point,weights;
  double bound{std::numeric_limits<double>::quiet_NaN()},total_s{0.};
  bool ls_certified{false},backend_attempted{false},retry_attempted{false};
  n::Result backend;
  native_forest_offline::Retry retry;
};
/**
 * @brief 用原测量正行的前2/4列作一次QR，harmonic其余参数置0，不裁剪或搜索。
 * @param p 原完整归一化问题。@param observation_rows 原有序测量正行ID。
 * @param targets 同一因果历史的y-offset，单位m/rad。
 * @return 拥有其点的候选/rank/完整QR耗时，无物理或源资格。
 * @throws invalid_argument 输入/形状/非有限非法；分配异常上抛。
 */
Candidate make_candidate(const n::Problem & p,const std::vector<int> & observation_rows,
  const std::vector<double> & targets);
/**
 * @brief 对本次完整A/b与unitbox严格区间核点；不使用数值容差证明非空。
 * @param p 原binary64物理行。@param point 当前归一化有限点。
 * @return 全部精确约束被向外证成才true；输入错误抛invalid_argument。
 */
bool interval_feasible(const n::Problem & p,const std::vector<double> & point);
/**
 * @brief 先严格证候选非空，否则保留一次原完整phase及既有等价失败重试。
 * @param p 原问题。@param candidate 本节点候选。@param control true强制原phase对照。
 * @return 严格primal或非负Farkas证明/未知及实际raw；不伪造未执行LP或delta排名。
 * @throws invalid_argument 输入非法；后端/区间/分配异常不提供可采用结果。
 */
PhaseResult phase(const n::Problem & p,const Candidate & candidate,bool control=false);

/** @brief 新支持证书与实际发现/唯一后端尝试；不继承旧截负上界的接纳含义。 */
struct SupportResult
{
  bool valid{false},selected_backend{false},guard_backend_attempted{false};
  std::string reason;
  std::vector<int> rows,raw_rows;
  std::vector<double> weights,primal,raw_lambda,raw_primal;
  double bound{std::numeric_limits<double>::quiet_NaN()},total_s{0.};
  r::Result discovery;
  n::Result guard_backend;
};
/**
 * @brief 同版本完整问题的连续原始支持发现；只carry行ID，每q重新factor与认证。
 * @details 不删约束/保存旧逆或旧乘子。内部失败及额外守门回退合计最多一次HPIPM。
 */
class Stream
{
public:
  /** @brief 拥有原完整问题；joint=false仅用原Session发现作为相同输入成本对照。 */
  explicit Stream(const n::Problem & problem,bool joint=true);
  /**
   * @brief 对新q求严格非负残差证书并保存所有实际失败；零q返回零证书。
   * @param q 当前同坐标有限方向，无量纲目标系数。
   * @return 拥有本次point/weights/raw尝试/实际耗时；valid不等于源/控制资格。
   * @throws invalid_argument 非法输入；分配/后端异常由调用者记录并拒绝。
   */
  SupportResult support(const std::vector<double> & q);
private:
  n::Problem problem_,augmented_;
  r::Session session_;
  std::vector<int> carry_;
  bool joint_;
};
}
