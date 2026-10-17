// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_actual_contact_offline/contact_continuation.hpp"
#include <vector>
namespace aruco_precision_landing_cpp::normal_slew
{
/** @brief 同一ACK的解析充分候选；失败不等于全可行集为空，所有原始余量保留。 */
struct WindowCandidate
{
  double target_s{0.},terminal_residual{0.},raw_min_inequality{0.},minimum_middle_gap{0.},first_s{-1.},first_velocity_mps{0.};
  bool valid{false};std::string reason;
  std::vector<double> holds,prefix,raw_plan,governed_plan;Eigen::VectorXd x,multipliers;
};
/** @brief 原始QP/有序尾部和模型证据；数值审计通过不授予原39/42或连续驻留资格。 */
struct Evidence
{
  std::string mode{"FAIL"},reason;
  double time_s{0.},target_s{0.},tail_source_s{-1.},model_error{0.},
    solve_s{0.},primal_violation{0.},stationarity{0.},first_s{-1.},first_velocity_mps{0.};
  int status{0},iterations{0};
  Eigen::MatrixXd P,A;Eigen::VectorXd q,lower,upper,x,y,certificate;
  std::vector<WindowCandidate> window;
  std::vector<double> holds,raw_plan,governed_plan;
  std::optional<TerminalNominalControl> requested,governed;
};
/**
 * @brief 静态已知源的触前法向QP及预载续控；保留原actual cache、box/slew和唯一实际状态。
 * @details 剩余≥3步优化，1～2步只消费原计划尾部；名义残差失配拒绝，绝不投影/reset实际状态。
 */
class Controller
{
public:
  /**
   * @brief 从当前测量/预测和实际previous产生原始请求；实际采用仍由原governor/owner完成。
   * @param measured NED COM/FRD姿态，omega为IMU；deck为同刻静态水平预测；model为原物理参数。
   * @param previous 实际cache，time/capture/hold单位秒；position_confirmed为真实POSITION确认。
   * @return 有效原始控制请求；非法/失配/不可行返回nullopt，evidence记录原因，无实际状态修改。
   * @note 成功更新本任务的预测/尾部/预载锁存；无Fn/触地评价/GT输入，不证明连续驻留。
   */
  std::optional<TerminalNominalControl> request(
    const TerminalNominalState & measured,const Eigen::Vector3d & omega,
    const TerminalDeckNode & deck,const TerminalNominalParameters & model,
    const TerminalNominalControl & previous,double time,double capture,double hold,
    bool position_confirmed);
  /** @brief 返回最近一次原始求解/拒绝证据；只供离线记录，不改变控制或模型。 */
  const Evidence & evidence() const {return evidence_;}
private:
  Evidence evidence_;
  std::optional<double> target_;double capture_{0.};
  std::optional<TerminalNominalState> expected_;
  TerminalNominalControl expected_cache_;
  double expected_at_{0.},tail_source_{-1.};
  std::vector<double> tail_,tail_holds_;
  bool preload_{false},have_history_{false};
};
/**
 * @brief 审计指定冻结h列表的线性QP；用于保留原中点否定证据，不产生实际控制/状态修改。
 * @return 完整原始矩阵及求解状态/不可行向量；只证明该固定浮点问题，不授予物理或概率资格。
 */
Evidence audit_fixed_plan(const TerminalNominalState & measured,const TerminalDeckNode & deck,
  const TerminalNominalParameters & model,const TerminalNominalControl & previous,
  const std::vector<double> & holds,double time);
/** @brief 写出完整原始QP/控制/时限证据JSON；I/O失败按调用者stream设置传播，不改变controller。 */
void write_evidence(std::ostream & out,const Evidence & e);
}  // namespace aruco_precision_landing_cpp::normal_slew
