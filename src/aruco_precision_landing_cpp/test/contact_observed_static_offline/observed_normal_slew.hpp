// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "window_adapter.hpp"
#include "aruco_precision_landing_cpp/terminal_nominal_model.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <vector>
#include <functional>

namespace aruco_precision_landing_cpp::observed_normal_slew
{
using Json=nlohmann::json;
using PolynomialMean=std::array<std::array<double,3>,6>;

/** @brief 原六轴二次mean的连续NED求值；角速度/加速度均为空间量，不授来源资格。 */
struct MeanState
{
  Eigen::Vector3d position,velocity,acceleration,omega_ned,alpha_ned;
  Eigen::Matrix3d rotation,rotation_derivative;
};

/**
 * @brief 求值原receipt的(x,y,z,yaw,roll,pitch) value/d1/d2模型。
 * @param mean 原6×3系数；tau为原origin后的秒，必须在[0,1]。
 * @return 原B*Rz*Rx*Ry及其空间导数；非法输入抛invalid_argument，无状态副作用。
 */
MeanState mean_at(const PolynomialMean & mean,double tau);

/** @brief 固定零rate物理轨迹的足端法向仿射行；系数乘以各段实际推力N。 */
struct FootProjection
{
  double gap_constant{},velocity_constant{};
  Eigen::VectorXd gap,velocity;
};

/**
 * @brief 从原NED自由飞行方程构造gap及其完整移动法向导数，保留v_d与n_dot项。
 * @param state 当前COM/FRD姿态；holds为原ZOH秒，elapsed为当前起点之后的秒。
 * @param deck 同一时刻完整连续mean；foot为原支撑点索引0..3。
 * @return 对推力的仿射行；非法模型/时钟/足索引抛invalid_argument，不修改输入。
 */
FootProjection project_foot(const TerminalNominalState & state,const TerminalNominalParameters & model,
  const std::vector<double> & holds,double elapsed,const MeanState & deck,int foot);

/** @brief 原增量代价与box/slew、逐足gap、终端法向速度和预载等式的完整浮点QP。 */
struct Problem
{
  Eigen::MatrixXd P,A;Eigen::VectorXd q,lower,upper;
  double preload{};int selected_foot{};
  std::vector<double> holds;
  std::vector<std::array<double,4>> gap_constants;
  std::vector<int> minimum_feet;
};

/**
 * @brief 用原完整连续mean构造最多18推力变量的observed QP，不求解或授予控制。
 * @param source_origin/time 绝对模型秒；全部节点须位于原[origin,origin+1]内。
 * @param selected_foot ACK确定的当前最小gap足，后续不得按结果换足。
 * @return 完整原始矩阵；非法输入/推力方向或时域抛invalid_argument，无控制副作用。
 */
Problem assemble(const TerminalNominalState & state,const TerminalNominalParameters & model,
  const TerminalNominalControl & previous,const PolynomialMean & mean,double source_origin,
  double time,const std::vector<double> & holds,int selected_foot);

/**
 * @brief 持有原完整packet/receipt的连续六轴mean；来源数学仍由原可信validator准入。
 * @details 逐201点核全部p/v/a/姿态/omega/alpha及原packet身份，不修改任何误差球或时钟。
 */
class ContinuousForecast
{
public:
  /** @brief 原loader/七字段闭包缺失或拒绝、模型/packet不一致时抛invalid_argument，无来源副作用。 */
  ContinuousForecast(const Json & receipt,const ContactPredictionPacket & packet,
    const ContactOfflinePredictionValidator & validator,
    const std::function<bool(const Json &)> & continuous_validator={},
    observed_static_offline::ConsumerProfile profile=observed_static_offline::ConsumerProfile::kLegacyZeroAge);
  /** @brief 求原horizon内绝对时刻mean；越界抛invalid_argument，不外推或插值。 */
  MeanState at(double absolute_time) const;
  /** @brief 重新核当前loader身份，拒绝被后续发布替换的packet；异常按false拒绝。 */
  bool current() const;
  const PolynomialMean & mean() const {return mean_;}
  const ContactPredictionPacket & packet() const {return packet_;}
  const Json & identity() const {return identity_;}
  double origin() const {return packet_.origin_time_s;}
  double horizon() const {return horizon_;}
private:
  PolynomialMean mean_{};ContactPredictionPacket packet_;Json identity_;
  ContactOfflinePredictionValidator validator_;std::function<bool(const Json &)> continuous_validator_;
  Json reference_;double horizon_{};
};

/** @brief 原mean下实际governor计划的全足连续首触证据；不授完整观测集合或驻留资格。 */
struct PlanAudit
{
  bool valid{false};std::string reason;
  double first_lower{-1.},first_upper{-1.},velocity_lower{},velocity_upper{};
  std::vector<double> requested_plan,governed_plan,holds;
  Json intervals=Json::array();
};

/**
 * @brief 对原连续mean和真实box/slew计划做逐cell区间首触/footprint审计，必要时接原预载尾。
 * @param requested/holds 原完整有序计划；source须当前已验，不补旧预测或更换物理窗。
 * @return 向外最早首触区间与全部前缀cell证据；无法闭合时valid=false和具体reason。
 * @note 使用父有向区间/三角函数，不使用采样充当连续界；无实际控制/状态副作用。
 */
PlanAudit audit_plan(const TerminalNominalState & state,const TerminalNominalParameters & model,
  const TerminalNominalControl & previous,const ContinuousForecast & source,
  const std::vector<double> & requested,const std::vector<double> & holds,double time,double capture);

/**
 * @brief 原scalar推力/零rate续控的observed连续mean入口，保留原静态入口和全部门。
 * @details ACK只选原16格点中最早充分计划；后续锁定target，短尾独占有序。
 * 原freeflight失配仍拒绝旧模型；测量确认退出且Source未排除接触时，按原有限阻尼再转预载。
 */
class Controller
{
public:
  /**
   * @brief 由当前测量、已绑定完整预测和实际previous产生原始控制请求。
   * @param state/omega 当前NED COM/FRD姿态与IMU角速度，source为本次已验完整连续forecast。
   * @param time/capture/hold 原绝对模型秒、固定Tc和真实hold；confirmed为原POSITION确认。
   * @return 原始推力/零rate请求；无效/不可行/连续包络失败返回nullopt，evidence保留失败。
   * @note 只更新自身target/cache/尾部历史；不改实际状态、Source、误差集合或旧controller。
   */
  std::optional<TerminalNominalControl> request(const TerminalNominalState & state,
    const Eigen::Vector3d & omega,const ContinuousForecast & source,const TerminalNominalParameters & model,
    const TerminalNominalControl & previous,double time,double capture,double hold,bool confirmed);
  /**
   * @brief 只审计原固定末50ms继续保持已采用PRELOAD缓存，不产生新请求、采用或Source未来证书。
   * @param state/omega 当前真实允许NED状态/FRD IMU，source仍须覆盖实际当前时刻和Tc+0.9。
   * @param previous/cache_time 最后真实采用缓存及其原创建时间；time/capture/hold为原绝对秒和50ms。
   * @param confirmed 原POSITION恢复确认；未测得模型退出、阻尼未结束或Source已过期均拒绝。
   * @return 含valid/reason及完整身份/几何/原域诊断；异常转为valid=false，无状态或缓存副作用。
   * @note 新派生年龄上限end-cache_time<=0.10严格比较，不是旧Trace自动提供的年龄证书。
   */
  Json final_preload_cache_hold(const TerminalNominalState & state,const Eigen::Vector3d & omega,
    const ContinuousForecast & source,const TerminalNominalParameters & model,
    const TerminalNominalControl & previous,double cache_time,double time,double capture,double hold,bool confirmed) const;
  /** @brief 最近完整原始矩阵/KKT/来源/连续计划或拒绝证据，不授runtime/驻留资格。 */
  const Json & evidence() const {return evidence_;}
private:
  Json evidence_;
  std::optional<double> target_;
  int foot_{};double capture_{},expected_at_{},tail_time_{};
  TerminalNominalControl expected_cache_;
  std::optional<TerminalNominalState> expected_;
  std::vector<double> tail_,tail_holds_;
  Json tail_source_;
  bool have_history_{false},preload_{false};
  bool measured_preload_{false};double measured_exit_time_{};
};
}
