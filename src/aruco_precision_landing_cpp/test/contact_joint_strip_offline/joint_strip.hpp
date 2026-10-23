// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "interval.hpp"
#include "strip_ellipsoid.hpp"
#include "causal_harmonic.hpp"
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace aruco_precision_landing_cpp::joint_strip_offline
{
namespace ellipsoid=strip_ellipsoid_offline;
namespace relative=causal_harmonic_offline;
constexpr double kPad=2e-10;
using Row=std::array<Interval,6>;
using Chart=Eigen::Matrix<double,6,3>;
using Bounds=std::array<std::array<Interval,3>,6>;
struct Leaf
{
  double lower{0.},upper{0.},frequency{0.},radius{0.};
  ellipsoid::State state;bool active{true};
  ellipsoid::Vector empty_direction{ellipsoid::Vector::Zero()};
  double empty_y{0.},empty_epsilon{0.},empty_beta{0.},empty_k_lower{0.},empty_k_upper{0.};
};
struct Axis
{
  bool harmonic{false};double amplitude{0.},drift{0.},reference{0.},offset{0.};
  ellipsoid::Vector scale{ellipsoid::Vector::Ones()};
  std::vector<double> times,values,epsilons;
  std::vector<Leaf> leaves;std::size_t visit_remaining{0};
};
struct Snapshot
{
  std::array<Axis,6> axes;double origin{0.},first_time{0.};
  Eigen::Vector3d first_body{Eigen::Vector3d::Zero()},first_velocity{Eigen::Vector3d::Zero()};
  std::uint64_t generation{0};
};
enum class Status {kAccepted,kYawRecaptured,kInvalid,kNonmonotonic,kOutside,kNumerical};
struct UpdateReport
{
  Status status{Status::kInvalid};std::array<std::size_t,6> samples{},retained{};
  std::array<std::size_t,5> cuts{};std::uint64_t generation{0};
};
struct Point
{
  double tau{0.};Chart native_mean{Chart::Zero()};Bounds bounds;
  relative::Point relative_mean;double ideal_gap_budget{0.};bool ideal_gap_possible{false};
};

/**
 * @brief 用区间三角函数构造六维连续频率提升行，含cos−1重参数化。
 * @param s 从该通道首样本起的秒区间；w为rad/s，derivative为0/1/2。
 * @return 同参数的值/速度/加速度行；非法导数/频率或算术溢出抛runtime_error。
 */
Row basis(Interval s,double w,int derivative,bool harmonic);
/** @brief 原提升二阶频率Taylor余项向上界；不缩噪声，非法域抛runtime_error。 */
double remainder(Interval s,double radius,double amplitude,int derivative);
/** @brief 原左乘旋转cube在ZXY图的状态相关yaw/roll/pitch误差外界。 */
std::array<double,3> angle_errors(double yaw,double roll);

/**
 * @brief 按条带与原频率先验推进联合参数外集合，只读当前对齐测量，不修改plant。
 * @note 适用原30s开发域；yaw相位重捕获保留其它通道历史。模型域违反/数值失败
 *       会阻止后续有效快照；没有自动重置实际状态或以GT重启的路径。
 */
class Estimator
{
public:
  /**
   * @brief 接纳NED测量与m/s机体估计速度，采用原noise cube/提升余项外更新。
   * @param receive_s 同一秒时钟，不得早于采样或上次接收；不能以未来接收数据查询过去。
   * @return 接纳/重捕获/拒绝状态与样本、叶和算子计数。非法/倒序不刷新历史，
   *         模型域或数值失败使新快照无效；已发出的值快照不受后续输入影响。
   */
  UpdateReport update(const relative::Observation & observation,
    const Eigen::Vector3d & body_velocity,double receive_s);
  /**
   * @brief 复制≥20样本/当前yaw代且年龄≤1s的不可变参数快照。
   * @param now_s 同一当前秒，必须不早于最后接收；域/时序/模型失败返回空。
   * @note 只复制本估计器，不推进状态，不将未资格H0转为源信任。
   */
  std::optional<Snapshot> snapshot(double now_s) const;
  /**
   * @brief 查询固定快照连续名义相对运动与联合参数的三个导数外界。
   * @param horizons 有限τ∈[0,1]；anchor为当前估计coasting参考，时钟必须同origin。
   * @return 全查询成功或整体空；不读取未来/GT，理想gap只作零执行误差诊断。
   */
  static std::optional<std::vector<Point>> predict(const Snapshot & snapshot,
    const std::vector<double> & horizons,const relative::Anchor & anchor);
  /** @brief 任意值/一阶/二阶联合方向的支持；保留同参数相关，不把三方向拆成独立球。 */
  static std::optional<Interval> joint_support(const Axis & axis,double origin,double tau,
    const Eigen::Vector3d & direction);
private:
  std::array<Axis,6> axes_;bool initialized_{false},failed_{false};double last_{0.},last_receive_{0.},first_time_{0.},last_yaw_{0.};
  Eigen::Vector3d first_body_{Eigen::Vector3d::Zero()},first_velocity_{Eigen::Vector3d::Zero()};
  std::uint64_t generation_{0};
};
}
