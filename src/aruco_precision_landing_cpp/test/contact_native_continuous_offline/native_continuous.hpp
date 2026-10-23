// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_joint_strip_offline/interval.hpp"
#include <array>
#include <vector>

namespace aruco_precision_landing_cpp::native_continuous_offline
{
using Interval=joint_strip_offline::Interval;
/** @brief 父源的六通道三导数/三个锚点误差与四至六阶导数界，不含GT或控制。 */
struct Input
{
  std::array<std::array<std::array<Interval,3>,3>,6> anchor{};
  std::array<std::array<double,3>,6> derivative_cap{};
  double roll_rate_max{0.},pitch_rate_max{0.};
};
struct Cell
{
  double left{0.},right{0.};
  std::array<std::array<Interval,3>,6> error{};
  std::array<double,4> balls{};
};
/**
 * @brief 将已外包的六轴p/v/a误差转换为原位置/速度/姿态/角速度四球。
 * @param cell 只更新balls；误差单位为m/rad及秒导数，保持原2e-10数值余量。
 * @param roll_rate_max/pitch_rate_max 同一名义参考在整个时域上的有限非负速率界。
 * @throws invalid_argument 非法区间/速率；runtime_error 舍入模式或区间溢出。
 */
void state_error_balls(Cell & cell,double roll_rate_max,double pitch_rate_max);
/**
 * @brief 固定三锚p/v/a的单轴C2名义参考，六轴使用相同核，无物理状态副作用。
 * @details 以精确实数锚距定义因式Hermite函数，组合系数始终保留区间外包。
 * 第一段延拓至tau=0；高阶仅为分段导数，在.25处取左右范围并集。
 */
class HermiteReference
{
public:
  using Centers=std::array<std::array<double,3>,3>;
  /**
   * @brief 从原支持区间的有限中心构造参考，不投影实际状态或修改支持集合。
   * @param centers 行为p/v/a，列为tau=.05/.25/1秒；位置m或角度rad。
   * @throws invalid_argument 非有限中心；runtime_error 非最近舍入或区间溢出。
   */
  explicit HermiteReference(const Centers & centers);
  /**
   * @brief 返回同一函数在闭tau区间上的导数外包；0..2阶端点严格共享。
   * @param derivative 0..6；3..6阶仅声称分段导数，非全局C6。
   * @param tau 原0..1s内有限有序区间，不扩任务或可信时域。
   * @return 向外范围；六阶在每段恒0，中间锚高阶包含两侧。
   * @throws invalid_argument 非法阶次/时域/区间；runtime_error 舍入或溢出。
   */
  Interval value(int derivative,Interval tau) const;
  /** @brief 返回同一参考四/五/六阶的分段绝对界，用于各锚段误差余项。 */
  std::array<double,3> derivative_caps456() const;
private:
  Centers centers_;
  std::array<std::vector<Interval>,2> coefficients_;
  Interval piece(int index,int derivative,Interval tau) const;
};
/**
 * @brief 固定200闭区间上的Hermite/Bernstein外包；构造时缓存原网格权重。
 * @details 复用父interval外包，不改变锚点、先验或H；不承担源输入/执行资格。
 * @throws std::runtime_error 非最近舍入或区间算术溢出；不更改舍入模式。
 */
class Envelope
{
public:
  Envelope();
  /**
   * @brief 计算六通道完整200 cell及原四球，输入只读、输出无全局副作用。
   * @param input 有限有序误差区间，非负有限导数界和roll/pitch速率界。
   * @return 全部闭区间，位置/速度单位m/m/s，角通道rad及相应时间导数。
   * @throws std::invalid_argument 非法输入；std::runtime_error 非最近舍入/溢出。
   */
  std::array<Cell,200> predict(const Input & input) const;
private:
  struct Weight {int anchor,order;Interval value;};
  struct Table
  {
    double left,right;
    std::array<std::vector<Weight>,3> weights;
    std::array<Interval,3> remainder;
  };
  std::array<Table,200> tables_;
};
}
