// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <vector>

namespace aruco_precision_landing_cpp::bernstein_support_offline
{
using Interval=joint_strip_offline::Interval;
using Controls=std::vector<std::vector<Interval>>;
/** @brief 一个控制点的实际支持证书；上界可为负，不证明集合非空或源/控制资格。 */
struct Certificate
{
  std::vector<double> q_mid,weights;
  double objective_pad{0.},support_bound{0.},upper{0.};
  bool unitbox{false};
};
/**
 * @brief 对同一unitbox后验的整个Bernstein方向多项式构造逐控制点外向上界。
 * @param selected 同一参数/RHS版本的真实行子集，n=1..7、m=0..7，单位由调用者固定。
 * @param transform 有限row-major m×n候选矩阵；仅产生非负乘子，无精确逆/可行性假设。
 * @param objectives 1..8个n维区间控制点；对应相同归一化z∈[0,1]，不按采样解释。
 * @param additive 同数量有限区间加项，含参考/offset/物理余项，单位与目标一致。
 * @return 实际λ、方向中点、区间余量及上界；正Bernstein加权和覆盖所有原可行u。
 * @throws invalid_argument 非法shape/资源/有限或有序性；runtime_error 舍入/溢出。
 * @note 只复用既有certify，不调用LP、不修改输入/真实状态/时钟/控制或GT。
 */
std::vector<Certificate> support_controls(const native_support_offline::Problem & selected,
  const std::vector<double> & transform,const Controls & objectives,
  const std::vector<Interval> & additive);
/**
 * @brief 把Σ c_k h^k在精确binary64端点h=left+(right-left)z上的函数转为区间控制点。
 * @param coefficients 1..8个有序有限区间；left/right有限有序，允许零宽数学区间。
 * @return 同次数的Bernstein控制点；全部组合运算向外，不取中点改写函数。
 * @throws invalid_argument 非法输入；runtime_error 舍入或算术溢出，无状态副作用。
 */
std::vector<Interval> bernstein_controls(const std::vector<Interval> & coefficients,
  double left,double right);
/**
 * @brief 用de Casteljau细分和控制点凸包外包完整闭子区间上的标量多项式。
 * @param controls 1..8个有限有序区间控制点；normalized是[0,1]内有限有序闭区间。
 * @return 该完整子区间的值范围；端点/退化区间合法，不以采样证明连续域。
 * @throws invalid_argument 非法输入/越界；runtime_error 舍入或溢出，无GT/状态副作用。
 */
Interval bernstein_range(const std::vector<Interval> & controls,Interval normalized);
}
