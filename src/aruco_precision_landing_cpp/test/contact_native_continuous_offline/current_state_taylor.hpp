// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "native_continuous.hpp"

namespace aruco_precision_landing_cpp::native_continuous_offline
{
/**
 * @brief 同一二次参考在完整有序时间差区间上的导数外包，不改变实际状态。
 * @param mean_pva 同一参考时刻的有限p/v/a；单轴位置m或角度rad及其秒导数。
 * @param derivative 0..6；三阶及以上恒零，不复用分段Hermite的标签。
 * @param elapsed 相对参考时刻的有限秒区间；支持有符号差分以包含时间舍入。
 * @return C2参考及其导数的向外范围；因果年龄/可信时域由源调用者另行验证。
 * @throws invalid_argument 非法输入；runtime_error 非最近舍入或算术溢出。
 */
Interval quadratic_reference(const std::array<double,3> & mean_pva,int derivative,
  Interval elapsed);

/**
 * @brief 同一后验p/v/a外盒的二次参考与三阶积分余项，无GT或控制副作用。
 * @details 不假设三个中点共同物理可实现；误差外包覆盖原联合状态的所有取值。
 * 有符号数学时差不扩大源的年龄/时域，实际源须检查其当前观测时钟。
 */
class CurrentStateTaylor
{
public:
  using Bounds=std::array<std::array<double,2>,3>;
  /**
   * @brief 从已经独立认证的同一时刻p/v/a区间及物理三阶导数界构造外包。
   * @param bounds 依次p/v/a的有限有序区间，保持原proxy或角chart及单位。
   * @param jerk_cap 有限非负J，须由调用者证明在整个积分区间上约束真实三阶导数。
   * @throws invalid_argument 非法输入；runtime_error 非最近舍入/区间溢出。
   * @note 不修改输入区间，不证明集合非空、源资格、可达性或实际执行状态。
   */
  CurrentStateTaylor(const Bounds & bounds,double jerk_cap);
  /** @brief 返回保存的L/2+U/2参考p/v/a中心；不是投影后的实际状态。 */
  const std::array<double,3> & mean_pva() const {return mean_;}
  /** @brief 返回调用者提供并经数值合法性校验的物理三阶绝对界。 */
  double jerk_cap() const {return jerk_;}
  /**
   * @brief 计算真实函数减同一二次参考在整个elapsed区间的p/v/a误差外包。
   * @param derivative 0..2；elapsed为相对共同参考时刻的有限有序秒区间。
   * @return 初态误差多项式与对称J*|h|^(3-d)/(3-d)!余项的向外和。
   * @throws invalid_argument 非法阶次/区间；runtime_error 舍入或溢出。
   */
  Interval error(int derivative,Interval elapsed) const;
private:
  std::array<double,3> mean_;
  std::array<Interval,3> initial_error_;
  double jerk_;
};
}
