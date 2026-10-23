// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_reoptimized_support_offline/reoptimized_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <array>

namespace aruco_precision_landing_cpp::incremental_halfspace_offline
{
namespace native=native_support_offline;
namespace solver=reoptimized_support_offline;
/** @brief 单叶固定坐标身份，六通道顺序x/y/z/yaw/roll/pitch，单位m/rad/s。 */
struct Specification
{
  int channel{0};bool harmonic{false};double first{0.},reference{0.},offset{0.};
  double amplitude{0.},frequency{0.},radius{0.},product_factor{0.};
  std::vector<double> scale;
};
struct Direction {std::vector<double> q;double pad{0.};};
struct Delta {std::vector<double> q;double positive{0.},negative{0.};};
struct Measurement {double time,value,epsilon;};
/**
 * @brief 按既有Taylor公式构造归一化行及系数/余项外界，不改变输入。
 * @param spec 已核验坐标/scale/频率/幅值；s为相对参考秒区间，derivative为0/1/2。
 * @return q及padding，不含query额外PAD；非法导数/维度/非有限值抛异常。
 * @note spec.amplitude若小于先验幅值，调用方必须已有对应系数证书；不提供源资格。
 */
Direction basis_direction(const Specification & spec,joint_strip_offline::Interval s,int derivative);
/**
 * @brief 完整[.1,3]频率根叶的因果追加基础；不承担树细分/均值/源注册或窗口资格。
 * @details 固定首帧+15s参考、原先验和McCormick面，所有历史观测只追加不删改。
 */
class FixedLeaf
{
public:
  /** @brief 从合法首帧构造固定坐标并接纳该帧；非法通道/数值/误差抛invalid_argument。 */
  FixedLeaf(int channel,double time,double value,double epsilon);
  /**
   * @brief 一次构造固定坐标的全部历史和已证明局部面，避免逐帧重分配历史矩阵。
   * @param spec 调用方已证明的参数外坐标/幅值cap；history严格有序且原30s内。
   * @param extra 同维有限额外外面，资格由调用方承担；可空。
   * @throws std::invalid_argument 非法输入；分配/算术异常上抛，无控制或历史副作用。
   * @note 不删除历史；旧首帧+15s构造器和append行为保持。
   */
  FixedLeaf(const Specification & spec,const std::vector<Measurement> & history,
    const native::Problem & extra);
  /**
   * @brief 按原Taylor/舍入外包追加一帧的正负面，不修改旧面或任何真实状态。
   * @param time 严格递增秒，原首帧起30s内；value/epsilon有限且epsilon>0。
   * @return 实际追加的binary64行，供独立核验和重放。
   * @throws std::invalid_argument 非法时序/域/数值；算术/分配异常上抛，不发布新快照。
   */
  Delta append(double time,double value,double epsilon);
  /** @brief 当前时钟origin及τ∈[0,1]的三导数方向，保留原2e-10 PAD；非法/过期抛异常。 */
  Direction direction(double origin,double tau,int derivative) const;
  /** @brief 对本叶当前原问题求支持，完整结果保留数值状态/对偶，不证明非空。 */
  solver::Result support(const std::vector<double> & q) {return solver_.support(q);}
  /** @brief 原行上的long double候选基入口，完整返回独立可认证证书与数值状态。 */
  solver::Result support_precise(const std::vector<double> & q) {return solver_.support_precise(q);}
  const Specification & spec() const {return spec_;}
  const native::Problem & problem() const {return solver_.problem();}
  int initial_rows() const {return solver_.initial_rows();}
  std::size_t samples() const {return samples_;}
  const Delta & last_delta() const {return delta_;}
private:
  Specification spec_;solver::Session solver_;double last_{0.};std::size_t samples_{0};Delta delta_;
};
}
