// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_reoptimized_support_offline/reoptimized_support.hpp"
#include <array>
namespace aruco_precision_landing_cpp::query_slot_offline
{
/** @brief 每次原行认证界与数值缓存/回退成本分列，不提供集合非空或控制资格。 */
struct Result
{
  cached_basis_offline::Bound certificate;
  double upper{0.},check_s{0.},certify_s{0.},retighten_s{0.},total_s{0.};
  bool cached{false},used_fallback{false},backend_basis_prepared{false};
  bool transfer_checked{false},transferred{false};double transfer_check_s{0.};
  std::size_t new_rows_checked{0};
  reoptimized_support_offline::Result fallback;
};
/**
 * @brief 同一参数坐标下22个实际查询槽的基/顶点缓存，所有返回界仍独立向外认证。
 * @details 仅追加原面或显式同A单调RHS更新；数值可行性只决定是否重优化，永不推空。
 * 新参数参考/A/频率尺度必须新建对象；RHS更新会重算顶点并要求全行复验。
 */
class Support
{
public:
  /** @brief 复制n<=7、原m<=2048有限问题及unitbox；非法输入抛invalid_argument。 */
  explicit Support(const native_support_offline::Problem & problem);
  /**
   * @brief 原子追加同坐标有限新面，保持初始box和旧面索引；空追加允许。
   * @param additional 同列数row-major A/b；总原始行不得超2048。
   * @throws invalid_argument 非法输入；分配失败上抛，旧状态保持，无控制/GT副作用。
   */
  void append(const native_support_offline::Problem & additional);
  /**
   * @brief 同A原子收紧RHS；复用逆但重算22槽顶点，清除旧可行检查进度。
   * @param rows 互异未增广原行索引；upper为同长度有限且不增大的当前单位RHS。
   * @throws invalid_argument 非法输入；全部分配先完成，失败保持原问题和查询槽。
   * @note 下次cached/原始候选须重新全行检查；不改A/box/观测/实际状态或原求解预算。
   */
  void tighten_bounds(const std::vector<int> & rows,const std::vector<double> & upper);
  /**
   * @brief 重用槽基，方向变化用可行顶点原始重优化，新面失效用原对偶重优化。
   * @param slot 0..21；前18个为未来导数/锚/符号，后4个为c/d系数方向；q仍须每次传入。
   * @param q n维有限方向；所有物理单位/参数坐标由调用者固定。
   * @param feasible_transfer 默认false；原槽不可用时仅复验同一会话既有末基，合格交原始接口。
   * @return 稀疏证书或完整后端证书、缓存诊断和实际成本，非实际状态/可达性证明。
   * @throws invalid_argument 非法slot/q；认证或分配异常上抛，不生成无效有效值。
   */
  Result support(std::size_t slot,const std::vector<double> & q,bool feasible_transfer=false);
  /**
   * @brief 从同一已构造问题的实际基行初始化槽，重新检查全部当前面。
   * @param slot 0..21；rows为n个稳定增广行索引，不传递旧数值最优或控制状态。
   * @return 基满秩/有限且数值可行才替换；失败保留旧槽，后续仍逐次外向认证。
   * @throws invalid_argument 非法slot；分配/数值异常沿原接口上抛。
   */
  bool prime(std::size_t slot,const std::vector<int> & rows);
  /**
   * @brief 复制当前槽已按全部当前行数值复验的系数提案，不改变缓存或求解状态。
   * @param slot 原0..21查询槽；append/RHS后未完成当前全行复验时返回空。
   * @return 有限n维副本，仅有原numeric1e−9资格，不证明严格可行/最优或backend合格。
   * @throws invalid_argument 非法slot；复制分配异常上抛，无控制副作用。
   * @note 调用者仍须保留本次原请求失败门，并在消费P上另证严格可行；不跨坐标借点。
   */
  std::vector<double> numeric_point(std::size_t slot) const;
  /** @brief 稳定box插入后的实际原行，供独立证书重建；append后引用元素可失效。 */
  const native_support_offline::Problem & augmented_problem() const {return augmented_;}
  /** @brief 当前未增广原问题，供核验既有HPIPM全dual。 */
  const native_support_offline::Problem & problem() const {return solver_.problem();}
private:
  struct Basis
  {
    bool valid{false};std::vector<int> rows;Eigen::MatrixXd inverse;Eigen::VectorXd primal;
    std::size_t checked{0};double max_violation{0.};
  };
  bool prepare(Basis & basis,const std::vector<int> & rows);
  reoptimized_support_offline::Session solver_;
  native_support_offline::Problem augmented_;
  std::array<Basis,22> slots_;
};
}
