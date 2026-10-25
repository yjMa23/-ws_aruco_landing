// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_row_cone_offline/kernel.hpp"
namespace aruco_precision_landing_cpp::owned_rowset_endpoint_offline
{
using row_cone_offline::Problem;
using row_cone_offline::Query;
using row_cone_offline::Proof;
using row_cone_offline::Clock;
/** @brief 一次不可变当前P的所属叶证明结果；没有严格点、非空、源或命令资格。 */
struct Result
{
  std::vector<Proof> proofs;
  int factorizations{},trials{},certifications{},reverse_preparations{},rejected{};
};
/**
 * @brief 从该叶同次返回行集为四个位置q生成完整非负原行/单位盒残差上界。
 * @param model 当前原P、轴、ID与RHS版本；归一化系数不表示实际UAV状态。
 * @param rowsets harmonic原四返回、linear原六返回的行索引；顺序去重、每集至多n行。
 * @param queries 同叶/版本的四个有限位置q及常数外包，固定端点正负顺序由调用者绑定。
 * @param generation 正帧代数，仅此调用内有效，不建立跨代缓存。
 * @param observed 原采样秒；now同钟、在采样后50ms以内；valid_until不早于now。
 * @param now 本次调用原秒；不能用CPU时钟代替。
 * @param valid_until 本次声明原秒期限，不表示源已验证该期限。
 * @param deadline steady_clock绝对期限，包含P核验/QR/全部试算/认证。
 * @return 全部四个证明及实际工作计数；没有native调用、点或状态副作用。
 * @throws runtime_error 版本/形状/时钟/浮点/非有限/期限非法或认证溢出；无半结果资格。
 * 仅数值score选赢家，最终仍外向认证；负系数完整展开，缺反向行保留单位盒。
 */
Result evaluate(const row_cone_offline::Model & model,const std::vector<std::vector<int>> & rowsets,
  const std::vector<Query> & queries,std::uint64_t generation,double observed,double now,
  double valid_until,Clock::time_point deadline);
}
