// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <cstdint>
#include <limits>
#include <vector>

namespace aruco_precision_landing_cpp::union_enclosure_offline
{
using joint_strip_offline::Interval;
using native_support_offline::Problem;
using Box=std::vector<Interval>;
using Matrix=std::vector<Box>;
/** @brief 原模型与坐标选择输入；q0是同一观测时刻原正d0方向，不是GT。 */
struct Model
{
  int id{},axis{};std::uint64_t revision{};Problem problem;
  std::vector<double> q0,scale;double shift{},cosine{1.},sine{};
};
/** @brief 一次Jacobi外盒收缩证明；每维上下界记录其原行，-1表示保留输入界。 */
struct Contraction {Box box;std::vector<int> lower,upper;};
/** @brief 拥有原P及完整变换行的叶；所有盒都是外包，不代表可行点。 */
struct Leaf
{
  Model model;Matrix forward,inverse,rows;std::vector<double> rhs;
  Contraction original,shifted;Box projected;
};
/** @brief 固定中分节点，成员为叶数组索引；行对齐外包只用于上界。 */
struct Node
{
  int id{},left{-1},right{-1};std::vector<int> members;Matrix rows;
  std::vector<double> rhs;Box box;
};
/** @brief 同一上下文的原方向与常数；常数使用两项区间精确外加而非先舍入。 */
struct Query {int leaf{};std::uint64_t revision{};std::vector<double> q;Interval constant;};
/** @brief 节点非负证书；记录原行乘子、非对称盒残差补偿和最终上界。 */
struct Bound {Box direction,residual;double constant{},rhs{},upper{};};
/**
 * @brief 原完整行与已证输入盒作一次Jacobi收缩；不顺序反馈本轮新界。
 * @param rows 原或已向外变换的行；每行维度与box一致。
 * @param rhs 原有限右端，与rows逐行对应。
 * @param box 已认证外盒，坐标/单位沿用rows。
 * @return 外盒和逐界行号；符号不确定的行跳过。
 * @throws runtime_error 维度、非有限或矛盾盒；不能解释为EMPTY，无外部副作用。
 */
Contraction contract(const Matrix & rows,const std::vector<double> & rhs,const Box & box);
/**
 * @brief 逐坐标最大端点积外包任意非对称盒支持，不要求盒以零为中心。
 * @param box 有限外盒，坐标和direction对应。
 * @param direction 区间方向，乘积单位为原目标单位。
 * @return 支持上端的向外区间；只有hi用于上界，无状态/控制副作用。
 * @throws runtime_error 维度错误、非有限或溢出。
 */
Interval support(const Box & box,const Box & direction);
/**
 * @brief 持有单观测frame的全部叶与固定树；仅较高generation可以在失败后恢复。
 * 原模型/版本和时间显式输入，拒绝stale、乱序、非法或超时；不提供控制采用接口。
 */
class Frame
{
public:
  /** @brief 构建两次盒和固定树；观测严格向前、now不回退，秒制0≤now-observed≤.05且now≤deadline。
   * @param generation 严格增加的帧代数，失败也不回退。
   * @param observed 原观测采样秒，必须严格晚于已处理观测。
   * @param now 当前调用秒，不早于前次调用或observed。
   * @param deadline 当前帧处理期限秒，不早于now。
   * @param models 当前完整原叶；复制拥有数据，坐标/单位见Model与理论文档。
   * @return 无值；成功替换树，失败使frame失效，不授权任何控制命令。
   * @throws runtime_error 任意失败令本frame失效，generation不会回退。 */
  void synchronize(std::uint64_t generation,double observed,double now,double deadline,
    const std::vector<Model> & models);
  /** @brief 完整axis查询的向外块界；λ严格非负且维度对应全部原行及原盒行。
   * @param node 当前固定树节点ID。
   * @param queries 节点axis的全部原方向/常数/版本，不能漏叶或重复。
   * @param weights 与节点完整行序对应的任意有限非负乘子。
   * @param now 同synchronize时钟的当前调用秒。
   * @return 原目标单位的外包与残差证明；推进调用时钟，不产生可采用命令。
   * @throws runtime_error 缺失/重复/版本错、时钟错或非有限λ令frame失效。 */
  Bound bound(int node,const std::vector<Query> & queries,const std::vector<double> & weights,
    double now);
  bool valid() const {return valid_;}
  const std::vector<Leaf> & leaves() const {return leaves_;}
  const std::vector<Node> & nodes() const {return nodes_;}
  const std::vector<int> & roots() const {return roots_;}
private:
  int tree(const std::vector<int> & members);
  bool valid_{false};std::uint64_t generation_{};
  double observed_{-std::numeric_limits<double>::infinity()},last_{-std::numeric_limits<double>::infinity()},deadline_{};
  std::vector<Leaf> leaves_;std::vector<Node> nodes_;std::vector<int> roots_;
};
}
