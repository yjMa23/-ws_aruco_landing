// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_support_offline/native_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <Eigen/Dense>
#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <vector>
namespace aruco_precision_landing_cpp::row_cone_offline
{
using native_support_offline::Problem;
using joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
struct Expansion;
/** @brief 当前不可变原叶，revision允许0；u是归一化系数，不是实际UAV状态。 */
struct Model {int id{},axis{};std::uint64_t revision{};Problem problem;};
/** @brief 原目标及精确常数和的外包；leaf为当前模型数组下标。 */
struct Query {int leaf{};std::uint64_t revision{};std::vector<double> q;Interval constant;};
/** @brief 已由原发现合同核验的精确点之坐标外包；不声称整个小盒可行。 */
struct Oracle {bool admitted{false};std::vector<double> weights;std::vector<Interval> point;};
/** @brief 现场原行族；负source_group表示公开原末两行的解析初始族。 */
struct Family {int axis{},columns{},rows{},source_group{-1},source_leaf{-1};std::vector<int> ids;};
/** @brief 原行非负证书，family=-1为零，-2为本组本叶原发现直接证书。 */
struct Proof {int leaf{},family{-1};std::vector<int> rows;std::vector<double> weights;std::vector<Interval> residual;double upper{};std::vector<double> signed_weights;};
/** @brief 已付发现及新族ID；原点由(source_group,leaf)唯一定位。 */
struct Visit {int leaf{},family{-1};double before{};std::vector<double> weights;std::vector<Interval> point;};
/** @brief 完整组原叶证明/严格原点来源与所有真实成本计数，不代表源或控制资格。 */
struct Result
{
  std::vector<Proof> proofs;std::vector<Visit> visits,lower_requests;double lower{},upper{},math_ms{};
  int lower_group{-1},lower_leaf{-1},factorizations{},trials{},negative_rejections{},numeric_rejections{};
  int trial_reuses{},point_dot_calls{},point_reuses{},proof_certifications{};
  int completion_preparations{},completed_trials{},completion_rejections{};
  bool tight{false};
};
/** @brief 当前P上的原行族适配核；失效清空资格，较高generation/严格向前观测才恢复。 */
class Frame
{
public:
  /**
   * @brief 拥有并全量核验当前原P/版本，默认复制，成功绑定清除所有旧族分解和原点。
   * @param generation 严格递增帧代数。
   * @param observed 严格向前的原采样秒。
   * @param now 不回退且0≤now-observed≤.05的调用秒。
   * @param valid_until 原秒制期限，不早于now。
   * @param models 1..4096原叶，n2/7、原行≤2048。
   * @param owned_models 默认空仍复制；显式不可变拥有强引用必须get()==&models，
   * 成功绑定后持有生命周期，成功新代绑定清旧引用/全部缓存；不允许可变别名修改。
   * @throws runtime_error 非法/舍入环境/时钟错误使frame失效，无控制副作用。
   */
  void synchronize(std::uint64_t generation,double observed,double now,double valid_until,const std::vector<Model> & models,
    std::shared_ptr<const std::vector<Model>> owned_models={});
  /**
   * @brief 薄QR重算非负λ，完整原残差认证后进行有限现场发现。
   * @param group 严格顺序组ID（从0开始），点来源不跨组伪装。
   * @param queries 显式当前cohort，调用者/读者负责完整原成员清单。
   * @param oracle 只在声明的现场访问时调用；原合格λ与已核严格点，失败不重试。
   * @param now 同synchronize的调用秒，必须有效且不回退。
   * @param deadline CPU绝对watchdog；包括全部QR/试算/发现/下界，过期拒绝。
   * @param lower 默认空保持原耦合路径；非空时upper可无点，仅当前最高上界已发现后按需
   * 调用一次，须返回已按完整当前P严格认证的n维精确点外包，失败使整帧失效。
   * @param deferred 默认false保持eager；true仅刷新已认证U最大的叶，未刷新叶保留有效原证书。
   * @param initial_lower 默认false；true须有lower，在无全局L的首次实际upper后立即付费认证严格点。
   * @param complete_signed 默认false；true将负族系数完整展开到当前精确反向原行，仍重核全部残差。
   * @return 每个原叶的安全上界及来源严格点，全局gap≤1e−9才tight。
   * @throws runtime_error 原oracle失败/负值/非有限/版本/时钟/资源错误整帧失效。
   */
  Result solve(int group,const std::vector<Query> & queries,const std::function<Oracle(int)> & oracle,double now,Clock::time_point deadline,
    const std::function<std::vector<Interval>(int)> & lower={},bool deferred=false,bool initial_lower=false,bool complete_signed=false);
  /**
   * @brief 仅用当前已发现族和单位盒提供非负支持上界，不调用oracle或下界，不判tight/非空。
   * @param queries 同轴、同维、同原行数的当前叶/版本/有限方向；按原id返回拥有证明。
   * @param now 同synchronize，过期或回退使帧失效；不消费solve的顺序组号。
   * @param deadline 包含所有QR/完整负项展开/原行残差认证的绝对期限。
   * @return 每叶安全提案及真实试算计数；lower为负无穷，tight恒false，无点/发现记录。
   * @throws runtime_error 坏形状/版本/浮点/时钟/期限或非有限上界，锁存失效。
   * @note 可新增当前族/叶的QR缓存，绝不新增族、严格点或恢复失效帧；无控制副作用。
   */
  Result proposal(const std::vector<Query> & queries,double now,Clock::time_point deadline);
  bool valid() const {return valid_;}
  const std::vector<Family> & families() const {return families_;}
private:
  struct Factor {bool usable{false},completion_ready{false};Eigen::MatrixXd q,r;std::vector<std::vector<int>> opposites;};
  struct Point {int group{},leaf{};std::vector<Interval> coordinates;};
  int family(int axis,int columns,int rows,const std::vector<int> & ids,int group,int leaf);
  bool trial(int id,const Model & model,const Query & query,bool complete_signed,Clock::time_point deadline,
    Result & out,std::vector<double> & candidate,Expansion & expanded,const std::vector<int> * & rows,
    const std::vector<double> * & weights,bool & negative);
  bool valid_{false};std::uint64_t generation_{};int last_group_{-1};
  double observed_{-std::numeric_limits<double>::infinity()},last_{-std::numeric_limits<double>::infinity()},valid_until_{};
  std::vector<Model> models_;std::shared_ptr<const std::vector<Model>> owned_models_;std::vector<Family> families_;
  std::vector<std::map<int,Factor>> factors_;std::vector<std::vector<Point>> points_;
};
}
