// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_native_forest_offline/forest.hpp"
#include "../contact_query_slot_offline/query_slot.hpp"
#include <memory>
#include <map>
namespace aruco_precision_landing_cpp::persistent_forest_offline
{
using Json=native_forest_offline::Json;
using History=native_forest_offline::History;
using Sink=std::function<void(Json)>;
/** @brief 同步只读数值提案视图，全部引用仅在callback内有效；不是严格点或控制资格。 */
struct ProposalView
{
  int axis,leaf;std::size_t samples,revision;double observed;bool coefficients,queries_accepted;
  const incremental_halfspace_offline::Specification & spec;
  const native_support_offline::Problem & problem;
  const std::vector<std::vector<double>> & points;
  const std::vector<Json> & results;
};
using ProposalSink=std::function<void(const ProposalView &)>;
/** @brief 实际持久槽事务及原物理行/稳定box位置；numeric仅为数值提案。 */
struct CurrentSupport
{
  query_slot_offline::Result raw;std::vector<double> numeric;
  std::size_t initial_rows{},physical_rows{};
};
/** @brief 默认-1/1/0为完整原轴；显式按初始叶序号均分，generation标记当前实例代际。 */
struct Ownership {int index{-1},count{1};std::uint64_t generation{0};};
/**
 * @brief 从同一时刻的3×3支持区间构造单轴C2参考描述，不修改原集合或实际状态。
 * @param lower/upper 行为p/v/a，列为.05/.25/1s锚点，须有限有序。
 * @param origin 当前有限参考时钟秒；新描述始终是未注册的开发源数据。
 * @return 显式kind/reference/anchors/centers描述，中心按L/2+U/2舍入保存。
 * @throws invalid_argument 非法形状、区间或时钟；分配异常上抛，无GT副作用。
 */
Json make_midpoint_reference(const Json & lower,const Json & upper,double origin);
/**
 * @brief 从已证明的c/d范围向外推出频率乘积u4/u5的绝对界，不改物理先验。
 * @param spec 已核验的7维harmonic原unitbox坐标、有限正scale和非负radius。
 * @param ranges 当前旧版本证书授权的c/d归一化有序范围，均在[-1,1]。
 * @return 两个有限非负β≤1，覆盖原物理Δω·c/d对应的归一化乘积；无状态副作用。
 * @throws invalid_argument 非法形状/范围/数值；runtime_error 非最近舍入或算术失败。
 */
std::array<double,2> product_support_bounds(
  const incremental_halfspace_offline::Specification & spec,
  const std::array<std::array<double,2>,2> & ranges);
/**
 * @brief 固定首参考/初始化频率分区的因果追加轴，保持全部未排除物理叶的外包含。
 * @details 默认只追加观测；显式选项按证书收紧同A的RHS，不跨代复用坐标。
 * 名义不是实际UAV状态；本对象没有GT、执行模型、控制授权或源注册副作用。
 */
class Axis
{
public:
  /**
   * @brief 按原因果历史实际初始化完整森林，prime未来槽并保留原始bootstrap证明。
   * @param axis x/y/z/yaw/roll/pitch=0..5；history原正误差/严格有序观测。
   * @param origin 当前秒，不能早于最新观测；sink接收bootstrap/cap/phase完整证据。
   * @param contract_rhs 显式启用已证明cap的同A测量RHS收紧/版本记录；默认保留原行为。
   * @param contract_products 同时启用4个后验乘积面，须有contract_rhs；默认关闭。
   * @param proposals 默认空；显式同步观测原数值提案/当前P，不参与求解或改变返回界。
   * @param defer 显式暂停初始化；调用initialize_step直到initialized，期间不得追加或预测。
   * @param ownership 默认完整轴；显式owner仍运行完整Builder，只建立所属叶的持久状态。
   * @throws invalid_argument 非法输入；初始化不完整/分配/数值异常上抛，不输出伪有效源。
   */
  Axis(int axis,const History & history,double origin,Sink sink,bool contract_rhs=false,
    bool contract_products=false,ProposalSink proposals={},bool defer=false,Ownership ownership={});
  /** @brief 初始化回调捕获本对象地址，地址须固定；调用者移动unique_ptr而非Axis对象。 */
  Axis(const Axis &)=delete;
  Axis & operator=(const Axis &)=delete;
  Axis(Axis &&)=delete;
  Axis & operator=(Axis &&)=delete;
  /**
   * @brief 执行一个完整原树节点/最终名义步骤，或一叶初始化contract；不内部抢占LP。
   * @return 无返回值；initialized后幂等，完成的仍是构造时历史快照而非当前源资格。
   * @throws 内部求解/输出异常锁存无效并上抛；后续调用拒绝重试失败节点。
   */
  void initialize_step();
  /** @brief 原快照树及全部初始化contract已完成；消费前仍须检查当前版本/时钟。 */
  bool initialized() const {return initialized_;}
  /**
   * @brief 原同坐标新观测向全部活叶追加，非法时序/有限值在修改前拒绝。
   * @param value 原秒、m/rad、正epsilon；首观测起不超过原30s域。
   * @throws invalid_argument 输入错误保持旧状态；内部异常使整轴不可发布，须因果重建。
   */
  void append(const incremental_halfspace_offline::Measurement & value);
  /**
   * @brief 同一固定坐标/cap下按原顺序追加整批观测，每活叶仅一次底层多行append。
   * @param values 原m/rad/s有限样本，正误差、严格晚于现有历史且原30s内；空批不刷新。
   * @return 实际活叶append次数，空批0；不表示当前严格点/非空或控制资格。
   * @throws logic_error 初始化未完成；invalid_argument 整批时序/数值/预算非法且不修改。
   * 内部构造/分配/提交异常锁存整轴无效，不发布半更新；旧缓存仍须复验全部新增行。
   */
  std::size_t append_many(const std::vector<incremental_halfspace_offline::Measurement> & values);
  /**
   * @brief 当前0..1s三锚/三导数并集及其中心的分段C2参考；失败不可消费。
   * @param origin 当前秒，不早于最后观测；proof仅增加当次证书记录，不改变计算。
   * @param current_state 显式使用最后观测处六次支持和物理三阶Taylor余项；默认旧三锚。
   * 显式owner仅支持current_state=true，返回complete=false/owner_complete，须完整合并后消费。
   * @return complete与原因、上下界/严格参考kind/导数物理cap/计数/实际成本，H始终0。
   * @throws 非法origin抛invalid_argument；内部异常锁存轴无效，不发布半更新。
   */
  Json predict(double origin,bool proof,bool current_state=false);
  /**
   * @brief 在已完成当前预测的原活叶上发一次槽0新方向，不冷重建或授予控制资格。
   * @param leaf 原叶ID；samples/revision/observed须匹配当前样本、RHS版本和原秒时钟。
   * @param now 同一原秒时钟，须observed≤now≤observed+50ms。
   * @param expected 完整稳定box增广P，A/b按binary64字节同当前真实状态。
   * @param q 原归一化坐标有限方向；返回raw保留全部原backend/认证/成本及signed dual。
   * @return 实际事务、当前数值提案及物理行索引身份；非严格点、非空或最优证明。
   * @throws logic_error 初始化/当前预测未完成；invalid_argument 版本/时钟/P/q非法。
   * 内部异常及原backend失败锁存轴无效；失败raw仍返回供独立读者核验，无重试。
   */
  CurrentSupport support_current(int leaf,std::size_t samples,std::size_t revision,
    double observed,double now,const native_support_offline::Problem & expected,const std::vector<double> & q);
  /** @brief 原始已接纳历史的只读引用，供独立因果重放。 */
  const History & history() const {return history_;}
private:
  std::size_t current_ready_samples_{0};
  Json predict_bounds(double origin,bool proof,bool current_state);
  Ownership ownership_;std::vector<int> population_;
  struct Leaf
  {
    int id{0};bool active{true};
    incremental_halfspace_offline::Specification spec;
    native_support_offline::Problem extra;
    std::unique_ptr<query_slot_offline::Support> support;
    Json interval;
    std::size_t initial_samples{0},contracted_samples{0};
    std::vector<double> row_caps;
    std::map<int,std::size_t> emitted_rows;
    std::size_t rhs_revision{0};
    int product_start{-1};
    std::array<double,2> product_bounds{1.,1.};
    Json exclusion;
  };
  Json certificate_record(Leaf & leaf,const std::vector<Json> & results);
  void count(const query_slot_offline::Result & result);
  bool exclude_if_empty(Leaf & leaf);
  bool contract(Leaf & leaf);
  /**
   * @brief cap证书已输出后，以认证差分收紧该叶全部测量面并发布连续RHS版本。
   * @param leaf 同一A/原历史/正误差和已证明新cap；不改prior/box或任何A。
   * @param products 该叶已授权的新乘积界；无乘积面时不使用。
   * @throws 算术/分配/记录异常上抛，由构造或predict整体失败处理，不发布有效半状态。
   */
  void tighten_observations(Leaf & leaf,const std::array<double,2> & products);
  int axis_;bool healthy_{true},contract_rhs_{false},contract_products_{false};History history_;Sink sink_;ProposalSink proposal_sink_;
  std::vector<Leaf> leaves_;
  std::array<std::size_t,3> counters_{};
  std::unique_ptr<native_forest_offline::Builder> initializer_;
  std::size_t init_contract_index_{0};bool initialized_{false};double initialization_origin_;
};
}
