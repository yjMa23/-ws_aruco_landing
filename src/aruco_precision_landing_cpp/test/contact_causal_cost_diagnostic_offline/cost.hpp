// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <nlohmann/json.hpp>
#include <array>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <exception>
#include <limits>
namespace aruco_precision_landing_cpp::causal_cost_diagnostic
{
enum Stage : int {ResultJson,Certificate,Callback,EventEmit,OtherEmit,StageCount};
struct Time {std::uint64_t calls{},wall_ns{},cpu_ns{},exceptions{};};
struct Support {std::uint64_t calls{},cached{},native{},total_ns{},prepare_ns{},solve_ns{},certify_ns{},native_total_ns{};};
/** @brief 单线程诊断状态，无模型/控制资格；initialization的Builder/prime内部计时仍未知。 */
struct State {bool invalid{},prediction{};std::array<Time,StageCount> stages{};std::array<Support,4> supports{};};
inline thread_local State state;
/** @brief 清空当前frame诊断，不修改模型、errno或浮点环境；无异常。 */
inline void reset() noexcept {state=State{};}
inline void add(std::uint64_t & target,std::uint64_t value) noexcept
{if(value>std::numeric_limits<std::uint64_t>::max()-target) {state.invalid=true;}else {target+=value;}}
/**
 * @brief 从binary64位型计算floor(seconds*1e9)，不执行浮点算术或改变FP环境。
 * @param seconds 原有限非负秒；允许负零。
 * @return 整数纳秒；小于1ns的截断误差，非法/溢出置诊断invalid并返回0，不抛异常。
 */
inline std::uint64_t nanoseconds(double seconds) noexcept
{
  static_assert(sizeof(double)==8&&std::numeric_limits<double>::is_iec559,"binary64 required");
  std::uint64_t bits;std::memcpy(&bits,&seconds,sizeof(bits));const auto magnitude=bits&0x7fffffffffffffffULL;const auto exponent=(bits>>52)&0x7ffULL;
  if(exponent==0x7ffULL||((bits>>63)&&magnitude!=0)) {state.invalid=true;return 0;}
  const std::uint64_t mantissa=(bits&0xfffffffffffffULL)|(exponent?1ULL<<52:0ULL);const int power=exponent?static_cast<int>(exponent)-1075:-1074;
  unsigned __int128 ns=static_cast<unsigned __int128>(mantissa)*1000000000ULL;
  if(power<0) {ns=(-power>=128)?0:ns>>(-power);}else {if(power>=64||ns>(static_cast<unsigned __int128>(std::numeric_limits<std::uint64_t>::max())>>power)) {state.invalid=true;return 0;}ns<<=power;}
  if(ns>std::numeric_limits<std::uint64_t>::max()) {state.invalid=true;return 0;}return static_cast<std::uint64_t>(ns);
}
inline std::uint64_t clock_ns(clockid_t id) noexcept
{
  timespec t{};if(clock_gettime(id,&t)!=0||t.tv_sec<0||t.tv_nsec<0||t.tv_nsec>=1000000000||static_cast<std::uint64_t>(t.tv_sec)>std::numeric_limits<std::uint64_t>::max()/1000000000ULL) {state.invalid=true;return 0;}
  const auto base=static_cast<std::uint64_t>(t.tv_sec)*1000000000ULL;if(static_cast<std::uint64_t>(t.tv_nsec)>std::numeric_limits<std::uint64_t>::max()-base) {state.invalid=true;return 0;}return base+t.tv_nsec;
}
/**
 * @brief 仅记录当前作用域wall/thread CPU和异常次数，整数计时；不吞掉原异常。
 * @param stage 原函数/调用体类别，Callback含EventEmit，不能重复相加。
 * @note 析构不抛错；时钟或计数故障仅撤销诊断valid，不改数学/FP/模型。
 */
struct Scope
{
  Stage stage;std::uint64_t wall,cpu;int exceptions;
  explicit Scope(Stage s) noexcept:stage(s),wall(clock_ns(CLOCK_MONOTONIC)),cpu(clock_ns(CLOCK_THREAD_CPUTIME_ID)),exceptions(std::uncaught_exceptions()) {if(s<0||s>=StageCount) {state.invalid=true;}}
  ~Scope() noexcept {if(stage<0||stage>=StageCount) {return;}const auto w=clock_ns(CLOCK_MONOTONIC),c=clock_ns(CLOCK_THREAD_CPUTIME_ID);auto & out=state.stages[stage];add(out.calls,1);if(w<wall||c<cpu) {state.invalid=true;}else {add(out.wall_ns,w-wall);add(out.cpu_ns,c-cpu);}if(std::uncaught_exceptions()>exceptions) {add(out.exceptions,1);}}
};
/** @brief 恢复型预测phase标记，初始化与predict计数分列，异常退出也恢复原phase。 */
struct Prediction
{
  bool previous;Prediction() noexcept:previous(state.prediction) {state.prediction=true;}~Prediction() noexcept {state.prediction=previous;}
};
/**
 * @brief 记录两个原支持调用点已经返回的计数/耗时；无新增求解或浮点运算。
 * @param current true为当前p/v/a，false为系数；phase由Prediction区分初始化。
 * @param r 原query_slot::Result，只读，原失败/数值/返回值保持。
 * @note total含native子项，不能相加；每个时长误差严格小于对应调用数ns。
 */
template<class Result> inline void support(bool current,const Result & r) noexcept
{
  auto & out=state.supports[(state.prediction?0:2)+(current?0:1)];add(out.calls,1);add(out.cached,r.cached?1:0);add(out.total_ns,nanoseconds(r.total_s));
  if(r.fallback.backend_attempted) {add(out.native,1);const auto & b=r.fallback.backend;add(out.prepare_ns,nanoseconds(b.prepare_s));add(out.solve_ns,nanoseconds(b.solve_s));add(out.certify_ns,nanoseconds(b.certify_s));add(out.native_total_ns,nanoseconds(b.total_s));}
}
/**
 * @brief 在原computed后生成诊断快照；自身/owner_frame后续编码费用不在快照内。
 * @return 有限整数诊断及明确null未测项；分配失败保持原异常路径，无控制资格。
 */
inline nlohmann::json snapshot()
{
  using Json=nlohmann::json;Json times=Json::object(),queries=Json::object();const std::array<const char *,StageCount> names{{"result_json","certificate_record","callback_body","event_emit","other_emit_before_snapshot"}};
  for(int i=0;i<StageCount;++i) {const auto & t=state.stages[i];times[names[i]]={{"calls",t.calls},{"wall_ns",t.wall_ns},{"thread_cpu_ns",t.cpu_ns},{"exceptions",t.exceptions}};}
  const std::array<const char *,4> kinds{{"predict_current","predict_coefficient","initialization_current","initialization_coefficient"}};
  for(int i=0;i<4;++i) {const auto & s=state.supports[i];queries[kinds[i]]={{"calls",s.calls},{"cached",s.cached},{"native",s.native},{"total_ns",s.total_ns},{"native_prepare_ns",s.prepare_ns},{"native_solve_ns",s.solve_ns},{"native_certify_ns",s.certify_ns},{"native_total_ns",s.native_total_ns},{"total_error_bound_ns",s.calls},{"native_field_error_bound_ns",s.native}};}
  return {{"valid",!state.invalid},{"phase","after_original_computed_before_owner_frame_emit"},{"stages",times},{"supports",queries},{"owner_frame_emit_after_snapshot_ns",nullptr},{"unclassified_builder_prime_support_ns",nullptr},{"source_gate_pass",false}};
}
}
