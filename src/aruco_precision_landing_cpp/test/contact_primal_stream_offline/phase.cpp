// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "joint_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <Eigen/QR>
#include <algorithm>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp::primal_stream_offline
{
namespace
{
using I=joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
bool finite(const std::vector<double> & values)
{return std::all_of(values.begin(),values.end(),[](double value) {return std::isfinite(value);});}
double elapsed(Clock::time_point started)
{return std::chrono::duration<double>(Clock::now()-started).count();}
void validate(const n::Problem & p)
{
  if((p.columns!=2 && p.columns!=7) || p.b.empty() || p.b.size()>2048 ||
    p.a.size()!=p.b.size()*static_cast<std::size_t>(p.columns) || !finite(p.a) || !finite(p.b))
  {throw std::invalid_argument("invalid complete phase problem");}
  if(std::fegetround()!=FE_TONEAREST) {throw std::runtime_error("phase requires nearest rounding");}
}
bool backend_point(const n::Problem & p,const n::Result & raw,std::vector<double> & point)
{
  if(raw.primal.size()!=static_cast<std::size_t>(p.columns+1)) {return false;}
  std::vector<double> candidate(raw.primal.begin(),raw.primal.begin()+p.columns);
  if(!finite(candidate) || !interval_feasible(p,candidate)) {return false;}
  point=std::move(candidate);return true;
}
}
namespace detail
{
// 单元测试直接覆盖微负乘子门；此内部函数不是旧certify的截负入口。
double strict_phase_bound(const n::Problem & p,const std::vector<double> & weights)
{
  if(weights.size()!=p.b.size() || !finite(weights) ||
    std::any_of(weights.begin(),weights.end(),[](double value) {return value<0.;}))
  {return std::numeric_limits<double>::quiet_NaN();}
  try {
    I rhs,total;std::vector<I> columns(p.columns);
    for(std::size_t i=0;i<weights.size();++i) {
      const I weight(weights[i]);rhs=rhs+I(p.b[i])*weight;total=total+weight;
      for(int j=0;j<p.columns;++j) {columns[j]=columns[j]+I(p.a[i*p.columns+j])*weight;}
    }
    if(total.lo<=0.) {return std::numeric_limits<double>::quiet_NaN();}
    I numerator=-rhs;
    for(const auto & column:columns) {numerator=numerator-I(column.magnitude());}
    return (numerator/total).lo;
  }catch(const std::runtime_error &) {return std::numeric_limits<double>::quiet_NaN();}
}
}
/** @brief 用原观测正行作一次固定QR；秩不足或内部结果非有限时返回无点候选。
 * @param p 原完整归一化问题。@param observation_rows 互异升序观测正行ID。
 * @param targets 同一因果历史的y-offset。@return 拥有候选、实际rank和完整耗时。
 * @throws std::invalid_argument 问题、行号、目标或形状非法；不修改原问题或求解状态。
 */
Candidate make_candidate(const n::Problem & p,const std::vector<int> & observation_rows,
  const std::vector<double> & targets)
{
  const auto started=Clock::now();validate(p);const int dimension=p.columns==2?2:4;
  if(observation_rows.size()!=targets.size() || observation_rows.size()<static_cast<std::size_t>(dimension) || !finite(targets))
  {throw std::invalid_argument("invalid causal QR observations");}
  Eigen::MatrixXd design(observation_rows.size(),dimension);Eigen::VectorXd values(targets.size());int previous=-1;
  for(std::size_t k=0;k<observation_rows.size();++k) {
    const int row=observation_rows[k];if(row<=previous || row<0 || row>=static_cast<int>(p.b.size()))
    {throw std::invalid_argument("invalid causal QR row IDs");}
    previous=row;values[k]=targets[k];
    for(int j=0;j<dimension;++j) {design(k,j)=p.a[row*p.columns+j];}
  }
  Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(design);Candidate out;out.rank=qr.rank();
  if(out.rank==dimension) {
    const Eigen::VectorXd coefficient=qr.solve(values);
    if(coefficient.allFinite()) {
      out.point.assign(p.columns,0.);
      for(int j=0;j<dimension;++j) {out.point[j]=coefficient[j];}
    }
  }
  out.total_s=elapsed(started);return out;
}
/** @brief 对当前完整A/b和单位盒作严格向外核验；不把数值容差或LS残差作证明。
 * @param p 原完整有限问题。@param point 当前normalized binary64点。
 * @return 每行残差上界均不正才true，边界不能证成或区间溢出返回false。
 * @throws std::invalid_argument 点形状/有限性非法；不改变输入或放宽物理约束。
 */
bool interval_feasible(const n::Problem & p,const std::vector<double> & point)
{
  validate(p);
  if(point.size()!=static_cast<std::size_t>(p.columns) || !finite(point))
  {throw std::invalid_argument("invalid phase candidate point");}
  if(std::any_of(point.begin(),point.end(),[](double value) {return std::abs(value)>1.;})) {return false;}
  try {
    for(std::size_t i=0;i<p.b.size();++i) {
      I residual;
      for(int j=0;j<p.columns;++j) {residual=residual+I(p.a[i*p.columns+j])*I(point[j]);}
      residual=residual-I(p.b[i]);if(residual.hi>0.) {return false;}
    }
  }catch(const std::runtime_error &) {return false;}
  return true;
}
/** @brief 仅以严格完整行点或严格非负Farkas证书分类；未证时保留原phase/既有重试。
 * @param p 原完整问题。@param candidate 本节点新QR候选，其耗时由调用者仅计一次。
 * @param control true时不使用LS快捷分支。@return 非空/排空/UNKNOWN及所有实际raw与总耗时。
 * @throws 输入、后端或分配异常上抛，由调用者保留失败；不伪造未执行LP状态或delta。
 */
PhaseResult phase(const n::Problem & p,const Candidate & candidate,bool control)
{
  const auto started=Clock::now();validate(p);PhaseResult out;
  if(!control && candidate.point.size()==static_cast<std::size_t>(p.columns) && finite(candidate.point) &&
    candidate.rank==(p.columns==2?2:4) && interval_feasible(p,candidate.point))
  {out.state=1;out.reason="LS_CERTIFIED_NONEMPTY";out.point=candidate.point;out.ls_certified=true;out.total_s=elapsed(started);return out;}
  out.backend_attempted=true;out.backend=n::solve(p,{},true);
  if(!out.backend.valid) {out.retry_attempted=true;out.retry=native_forest_offline::retry_equilibrated(p,{},true);}
  if(backend_point(p,out.backend,out.point)) {
    out.state=1;out.reason=out.backend.valid && out.backend.status==0?
      "CERTIFIED_NONEMPTY_FROM_BACKEND_POINT":"CERTIFIED_NONEMPTY_FROM_FAILED_BACKEND_POINT";
  }else if(out.retry_attempted && backend_point(p,out.retry.raw,out.point)) {
    out.state=1;out.reason=out.retry.raw.valid && out.retry.raw.status==0?
      "CERTIFIED_NONEMPTY_FROM_RETRY_POINT":"CERTIFIED_NONEMPTY_FROM_FAILED_RETRY_POINT";
  }else {
    if(out.backend.valid && out.backend.status==0) {
      const double bound=detail::strict_phase_bound(p,out.backend.dual);
      if(std::isfinite(bound) && bound>1e-10) {out.state=-1;out.reason="CERTIFIED_EMPTY_FROM_BACKEND";out.weights=out.backend.dual;out.bound=bound;}
    }
    if(out.state==0 && out.retry_attempted && out.retry.raw.valid && out.retry.raw.status==0 &&
      out.retry.raw.dual.size()==p.b.size() && out.retry.row_scales.size()==p.b.size() && finite(out.retry.raw.dual) &&
      std::all_of(out.retry.raw.dual.begin(),out.retry.raw.dual.end(),[](double value) {return value>=0.;}) &&
      finite(out.retry.row_scales) && std::all_of(out.retry.row_scales.begin(),out.retry.row_scales.end(),[](double value) {return value>0.;})) {
      // 旧Retry.mapped为完整保留原件，可能已经截负；新证书只从原raw独立映回。
      std::vector<double> weights(p.b.size());
      for(std::size_t i=0;i<weights.size();++i) {weights[i]=out.retry.raw.dual[i]*out.retry.row_scales[i];}
      const double bound=detail::strict_phase_bound(p,weights);
      if(std::isfinite(bound) && bound>1e-10) {out.state=-1;out.reason="CERTIFIED_EMPTY_FROM_RETRY";out.weights=std::move(weights);out.bound=bound;}
    }
  }
  if(out.state==0) {out.reason="UNKNOWN_NO_STRICT_PHASE_CERTIFICATE";}
  out.total_s=elapsed(started);return out;
}
}
