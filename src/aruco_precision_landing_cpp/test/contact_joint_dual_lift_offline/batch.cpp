// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "batch.hpp"
#include "lift.hpp"

#include <algorithm>
#include <cfenv>
#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp::joint_dual_lift_offline
{
using primitive::WitnessBank;using primitive::NewtonFactor;using primitive::validate_problem;
using primitive::strict_point;using primitive::numeric_point;
namespace
{
using V=Eigen::VectorXd;
using M=Eigen::MatrixXd;
using I=Interval;
void need(bool ok,const char * reason) {if(!ok) {throw std::runtime_error(reason);}}
void within(Clock::time_point deadline) {need(Clock::now()<deadline,"DEADLINE");}
bool finite(const std::vector<double> & values)
{return std::all_of(values.begin(),values.end(),[](double v) {return std::isfinite(v);});}
struct Prepared
{
  M original,g;
  V bounds,h,rho;
  explicit Prepared(const Problem & p,bool phase=false)
  {
    const int n=p.columns,m=static_cast<int>(p.b.size()),rows=m+2*n;
    original=M::Zero(rows,n+(phase?1:0));bounds=V::Ones(rows);
    for(int r=0;r<m;++r) {
      for(int j=0;j<n;++j) {original(r,j)=p.a[r*n+j];}
      if(phase) {original(r,n)=-1.;}bounds[r]=p.b[r];
    }
    for(int j=0;j<n;++j) {original(m+2*j,j)=1.;original(m+2*j+1,j)=-1.;}
    // 缩放只服务数值迭代；最终乘子转换回原行，证书仍逐原G/h向外核验。
    g=original;h=bounds;rho.resize(rows);
    for(int r=0;r<rows;++r) {
      rho[r]=1./std::max({1.,std::abs(bounds[r]),original.row(r).cwiseAbs().maxCoeff()});
      need(std::isfinite(rho[r]) && rho[r]>0.,"ROW_SCALE");g.row(r)*=rho[r];h[r]*=rho[r];
    }
    need(g.allFinite() && h.allFinite(),"PREPARATION_NONFINITE");
  }
};
std::vector<double> vector(const V & x,int n)
{return {x.data(),x.data()+n};}
struct Bounds {I rhs;std::vector<I> columns;};
Bounds sums(const Prepared & p,const std::vector<double> & w,int n,Clock::time_point deadline)
{
  need(w.size()==static_cast<std::size_t>(p.original.rows()) && finite(w) &&
    std::all_of(w.begin(),w.end(),[](double v) {return v>=0.;}),"ORIGINAL_WEIGHTS");
  Bounds out;out.columns.assign(n,I(0.));
  for(std::size_t r=0;r<w.size();++r) {
    if(r%32==0) {within(deadline);}if(w[r]==0.) {continue;}
    out.rhs=out.rhs+I(w[r])*I(p.bounds[r]);
    for(int j=0;j<n;++j) {out.columns[j]=out.columns[j]+I(w[r])*I(p.original(r,j));}
  }return out;
}
Support certify(const Problem & problem,const Prepared & p,const V & x,const V & w,
  const std::vector<double> & q,int iterations,WitnessBank & bank,Clock::time_point deadline,bool lifted=false)
{
  Support out;out.iterations=iterations;out.point=vector(x,problem.columns);
  out.weights.resize(w.size());for(int r=0;r<w.size();++r) {out.weights[r]=w[r]*p.rho[r];}
  need(finite(out.weights) && std::all_of(out.weights.begin(),out.weights.end(),[lifted](double v) {return lifted?v>=0.:v>0.;}),"WEIGHT_CONVERSION");
  auto bounds=sums(p,out.weights,problem.columns,deadline);out.rhs=bounds.rhs;out.columns=bounds.columns;out.upper=out.rhs;
  for(int j=0;j<problem.columns;++j) {
    out.upper=out.upper+I((I(q[j])-out.columns[j]).magnitude());
  }
  out.witness=bank.bound(q,out.point,deadline);out.numeric_gate=out.witness.numeric_gate;out.lower=out.witness.value;
  out.valid=out.numeric_gate && out.witness.valid &&
    (out.upper-out.lower).hi<=1e-9*std::max(1.,std::abs(out.lower.lo));
  out.reason=out.valid?"CERTIFIED":"POINT_OR_GAP_PENDING";return out;
}
Phase phase_certificate(const Problem & problem,const Prepared & p,const V & x,const V & w,
  int iterations,Clock::time_point deadline)
{
  Phase out;out.solved=true;out.iterations=iterations;out.method="PHASE_INTERIOR";out.point=vector(x,problem.columns);
  out.weights.resize(w.size());for(int r=0;r<w.size();++r) {out.weights[r]=w[r]*p.rho[r];}
  const auto b=sums(p,out.weights,problem.columns,deadline);out.rhs=b.rhs;out.columns=b.columns;
  for(std::size_t r=0;r<problem.b.size();++r) {out.physical_sum=out.physical_sum+I(out.weights[r]);}
  // δ没有单位盒，必须除完整物理权重和得到phase下界，不能套支持残差公式。
  if(out.physical_sum.lo>0.) {
    out.lower=-out.rhs;for(auto c:out.columns) {out.lower=out.lower-I(c.magnitude());}
    out.lower=out.lower/out.physical_sum;
  }
  const bool point_ok=strict_point(problem,out.point,deadline);
  need(!(point_ok && out.physical_sum.lo>0. && out.lower.lo>1e-10),"INCONSISTENT_PHASE");
  out.state=point_ok?1:(out.physical_sum.lo>0. && out.lower.lo>1e-10?-1:0);return out;
}
struct Lane
{
  V x,s,w,c;
  bool done{false};
  int factorizations{0};
  explicit Lane(const Prepared & p,const V & objective):x(V::Zero(p.g.cols())),s(p.h.cwiseAbs().array()+1.),
    w(V::Ones(p.g.rows())),c(objective) {}
};
double step(const V & value,const V & direction)
{
  double alpha=1.;for(int i=0;i<value.size();++i) {if(direction[i]<0.) {alpha=std::min(alpha,-value[i]/direction[i]);}}
  return alpha;
}
/**
 * @brief 同时推进固定锚点的原始—对偶发现，或单个无盒δ的phase过程。
 * @param problem/p 当前完整原P与对应准备矩阵；queries为本次固定锚点原方向。
 * @param deadline 含全部迭代/认证的绝对期限；phase非空时输出原S_I/D分类。
 * @param bank 当前P的严格可行点池，可因本次认证加入点，不能跨P免验。
 * @param final 可选输出全部最终x/s/w，仅供同批组校正，不跨版本缓存。
 * @return 所有锚点的合格/失败原始结果，首次数值异常后不隐藏重启。
 * @note 循环内数值异常保存为失败；循环前的分配异常仍向调用者传播。
 */
std::vector<Support> run(const Problem & problem,const Prepared & p,const std::vector<std::vector<double>> & queries,
  Clock::time_point deadline,Phase * phase,WitnessBank & bank,std::vector<Lane> * final=nullptr)
{
  const int n=p.g.cols();std::vector<Lane> lanes;std::vector<Support> out(queries.size());
  std::vector<bool> offered(queries.size(),false);std::vector<int> last(queries.size(),0);std::string failure;
  for(std::size_t k=0;k<queries.size();++k) {
    V c=V::Zero(n);for(int j=0;j<problem.columns;++j) {c[j]=-queries[k][j];}if(phase) {c[n-1]=1.;}
    lanes.emplace_back(p,c);
    if(!phase && std::all_of(queries[k].begin(),queries[k].end(),[](double v) {return v==0.;})) {
      out[k].valid=true;out[k].reason="ZERO_DIRECTION";out[k].weights.assign(p.g.rows(),0.);lanes[k].done=true;
    }
  }
  try {for(int iteration=0;iteration<=60;++iteration) {
    within(deadline);bool complete=true;
    for(std::size_t k=0;k<lanes.size();++k) {
      auto & lane=lanes[k];if(lane.done) {continue;}complete=false;last[k]=iteration;
      need(lane.x.allFinite() && lane.s.allFinite() && lane.w.allFinite() &&
        lane.s.minCoeff()>0. && lane.w.minCoeff()>0.,"INTERIOR_LOST");
      const V rp=p.g*lane.x+lane.s-p.h,rd=p.g.transpose()*lane.w+lane.c;
      const double mu=lane.s.dot(lane.w)/p.g.rows();need(std::isfinite(mu) && mu>0.,"INVALID_MU");
      const bool near=rp.lpNorm<Eigen::Infinity>()<=1e-10*std::max(1.,p.h.lpNorm<Eigen::Infinity>()) &&
        rd.lpNorm<Eigen::Infinity>()<=1e-10*std::max(1.,lane.c.lpNorm<Eigen::Infinity>()) && mu*p.g.rows()<=1e-9;
      if(phase && (near || lane.x[n-1]<-1e-8)) {
        auto candidate=phase_certificate(problem,p,lane.x,lane.w,iteration,deadline);
        *phase=std::move(candidate);if(phase->state!=0) {lane.done=true;continue;}
      } else if(!phase && near) {
        if(!offered[k]) {offered[k]=bank.offer(vector(lane.x,problem.columns),deadline);}
        out[k]=certify(problem,p,lane.x,lane.w,queries[k],iteration,bank,deadline);
        if(out[k].valid) {lane.done=true;continue;}
      }
      if(iteration==60) {
        out[k].iterations=iteration;out[k].reason="ITERATION_BUDGET";out[k].point=vector(lane.x,problem.columns);
        out[k].weights=vector((lane.w.array()*p.rho.array()).matrix(),lane.w.size());
        if(phase) {*phase=phase_certificate(problem,p,lane.x,lane.w,iteration,deadline);phase->method="PHASE_ITERATION_BUDGET";}
        continue;
      }
      ++lane.factorizations;NewtonFactor factor(p.g,lane.s,lane.w,deadline);
      const V product=lane.s.array()*lane.w.array();const auto affine=factor.solve(rp,rd,product,deadline);
      const double ap=step(lane.s,affine.s),ad=step(lane.w,affine.w);
      const double ma=(lane.s+ap*affine.s).dot(lane.w+ad*affine.w)/p.g.rows();
      need(std::isfinite(ma) && ma>=0.,"AFFINE_MU");const double sigma=std::min(1.,std::pow(ma/mu,3));
      const V rc=(product.array()+affine.s.array()*affine.w.array()-sigma*mu).matrix();
      const auto correct=factor.solve(rp,rd,rc,deadline);
      // 分别限制primal/dual步长以维持正值，不用事后裁剪负乘子掩盖失效。
      const double alpha_p=.995*step(lane.s,correct.s),alpha_d=.995*step(lane.w,correct.w);
      lane.x+=alpha_p*correct.x;lane.s+=alpha_p*correct.s;lane.w+=alpha_d*correct.w;
    }
    if(complete) {break;}
  }}catch(const std::exception & e) {failure=e.what();}
  // 首次数值失败停止整批，但已完成结果保留，未完成项显式携带最终raw与原因。
  for(std::size_t k=0;k<out.size();++k) {
    if(lanes[k].done) {continue;}out[k].valid=false;out[k].iterations=last[k];
    out[k].reason=failure.empty()?"ITERATION_BUDGET":failure;out[k].point=vector(lanes[k].x,problem.columns);
    out[k].weights=vector((lanes[k].w.array()*p.rho.array()).matrix(),lanes[k].w.size());
    out[k].numeric_gate=numeric_point(problem,out[k].point);out[k].columns.clear();out[k].rhs=I(0.);out[k].upper=I(0.);out[k].lower=I(0.);out[k].witness=LowerWitness{};
  }
  if(phase && !failure.empty()) {phase->method=failure;phase->solved=true;phase->iterations=last.empty()?0:last[0];}
  if(final) {*final=std::move(lanes);}return out;
}
}
struct Batch::PreparedState {Prepared support;explicit PreparedState(const Problem & p):support(p) {}};
Batch::Batch()=default;
Batch::~Batch()=default;
void Batch::synchronize(const Problem & problem,std::uint64_t revision,
  const std::string & coordinates,Clock::time_point deadline)
{
  try {
    if(has_revision_ && revision<=revision_)
    {throw std::invalid_argument("INVALID_REVISION_OR_COORDINATES");}
    // 新版本一旦进入同步即消耗，失败后只能以更高版本恢复。
    revision_=revision;has_revision_=true;
    if(coordinates.empty() || coordinates.size()>4096) {throw std::invalid_argument("INVALID_COORDINATES");}
    validate_problem(problem);within(deadline);
    if(coordinates!=coordinates_ || problem.columns!=problem_.columns) {guess_.clear();}
    problem_=problem;coordinates_=coordinates;prepared_=std::make_unique<PreparedState>(problem_);within(deadline);ready_=true;
  }catch(...) {ready_=false;prepared_.reset();throw;}
}
Result Batch::solve(const std::vector<Query> & queries,bool require_phase,
  std::uint64_t revision,Clock::time_point deadline)
{
  const auto started=Clock::now();Result out;out.revision=revision;
  try {
    need(ready_ && revision==revision_,"STALE_OR_INVALID_REVISION");within(deadline);validate_problem(problem_);
    need(queries.size()<=20 && (require_phase || !queries.empty()),"BATCH_SIZE");
    // 只按公开future/d0/sign分组；不从结果、活跃行或历史owner选择锚点。
    std::vector<std::vector<int>> groups;
    for(std::size_t k=0;k<queries.size();++k) {
      const auto & q=queries[k];need(q.q.size()==static_cast<std::size_t>(problem_.columns) && finite(q.q) &&
        (q.sign==1 || q.sign==-1) && q.derivative>=0 && q.derivative<=2 && std::isfinite(q.tau) &&
        (q.future?(q.derivative==0 && q.tau>0.):q.tau==0.),"INVALID_DIRECTION_OR_CONTEXT");
      bool joined=false;
      if(q.future) {for(auto & group:groups) {
        const auto & first=queries[group[0]];if(first.future && first.sign==q.sign) {
          need(q.tau>queries[group.back()].tau,"UNORDERED_FUTURE");group.push_back(k);joined=true;break;
        }
      }}
      if(!joined) {groups.push_back({static_cast<int>(k)});}
    }
    std::vector<std::vector<double>> anchors;
    for(const auto & group:groups) {const int id=group[group.size()/2];out.anchor_query_ids.push_back(id);anchors.push_back(queries[id].q);}
    need(static_cast<bool>(prepared_),"MISSING_PREPARATION");const Prepared & p=prepared_->support;
    WitnessBank bank(problem_);if(guess_.empty()) {guess_.assign(problem_.columns,0.);}bank.offer(guess_,deadline);
    std::vector<Lane> final;const auto found=run(problem_,p,anchors,deadline,nullptr,bank,&final);
    out.supports.resize(queries.size());
    for(std::size_t k=0;k<groups.size();++k) {
      const int id=out.anchor_query_ids[k];out.supports[id]=found[k];out.supports[id].anchor_query_id=id;
      out.nonzero_anchors+=!std::all_of(anchors[k].begin(),anchors[k].end(),[](double v) {return v==0.;});
      out.anchor_factorizations+=final[k].factorizations;
      for(int member:groups[k]) {out.supports[member].anchor_query_id=id;if(member!=id) {out.supports[member].reason="ANCHOR_UNQUALIFIED";}}
    }
    if(require_phase && bank.size()) {out.phase.state=1;out.phase.point=bank.center();out.phase.method="WITNESS_POOL";}
    if(bank.size()) {guess_=bank.center();}
    // 锚点失败不补原逐q求解；其原始结果保留，其余义务显式失效。
    need(std::all_of(found.begin(),found.end(),[](const Support & s) {return s.valid;}),"ANCHOR_FAILURE");
    for(std::size_t k=0;k<groups.size();++k) {
      const int anchor=out.anchor_query_ids[k];if(groups[k].size()==1) {continue;}
      ++out.lift_factorizations;DualLift lift(p.g,final[k].s,final[k].w,deadline);
      for(int member:groups[k]) {
        if(member==anchor) {continue;}within(deadline);++out.transfer_attempts;
        out.supports[member].transferred=true;out.supports[member].point=found[k].point;
        out.supports[member].reason="TRANSFER_EXCEPTION_OR_DEADLINE";
        const auto & q=queries[member].q;
        if(std::all_of(q.begin(),q.end(),[](double v) {return v==0.;})) {
          auto & zero=out.supports[member];zero.valid=true;zero.reason="ZERO_DIRECTION";zero.weights.assign(p.g.rows(),0.);continue;
        }
        V target=Eigen::Map<const V>(q.data(),q.size());
        const V w=lift.weights(target,deadline);Support support;support.transferred=true;support.anchor_query_id=anchor;
        support.point=found[k].point;support.iterations=0;support.reason="TRANSFER_NEGATIVE_OR_NONFINITE";
        support.weights=vector((w.array()*p.rho.array()).matrix(),w.size());
        support.numeric_gate=numeric_point(problem_,support.point);
        if(w.allFinite() && (w.array()>=0.).all()) {
          try {support=certify(problem_,p,final[k].x,w,q,0,bank,deadline,true);}
          catch(const std::exception & e) {support.reason=e.what();}
          support.transferred=true;support.anchor_query_id=anchor;
        }
        out.supports[member]=std::move(support);
      }
    }
    if(require_phase && !out.phase.state) {
      Prepared pp(problem_,true);Phase phase;
      run(problem_,pp,{std::vector<double>(problem_.columns)},deadline,&phase,bank);out.phase=std::move(phase);if(out.phase.state==1) {guess_=out.phase.point;}
    }
    need(std::all_of(out.supports.begin(),out.supports.end(),[](const Support & s) {return s.valid;}),"SUPPORT_FAILURE");
    need(!require_phase || out.phase.state==1,out.phase.state==-1?"PHASE_EMPTY":"PHASE_UNKNOWN");within(deadline);
    out.valid=true;out.reason="CERTIFIED";
  }catch(const std::exception & e) {out.reason=e.what();ready_=false;}
  out.elapsed_s=std::chrono::duration<double>(Clock::now()-started).count();return out;
}
}
