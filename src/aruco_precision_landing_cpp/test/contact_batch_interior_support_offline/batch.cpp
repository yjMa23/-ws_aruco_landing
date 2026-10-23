// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "batch.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cfenv>
#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp::batch_interior_support_offline
{
namespace
{
using V=Eigen::VectorXd;
using M=Eigen::MatrixXd;
using I=Interval;
void need(bool ok,const char * reason) {if(!ok) {throw std::runtime_error(reason);}}
void within(Clock::time_point deadline) {need(Clock::now()<deadline,"DEADLINE");}
bool finite(const std::vector<double> & values)
{return std::all_of(values.begin(),values.end(),[](double v) {return std::isfinite(v);});}
void validate(const Problem & p)
{
  if((p.columns!=2 && p.columns!=7) || p.b.size()>2048 ||
    p.a.size()!=p.b.size()*static_cast<std::size_t>(p.columns) || !finite(p.a) || !finite(p.b))
  {throw std::invalid_argument("INVALID_PROBLEM");}
  need(std::fegetround()==FE_TONEAREST,"NEAREST_ROUNDING_REQUIRED");
}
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
bool strict_point(const Problem & p,const std::vector<double> & point,Clock::time_point deadline)
{
  if(point.size()!=static_cast<std::size_t>(p.columns) || !finite(point)) {return false;}
  for(double v:point) {if(std::abs(v)>1.) {return false;}}
  for(std::size_t r=0;r<p.b.size();++r) {
    if(r%32==0) {within(deadline);}I dot(0.);
    for(int j=0;j<p.columns;++j) {dot=dot+I(p.a[r*p.columns+j])*I(point[j]);}
    if((dot-I(p.b[r])).hi>0.) {return false;}
  }return true;
}
bool numeric_point(const Problem & p,const std::vector<double> & point)
{
  if(point.size()!=static_cast<std::size_t>(p.columns) || !finite(point)) {return false;}
  for(double v:point) {if(std::abs(v)>1.+1e-9) {return false;}}
  for(std::size_t r=0;r<p.b.size();++r) {
    double dot=-p.b[r];for(int j=0;j<p.columns;++j) {dot+=p.a[r*p.columns+j]*point[j];}
    if(!std::isfinite(dot) || dot>1e-9) {return false;}
  }return true;
}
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
  const std::vector<double> & q,int iterations,Clock::time_point deadline)
{
  Support out;out.iterations=iterations;out.point=vector(x,problem.columns);
  out.weights.resize(w.size());for(int r=0;r<w.size();++r) {out.weights[r]=w[r]*p.rho[r];}
  need(finite(out.weights) && std::all_of(out.weights.begin(),out.weights.end(),[](double v) {return v>0.;}),"WEIGHT_CONVERSION");
  auto bounds=sums(p,out.weights,problem.columns,deadline);out.rhs=bounds.rhs;out.columns=bounds.columns;out.upper=out.rhs;
  for(int j=0;j<problem.columns;++j) {
    out.upper=out.upper+I((I(q[j])-out.columns[j]).magnitude());out.lower=out.lower+I(q[j])*I(out.point[j]);
  }
  out.valid=numeric_point(problem,out.point) && strict_point(problem,out.point,deadline) &&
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
  explicit Lane(const Prepared & p,const V & objective):x(V::Zero(p.g.cols())),s(p.h.cwiseAbs().array()+1.),
    w(V::Ones(p.g.rows())),c(objective) {}
};
double step(const V & value,const V & direction)
{
  double alpha=1.;for(int i=0;i<value.size();++i) {if(direction[i]<0.) {alpha=std::min(alpha,-value[i]/direction[i]);}}
  return alpha;
}
struct Direction {V x,s,w;};
Direction direction(const Prepared & p,const Lane & lane,const V & rp,const V & rd,
  const V & rc,const Eigen::LLT<M> & factor)
{
  // 消去slack/dual后解小维Newton系统；符号来自原始不等式KKT残差。
  Direction d;const V rhs=-rd+p.g.transpose()*(rc.array()/lane.s.array()-lane.w.array()/lane.s.array()*rp.array()).matrix();
  d.x=factor.solve(rhs);d.s=-rp-p.g*d.x;d.w=(-rc.array()-lane.w.array()*d.s.array())/lane.s.array();
  need(d.x.allFinite() && d.s.allFinite() && d.w.allFinite(),"NEWTON_NONFINITE");return d;
}
std::vector<Support> run(const Problem & problem,const Prepared & p,const std::vector<std::vector<double>> & queries,
  Clock::time_point deadline,Phase * phase)
{
  const int n=p.g.cols();std::vector<Lane> lanes;std::vector<Support> out(queries.size());
  for(std::size_t k=0;k<queries.size();++k) {
    V c=V::Zero(n);for(int j=0;j<problem.columns;++j) {c[j]=-queries[k][j];}if(phase) {c[n-1]=1.;}
    lanes.emplace_back(p,c);
    if(!phase && std::all_of(queries[k].begin(),queries[k].end(),[](double v) {return v==0.;})) {
      out[k].valid=true;out[k].reason="ZERO_DIRECTION";out[k].weights.assign(p.g.rows(),0.);lanes[k].done=true;
    }
  }
  for(int iteration=0;iteration<=60;++iteration) {
    within(deadline);bool complete=true;
    for(std::size_t k=0;k<lanes.size();++k) {
      auto & lane=lanes[k];if(lane.done) {continue;}complete=false;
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
        out[k]=certify(problem,p,lane.x,lane.w,queries[k],iteration,deadline);
        if(out[k].valid) {lane.done=true;continue;}
      }
      if(iteration==60) {
        out[k].iterations=iteration;out[k].reason="ITERATION_BUDGET";out[k].point=vector(lane.x,problem.columns);
        out[k].weights=vector((lane.w.array()*p.rho.array()).matrix(),lane.w.size());
        if(phase) {*phase=phase_certificate(problem,p,lane.x,lane.w,iteration,deadline);phase->method="PHASE_ITERATION_BUDGET";}
        continue;
      }
      const V diagonal=lane.w.array()/lane.s.array();
      // 每q只复用本迭代的因子供两rhs；其他方向或版本的权重比不同，不共享因子。
      const M h=p.g.transpose()*diagonal.asDiagonal()*p.g;
      Eigen::LLT<M> factor(h);need(factor.info()==Eigen::Success,"LLT_FAILURE");
      const V product=lane.s.array()*lane.w.array();const auto affine=direction(p,lane,rp,rd,product,factor);
      const double ap=step(lane.s,affine.s),ad=step(lane.w,affine.w);
      const double ma=(lane.s+ap*affine.s).dot(lane.w+ad*affine.w)/p.g.rows();
      need(std::isfinite(ma) && ma>=0.,"AFFINE_MU");const double sigma=std::min(1.,std::pow(ma/mu,3));
      const V rc=(product.array()+affine.s.array()*affine.w.array()-sigma*mu).matrix();
      const auto correct=direction(p,lane,rp,rd,rc,factor);
      // 分别限制primal/dual步长以维持正值，不用事后裁剪负乘子掩盖失效。
      const double alpha_p=.995*step(lane.s,correct.s),alpha_d=.995*step(lane.w,correct.w);
      lane.x+=alpha_p*correct.x;lane.s+=alpha_p*correct.s;lane.w+=alpha_d*correct.w;
    }
    if(complete) {break;}
  }
  return out;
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
    validate(problem);within(deadline);
    if(coordinates!=coordinates_ || problem.columns!=problem_.columns) {guess_.clear();}
    problem_=problem;coordinates_=coordinates;prepared_=std::make_unique<PreparedState>(problem_);within(deadline);ready_=true;
  }catch(...) {ready_=false;prepared_.reset();throw;}
}
Result Batch::solve(const std::vector<std::vector<double>> & queries,bool require_phase,
  std::uint64_t revision,Clock::time_point deadline)
{
  const auto started=Clock::now();Result out;out.revision=revision;
  try {
    need(ready_ && revision==revision_,"STALE_OR_INVALID_REVISION");within(deadline);validate(problem_);
    need(queries.size()<=20 && (require_phase || !queries.empty()),"BATCH_SIZE");
    for(const auto & q:queries) {need(q.size()==static_cast<std::size_t>(problem_.columns) && finite(q),"INVALID_DIRECTION");}
    need(static_cast<bool>(prepared_),"MISSING_PREPARATION");const Prepared & p=prepared_->support;within(deadline);
    if(require_phase) {
      if(guess_.empty()) {guess_.assign(problem_.columns,0.);}
      if(strict_point(problem_,guess_,deadline)) {out.phase.state=1;out.phase.point=guess_;out.phase.method="CURRENT_FULL_POINT";}
    }
    out.supports=run(problem_,p,queries,deadline,nullptr);
    for(std::size_t k=0;k<out.supports.size();++k) {
      const auto & s=out.supports[k];
      if(s.valid && !s.point.empty()) {
        guess_=s.point;
        if(require_phase && !out.phase.state) {out.phase.state=1;out.phase.point=s.point;out.phase.method="SUPPORT_POINT";out.phase.support_index=k;}
      }
    }
    if(require_phase && !out.phase.state) {
      Prepared pp(problem_,true);Phase phase;
      run(problem_,pp,{std::vector<double>(problem_.columns)},deadline,&phase);out.phase=std::move(phase);
    }
    need(std::all_of(out.supports.begin(),out.supports.end(),[](const Support & s) {return s.valid;}),"SUPPORT_FAILURE");
    need(!require_phase || out.phase.state==1,out.phase.state==-1?"PHASE_EMPTY":"PHASE_UNKNOWN");within(deadline);
    out.valid=true;out.reason="CERTIFIED";
  }catch(const std::exception & e) {out.reason=e.what();ready_=false;}
  out.elapsed_s=std::chrono::duration<double>(Clock::now()-started).count();return out;
}
}
