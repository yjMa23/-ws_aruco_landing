// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "transaction.hpp"
#include <lp_lib.h>
#include <algorithm>
#include <cfenv>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace aruco_precision_landing_cpp::persistent_dual_lp_offline
{
namespace
{
static_assert(std::is_same_v<REAL,double> && std::is_same_v<COUNTER,long long> && sizeof(MYBOOL)==1);
using I=Interval;
double seconds(Clock::time_point begin) {return std::chrono::duration<double>(Clock::now()-begin).count();}
void need(bool ok,const char * reason) {if(!ok) {throw std::runtime_error(reason);}}
bool finite(const std::vector<double> & x)
{return std::all_of(x.begin(),x.end(),[](double v) {return std::isfinite(v);});}
bool same_bits(const std::vector<double> & a,const std::vector<double> & b,std::size_t size)
{return size==0 || std::memcmp(a.data(),b.data(),size*sizeof(double))==0;}
void validate(const Problem & p)
{
  if((p.columns!=2 && p.columns!=7) || p.b.size()>2048 ||
    p.a.size()!=p.b.size()*static_cast<std::size_t>(p.columns) || !finite(p.a) || !finite(p.b))
  {throw std::invalid_argument("INVALID_PROBLEM");}
  if(std::fegetround()!=FE_TONEAREST) {throw std::invalid_argument("NEAREST_ROUNDING_REQUIRED");}
}
void within(Clock::time_point deadline) {need(Clock::now()<deadline,"DEADLINE");}

// getter恒等式绑定原metadata默认profile；只有quiet和显式presolve NONE有设置。
void profile(lprec * lp,bool quiet)
{
  need(get_simplextype(lp)==6 && get_scaling(lp)==196 && get_scalelimit(lp)==5 &&
    get_epsb(lp)==1e-10 && get_epsd(lp)==1e-9 && get_epsel(lp)==1e-12 &&
    get_epsint(lp)==1e-7 && get_epsperturb(lp)==1e-5 && get_epspivot(lp)==2e-7 &&
    get_presolve(lp)==0 && get_presolveloops(lp)==2147483647 && get_pivoting(lp)==34 &&
    get_anti_degen(lp)==5 && get_maxpivot(lp)==250 && get_timeout(lp)==0 &&
    get_improve(lp)==6 && get_basiscrash(lp)==0 && get_verbose(lp)==(quiet?0:4) &&
    get_print_sol(lp)==0 && get_infinite(lp)==1e30 && get_obj_bound(lp)==1e30 &&
    get_negrange(lp)==-1000000 && get_break_numeric_accuracy(lp)==5e-7 &&
    get_break_at_value(lp)==-1e30 && get_solutionlimit(lp)==1 && get_bb_rule(lp)==17445 &&
    get_bb_floorfirst(lp)==2 && get_bb_depthlimit(lp)==-50 && !get_bounds_tighter(lp) &&
    !is_maxim(lp) && is_obj_in_basis(lp) && !is_break_at_first(lp) && !is_debug(lp) &&
    !is_trace(lp) && !is_lag_trace(lp) && !is_add_rowmode(lp) && is_nativeBFP(lp) &&
    !is_nativeXLI(lp) && get_multiprice(lp,FALSE)==0 && get_multiprice(lp,TRUE)==0 &&
    get_mip_gap(lp,FALSE)==1e-11 && get_mip_gap(lp,TRUE)==1e-11,"PROFILE_CHANGED");
}
bool strict_weights(const std::vector<double> & w,std::size_t expected)
{return w.size()==expected && finite(w) && std::all_of(w.begin(),w.end(),[](double v) {return v>=0.;});}
bool numeric_feasible(const Problem & p,const std::vector<double> & point)
{
  if(point.size()!=static_cast<std::size_t>(p.columns) || !finite(point)) {return false;}
  for(double v:point) {if(std::abs(v)-1.>1e-9) {return false;}}
  for(std::size_t r=0;r<p.b.size();++r) {
    double v=-p.b[r];for(int j=0;j<p.columns;++j) {v+=p.a[r*p.columns+j]*point[j];}
    if(!std::isfinite(v) || v>1e-9) {return false;}
  }return true;
}
bool strict_point(const Problem & p,const std::vector<double> & point)
{
  if(point.size()<static_cast<std::size_t>(p.columns) || !finite(point)) {return false;}
  for(int j=0;j<p.columns;++j) {if(std::abs(point[j])>1.) {return false;}}
  for(std::size_t r=0;r<p.b.size();++r) {
    I dot(0.);for(int j=0;j<p.columns;++j) {dot=dot+I(p.a[r*p.columns+j])*I(point[j]);}
    if((dot-I(p.b[r])).hi>0.) {return false;}
  }return true;
}
Certificate certify(const Problem & p,const std::vector<double> & w,
  const std::vector<double> & point,const std::vector<double> & q,bool phase)
{
  const std::size_t m=p.b.size();const int n=p.columns;
  need(strict_weights(w,m+2*n),"RAW_WEIGHTS");
  Certificate out;out.columns.assign(n,I(0.));
  for(std::size_t r=0;r<w.size();++r) {
    if(w[r]==0.) {continue;}
    out.rhs=out.rhs+I(w[r])*I(r<m?p.b[r]:1.);
    for(int j=0;j<n;++j) {
      const double a=r<m?p.a[r*n+j]:((r-m)/2==static_cast<std::size_t>(j)?((r-m)%2?-1.:1.):0.);
      out.columns[j]=out.columns[j]+I(w[r])*I(a);
    }
  }
  if(!phase) {
    out.upper=out.rhs;for(int j=0;j<n;++j) {out.upper=out.upper+I((I(q[j])-out.columns[j]).magnitude());}
  } else {
    for(std::size_t r=0;r<m;++r) {out.physical_sum=out.physical_sum+I(w[r]);}
    if(out.physical_sum.lo>0.) {
      I lower=-out.rhs;for(I c:out.columns) {lower=lower-I(c.magnitude());}
      out.phase_lower=lower/out.physical_sum;out.has_phase_lower=true;
    }
    out.state=strict_point(p,point)?1:(out.has_phase_lower && out.phase_lower.lo>1e-10?-1:0);
  }return out;
}
struct Abort
{
  Clock::time_point deadline;
  bool budget{false},late{false},error{false};
};
int __WINAPI abort_callback(lprec * lp,void * data) noexcept
{
  auto & c=*static_cast<Abort *>(data);
  try {c.budget=c.budget || get_total_iter(lp)>=100;c.late=c.late || Clock::now()>=c.deadline;
    return c.budget || c.late?1:0;
  }catch(...) {c.error=true;return 1;}
}
bool admission(const Result & r,Clock::time_point deadline)
{return r.status==OPTIMAL && r.iterations>=0 && r.iterations<=100 &&
  !r.budget && !r.deadline && !r.callback_error && Clock::now()<deadline;}
}

/** @brief 原生对象只拥有库列身份；所有认证始终读取Transaction持有的原模型。 */
struct Transaction::Model
{
  struct Column {int physical{-1},coordinate{-1},sign{0};};
  std::unique_ptr<lprec,decltype(&delete_lp)> lp{nullptr,delete_lp};
  int n;bool phase;std::size_t rows{0};std::vector<Column> columns;
  Model(const Problem & p,bool phase_mode):lp(make_lp(p.columns+(phase_mode?1:0),0),delete_lp),n(p.columns),phase(phase_mode)
  {
    need(static_cast<bool>(lp),"MAKE_LP");int major=0,minor=0,release=0,build=0;
    lp_solve_version(&major,&minor,&release,&build);
    need(major==5 && minor==5 && release==2 && build==5,"LIBRARY_VERSION");profile(lp.get(),false);
    set_presolve(lp.get(),PRESOLVE_NONE,0);set_verbose(lp.get(),NEUTRAL);
    for(int r=1;r<=n+(phase?1:0);++r) {need(set_constr_type(lp.get(),r,EQ),"SET_EQUALITY");}
    for(std::size_t r=0;r<p.b.size();++r) {append(p,{static_cast<int>(r),-1,0});}
    for(int j=0;j<n;++j) {append(p,{-1,j,1});append(p,{-1,j,-1});}
    rows=p.b.size();profile(lp.get(),true);mapping();
  }
  void append(const Problem & p,Column c)
  {
    std::vector<double> col(n+(phase?1:0)+1,0.);
    if(c.physical>=0) {
      col[0]=p.b[c.physical];for(int j=0;j<n;++j) {col[j+1]=p.a[c.physical*n+j];}
      if(phase) {col[n+1]=1.;}
    } else {col[0]=1.;col[c.coordinate+1]=c.sign;}
    need(add_column(lp.get(),col.data()),"ADD_COLUMN");
    const int index=get_Ncolumns(lp.get());
    need(get_lowbo(lp.get(),index)==0. && get_upbo(lp.get(),index)==get_infinite(lp.get()),"COLUMN_BOUNDS");
    columns.push_back(c);
  }
  std::vector<int> mapping() const
  {
    need(get_Nrows(lp.get())==n+(phase?1:0) && get_Ncolumns(lp.get())==static_cast<int>(rows)+2*n &&
      columns.size()==rows+2*n,"NATIVE_SHAPE");
    std::vector<int> out;std::vector<bool> seen(columns.size(),false);
    for(const auto & c:columns) {
      const int k=c.physical>=0?c.physical:static_cast<int>(rows)+2*c.coordinate+(c.sign<0?1:0);
      need(k>=0 && k<static_cast<int>(seen.size()) && !seen[k],"COLUMN_MAPPING");seen[k]=true;out.push_back(k);
    }return out;
  }
  void update(const Problem & p)
  {
    for(std::size_t r=rows;r<p.b.size();++r) {append(p,{static_cast<int>(r),-1,0});}
    rows=p.b.size();std::vector<double> costs(columns.size()+1,0.);
    for(std::size_t c=0;c<columns.size();++c) {costs[c+1]=columns[c].physical<0?1.:p.b[columns[c].physical];}
    need(set_obj_fn(lp.get(),costs.data()),"SET_OBJECTIVE");mapping();profile(lp.get(),true);
  }
};

Transaction::Transaction()=default;
Transaction::~Transaction()=default;
void Transaction::invalidate() noexcept {ready_=false;support_.reset();phase_.reset();}
Update Transaction::synchronize(const Problem & p,std::uint64_t revision,
  const std::string & coordinates,Clock::time_point deadline)
{
  const auto started=Clock::now();
  try {
    validate(p);if(coordinates.empty() || coordinates.size()>4096 || (has_revision_ && revision<=revision_))
    {throw std::invalid_argument("INVALID_REVISION_OR_COORDINATES");}
    within(deadline);Update out;
    const bool prefix=ready_ && coordinates==coordinates_ && p.columns==problem_.columns &&
      p.b.size()>=problem_.b.size() && same_bits(p.a,problem_.a,problem_.a.size());
    if(!prefix) {invalidate();out.operation="REBUILD";}
    else {
      out.appended_rows=p.b.size()-problem_.b.size();out.operation=out.appended_rows?"APPEND":"SAME_A";
      if(support_) {support_->update(p);}if(phase_) {phase_->update(p);}
    }
    problem_=p;coordinates_=coordinates;revision_=revision;has_revision_=true;within(deadline);
    ready_=true;out.total_s=seconds(started);return out;
  }catch(...) {invalidate();throw;}
}
Result Transaction::support(const std::vector<double> & q,std::uint64_t revision,Clock::time_point deadline)
{return query(q,revision,deadline,false);}
Result Transaction::phase(std::uint64_t revision,Clock::time_point deadline)
{return query({},revision,deadline,true);}
Result Transaction::query(const std::vector<double> & q,std::uint64_t revision,Clock::time_point deadline,bool phase)
{
  const auto started=Clock::now();Result out;out.revision=revision;
  try {
    need(ready_ && revision==revision_,"STALE_OR_INVALID_REVISION");validate(problem_);within(deadline);
    if(!phase) {
      need(q.size()==static_cast<std::size_t>(problem_.columns) && finite(q),"INVALID_DIRECTION");
      if(std::all_of(q.begin(),q.end(),[](double v) {return v==0.;})) {
        out.weights.assign(problem_.b.size()+2*problem_.columns,0.);out.valid=true;out.reason="ZERO_DIRECTION";
        within(deadline);out.total_s=seconds(started);return out;
      }
    }
    auto & owned=phase?phase_:support_;
    if(!owned) {owned=std::make_unique<Model>(problem_,phase);}
    auto & model=*owned;lprec * lp=model.lp.get();const int rows=model.n+(phase?1:0);
    out.library_to_canonical=model.mapping();profile(lp,true);within(deadline);
    for(int r=1;r<=rows;++r) {need(set_rh(lp,r,phase?(r==rows?1.:0.):q[r-1]),"SET_RHS");}
    Abort abort{deadline};put_abortfunc(lp,abort_callback,&abort);
    out.native_called=true;out.status=solve(lp);out.iterations=get_total_iter(lp);
    put_abortfunc(lp,nullptr,nullptr);
    out.budget=abort.budget;out.deadline=abort.late || Clock::now()>=deadline;out.callback_error=abort.error;
    const int count=get_Ncolumns(lp);out.library_weights.assign(count,std::numeric_limits<double>::quiet_NaN());
    std::vector<double> dual(1+rows+count,std::numeric_limits<double>::quiet_NaN());out.basis.assign(1+rows+count,0);
    const bool variables_ok=get_variables(lp,out.library_weights.data());
    const bool dual_ok=get_dual_solution(lp,dual.data());const bool basis_ok=get_basis(lp,out.basis.data(),TRUE);
    if(dual_ok) {out.primal.assign(dual.begin()+1,dual.begin()+1+rows);}
    profile(lp,true);
    need(admission(out,deadline) && variables_ok && dual_ok && basis_ok,"NATIVE_GUARD");
    need(strict_weights(out.library_weights,model.columns.size()) && finite(out.primal),"RAW_WEIGHTS_OR_POINT");
    out.weights.resize(count);
    for(int c=0;c<count;++c) {out.weights[out.library_to_canonical[c]]=out.library_weights[c];}
    // 公开基前rows项的真实非负变量对应原面；slack只保留raw，不伪造面。
    for(int r=1;r<=rows;++r) {
      const int variable=std::abs(out.basis[r]);
      if(variable>rows && variable<=rows+count) {out.basis_rows.push_back(out.library_to_canonical[variable-rows-1]);}
    }
    if(!phase) {need(numeric_feasible(problem_,out.primal),"FULL_NUMERIC_POINT");}
    out.certificate=certify(problem_,out.weights,out.primal,q,phase);within(deadline);
    out.valid=!phase || out.certificate.state!=0;out.reason=out.valid?"CERTIFIED":"PHASE_UNKNOWN";
    if(!out.valid) {invalidate();}
  }catch(const std::exception & e) {
    out.valid=false;out.deadline=out.deadline || Clock::now()>=deadline;out.reason=e.what();invalidate();
  }
  out.total_s=seconds(started);return out;
}
}
