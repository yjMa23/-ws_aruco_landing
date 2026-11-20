// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "backend.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <stdexcept>
namespace aruco_precision_landing_cpp::demand_witness_offline
{
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::runtime_error(why);}}
void within(Clock::time_point t) {need(Clock::now()<t,"DEADLINE");}
/**
 * @brief 从同一原P的严格POINT沿当前q取一次保守半步，只返回待原门重证的候选。
 * @param p 原完整约束；另检查每维unitbox。@param q 当前原系数目标方向。
 * @param point 当前已证POINT，位于原归一化系数空间。@param deadline 含全行扫描的原期限。
 * @return 有限正步且舍入后改变时返回binary64候选；无步长或算术溢出返回空。
 * @throws 原deadline、舍入环境及其它异常沿原事务传播；不调用LP、不改bank或P。
 */
std::vector<double> point_ray(const Problem & p,const std::vector<double> & q,
  const std::vector<double> & point,Clock::time_point deadline)
{
  using I=Interval;within(deadline);square_root_joint_support_offline::validate_problem(p);
  if(std::all_of(q.begin(),q.end(),[](double x) {return x==0.;})) {return {};}
  double step=std::numeric_limits<double>::max();
  const auto limit=[&](double slack_lo,double slope_hi) {
      if(slope_hi>0.) {
        // 已证非负slack与区间相交；单次向下除法允许正溢出变为安全DBL_MAX限制。
        const double bound=joint_strip_offline::down(std::max(0.,slack_lo)/slope_hi);
        step=std::min(step,std::max(0.,bound));
      }
    };
  try {
    for(std::size_t r=0;r<p.b.size();++r) {
      if(r%32==0) {within(deadline);}I value,direction;
      for(int k=0;k<p.columns;++k) {const double a=p.a[r*p.columns+k];value=value+I(a)*I(point[k]);
        // 数学上为零的方向项不引入人为正subnormal斜率；其它项仍逐步向外。
        if(a!=0.&&q[k]!=0.) {direction=direction+I(a)*I(q[k]);}}
      limit((I(p.b[r])-value).lo,direction.hi);
    }
    for(int k=0;k<p.columns;++k) {for(double sign:{1.,-1.}) {
      limit((I(1.)-I(sign)*I(point[k])).lo,sign*q[k]);}}
  }catch(const std::runtime_error & error) {
    if(std::string(error.what())!="unbounded interval") {throw;}
    within(deadline);square_root_joint_support_offline::validate_problem(p);return {};
  }
  within(deadline);const double half=std::max(0.,joint_strip_offline::down(step*.5));
  if(!std::isfinite(half)||half<=0.) {return {};}
  std::vector<double> result(point.size());for(std::size_t k=0;k<point.size();++k) {
    result[k]=point[k]+half*q[k];if(!std::isfinite(result[k])) {return {};}}
  return result==point?std::vector<double>{}:result;
}
}
struct Backend::State
{
  std::unique_ptr<query_slot_offline::Support> support;square_root_joint_support_offline::WitnessBank bank;
  std::unique_ptr<square_root_joint_support_offline::WitnessBank> recovery;bool phase_attempted{false};double upper{};
  std::vector<double> q;std::vector<std::vector<double>> proposals;
  State(const Problem & p,bool cold):support(cold?std::make_unique<query_slot_offline::Support>(p):nullptr),bank(p) {}
};
Backend::Backend(const std::vector<Model> & models,ExistingQuery existing,std::shared_ptr<const std::vector<Model>> owned_models)
:models_(owned_models?std::vector<Model>{}:models),owned_models_(std::move(owned_models)),states_(models.size()),existing_(std::move(existing))
{if(owned_models_&&(owned_models_.get()!=&models||owned_models_.use_count()==0)) {throw std::invalid_argument("OWNED_CURRENT_MODEL_IDENTITY");}}
Backend::~Backend()=default;
Upper Backend::upper(int leaf,const std::vector<double> & q,Clock::time_point deadline)
{
  const auto start=Clock::now();Upper out;
  try {
    need(valid_,"BACKEND_INVALID");within(deadline);need(leaf>=0&&leaf<static_cast<int>(states_.size()),"LEAF");
    const auto & p=(owned_models_?*owned_models_:models_)[leaf].problem;if(!states_[leaf]) {states_[leaf]=std::make_unique<State>(p,!existing_);}auto & s=*states_[leaf];
    if(existing_) {auto live=existing_(leaf,q);out.raw=std::move(live.raw);out.numeric=std::move(live.numeric);out.initial_rows=live.initial_rows;out.physical_rows=live.physical_rows;
      need(out.initial_rows<=out.physical_rows&&out.physical_rows+2*p.columns==p.b.size(),"EXISTING_ROW_IDENTITY");}
    else {out.raw=s.support->support(0,q);out.numeric=s.support->numeric_point(0);out.initial_rows=out.physical_rows=p.b.size();}
    need(!out.raw.fallback.backend_attempted||out.raw.fallback.backend.valid,"ORIGINAL_BACKEND_FAILURE");
    const auto & c=out.raw.certificate;out.oracle.weights.assign(p.b.size()+2*p.columns,0.);
    for(int k=0;k<c.size;++k) {need(c.rows[k]>=0&&static_cast<std::size_t>(c.rows[k])<out.oracle.weights.size(),"ORIGINAL_CERTIFICATE_ROW");out.oracle.weights[c.rows[k]]=c.weights[k];}
    if(out.raw.fallback.backend_attempted&&out.raw.fallback.backend.certified_bound<c.bound) {
      // 继承原HPIPM非负残差证书公式；原始dual（含负值）另存，紧致性仍独立硬验。
      out.full_backend_certificate=true;std::fill(out.oracle.weights.begin(),out.oracle.weights.end(),0.);
      need(out.raw.fallback.backend.dual.size()==out.physical_rows,"ORIGINAL_DUAL_SHAPE");
      for(std::size_t k=0;k<out.physical_rows;++k) {const auto row=existing_&&k>=out.initial_rows?k+2*p.columns:k;out.oracle.weights[row]=std::max(0.,out.raw.fallback.backend.dual[k]);}
    }
    if(!square_root_joint_support_offline::numeric_point(p,out.numeric)) {out.numeric=out.raw.fallback.primal;}
    if(!square_root_joint_support_offline::numeric_point(p,out.numeric)) {out.numeric=out.raw.fallback.backend.primal;}
    if(!square_root_joint_support_offline::numeric_point(p,out.numeric)) {out.numeric.clear();}
    s.q=q;s.upper=out.raw.upper;s.proposals={out.numeric,out.raw.fallback.primal};
    if(out.raw.fallback.backend_attempted) {s.proposals.push_back(out.raw.fallback.backend.primal);}
    within(deadline);out.oracle.admitted=true;out.reason="CURRENT_NONNEGATIVE_UPPER";
  }catch(const std::exception & e) {out.reason=e.what();valid_=false;}
  out.total_s=std::chrono::duration<double>(Clock::now()-start).count();return out;
}
Lower Backend::lower(int leaf,const std::vector<double> & q,Clock::time_point deadline)
{
  const auto start=Clock::now();Lower out;
  try {
    need(valid_,"BACKEND_INVALID");within(deadline);need(leaf>=0&&leaf<static_cast<int>(states_.size())&&states_[leaf]&&states_[leaf]->q==q,"CURRENT_DISCOVERY_REQUIRED");
    auto & s=*states_[leaf];const auto & p=(owned_models_?*owned_models_:models_)[leaf].problem;
    std::vector<const std::vector<double> *> candidates,unproved;const std::vector<double> * selected=nullptr;double best=0.;
    for(const auto & raw:s.proposals) {
      within(deadline);if(!square_root_joint_support_offline::numeric_point(p,raw) ||
        std::any_of(candidates.begin(),candidates.end(),[&](const auto * x) {return *x==raw;})) {continue;}
      candidates.push_back(&raw);
      if(square_root_joint_support_offline::strict_point(p,raw,deadline)) {
        Interval score;for(std::size_t k=0;k<q.size();++k) {score=score+Interval(q[k])*Interval(raw[k]);}
        if(!selected || score.lo>best) {selected=&raw;best=score.lo;}
      }else {unproved.push_back(&raw);}
    }
    // 每请求只保留一个最强严格原点，避免多提案耗尽原21点容量；上界发现不付此成本。
    if(selected) {need(s.bank.offer(*selected,deadline),"STRICT_SELECTED_POINT");}
    auto phase=[&]() {
      out.phase_called=true;s.phase_attempted=true;out.phase=native_support_offline::solve(p,{},true);
      need(out.phase.valid&&out.phase.primal.size()==static_cast<std::size_t>(p.columns+1),"ORIGINAL_PHASE_FAILURE");
      std::vector<double> point(out.phase.primal.begin(),out.phase.primal.begin()+p.columns);
      s.recovery=std::make_unique<square_root_joint_support_offline::WitnessBank>(p);need(s.recovery->offer(point,deadline),"STRICT_PHASE_POINT");
      if(s.bank.size()==0) {need(s.bank.offer(point,deadline),"STRICT_PHASE_POINT");}
    };
    if(s.bank.size()==0) {phase();}
    // 名义目标最大者经MIX后可能更差；只比较原严格认证后的下端，相等保持原顺序。
    if(candidates.empty()) {candidates.push_back(&s.bank.center());}
    auto consider=[&](const square_root_joint_support_offline::WitnessBank & bank) {
      for(const auto * raw:candidates) {
        const auto witness=bank.bound(q,*raw,deadline);need(witness.valid&&witness.numeric_gate,"STRICT_CURRENT_LOWER");
        if(!out.witness.valid || witness.value.lo>out.witness.value.lo) {out.witness=witness;out.bound_raw=*raw;}
      }
    };
    consider(s.bank);if(s.recovery) {consider(*s.recovery);}
    const double gate=1e-9*std::max(1.,std::abs(out.witness.value.lo));bool potential=false;
    for(const auto * raw:unproved) {
      Interval score;for(std::size_t k=0;k<q.size();++k) {score=score+Interval(q[k])*Interval((*raw)[k]);}
      potential|=score.hi-out.witness.value.lo>gate;
    }
    // 严格可行参考点也可能贴边；仅有未证候选的明显收益时，每个原P付一次phase刷新。
    if(!s.phase_attempted&&s.upper-out.witness.value.lo>gate&&potential) {phase();consider(*s.recovery);}
    if(out.witness.kind=="POINT"&&s.upper-out.witness.value.lo>1e-9*std::max(1.,std::abs(out.witness.value.lo))) {
      const auto candidate=point_ray(p,q,out.witness.point,deadline);
      try {
        if(!candidate.empty()&&square_root_joint_support_offline::numeric_point(p,candidate)&&
          square_root_joint_support_offline::strict_point(p,candidate,deadline)) {
          const auto improved=s.bank.bound(q,candidate,deadline);
          if(improved.valid&&improved.numeric_gate&&improved.value.lo>out.witness.value.lo) {
            out.witness=improved;out.bound_raw=candidate;
          }
        }
      }catch(const std::runtime_error & error) {
        // 新候选的目标点积也可能中间溢出；原有效POINT保留，原事务错误仍传播。
        if(std::string(error.what())!="unbounded interval") {throw;}
        within(deadline);square_root_joint_support_offline::validate_problem(p);
      }
    }
    for(int k=0;k<p.columns;++k) {Interval value(out.witness.point[k]);
      if(out.witness.kind=="MIX") {value=(Interval(1.)-Interval(out.witness.tau))*value+Interval(out.witness.tau)*Interval(out.witness.center[k]);}out.point.push_back(value);}
    within(deadline);out.admitted=true;out.reason="STRICT_CURRENT_LOWER";
  }catch(const std::exception & e) {out.reason=e.what();valid_=false;}
  out.total_s=std::chrono::duration<double>(Clock::now()-start).count();return out;
}
}
