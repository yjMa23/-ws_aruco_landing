// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "backend.hpp"
#include <algorithm>
#include <stdexcept>
namespace aruco_precision_landing_cpp::demand_witness_offline
{
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::runtime_error(why);}}
void within(Clock::time_point t) {need(Clock::now()<t,"DEADLINE");}
}
struct Backend::State
{
  std::unique_ptr<query_slot_offline::Support> support;square_root_joint_support_offline::WitnessBank bank;
  std::vector<double> q,numeric;
  State(const Problem & p,bool cold):support(cold?std::make_unique<query_slot_offline::Support>(p):nullptr),bank(p) {}
};
Backend::Backend(const std::vector<Model> & models,ExistingQuery existing):models_(models),states_(models.size()),existing_(std::move(existing)) {}
Backend::~Backend()=default;
Upper Backend::upper(int leaf,const std::vector<double> & q,Clock::time_point deadline)
{
  const auto start=Clock::now();Upper out;
  try {
    need(valid_,"BACKEND_INVALID");within(deadline);need(leaf>=0&&leaf<static_cast<int>(models_.size()),"LEAF");
    const auto & p=models_[leaf].problem;if(!states_[leaf]) {states_[leaf]=std::make_unique<State>(p,!existing_);}auto & s=*states_[leaf];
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
    s.q=q;s.numeric=out.numeric;within(deadline);out.oracle.admitted=true;out.reason="CURRENT_NONNEGATIVE_UPPER";
  }catch(const std::exception & e) {out.reason=e.what();valid_=false;}
  out.total_s=std::chrono::duration<double>(Clock::now()-start).count();return out;
}
Lower Backend::lower(int leaf,const std::vector<double> & q,Clock::time_point deadline)
{
  const auto start=Clock::now();Lower out;
  try {
    need(valid_,"BACKEND_INVALID");within(deadline);need(leaf>=0&&leaf<static_cast<int>(states_.size())&&states_[leaf]&&states_[leaf]->q==q,"CURRENT_DISCOVERY_REQUIRED");
    auto & s=*states_[leaf];const auto & p=models_[leaf].problem;out.bound_raw=s.numeric;
    if(!out.bound_raw.empty()) {s.bank.offer(out.bound_raw,deadline);}
    if(s.bank.size()==0) {
      out.phase_called=true;out.phase=native_support_offline::solve(p,{},true);
      need(out.phase.valid&&out.phase.primal.size()==static_cast<std::size_t>(p.columns+1),"ORIGINAL_PHASE_FAILURE");
      std::vector<double> point(out.phase.primal.begin(),out.phase.primal.begin()+p.columns);need(s.bank.offer(point,deadline),"STRICT_PHASE_POINT");
    }
    // 数值支持点缺失时明确使用本次已证明phase点；不能将原支持点门改标通过。
    if(out.bound_raw.empty()) {out.bound_raw=s.bank.center();}
    out.witness=s.bank.bound(q,out.bound_raw,deadline);need(out.witness.valid&&out.witness.numeric_gate,"STRICT_CURRENT_LOWER");
    for(int k=0;k<p.columns;++k) {Interval value(out.witness.point[k]);
      if(out.witness.kind=="MIX") {value=(Interval(1.)-Interval(out.witness.tau))*value+Interval(out.witness.tau)*Interval(out.witness.center[k]);}out.point.push_back(value);}
    within(deadline);out.admitted=true;out.reason="STRICT_CURRENT_LOWER";
  }catch(const std::exception & e) {out.reason=e.what();valid_=false;}
  out.total_s=std::chrono::duration<double>(Clock::now()-start).count();return out;
}
}
