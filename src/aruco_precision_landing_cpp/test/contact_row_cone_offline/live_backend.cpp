// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "live_backend.hpp"
#include <algorithm>
#include <stdexcept>
namespace aruco_precision_landing_cpp::row_cone_offline
{
namespace
{
void need(bool ok,const char * reason) {if(!ok) {throw std::runtime_error(reason);}}
void within(Clock::time_point deadline) {need(Clock::now()<deadline,"DEADLINE");}
}
struct LiveBackend::State
{
  persistent_dual_lp_offline::Transaction transaction;
  square_root_joint_support_offline::WitnessBank bank;
  explicit State(const Problem & p):bank(p) {}
};
LiveBackend::LiveBackend(const std::vector<Model> & models):models_(models),states_(models.size()) {}
LiveBackend::~LiveBackend()=default;
Discovery LiveBackend::discover(int leaf,const std::vector<double> & q,Clock::time_point deadline)
{
  Discovery out;
  try {
    need(valid_,"BACKEND_INVALID");within(deadline);need(leaf>=0&&leaf<static_cast<int>(models_.size()),"LEAF");
    const auto & model=models_[leaf];const auto & p=model.problem;
    if(!states_[leaf]) {auto state=std::make_unique<State>(p);
      state->transaction.synchronize(p,model.revision,"current-original-model:"+std::to_string(model.id),deadline);states_[leaf]=std::move(state);}
    auto & state=*states_[leaf];out.support=state.transaction.support(q,model.revision,deadline);
    need(out.support.valid,"SUPPORT_REJECTED");
    if(!out.support.primal.empty()) {state.bank.offer(out.support.primal,deadline);}
    if(state.bank.size()==0 || out.support.primal.empty()) {
      out.phase_called=true;out.phase=state.transaction.phase(model.revision,deadline);
      need(out.phase.valid&&out.phase.certificate.state==1&&out.phase.primal.size()==static_cast<std::size_t>(p.columns+1),"PHASE_REJECTED");
      const std::vector<double> point(out.phase.primal.begin(),out.phase.primal.begin()+p.columns);
      need(state.bank.offer(point,deadline),"STRICT_PHASE_POINT");
    }
    // 零方向没有原support点，只有现场phase证明后才能使用严格零下界。
    const auto & raw=out.support.primal.empty()?state.bank.center():out.support.primal;
    out.lower=state.bank.bound(q,raw,deadline);need(out.lower.valid&&out.lower.numeric_gate,"STRICT_LOWER");
    out.oracle.weights=out.support.weights;
    for(int k=0;k<p.columns;++k) {
      Interval value(out.lower.point[k]);
      if(out.lower.kind=="MIX") {value=(Interval(1.)-Interval(out.lower.tau))*value+Interval(out.lower.tau)*Interval(out.lower.center[k]);}
      out.oracle.point.push_back(value);
    }
    within(deadline);out.oracle.admitted=true;out.reason="CERTIFIED_CURRENT_DISCOVERY";
  }catch(const std::exception & e) {out.oracle.admitted=false;out.reason=e.what();valid_=false;}
  return out;
}
}
