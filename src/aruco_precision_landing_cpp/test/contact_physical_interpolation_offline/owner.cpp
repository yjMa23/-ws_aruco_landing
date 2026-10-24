// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "physical.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <map>
#include <sstream>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
using Json=nlohmann::json;
namespace c=aruco_precision_landing_cpp::continuous_row_chord_offline;
namespace n=aruco_precision_landing_cpp::native_continuous_offline;
namespace
{
Json intervals(const std::vector<Interval> & a) {Json out=Json::array();for(auto v:a) {out.push_back({v.lo,v.hi});}return out;}
Json native(const aruco_precision_landing_cpp::native_support_offline::Result & r)
{return {{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"primal",r.primal},{"dual",r.dual},{"bound",r.valid?Json(r.certified_bound):Json(nullptr)},
  {"prepare_s",r.prepare_s},{"solve_s",r.solve_s},{"certify_s",r.certify_s},{"total_s",r.total_s}};}
Json raw(const aruco_precision_landing_cpp::query_slot_offline::Result & r)
{
  const auto & c=r.certificate;const auto & b=r.fallback;
  return {{"upper",r.upper},{"rows",std::vector<int>(c.rows.begin(),c.rows.begin()+c.size)},{"weights",std::vector<double>(c.weights.begin(),c.weights.begin()+c.size)},
    {"sparse_bound",c.bound},{"cached",r.cached},{"used_fallback",r.used_fallback},{"backend_attempted",b.backend_attempted},{"used_backend",b.used_backend},
    {"backend_basis_prepared",r.backend_basis_prepared},{"new_rows_checked",r.new_rows_checked},{"total_s",r.total_s},
    {"check_s",r.check_s},{"certify_s",r.certify_s},{"retighten_s",r.retighten_s},
    {"fallback",{{"stop",static_cast<int>(b.stop)},{"pivots",b.pivots},{"clipped",b.clipped},{"primal",b.primal},{"max_violation",std::isfinite(b.max_violation)?Json(b.max_violation):Json(nullptr)},{"total_s",b.total_s}}},
    {"backend",b.backend_attempted?native(b.backend):Json(nullptr)}};
}
Json events(const std::vector<Visit> & values)
{Json out=Json::array();for(const auto & v:values) {out.push_back({{"leaf",v.leaf},{"family",v.family},{"before",v.before},{"weights",v.weights},{"point_interval",intervals(v.point)}});}return out;}
}

namespace aruco_precision_landing_cpp::physical_interpolation_offline
{
Result solve(const Axis & axis,int sign,Clock::time_point core,Clock::time_point watchdog,const UpperTransform & transform,SupportExecution execution,
  std::shared_ptr<const std::vector<Model>> owned_models)
{
  Result result;result.begin_ms=std::chrono::duration<double,std::milli>(Clock::now()-core).count();std::ostringstream output;const bool initial=execution==SupportExecution::InitialStrictLower,completed=execution==SupportExecution::CompletedFamily,deferred=execution==SupportExecution::DeferredSparse||initial||completed;prediction_journal_offline::Writer writer(output,true,deferred);int group=0;
  result.lower=-std::numeric_limits<double>::infinity();result.upper=-std::numeric_limits<double>::infinity();
  try {
    if(sign!=-1&&sign!=1) {throw std::invalid_argument("signed owner required");}
    if(owned_models&&(owned_models.get()!=&axis.models||owned_models.use_count()==0)) {throw std::invalid_argument("OWNED_CURRENT_AXIS_IDENTITY");}
    writer.write({{"record","owner_begin"},{"axis",axis.axis},{"sign",sign},{"models",axis.models.size()},{"begin_ms",result.begin_ms}});
    Backend backend(axis.models,{},owned_models);Frame frame;frame.synchronize(1,axis.origin,axis.origin,axis.origin+.05,axis.models,owned_models);std::map<std::pair<int,int>,std::vector<Interval>> points;std::array<std::vector<double>,2> highs;std::size_t emitted=0;
    for(int endpoint=0;endpoint<2;++endpoint) {const double tau=endpoint?axis.b:axis.a;const auto & queries=axis.queries[sign==1][endpoint];Json metadata=Json::array();
      for(std::size_t i=0;i<axis.models.size();++i) {const auto & q=queries.at(i);metadata.push_back({{"leaf",i},{"id",axis.models[i].id},{"revision",axis.models[i].revision},{"q",q.q},{"pad",axis.pads[endpoint][i]},{"constant_interval",{q.constant.lo,q.constant.hi}}});}
      writer.write({{"record","directions"},{"group",group},{"axis",axis.axis},{"tau",tau},{"sign",sign},{"derivative",0},{"queries",std::move(metadata)}});
      const auto r=frame.solve(group,queries,[&](int leaf) {
        auto u=backend.upper(leaf,queries.at(leaf).q,watchdog);++result.upper_calls;result.native_calls+=u.raw.fallback.backend_attempted;
        Json provider;if(transform) {provider=transform(leaf,queries.at(leaf).q,u,watchdog);}
        Json event={{"record","upper"},{"group",group},{"leaf",leaf},{"revision",axis.models[leaf].revision},{"q",queries.at(leaf).q},{"admitted",u.oracle.admitted},{"reason",u.reason},
          {"weights",u.oracle.weights},{"numeric",u.numeric},{"full_backend_certificate",u.full_backend_certificate},{"raw",raw(u.raw)},{"total_s",u.total_s}};if(transform) {event["provider"]=std::move(provider);}writer.write(std::move(event));return std::move(u.oracle);
      },axis.origin,watchdog,[&](int leaf) {
        const auto l=backend.lower(leaf,queries.at(leaf).q,watchdog);++result.lower_calls;result.phases+=l.phase_called;result.native_calls+=l.phase_called;const auto & w=l.witness;
        writer.write({{"record","lower"},{"group",group},{"leaf",leaf},{"revision",axis.models[leaf].revision},{"q",queries.at(leaf).q},{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},
          {"phase",l.phase_called?native(l.phase):Json(nullptr)},{"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},{"total_s",l.total_s},
          {"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}});points[{group,leaf}]=l.point;return l.point;
      },deferred,initial,completed);
      Json families=Json::array();for(;emitted<frame.families().size();++emitted) {const auto & f=frame.families()[emitted];families.push_back({{"id",emitted},{"axis",f.axis},{"columns",f.columns},{"original_rows",f.rows},{"source_group",f.source_group},{"source_leaf",f.source_leaf},{"rows",f.ids}});}
      Json proofs=Json::array();highs[endpoint].resize(axis.models.size());for(const auto & p:r.proofs) {highs[endpoint][p.leaf]=p.upper;Json proof={{"leaf",p.leaf},{"family",p.family},{"rows",p.rows},{"weights",p.weights},{"residual",intervals(p.residual)},{"upper",p.upper}};if(completed) {proof["signed_weights"]=p.signed_weights;}proofs.push_back(std::move(proof));}
      const auto & s=axis.specs.at(r.lower_leaf);const auto & point=points.at({r.lower_group,r.lower_leaf});const auto elapsed=Interval(axis.origin)+Interval(tau)-Interval(s.reference);const auto q=c::analytic(s,elapsed,0);
      Interval value=Interval(sign)*(Interval(s.offset)-n::quadratic_reference(axis.mean,0,Interval(tau)))+c::remainder(s,elapsed)+Interval(2e-10);
      for(std::size_t k=0;k<q.size();++k) {value=value+Interval(sign)*q[k]*point[k];}result.lower=std::max(result.lower,value.lo);
      Json group_record={{"record","group"},{"id",group},{"axis",axis.axis},{"tau",tau},{"sign",sign},{"families_added",std::move(families)},{"visits",events(r.visits)},{"lower_requests",events(r.lower_requests)},
        {"proofs",std::move(proofs)},{"upper",r.upper},{"lower",r.lower},{"lower_group",r.lower_group},{"lower_leaf",r.lower_leaf},{"analytic_lower_interval",{value.lo,value.hi}},{"tight",r.tight},
        {"math_ms",r.math_ms},{"factorizations",r.factorizations},{"trials",r.trials}};
      if(completed) {group_record["completion_preparations"]=r.completion_preparations;group_record["completed_trials"]=r.completed_trials;group_record["completion_rejections"]=r.completion_rejections;}writer.write(std::move(group_record));++group;if(!r.tight) {throw std::runtime_error("ENDPOINT_NOT_TIGHT");}
    }
    for(std::size_t leaf=0;leaf<axis.models.size();++leaf) {const double M=axis.curvature.at(leaf),U=c::maximum(highs[0][leaf],highs[1][leaf],M,Interval(axis.b)-Interval(axis.a));result.upper=std::max(result.upper,U);++result.curves;
      writer.write({{"record","physical_interpolation"},{"leaf",leaf},{"id",axis.models[leaf].id},{"revision",axis.models[leaf].revision},{"curvature",M},{"upper",U}});}
    result.complete=true;writer.write({{"record","owner_end"},{"axis",axis.axis},{"sign",sign},{"groups",group},{"obligations",2*axis.models.size()},{"interpolation_obligations",axis.models.size()},
      {"upper",result.upper},{"lower",result.lower},{"upper_calls",result.upper_calls},{"lower_calls",result.lower_calls},{"native_calls",result.native_calls},{"phases",result.phases},{"source_gate_pass",false},{"adoptable",false}},true);
  }catch(const std::exception & e) {result.complete=false;writer.write({{"record","owner_failure"},{"axis",axis.axis},{"sign",sign},{"group",group},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}},true);}
  result.groups=group;result.journal=output.str();result.finish_ms=std::chrono::duration<double,std::milli>(Clock::now()-core).count();return result;
}
}
