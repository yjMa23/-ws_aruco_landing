// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "transaction.hpp"
#include "../contact_purified_transaction_offline/provider.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <algorithm>
#include <map>
#include <fstream>
#include <filesystem>
#include <set>
#include <sstream>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
namespace n=aruco_precision_landing_cpp::native_continuous_offline;
namespace provider=aruco_precision_landing_cpp::purified_transaction_offline;
using Json=nlohmann::json;
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::runtime_error(why);}}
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
Json proofs(const Result & r)
{Json out=Json::array();for(const auto & p:r.proofs) {out.push_back({{"leaf",p.leaf},{"family",p.family},{"rows",p.rows},{"weights",p.weights},{"residual",intervals(p.residual)},{"upper",p.upper},{"signed_weights",p.signed_weights}});}return out;}
Json counters(const Result & r)
{return {{"factorizations",r.factorizations},{"trials",r.trials},{"proof_certifications",r.proof_certifications},{"completion_preparations",r.completion_preparations},{"completed_trials",r.completed_trials},{"completion_rejections",r.completion_rejections}};}
}
namespace aruco_precision_landing_cpp::demand_publication_offline
{
Transaction transact(const Json & input,const Json & assignment,Clock::time_point core,Clock::time_point deadline,const std::string & journal_path)
{
  Transaction out;out.begin_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-core).count();out.begin_ms=out.begin_ns/1e6;std::ostringstream stream;std::ofstream retained;
  if(!journal_path.empty()) {need(!std::filesystem::exists(journal_path),"JOURNAL_ALREADY_EXISTS");retained.open(journal_path,std::ios::binary);need(retained.good(),"JOURNAL_OPEN_FAILED");}
  prediction_journal_offline::Writer writer(journal_path.empty()?static_cast<std::ostream &>(stream):static_cast<std::ostream &>(retained),true,true);
  const auto write=[&](Json value,bool flush=false) {writer.write(std::move(value),flush||!journal_path.empty());};
  int group=0,ordinal=0,axis=-1,owner=-1;std::size_t emitted=0;
  try {
    axis=assignment.at("axis");owner=assignment.at("owner");need(axis>=0&&axis<6&&out.begin_ns>=0&&Clock::now()<deadline,"OWNER_ID_OR_DEADLINE");const double origin=input.at("origin");need(input.at("axes").at(axis).at("axis")==axis&&input.at("axes").at(axis).at("observed")==origin,"ORIGINAL_AXIS_OBSERVATION_CLOCK");Json selected={{"axis",axis},{"observed",origin},{"models",Json::array()}};
    std::map<int,const Json *> by_id;for(const auto & m:input.at("axes").at(axis).at("models")) {need(by_id.emplace(m.at("id"),&m).second,"DUPLICATE_MODEL");}
    const auto ids=assignment.at("model_ids").get<std::vector<int>>(),original=assignment.at("original_leaf_ids").get<std::vector<int>>();need(!ids.empty()&&ids.size()==original.size(),"OWNER_MEMBERS");std::set<int> unique;
    for(std::size_t k=0;k<ids.size();++k) {need(unique.insert(ids[k]).second&&by_id.count(ids[k]),"OWNER_MEMBER_ID");const auto & m=*by_id.at(ids[k]);need(m.at("key").at(3)==original[k],"ORIGINAL_LEAF_ID");selected["models"].push_back(m);}
    const auto owned=std::make_shared<const p::Axis>(p::prepare(selected,input.at("reference_axes").at(axis),origin,0.,.16));const auto & prepared=*owned;const auto & models=prepared.models;const std::shared_ptr<const std::vector<Model>> held(owned,&models);const int count=models.size();
    write({{"record","owner_begin"},{"axis",axis},{"owner",owner},{"count",assignment.at("count")},{"ids",ids},{"begin_ms",out.begin_ms},{"begin_ns",out.begin_ns}});
    Backend backend(models,{},held);Frame frame;frame.synchronize(1,origin,origin,origin+.05,models,held);out.leaves.resize(count);bool health=false;
    for(int leaf=0;leaf<count;++leaf) {auto & bound=out.leaves[leaf];bound.id=models[leaf].id;bound.axis=axis;bound.revision=models[leaf].revision;const auto & s=prepared.specs[leaf];
      bound.curvature=curvature(s,s.harmonic?selected["models"][leaf]["interval"].get<std::array<double,2>>():std::array<double,2>{0.,0.},prepared.mean);bound.jerk=bound.curvature[1];}
    for(int endpoint=0;endpoint<2;++endpoint) {for(int d=0;d<3;++d) {for(int side=0;side<2;++side,++ordinal) {
      const int sign=side*2-1;const double tau=endpoint?.16:0.;std::vector<Query> queries;Json metadata=Json::array();
      for(int leaf=0;leaf<count;++leaf) {const auto & s=prepared.specs[leaf];const auto direction=incremental_halfspace_offline::basis_direction(s,I(origin)+I(tau)-I(s.reference),d);auto q=direction.q;for(auto & x:q) {x*=sign;}
        const double pad=(I(direction.pad)+I(2e-10)).hi;const auto constant=I(pad)+I(sign)*(I(d==0?s.offset:0.)-n::quadratic_reference(prepared.mean,d,I(tau)));
        queries.push_back({leaf,models[leaf].revision,q,constant});metadata.push_back({{"leaf",leaf},{"id",models[leaf].id},{"revision",models[leaf].revision},{"q",q},{"pad",pad},{"constant_interval",{constant.lo,constant.hi}}});}
      const bool zero=!prepared.specs.front().harmonic&&d==2;const int this_group=zero?-1:group;
      write({{"record","directions"},{"ordinal",ordinal},{"group",this_group},{"axis",axis},{"tau",tau},{"derivative",d},{"sign",sign},{"analytic_zero",zero},{"queries",metadata}});
      Result result;
      if(zero) {need(health&&frame.valid(),"ZERO_REQUIRES_CURRENT_HEALTH");for(const auto & q:queries) {need(std::all_of(q.q.begin(),q.q.end(),[](double x){return x==0.;}),"ANALYTIC_ZERO_DIRECTION");}result=frame.proposal(queries,origin,deadline);}
      else {
        result=frame.solve(group,queries,[&](int leaf) {auto u=backend.upper(leaf,queries.at(leaf).q,deadline);++out.upper_calls;out.native_calls+=u.raw.fallback.backend_attempted;const auto transform=provider::transform(models[leaf],queries.at(leaf).q,u,deadline);
          write({{"record","upper"},{"group",group},{"leaf",leaf},{"revision",models[leaf].revision},{"q",queries.at(leaf).q},{"admitted",u.oracle.admitted},{"reason",u.reason},{"weights",u.oracle.weights},{"numeric",u.numeric},{"full_backend_certificate",u.full_backend_certificate},{"raw",raw(u.raw)},{"provider",transform},{"total_s",u.total_s}});return std::move(u.oracle);
        },origin,deadline,[&](int leaf) {const auto l=backend.lower(leaf,queries.at(leaf).q,deadline);++out.lower_calls;out.phases+=l.phase_called;out.native_calls+=l.phase_called;const auto & w=l.witness;
          write({{"record","lower"},{"group",group},{"leaf",leaf},{"revision",models[leaf].revision},{"q",queries.at(leaf).q},{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},{"phase",l.phase_called?native(l.phase):Json(nullptr)},{"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},{"total_s",l.total_s},{"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}});return l.point;
        },true,true,true);health=health||result.tight;++group;
      }
      Json families=Json::array();for(;emitted<frame.families().size();++emitted) {const auto & f=frame.families()[emitted];families.push_back({{"id",emitted},{"axis",f.axis},{"columns",f.columns},{"original_rows",f.rows},{"source_group",f.source_group},{"source_leaf",f.source_leaf},{"rows",f.ids}});}
      write({{"record","group"},{"id",this_group},{"ordinal",ordinal},{"axis",axis},{"tau",tau},{"derivative",d},{"sign",sign},{"analytic_zero",zero},{"families_added",families},{"visits",events(result.visits)},{"lower_requests",events(result.lower_requests)},{"proofs",proofs(result)},{"upper",result.upper},{"lower",zero?Json(nullptr):Json(result.lower)},{"lower_group",result.lower_group},{"lower_leaf",result.lower_leaf},{"tight",result.tight},{"math_ms",result.math_ms},{"counters",counters(result)}});
      need(zero||result.tight,"ENDPOINT_NOT_TIGHT");for(const auto & proof:result.proofs) {out.leaves.at(proof.leaf).upper[endpoint][d][side]=proof.upper;}
    }}}
    out.groups=group;
    for(int leaf=0;leaf<count;++leaf) {const auto & s=prepared.specs[leaf];if(!s.harmonic) {continue;}
      for(int coordinate=2;coordinate<=3;++coordinate) {for(int side=0;side<2;++side) {std::vector<double> direction(s.scale.size(),0.);direction[coordinate]=side*2-1;const Query q{leaf,models[leaf].revision,direction,I()};const auto result=frame.proposal({q},origin,deadline);
        write({{"record","coefficient_proposal"},{"leaf",leaf},{"id",models[leaf].id},{"revision",models[leaf].revision},{"coordinate",coordinate},{"sign",side*2-1},{"q",direction},{"constant_interval",{0.,0.}},{"proofs",proofs(result)},{"upper",result.upper},{"tight",result.tight},{"lower",nullptr},{"native_calls",0},{"counters",counters(result)}});++out.coefficients;}}
    }
    Json leaves=Json::array();for(const auto & l:out.leaves) {leaves.push_back({{"id",l.id},{"axis",l.axis},{"revision",l.revision},{"upper",l.upper},{"curvature",l.curvature},{"jerk",l.jerk}});}
    write({{"record","owner_end"},{"axis",axis},{"owner",owner},{"groups",out.groups},{"business_directions",12},{"coefficients",out.coefficients},{"native_calls",out.native_calls},{"phases",out.phases},{"upper_calls",out.upper_calls},{"lower_calls",out.lower_calls},{"leaves",leaves},{"source_gate_pass",false},{"adoptable",false}},true);need(Clock::now()<deadline,"DEADLINE");out.complete=true;
  }catch(const std::exception & e) {write({{"record","owner_failure"},{"axis",axis},{"owner",owner},{"ordinal",ordinal},{"group",group},{"reason",e.what()},{"native_calls",out.native_calls},{"phases",out.phases},{"source_gate_pass",false},{"adoptable",false}},true);}
  if(retained.is_open()) {retained.close();need(!retained.fail(),"JOURNAL_CLOSE_FAILED");}
  out.journal=stream.str();out.finish_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-core).count();out.finish_ms=out.finish_ns/1e6;return out;
}
}
