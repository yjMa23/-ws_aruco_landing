// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "publication.hpp"
#include "../contact_purified_transaction_offline/provider.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
namespace aruco_precision_landing_cpp::global_position_publication_offline
{
namespace j=prediction_journal_offline;
namespace provider=purified_transaction_offline;
using namespace d;
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::runtime_error(why);}}
std::int64_t elapsed(Clock::time_point core) {return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-core).count();}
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
Owner prepare(const Json & input,const Json & assignment,int index,Clock::time_point core,Clock::time_point deadline,const std::string & path,const Admission & before_write,ExistingQuery existing)
{
  Owner out;out.index=index;out.begin_ns=elapsed(core);std::ostringstream stream;std::ofstream retained;
  if(!path.empty()) {need(!std::filesystem::exists(path),"JOURNAL_ALREADY_EXISTS");retained.open(path,std::ios::binary);need(retained.good(),"JOURNAL_OPEN_FAILED");}
  j::Writer writer(path.empty()?static_cast<std::ostream &>(stream):static_cast<std::ostream &>(retained),true,true);const auto write=[&](Json value){if(before_write) {before_write();}writer.write(std::move(value),true);};
  try {out.axis=assignment.at("axis");out.local=assignment.at("owner");out.count=assignment.at("count");need(out.begin_ns>=0&&Clock::now()<deadline&&index>=0&&out.axis>=0&&out.axis<6&&out.local>=0&&out.local<out.count,"OWNER_CLOCK_OR_ID");
    const double origin=input.at("origin");const auto & original=input.at("axes").at(out.axis);need(original.at("axis")==out.axis&&original.at("observed")==origin,"ORIGINAL_AXIS_CLOCK");
    const auto ids=assignment.at("model_ids").get<std::vector<int>>(),leafids=assignment.at("original_leaf_ids").get<std::vector<int>>();need(!ids.empty()&&ids.size()==leafids.size(),"OWNER_MEMBERS");
    Json selected={{"axis",out.axis},{"observed",origin},{"expected_samples",original.value("expected_samples",Json(171))},{"models",Json::array()}};std::map<int,const Json *> pool;for(const auto & m:original.at("models")) {need(pool.emplace(m.at("id"),&m).second,"DUPLICATE_ORIGINAL_ID");}std::set<int> unique;
    for(std::size_t k=0;k<ids.size();++k) {need(unique.insert(ids[k]).second&&pool.count(ids[k]),"ORIGINAL_MEMBER_ID");const auto & m=*pool.at(ids[k]);need(m.at("key").at(3)==leafids[k],"ORIGINAL_LEAF_ID");selected["models"].push_back(m);out.frequencies.push_back(m.at("spec").at("harmonic").get<bool>()?m.at("interval").get<std::array<double,2>>():std::array<double,2>{0.,0.});}
    write({{"record","owner_begin"},{"index",index},{"axis",out.axis},{"owner",out.local},{"count",out.count},{"ids",ids},{"begin_ns",out.begin_ns}});
    out.prepared=std::make_shared<const p::Axis>(p::prepare(selected,input.at("reference_axes").at(out.axis),origin,0.,.16));const std::shared_ptr<const std::vector<Model>> held(out.prepared,&out.prepared->models);
    out.backend=std::make_unique<Backend>(out.prepared->models,std::move(existing),held);need(Clock::now()<deadline,"PREPARE_DEADLINE");out.ready=true;
    write({{"record","owner_ready"},{"index",index},{"axis",out.axis},{"ids",ids},{"source_gate_pass",false},{"adoptable",false}});
  }catch(const std::exception & e) {out.ready=false;writer.write({{"record","owner_failure"},{"index",index},{"axis",out.axis},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}},true);}
  if(retained.is_open()) {retained.close();need(!retained.fail(),"JOURNAL_CLOSE_FAILED");}out.ready_ns=elapsed(core);out.journal=stream.str();return out;
}
AxisResult transact(const Json & input,int axis,const std::vector<Owner *> & owners,Clock::time_point core,Clock::time_point deadline,const std::string & path,const Admission & before_write)
{
  AxisResult out;out.axis=axis;out.begin_ns=elapsed(core);std::ostringstream stream;std::ofstream retained;
  if(!path.empty()) {need(!std::filesystem::exists(path),"JOURNAL_ALREADY_EXISTS");retained.open(path,std::ios::binary);need(retained.good(),"JOURNAL_OPEN_FAILED");}
  j::Writer writer(path.empty()?static_cast<std::ostream &>(stream):static_cast<std::ostream &>(retained),true,true);const auto write=[&](Json value){if(before_write) {before_write();}writer.write(std::move(value),true);};int ordinal=0;
  try {need(axis>=0&&axis<6&&out.begin_ns>=0&&Clock::now()<deadline&&!owners.empty(),"AXIS_ID_OR_CLOCK");const double origin=input.at("origin");const auto mean=input.at("reference_axes").at(axis).at("curve").at("mean_pva").get<std::array<double,3>>();
    struct Route {Owner * owner;int local;};std::map<int,Route> by_id;std::set<int> owner_ids,locals;
    for(auto * o:owners) {need(o&&o->ready&&!o->consumed&&o->prepared&&o->backend&&o->axis==axis&&owner_ids.insert(o->index).second&&locals.insert(o->local).second,"READY_UNIQUE_ORIGINAL_OWNER");o->consumed=true;const auto & prepared=*o->prepared;
      need(o->count==static_cast<int>(owners.size())&&prepared.axis==axis&&prepared.origin==origin&&prepared.mean==mean&&input.at("axes").at(axis).value("expected_samples",Json(171))==prepared.samples,"SAME_OWNER_REFERENCE");
      for(std::size_t leaf=0;leaf<prepared.models.size();++leaf) {need(by_id.emplace(prepared.models[leaf].id,Route{o,static_cast<int>(leaf)}).second,"DUPLICATE_ROUTE");}}
    for(std::size_t k=0;k<owners.size();++k) {need(locals.count(k),"ALL_ORIGINAL_OWNER_ORDINALS");}
    std::set<int> expected;for(const auto & m:input.at("axes").at(axis).at("models")) {need(expected.insert(m.at("id").get<int>()).second,"DUPLICATE_AXIS_INPUT");}need(expected.size()==by_id.size(),"ALL_AXIS_MODELS");
    std::vector<Model> copied;std::vector<Route> routes;Json mapping=Json::array();for(const auto & [id,route]:by_id) {need(expected.count(id),"ORIGINAL_ROUTE_ID");const auto & m=route.owner->prepared->models.at(route.local);copied.push_back(m);routes.push_back(route);mapping.push_back({{"id",id},{"owner_index",route.owner->index},{"local_leaf",route.local},{"revision",m.revision}});}
    const auto models=std::make_shared<const std::vector<Model>>(std::move(copied));Frame frame;frame.synchronize(1,origin,origin,origin+.05,*models,models);std::size_t emitted=0;
    write({{"record","axis_begin"},{"axis",axis},{"begin_ns",out.begin_ns},{"mapping",mapping},{"complete_original_members",true}});out.leaves.resize(models->size());
    for(std::size_t leaf=0;leaf<models->size();++leaf) {const auto & route=routes[leaf];const auto & prepared=*route.owner->prepared;const auto & s=prepared.specs.at(route.local);const auto & m=models->at(leaf);auto & result=out.leaves[leaf];result.id=m.id;result.axis=axis;result.revision=m.revision;result.curvature=prepared.curvature.at(route.local);
      I cap;const auto & original=*std::find_if(input.at("axes").at(axis).at("models").begin(),input.at("axes").at(axis).at("models").end(),[&](const Json & value){return value.at("id")==m.id;});const auto & problem=original.at("problem"),&spec=original.at("spec");
      need(original.at("axis")==axis&&original.at("observed")==origin&&original.at("samples")==prepared.samples&&original.at("revision")==m.revision&&problem.at("columns")==m.problem.columns&&problem.at("a")==Json(m.problem.a)&&problem.at("b")==Json(m.problem.b),"SAME_FULL_BACKEND_P_VERSION");
      need(spec.at("harmonic")==s.harmonic&&spec.at("first")==s.first&&spec.at("reference")==s.reference&&spec.at("offset")==s.offset&&spec.at("amplitude")==s.amplitude&&spec.at("frequency")==s.frequency&&spec.at("radius")==s.radius&&spec.at("product_factor")==s.product_factor&&spec.at("scale")==Json(s.scale),"SAME_PHYSICAL_SPEC");
      if(s.harmonic) {const auto frequency=route.owner->frequencies.at(route.local);need(original.at("interval")==Json(frequency),"SAME_FREQUENCY_DOMAIN");const I w(std::max(std::abs(frequency[0]),std::abs(frequency[1])));cap=I(s.amplitude)*w*w;result.jerk=(cap*w).hi;}result.acceleration=-I(mean[2])+I(-cap.hi,cap.hi);
    }
    for(int endpoint=0;endpoint<2;++endpoint) {for(int side=0;side<2;++side,++ordinal) {const int sign=side*2-1;const double tau=endpoint?.16:0.;std::vector<Query> queries;Json metadata=Json::array();
      for(std::size_t leaf=0;leaf<models->size();++leaf) {const auto & route=routes[leaf];const auto & prepared=*route.owner->prepared;auto q=prepared.queries[side][endpoint].at(route.local);const auto & m=models->at(leaf);const auto & local=prepared.models.at(route.local);need(m.id==local.id&&m.revision==local.revision&&q.leaf==route.local&&q.revision==m.revision,"IMMUTABLE_BACKEND_ROUTE");q.leaf=leaf;queries.push_back(q);
        metadata.push_back({{"leaf",leaf},{"id",m.id},{"revision",m.revision},{"q",q.q},{"pad",prepared.pads[endpoint].at(route.local)},{"constant_interval",{q.constant.lo,q.constant.hi}}});}
      write({{"record","directions"},{"axis",axis},{"ordinal",ordinal},{"group",ordinal},{"tau",tau},{"derivative",0},{"sign",sign},{"analytic_zero",false},{"queries",metadata}});
      const auto result=frame.solve(ordinal,queries,[&](int leaf) {auto & route=routes.at(leaf);auto & o=*route.owner;const auto & q=queries.at(leaf).q;auto u=o.backend->upper(route.local,q,deadline);++o.upper_calls;o.native_calls+=u.raw.fallback.backend_attempted;const auto transform=provider::transform(models->at(leaf),q,u,deadline);
        write({{"record","upper"},{"axis",axis},{"group",ordinal},{"leaf",leaf},{"owner_index",o.index},{"local_leaf",route.local},{"revision",models->at(leaf).revision},{"q",q},{"admitted",u.oracle.admitted},{"reason",u.reason},{"weights",u.oracle.weights},{"numeric",u.numeric},{"full_backend_certificate",u.full_backend_certificate},{"initial_rows",u.initial_rows},{"physical_rows",u.physical_rows},{"raw",raw(u.raw)},{"provider",transform},{"total_s",u.total_s}});return std::move(u.oracle);
      },origin,deadline,[&](int leaf) {auto & route=routes.at(leaf);auto & o=*route.owner;const auto & q=queries.at(leaf).q;const auto l=o.backend->lower(route.local,q,deadline);++o.lower_calls;o.phases+=l.phase_called;o.native_calls+=l.phase_called;const auto & w=l.witness;
        write({{"record","lower"},{"axis",axis},{"group",ordinal},{"leaf",leaf},{"owner_index",o.index},{"local_leaf",route.local},{"revision",models->at(leaf).revision},{"q",q},{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},{"phase",l.phase_called?native(l.phase):Json(nullptr)},{"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},{"total_s",l.total_s},{"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}});return l.point;
      },true,true,true);
      Json families=Json::array();for(;emitted<frame.families().size();++emitted) {const auto & f=frame.families()[emitted];families.push_back({{"id",emitted},{"axis",f.axis},{"columns",f.columns},{"original_rows",f.rows},{"source_group",f.source_group},{"source_leaf",f.source_leaf},{"rows",f.ids}});}
      write({{"record","group"},{"id",ordinal},{"ordinal",ordinal},{"axis",axis},{"tau",tau},{"derivative",0},{"sign",sign},{"analytic_zero",false},{"families_added",families},{"visits",events(result.visits)},{"lower_requests",events(result.lower_requests)},{"proofs",proofs(result)},{"upper",result.upper},{"lower",std::isfinite(result.lower)?Json(result.lower):Json(nullptr)},{"lower_group",result.lower_group},{"lower_leaf",result.lower_leaf},{"tight",result.tight},{"math_ms",result.math_ms},{"counters",counters(result)}});++out.groups;
      need(result.tight,"GLOBAL_ENDPOINT_NOT_TIGHT");for(const auto & proof:result.proofs) {out.leaves.at(proof.leaf).upper[endpoint][side]=proof.upper;}
    }}
    for(std::size_t leaf=0;leaf<models->size();++leaf) {const auto & route=routes[leaf];if(!route.owner->prepared->specs.at(route.local).harmonic) {continue;}
      for(int coordinate=2;coordinate<=3;++coordinate) {for(int side=0;side<2;++side) {const auto & m=models->at(leaf);std::vector<double> q(m.problem.columns);q[coordinate]=side*2-1;const auto result=frame.proposal({Query{static_cast<int>(leaf),m.revision,q,I()}},origin,deadline);
        write({{"record","coefficient_proposal"},{"axis",axis},{"leaf",leaf},{"id",m.id},{"revision",m.revision},{"coordinate",coordinate},{"sign",side*2-1},{"q",q},{"constant_interval",{0.,0.}},{"proofs",proofs(result)},{"upper",result.upper},{"tight",result.tight},{"lower",nullptr},{"native_calls",0},{"counters",counters(result)}});++out.coefficients;}}
    }
    Json leaves=Json::array();for(const auto & l:out.leaves) {leaves.push_back({{"id",l.id},{"axis",l.axis},{"revision",l.revision},{"upper",l.upper},{"curvature",l.curvature},{"jerk",l.jerk},{"acceleration",{l.acceleration.lo,l.acceleration.hi}}});}
    write({{"record","axis_end"},{"axis",axis},{"groups",out.groups},{"coefficients",out.coefficients},{"leaves",leaves},{"source_gate_pass",false},{"adoptable",false}});need(Clock::now()<deadline,"AXIS_DEADLINE");out.complete=true;
  }catch(const std::exception & e) {out.complete=false;Json counts=Json::array();for(auto * o:owners) {if(o) {counts.push_back({{"index",o->index},{"upper_calls",o->upper_calls},{"lower_calls",o->lower_calls},{"native_calls",o->native_calls},{"phases",o->phases}});}}
    writer.write({{"record","axis_failure"},{"axis",axis},{"ordinal",ordinal},{"reason",e.what()},{"counts",counts},{"source_gate_pass",false},{"adoptable",false}},true);}
  // 原owner完整生命周期属于本轴费用，不能把Backend/P释放留到主core计时之后。
  for(auto * o:owners) {if(o&&o->axis==axis) {o->backend.reset();o->prepared.reset();std::vector<std::array<double,2>>{}.swap(o->frequencies);}}
  if(retained.is_open()) {retained.close();need(!retained.fail(),"JOURNAL_CLOSE_FAILED");}out.finish_ns=elapsed(core);out.journal=stream.str();return out;
}
}
