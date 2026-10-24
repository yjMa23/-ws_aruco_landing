// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "cohort.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <fstream>
#include <iostream>
#include <map>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
using namespace aruco_precision_landing_cpp::current_cohort_offline;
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
/** @brief 固定一轴完整六组冷事务；START前仅读DOM，不预建QP/方向/点/族。失败完整前缀保留。 */
int main(int argc,char ** argv)
{
  aruco_precision_landing_cpp::prediction_journal_offline::Writer writer(std::cout,true);
  auto emit=[&](Json value) {writer.write(std::move(value));};int group=0;
  try {
    if(argc!=2) {throw std::invalid_argument("one input required");}std::ifstream in(argv[1]);Json data;in>>data;
    writer.write({{"record","frame"},{"value",{{"kind","boot"},{"axis",data.at("axis")}}}},true);
    std::string start;std::getline(std::cin,start);if(start!="START") {throw std::invalid_argument("START required");}
    const auto begin=Clock::now(),watchdog=begin+std::chrono::seconds(1);std::vector<Model> models;
    for(const auto & m:data.at("models")) {const auto & p=m.at("problem");models.push_back({m.at("id"),m.at("axis"),m.at("revision"),{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()}});}
    Backend backend(models);Frame frame;const double now=data.at("observed");frame.synchronize(1,now,now,now+.05,models);
    int uppers=0,lowers=0,phases=0,natives=0,obligations=0;std::size_t emitted=0;Json highs=Json::array();
    for(int d=0;d<3;++d) {for(int sign:{-1,1}) {std::vector<Query> queries;Json metadata=Json::array();
      for(std::size_t i=0;i<models.size();++i) {auto q=direction(data.at("models").at(i),i,now,d,sign);
        metadata.push_back({{"leaf",i},{"id",models[i].id},{"revision",q.revision},{"q",q.q},{"constant_interval",{q.constant.lo,q.constant.hi}}});queries.push_back(std::move(q));}
      emit({{"record","directions"},{"group",group},{"axis",data.at("axis")},{"derivative",d},{"sign",sign},{"queries",metadata}});
      const auto result=frame.solve(group,queries,[&](int leaf) {
        const auto u=backend.upper(leaf,queries.at(leaf).q,watchdog);++uppers;natives+=u.raw.fallback.backend_attempted;
        emit({{"record","upper"},{"group",group},{"leaf",leaf},{"q",queries.at(leaf).q},{"revision",models[leaf].revision},{"admitted",u.oracle.admitted},{"reason",u.reason},
          {"weights",u.oracle.weights},{"numeric",u.numeric},{"full_backend_certificate",u.full_backend_certificate},{"raw",raw(u.raw)},{"total_s",u.total_s}});return u.oracle;
      },now,watchdog,[&](int leaf) {
        const auto l=backend.lower(leaf,queries.at(leaf).q,watchdog);++lowers;phases+=l.phase_called;natives+=l.phase_called;const auto & w=l.witness;
        emit({{"record","lower"},{"group",group},{"leaf",leaf},{"q",queries.at(leaf).q},{"revision",models[leaf].revision},{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},
          {"phase",l.phase_called?native(l.phase):Json(nullptr)},{"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},{"total_s",l.total_s},
          {"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}});return l.point;
      });
      Json families=Json::array();for(;emitted<frame.families().size();++emitted) {const auto & f=frame.families()[emitted];families.push_back({{"id",emitted},{"axis",f.axis},{"columns",f.columns},{"original_rows",f.rows},{"source_group",f.source_group},{"source_leaf",f.source_leaf},{"rows",f.ids}});}
      Json proofs=Json::array();for(const auto & p:result.proofs) {proofs.push_back({{"leaf",p.leaf},{"family",p.family},{"rows",p.rows},{"weights",p.weights},{"residual",intervals(p.residual)},{"upper",p.upper}});}
      emit({{"record","group"},{"id",group},{"axis",data.at("axis")},{"families_added",families},{"visits",events(result.visits)},{"lower_requests",events(result.lower_requests)},{"proofs",proofs},
        {"lower",result.lower},{"lower_group",result.lower_group},{"lower_leaf",result.lower_leaf},{"upper",result.upper},{"tight",result.tight},{"math_ms",result.math_ms},{"factorizations",result.factorizations},{"trials",result.trials}});
      ++group;obligations+=queries.size();highs.push_back(result.upper);if(!result.tight) {throw std::runtime_error("COHORT_NOT_TIGHT");}
    }}
    aruco_precision_landing_cpp::native_continuous_offline::CurrentStateTaylor::Bounds bounds;for(int d=0;d<3;++d) {bounds[d]={-highs.at(2*d).get<double>(),highs.at(2*d+1).get<double>()};}
    const auto formed=axis(bounds,data.at("jerk"),now);
    writer.write({{"record","frame"},{"value",{{"kind","done"},{"axis",data.at("axis")},{"groups",group},{"obligations",obligations},{"upper_calls",uppers},{"lower_calls",lowers},{"phases",phases},{"native_calls",natives},
      {"highs",highs},{"formed",formed},{"elapsed_before_done_ms",std::chrono::duration<double,std::milli>(Clock::now()-begin).count()},{"source_gate_pass",false}}}},true);return 0;
  }catch(const std::exception & e) {writer.write({{"record","frame"},{"value",{{"kind","failure"},{"group",group},{"reason",e.what()}}}},true);return 1;}
}
