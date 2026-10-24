// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "live_backend.hpp"
#include "../contact_joint_dual_lift_offline/wire.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
using namespace aruco_precision_landing_cpp::row_cone_offline;
using Json=nlohmann::json;
using aruco_precision_landing_cpp::joint_dual_lift_offline::emit;
namespace
{
Json intervals(const std::vector<Interval> & a) {Json out=Json::array();for(auto v:a) {out.push_back({v.lo,v.hi});}return out;}
Json raw(const aruco_precision_landing_cpp::persistent_dual_lp_offline::Result & r) {
 return {{"valid",r.valid},{"native_called",r.native_called},{"budget",r.budget},{"deadline",r.deadline},{"callback_error",r.callback_error},
 {"revision",r.revision},{"status",r.status},{"iterations",r.iterations},{"reason",r.reason},{"library_weights",r.library_weights},{"weights",r.weights},
 {"primal",r.primal},{"library_to_canonical",r.library_to_canonical},{"basis",r.basis},{"basis_rows",r.basis_rows},{"total_s",r.total_s},
 {"certificate",{{"rhs",{r.certificate.rhs.lo,r.certificate.rhs.hi}},{"columns",intervals(r.certificate.columns)},
 {"upper",{r.certificate.upper.lo,r.certificate.upper.hi}},{"physical_sum",{r.certificate.physical_sum.lo,r.certificate.physical_sum.hi}},
 {"phase_lower",{r.certificate.phase_lower.lo,r.certificate.phase_lower.hi}},{"has_phase_lower",r.certificate.has_phase_lower},{"state",r.certificate.state}}}};
}

}
/** @brief 单次现场真实LP/严格点必要筛选；完整raw即刻写出，不登记源或产生命令。 */
int main(int argc,char ** argv)
{
  const auto start=Clock::now();
  try {
    if(argc!=2) {throw std::runtime_error("INPUT_PATH_REQUIRED");}std::ifstream input(argv[1]);Json data;input>>data;
    std::vector<Model> models;for(const auto & x:data.at("models")) {const auto & p=x.at("problem");models.push_back({x.at("id"),x.at("axis"),x.at("revision"),{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()}});}
    Frame frame;const auto begin=Clock::now();LiveBackend backend(models);frame.synchronize(data.at("generation"),data.at("observed"),data.at("now"),data.at("deadline"),models);
    double math_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();const auto watchdog=Clock::now()+std::chrono::seconds(1);
    int discoveries=0,phases=0,native_calls=0;int group=0,visits=0,obligations=0,factorizations=0,trials=0,negative=0,numeric=0,reused=0,point_calls=0,point_reused=0,certifications=0;bool tight=true;std::size_t emitted=0;
    for(const auto & g:data.at("groups")) {std::vector<Query> queries;std::map<int,Json> source;
      for(const auto & x:g.at("queries")) {const auto c=x.at("constant_interval");queries.push_back({x.at("leaf"),x.at("revision"),x.at("q").get<std::vector<double>>(),{c.at(0).get<double>(),c.at(1).get<double>()}});if(!source.emplace(x.at("leaf").get<int>(),x).second) {throw std::runtime_error("DUPLICATE_LEAF");}}
      const auto result=frame.solve(group,queries,[&](int leaf){const auto & x=source.at(leaf);const auto found=backend.discover(leaf,x.at("q").get<std::vector<double>>(),watchdog);++discoveries;phases+=found.phase_called;native_calls+=found.support.native_called+found.phase.native_called;
        emit({{"record","discovery"},{"group",group},{"leaf",leaf},{"revision",x.at("revision")},{"q",x.at("q")},{"admitted",found.oracle.admitted},{"reason",found.reason},
          {"support",raw(found.support)},{"phase_called",found.phase_called},{"phase",found.phase_called?raw(found.phase):Json(nullptr)},
          {"lower",{{"valid",found.lower.valid},{"numeric_gate",found.lower.numeric_gate},{"kind",found.lower.kind},{"point",found.lower.point},{"center",found.lower.center},{"tau",found.lower.tau},{"value",{found.lower.value.lo,found.lower.value.hi}}}},
          {"point_interval",intervals(found.oracle.point)}});return found.oracle;},data.at("now"),watchdog);
      Json families=Json::array();for(;emitted<frame.families().size();++emitted) {const auto & f=frame.families()[emitted];families.push_back({{"id",emitted},{"axis",f.axis},{"columns",f.columns},{"original_rows",f.rows},{"source_group",f.source_group},{"source_leaf",f.source_leaf},{"rows",f.ids}});}
      Json proofs=Json::array(),events=Json::array();for(const auto & p:result.proofs) {proofs.push_back({{"leaf",p.leaf},{"family",p.family},{"rows",p.rows},{"weights",p.weights},{"residual",intervals(p.residual)},{"upper",p.upper}});}
      for(const auto & v:result.visits) {events.push_back({{"leaf",v.leaf},{"family",v.family},{"before",v.before},{"weights",v.weights},{"point_interval",intervals(v.point)}});}
      emit({{"record","group"},{"id",group},{"axis",g.at("axis")},{"context",g.at("context")},{"cohort",g.at("cohort")},{"families_added",families},{"visits",events},{"proofs",proofs},
        {"lower",result.lower},{"lower_group",result.lower_group},{"lower_leaf",result.lower_leaf},{"upper",result.upper},{"tight",result.tight},{"math_ms",result.math_ms},
        {"factorizations",result.factorizations},{"trials",result.trials},{"negative_rejections",result.negative_rejections},{"numeric_rejections",result.numeric_rejections},
        {"trial_reuses",result.trial_reuses},{"point_dot_calls",result.point_dot_calls},{"point_reuses",result.point_reuses},{"proof_certifications",result.proof_certifications}});
      ++group;visits+=result.visits.size();obligations+=queries.size();math_ms+=result.math_ms;factorizations+=result.factorizations;trials+=result.trials;negative+=result.negative_rejections;numeric+=result.numeric_rejections;
      reused+=result.trial_reuses;point_calls+=result.point_dot_calls;point_reused+=result.point_reuses;certifications+=result.proof_certifications;tight=tight&&result.tight;if(!tight) {break;}
    }
    emit({{"record","summary"},{"models",models.size()},{"groups",group},{"visits",visits},{"obligations",obligations},{"math_ms",math_ms},{"tight",tight},{"families",frame.families().size()},
      {"factorizations",factorizations},{"trials",trials},{"negative_rejections",negative},{"numeric_rejections",numeric},{"new_lp_calls",native_calls},{"discoveries",discoveries},{"phases",phases},{"source_gate_pass",false},
      {"trial_reuses",reused},{"point_dot_calls",point_calls},{"point_reuses",point_reused},{"proof_certifications",certifications},
      {"elapsed_before_summary_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()}});return tight?0:1;
  } catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
