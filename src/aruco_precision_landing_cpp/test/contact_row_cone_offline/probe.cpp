// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "kernel.hpp"
#include "../contact_joint_dual_lift_offline/wire.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
using namespace aruco_precision_landing_cpp::row_cone_offline;
using Json=nlohmann::json;
using aruco_precision_landing_cpp::joint_dual_lift_offline::emit;
namespace
{
std::vector<Interval> box(const Json & a) {std::vector<Interval> out;for(const auto & p:a) {out.emplace_back(p.at(0).get<double>(),p.at(1).get<double>());}return out;}
Json intervals(const std::vector<Interval> & a) {Json out=Json::array();for(auto v:a) {out.push_back({v.lo,v.hi});}return out;}
}
/** @brief 单次已付oracle必要回放，真实QR/试算/编码保留；不登记源或产生控制命令。 */
int main(int argc,char ** argv)
{
  const auto start=Clock::now();
  try {
    if(argc!=2) {throw std::runtime_error("INPUT_PATH_REQUIRED");}std::ifstream input(argv[1]);Json data;input>>data;
    std::vector<Model> models;for(const auto & x:data.at("models")) {const auto & p=x.at("problem");models.push_back({x.at("id"),x.at("axis"),x.at("revision"),{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()}});}
    Frame frame;const auto begin=Clock::now();frame.synchronize(data.at("generation"),data.at("observed"),data.at("now"),data.at("deadline"),models);
    double math_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();const auto watchdog=Clock::now()+std::chrono::seconds(1);
    int group=0,visits=0,obligations=0,factorizations=0,trials=0,negative=0,numeric=0,reused=0,point_calls=0,point_reused=0,certifications=0;bool tight=true;std::size_t emitted=0;
    for(const auto & g:data.at("groups")) {std::vector<Query> queries;std::map<int,Json> source;
      for(const auto & x:g.at("queries")) {const auto c=x.at("constant_interval");queries.push_back({x.at("leaf"),x.at("revision"),x.at("q").get<std::vector<double>>(),{c.at(0).get<double>(),c.at(1).get<double>()}});if(!source.emplace(x.at("leaf").get<int>(),x).second) {throw std::runtime_error("DUPLICATE_LEAF");}}
      const auto result=frame.solve(group,queries,[&](int leaf){const auto & x=source.at(leaf);return Oracle{x.at("oracle_admitted"),x.at("dual").get<std::vector<double>>(),box(x.at("point_interval"))};},data.at("now"),watchdog);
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
      {"factorizations",factorizations},{"trials",trials},{"negative_rejections",negative},{"numeric_rejections",numeric},{"new_lp_calls",0},{"source_gate_pass",false},
      {"trial_reuses",reused},{"point_dot_calls",point_calls},{"point_reuses",point_reused},{"proof_certifications",certifications},
      {"elapsed_before_summary_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()}});return tight?0:1;
  } catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
