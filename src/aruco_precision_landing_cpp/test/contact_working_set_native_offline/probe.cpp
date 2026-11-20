// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "support.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <future>
#include <iostream>
#include <map>
#include <mutex>
namespace w=aruco_precision_landing_cpp::working_set_native_offline;
using Json=nlohmann::json;
namespace
{
Json intervals(const std::vector<w::I> & v) {Json out=Json::array();for(auto x:v) {out.push_back({x.lo,x.hi});}return out;}
Json raw(const aruco_precision_landing_cpp::native_support_offline::Result & r)
{return {{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"primal",r.primal},{"dual",r.dual},{"bound",r.valid?Json(r.certified_bound):Json(nullptr)},{"prepare_s",r.prepare_s},{"solve_s",r.solve_s},{"certify_s",r.certify_s},{"total_s",r.total_s}};}
Json result(const w::Result & r)
{
  Json steps=Json::array();for(const auto & s:r.steps) {steps.push_back({{"rows",s.rows},{"added",s.added},{"full_fallback",s.full_fallback},{"full_numeric",s.full_numeric},{"scan_max",s.scan_max},{"raw",raw(s.raw)}});}
  const auto & p=r.purification;
  return {{"valid",r.valid},{"reason",r.reason},{"upper",r.valid?Json(r.upper):Json(nullptr)},{"rows",r.rows},{"weights",r.weights},{"primal",r.primal},{"residual",intervals(r.residual)},{"steps",steps},{"full_scans",r.full_scans},{"scan_row_tests",r.scan_row_tests},{"numeric_checks",r.numeric_checks},{"used_full_fallback",r.used_full_fallback},{"whole_s",r.total_s},
    {"purification",{{"valid",p.valid},{"tight",p.tight},{"reason",p.reason},{"rows",p.rows},{"weights",p.weights},{"upper",p.valid?Json(p.upper):Json(nullptr)},{"total_s",p.total_s}}}};
}
struct Owner {int index{},models{},queries{},native{},failures{},fallbacks{};w::Clock::time_point begin,end;};
}
/** @brief 固定原分区的必要数学业务；不接观测源/控制器，任何失败前缀原样输出。 */
int main(int argc,char ** argv)
{
  const auto parent=w::Clock::now();std::mutex mutex;
  auto emit=[&](const Json & value) {std::lock_guard<std::mutex> lock(mutex);std::cout<<value.dump()<<std::endl;};
  try {
    if(argc!=3||std::string(argv[1])!="--math-only") {throw std::runtime_error("MATH_ONLY_REQUIRED");}
    std::ifstream file(argv[2]);Json input;file>>input;const auto core=w::Clock::now();
    if(input.at("kind")!="working_set_full_P_necessary193"||input.at("models").size()!=275||input.at("owners").size()!=12) {throw std::runtime_error("FIXED_ORIGINAL_BUSINESS_REQUIRED");}
    std::map<int,const Json *> models;for(const auto & m:input.at("models")) {if(!models.emplace(m.at("id"),&m).second) {throw std::runtime_error("DUPLICATE_MODEL");}}
    const auto deadline=core+std::chrono::seconds(3);std::vector<std::future<Owner>> jobs;int index=0;
    for(const auto & assignment:input.at("owners")) {const int own=index++;jobs.push_back(std::async(std::launch::async,[&,own,assignment]() {
        Owner out;out.index=own;out.begin=w::Clock::now();
        try {
          for(int id:assignment.at("model_ids").get<std::vector<int>>()) {
            const auto & m=*models.at(id);if(m.at("axis")!=assignment.at("axis")) {throw std::runtime_error("OWNER_AXIS_IDENTITY");}Json record={{"record","model"},{"owner",own},{"id",id},{"axis",m.at("axis")},{"coefficient",Json::array()},{"position",Json::array()}};bool healthy=true;
            for(const std::string stage:{"coefficient","position"}) {
              if(stage=="coefficient"&&m.at(stage).is_null()) {continue;}const auto & item=m.at(stage);const auto & p=item.at("problem");w::Problem problem{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()};
              w::Session session(problem,item.at("revision"),m.at("generation"),m.at("observed"));int ordinal=0;
              for(const auto & q:item.at("queries")) {auto r=session.support(q.get<std::vector<double>>(),item.at("revision"),m.at("generation"),m.at("observed"),deadline);++out.queries;out.native+=r.steps.size();out.fallbacks+=r.used_full_fallback;auto value=result(r);value["ordinal"]=ordinal++;record[stage].push_back(std::move(value));
                if(!r.valid) {healthy=false;++out.failures;break;}}
              if(!healthy) {break;}
            }
            record["complete"]=healthy;emit(record);++out.models;
          }
          emit({{"record","owner_end"},{"owner",own},{"models",out.models},{"queries",out.queries},{"native",out.native},{"failures",out.failures},{"fallbacks",out.fallbacks}});
        }catch(const std::exception & e) {++out.failures;emit({{"record","owner_failure"},{"owner",own},{"reason",e.what()},{"models",out.models},{"queries",out.queries},{"native",out.native}});}
        out.end=w::Clock::now();return out;
      }));}
    Json owners=Json::array();int query_count=0,native_count=0,failures=0;for(auto & job:jobs) {const auto o=job.get();owners.push_back({{"owner",o.index},{"models",o.models},{"queries",o.queries},{"native",o.native},{"failures",o.failures},{"fallbacks",o.fallbacks},{"complete_through_owner_end_flush_ns",std::chrono::duration_cast<std::chrono::nanoseconds>(o.end-o.begin).count()}});query_count+=o.queries;native_count+=o.native;failures+=o.failures;}
    const auto end=w::Clock::now();emit({{"record","summary"},{"owners",owners},{"queries",query_count},{"native",native_count},{"failures",failures},{"complete",failures==0&&query_count==2188},{"core_through_owners_ns",std::chrono::duration_cast<std::chrono::nanoseconds>(end-core).count()},{"through_input_and_owners_ns",std::chrono::duration_cast<std::chrono::nanoseconds>(end-parent).count()},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}});return failures==0&&query_count==2188?0:1;
  }catch(const std::exception & e) {emit({{"record","failure"},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}});return 1;}
}
