// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "transaction.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <fstream>
#include <future>
#include <filesystem>
#include <sstream>
#include <optional>
#include <iostream>
#include <set>
namespace d=aruco_precision_landing_cpp::demand_publication_offline;
namespace j=aruco_precision_landing_cpp::prediction_journal_offline;
using Json=nlohmann::json;
/**
 * @brief 唯一固定193静态必要事务，实际冷准备/所有证明/200cell/基线/输出全计费。
 * @param argv 原完整输入与原owner身份映射路径，由冻结父进程另核精确散列。
 * @return 所有owner数学事务完成0，否则1；全部窗口/成本门由独立读者判定。
 * @note 原观测→发布/交接/命令采用未执行，保持null；不运行控制或授源资格。
 */
int main(int argc,char ** argv)
{
  using Clock=d::p::d::Clock;const auto start=Clock::now();auto core=start;std::optional<j::Writer> writer;
  try {
    if(argc!=4) {throw std::invalid_argument("fixed input, original owner mapping and new owner journal directory required");}std::ifstream file(argv[1]),map_file(argv[2]);Json input,assignment;file>>input;map_file>>assignment;
    if(input.at("origin")!=1009.65||input.at("a")!=.155||input.at("b")!=.16||input.at("axes").size()!=6||input.at("reference_axes").size()!=6||assignment.at("owners").size()!=12||assignment.at("frame")!=193||assignment.at("origin")!=input.at("origin")||assignment.at("identity_metadata_only")!=true) {throw std::invalid_argument("original fixed193 identities required");}
    const std::array<int,6> counts{1,1,3,1,3,3};std::set<int> all,covered;std::size_t owner=0;
    for(int axis=0;axis<6;++axis) {for(const auto & m:input.at("axes").at(axis).at("models")) {if(!all.insert(m.at("id").get<int>()).second) {throw std::invalid_argument("duplicate global model");}}
      for(int local=0;local<counts[axis];++local,++owner) {const auto & a=assignment.at("owners").at(owner);if(a.at("axis")!=axis||a.at("owner")!=local||a.at("count")!=counts[axis]) {throw std::invalid_argument("original ordered owners required");}
        for(int id:a.at("model_ids").get<std::vector<int>>()) {if(!covered.insert(id).second) {throw std::invalid_argument("duplicate owner leaf");}}}}
    if(all.size()!=275||all!=covered) {throw std::invalid_argument("all275 exactly once required");}
    core=Clock::now();writer.emplace(std::cout,true,true);const auto deadline=core+std::chrono::seconds(1);d::Mean means{};
    for(int axis=0;axis<6;++axis) {means[axis]=input.at("reference_axes").at(axis).at("curve").at("mean_pva").get<std::array<double,3>>();}
    writer->write({{"record","setup"},{"origin",input.at("origin")},{"owners",12},{"models",275},{"span",{0.,.16}},{"original_model_owner_partition",true},{"source_gate_pass",false},{"adoptable",false},{"weight_encoding","sparse_f64_v1"}});
    std::array<std::future<d::Transaction>,12> futures;for(int id=0;id<12;++id) {futures[id]=std::async(std::launch::async,[&,id]{return d::transact(input,assignment.at("owners").at(id),core,deadline,(std::filesystem::path(argv[3])/("owner"+std::to_string(id)+".cpj")).string());});}
    std::array<d::Transaction,12> results;bool complete=true;int native=0,phases=0,groups=0,coefficients=0;std::vector<d::Leaf> leaves;
    for(int id=0;id<12;++id) {results[id]=futures[id].get();const auto & r=results[id];complete&=r.complete;native+=r.native_calls;phases+=r.phases;groups+=r.groups;coefficients+=r.coefficients;if(r.complete) {leaves.insert(leaves.end(),r.leaves.begin(),r.leaves.end());}}
    const auto joined_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-core).count();const double joined=joined_ns/1e6;
    for(int id=0;id<12;++id) {const auto & r=results[id];std::ifstream source(std::filesystem::path(argv[3])/("owner"+std::to_string(id)+".cpj"),std::ios::binary);std::ostringstream payload;payload<<source.rdbuf();const auto journal=payload.str();if(journal.size()<8||journal.compare(0,8,"CPJCB001")) {throw std::runtime_error("owner journal magic");}std::cout.write(journal.data()+8,journal.size()-8);
      writer->write({{"record","owner_clock"},{"id",id},{"axis",assignment["owners"][id]["axis"]},{"owner",assignment["owners"][id]["owner"]},{"begin_ms",r.begin_ms},{"finish_ms",r.finish_ms},{"begin_ns",r.begin_ns},{"finish_ns",r.finish_ns},{"complete",r.complete}});}
    if(complete) {const auto predicted=d::envelope(leaves,means,input.at("origin"));const auto baseline=aruco_precision_landing_cpp::persistent_forest_offline::continuous_snapshot(input.at("reference_axes"),input.at("origin"),aruco_precision_landing_cpp::native_continuous_offline::Envelope{},true);
      writer->write({{"record","comparison"},{"new_snapshot",predicted},{"baseline",baseline},{"gates_deferred_to_independent_reader",true}});}
    writer->write({{"record","summary"},{"all_owners_complete",complete},{"groups",groups},{"business_directions",complete?Json(144):Json(nullptr)},{"coefficients",coefficients},{"native_calls",native},{"phases",phases},{"joined_ms",joined},{"joined_ns",joined_ns},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false},{"observation_to_publication_ms",nullptr},{"handover_ms",nullptr},{"command_adoption_ms",nullptr}},true);
    const auto end=Clock::now();const auto dom_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(core-start).count(),core_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(end-core).count(),internal_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(end-start).count();
    std::cerr<<Json{{"record","timing"},{"dom_ns",dom_ns},{"core_ns",core_ns},{"internal_ns",internal_ns},{"dom_ms",dom_ns/1e6},{"core_inclusive_ms",core_ns/1e6},{"internal_inclusive_ms",internal_ns/1e6}}.dump()<<'\n';return complete?0:1;
  }catch(const std::exception & e) {if(!writer) {writer.emplace(std::cout,true,true);}writer->write({{"record","failure"},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}},true);std::cerr<<Json{{"record","failure"},{"reason",e.what()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()}}.dump()<<'\n';return 1;}
}
