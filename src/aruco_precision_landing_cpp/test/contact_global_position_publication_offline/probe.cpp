// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "publication.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <optional>
#include <set>
#include <sstream>
namespace g=aruco_precision_landing_cpp::global_position_publication_offline;
namespace j=aruco_precision_landing_cpp::prediction_journal_offline;
using Json=nlohmann::json;
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::invalid_argument(why);}}
void merge(const std::filesystem::path & path)
{std::ifstream source(path,std::ios::binary);std::ostringstream buffer;buffer<<source.rdbuf();const auto raw=buffer.str();need(raw.size()>=8&&raw.compare(0,8,"CPJCB001")==0,"RETAINED_JOURNAL_MAGIC");std::cout.write(raw.data()+8,raw.size()-8);}
}
/**
 * @brief 原12冷准备→6全轴需求→完整200cell/比较/实际输出，唯一固定193必要事务。
 * @param argv 固定模式input/mapping/新日志目录；--synthetic显式限制≤12叶，仅供单元异常。
 * @return 完整数学业务0，失败1；完整成本/窗口门由独立读者判定，无源/控制资格。
 * @note 每个原owner计时包含等待及所属轴全部工作，所有线程/前缀均收齐；无GT/命令。
 */
int main(int argc,char ** argv)
{
  using Clock=g::Clock;const auto start=Clock::now();auto core=start;std::optional<j::Writer> writer;
  try {const bool synthetic=argc==3&&std::string(argv[1])=="--synthetic";need(synthetic||argc==4,"fixed input mapping new journal directory, or --synthetic small_input required");
    std::ifstream input_file(argv[synthetic?2:1]);Json loaded;input_file>>loaded;const Json input=synthetic?loaded.at("source"):loaded;Json mapping;std::filesystem::path directory;
    if(synthetic) {need(loaded.at("synthetic")==true,"SYNTHETIC_ONLY");mapping=loaded.at("mapping");directory=loaded.at("journal_directory").get<std::string>();}else {std::ifstream map_file(argv[2]);map_file>>mapping;directory=argv[3];}
    need(input.at("origin")==1009.65&&input.at("axes").size()==6&&input.at("reference_axes").size()==6,"ORIGINAL_REFERENCE");const auto assignments=mapping.at("owners");need(!assignments.empty()&&assignments.size()<=12,"OWNER_COUNT");std::set<int> all,covered;int harmonic=0;
    for(int axis=0;axis<6;++axis) {for(const auto & m:input.at("axes").at(axis).at("models")) {need(all.insert(m.at("id").get<int>()).second,"DUPLICATE_GLOBAL_ID");harmonic+=m.at("spec").at("harmonic").get<bool>();}}
    if(!synthetic) {need(all.size()==275&&assignments.size()==12&&input.at("a")==.155&&input.at("b")==.16&&mapping.at("frame")==193&&mapping.at("origin")==1009.65&&mapping.at("identity_metadata_only")==true,"ORIGINAL_FIXED193");const std::array<int,6> counts{1,1,3,1,3,3};int id=0;for(int axis=0;axis<6;++axis) {for(int local=0;local<counts[axis];++local,++id) {need(assignments[id].at("axis")==axis&&assignments[id].at("owner")==local&&assignments[id].at("count")==counts[axis],"ORIGINAL_ORDERED_PARTITIONS");}}}
    else {need(all.size()<=12,"SMALL_SYNTHETIC_ONLY");}
    for(const auto & a:assignments) {for(int id:a.at("model_ids").get<std::vector<int>>()) {need(covered.insert(id).second,"DUPLICATE_PARTITION_MEMBER");}}need(all==covered,"EXACT_FULL_POPULATION");need(std::filesystem::is_directory(directory),"NEW_JOURNAL_DIRECTORY_REQUIRED");
    core=Clock::now();writer.emplace(std::cout,true,true);const auto deadline=core+std::chrono::seconds(1);const int count=assignments.size();g::Mean means{};for(int axis=0;axis<6;++axis) {means[axis]=input.at("reference_axes").at(axis).at("curve").at("mean_pva").get<std::array<double,3>>();}
    writer->write({{"record","setup"},{"origin",1009.65},{"owners",count},{"models",all.size()},{"span",{0.,.16}},{"original_model_owner_partition",true},{"source_gate_pass",false},{"adoptable",false},{"weight_encoding","sparse_f64_v1"}});
    std::vector<std::future<g::Owner>> prep;for(int id=0;id<count;++id) {prep.push_back(std::async(std::launch::async,[&,id]{return g::prepare(input,assignments[id],id,core,deadline,(directory/("owner"+std::to_string(id)+".cpj")).string());}));}
    std::vector<g::Owner> owners(count);bool complete=true;for(int id=0;id<count;++id) {try {owners[id]=prep[id].get();}catch(const std::exception & e) {owners[id].index=id;owners[id].axis=assignments[id].at("axis");writer->write({{"record","prepare_exception"},{"owner_index",id},{"reason",e.what()}});}complete&=owners[id].ready;}
    const auto prepared_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-core).count();std::array<std::future<g::AxisResult>,6> tasks;
    for(int axis=0;axis<6;++axis) {tasks[axis]=std::async(std::launch::async,[&,axis]{std::vector<g::Owner *> selected;for(auto & o:owners) {if(o.axis==axis) {selected.push_back(&o);}}return g::transact(input,axis,selected,core,deadline,(directory/("axis"+std::to_string(axis)+".cpj")).string());});}
    std::array<g::AxisResult,6> results;std::vector<g::Leaf> leaves;int groups=0,coefficients=0;for(int axis=0;axis<6;++axis) {try {results[axis]=tasks[axis].get();}catch(const std::exception & e) {results[axis].axis=axis;results[axis].finish_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-core).count();writer->write({{"record","axis_exception"},{"axis",axis},{"reason",e.what()}});}const auto & r=results[axis];complete&=r.complete;groups+=r.groups;coefficients+=r.coefficients;if(r.complete) {leaves.insert(leaves.end(),r.leaves.begin(),r.leaves.end());}}
    const auto joined_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-core).count();int native=0,phases=0,uppers=0,lowers=0;
    for(int id=0;id<count;++id) {const auto & o=owners[id];merge(directory/("owner"+std::to_string(id)+".cpj"));native+=o.native_calls;phases+=o.phases;uppers+=o.upper_calls;lowers+=o.lower_calls;
      const auto finish=o.axis>=0&&o.axis<6?std::max(o.ready_ns,results[o.axis].finish_ns):o.ready_ns;writer->write({{"record","owner_clock"},{"id",id},{"axis",o.axis},{"owner",o.local},{"begin_ns",o.begin_ns},{"ready_ns",o.ready_ns},{"finish_ns",finish},{"upper_calls",o.upper_calls},{"lower_calls",o.lower_calls},{"native_calls",o.native_calls},{"phases",o.phases},{"complete",o.ready&&results[o.axis].complete},{"includes_wait_copy_coordination_and_axis_output",true}});}
    for(int axis=0;axis<6;++axis) {merge(directory/("axis"+std::to_string(axis)+".cpj"));writer->write({{"record","axis_clock"},{"axis",axis},{"begin_ns",results[axis].begin_ns},{"finish_ns",results[axis].finish_ns},{"complete",results[axis].complete}});}
    complete=complete&&groups==24&&coefficients==4*harmonic&&leaves.size()==all.size();if(complete) {const auto predicted=g::envelope(leaves,means,1009.65);const auto baseline=aruco_precision_landing_cpp::persistent_forest_offline::continuous_snapshot(input.at("reference_axes"),1009.65,aruco_precision_landing_cpp::native_continuous_offline::Envelope{},true);writer->write({{"record","comparison"},{"new_snapshot",predicted},{"baseline",baseline},{"gates_deferred_to_independent_reader",true}});}
    writer->write({{"record","summary"},{"all_axes_complete",complete},{"groups",groups},{"business_directions",complete?Json(24):Json(nullptr)},{"coefficients",coefficients},{"required_coefficients",4*harmonic},{"endpoint_certificates",complete?Json(4*all.size()):Json(nullptr)},{"native_calls",native},{"phases",phases},{"upper_calls",uppers},{"lower_calls",lowers},{"prepared_ns",prepared_ns},{"joined_ns",joined_ns},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false},{"observation_to_publication_ms",nullptr},{"handover_ms",nullptr},{"command_adoption_ms",nullptr}},true);
    const auto end=Clock::now();const auto dom=std::chrono::duration_cast<std::chrono::nanoseconds>(core-start).count(),paid=std::chrono::duration_cast<std::chrono::nanoseconds>(end-core).count(),internal=std::chrono::duration_cast<std::chrono::nanoseconds>(end-start).count();std::cerr<<Json{{"record","timing"},{"dom_ns",dom},{"core_ns",paid},{"internal_ns",internal}}.dump()<<'\n';return complete?0:1;
  }catch(const std::exception & e) {if(!writer) {writer.emplace(std::cout,true,true);}writer->write({{"record","failure"},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}},true);std::cerr<<Json{{"record","failure"},{"reason",e.what()},{"internal_ns",std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-start).count()}}.dump()<<'\n';return 1;}
}
