// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_purified_transaction_offline/provider.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <exception>
#include <memory>
#include <fstream>
#include <future>
#include <iostream>
namespace q=aruco_precision_landing_cpp::physical_interpolation_offline;
namespace provider=aruco_precision_landing_cpp::purified_transaction_offline;
namespace n=aruco_precision_landing_cpp::native_continuous_offline;
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
using Json=nlohmann::json;
using I=q::c::I;
/**
 * @brief 不可变拥有/独立参考重叠执行：六轴/275P有符号行族非负展开现场事务：全部发现/认证/物理插值/输出完整付费。
 * @param argv 原白名单输入路径，无归档point/λ/GT。
 * @return 数学/本cell改善全部通过为0，否则1；成本由父读者独立判定，无控制副作用。
 */
int main(int argc,char ** argv)
{
  using Clock=q::d::Clock;const auto start=Clock::now();auto core=start;aruco_precision_landing_cpp::prediction_journal_offline::Writer writer(std::cout,true);
  try {
    if(argc!=2) {throw std::invalid_argument("one fixed input required");}std::ifstream file(argv[1]);Json input;file>>input;core=Clock::now();const auto watchdog=core+std::chrono::seconds(1);
    const double origin=input.at("origin"),a=input.at("a"),b=input.at("b");if(origin!=1009.65||a!=.155||b!=.160||input.at("axes").size()!=6||input.at("reference_axes").size()!=6) {throw std::invalid_argument("fixed complete case required");}
    std::array<std::shared_ptr<const q::Axis>,6> axes;std::size_t models=0;for(int j=0;j<6;++j) {axes[j]=std::make_shared<const q::Axis>(q::prepare(input.at("axes").at(j),input.at("reference_axes").at(j),origin,a,b));if(axes[j]->axis!=j) {throw std::invalid_argument("ordered six axes required");}models+=axes[j]->models.size();}
    if(models!=275) {throw std::invalid_argument("all original275 required");}
    writer.write({{"record","setup"},{"origin",origin},{"a",a},{"b",b},{"models",models},{"owners",12},{"physical_curve_interpolation",true},{"not_full_LP_curve_bound",true},{"live_current_native_purification",true},{"completed_original_families",true},{"deferred_families",true},{"weight_encoding","sparse_f64_v1"}});
    std::array<std::future<q::Result>,12> futures;for(int id=0;id<12;++id) {futures[id]=std::async(std::launch::async,[&,id] {return q::solve(*axes[id/2],id%2*2-1,core,watchdog,[&,id](int leaf,const std::vector<double> & direction,q::d::Upper & u,Clock::time_point deadline) {return provider::transform(axes[id/2]->models.at(leaf),direction,u,deadline);},q::SupportExecution::CompletedFamily,std::shared_ptr<const std::vector<q::d::Model>>(axes[id/2],&axes[id/2]->models));});}
    // 只读原参考与owner无数据依赖；异常延后到收齐原失败前缀之后处理。
    Json baseline;std::exception_ptr baseline_error;try {baseline=p::continuous_snapshot(input.at("reference_axes"),origin,n::Envelope{},true);}catch(...) {baseline_error=std::current_exception();}
    std::array<q::Result,12> results;bool complete=true;int groups=0,obligations=0,curves=0,upper_calls=0,lower_calls=0,native_calls=0,phases=0;
    for(int id=0;id<12;++id) {results[id]=futures[id].get();complete&=results[id].complete;groups+=results[id].groups;obligations+=results[id].groups*axes[id/2]->models.size();curves+=results[id].curves;upper_calls+=results[id].upper_calls;lower_calls+=results[id].lower_calls;native_calls+=results[id].native_calls;phases+=results[id].phases;}
    const double joined=std::chrono::duration<double,std::milli>(Clock::now()-core).count();
    // 各子流保持原CPJ记录/顺序；仅省去重复magic，失败前缀也完整并入，不选快轴。
    for(int id=0;id<12;++id) {const auto & r=results[id];if(r.journal.size()<8||r.journal.compare(0,8,"CPJCB001")) {throw std::runtime_error("invalid owner journal");}
      std::cout.write(r.journal.data()+8,r.journal.size()-8);writer.write({{"record","owner_clock"},{"axis",id/2},{"sign",id%2*2-1},{"begin_ms",r.begin_ms},{"finish_ms",r.finish_ms},{"complete",r.complete}});}
    bool math=false,improved=false;
    if(complete) {
      if(baseline_error) {std::rethrow_exception(baseline_error);}const auto & old=baseline.at("cells").at(31);n::Cell cell{};cell.left=a;cell.right=b;Json gaps=Json::array(),upper=Json::array(),lower=Json::array();math=true;
      for(int j=0;j<6;++j) {for(int d=0;d<3;++d) {cell.error[j][d]=I(old.at("axis_error").at(j).at(d).at(0).get<double>(),old.at("axis_error").at(j).at(d).at(1).get<double>());}
        cell.error[j][0]=I(-results[2*j].upper,results[2*j+1].upper);Json g=Json::array(),u=Json::array(),l=Json::array();for(int side=0;side<2;++side) {const auto & r=results[2*j+side];const double gap=(I(r.upper)-I(r.lower)).hi;math&=gap>=0.&&gap<=50e-6;g.push_back(gap);u.push_back(r.upper);l.push_back(r.lower);}gaps.push_back(g);upper.push_back(u);lower.push_back(l);}
      n::state_error_balls(cell,baseline.at("rate").at(0),baseline.at("rate").at(1));std::array<I,3> angles;for(int j=0;j<3;++j) {angles[j]=n::quadratic_reference(axes[j+3]->mean,0,I(a,b))+I(-2e-10,2e-10);}
      const double budget=p::ideal_gap_budget(angles,cell),old_budget=old.at("ideal_gap_budget_m");improved=budget<.005&&old_budget-budget>=.0005;Json errors=Json::array();for(const auto & axis:cell.error) {Json row=Json::array();for(auto e:axis) {row.push_back({e.lo,e.hi});}errors.push_back(row);}
      writer.write({{"record","comparison"},{"baseline",std::move(baseline)},{"new_cell",{{"start",a},{"end",b},{"axis_error",errors},{"balls",cell.balls},{"ideal_gap_budget_m",budget}}},{"upper",upper},{"lower",lower},{"gaps",gaps},{"math_gate",math},{"improvement_gate",improved}});
    }
    writer.write({{"record","summary"},{"all_owners_complete",complete},{"owners",12},{"groups",groups},{"obligations",obligations},{"interpolation_obligations",curves},{"upper_calls",upper_calls},{"lower_calls",lower_calls},{"native_calls",native_calls},{"phases",phases},{"joined_ms",joined},{"math_gate",math},{"improvement_gate",improved},{"H_s",0},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}},true);
    const auto end=Clock::now();std::cerr<<Json{{"record","timing"},{"dom_ms",std::chrono::duration<double,std::milli>(core-start).count()},{"core_inclusive_ms",std::chrono::duration<double,std::milli>(end-core).count()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(end-start).count()}}.dump()<<'\n';return complete&&math&&improved?0:1;
  }catch(const std::exception & e) {writer.write({{"record","failure"},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}},true);std::cerr<<Json{{"record","failure"},{"reason",e.what()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()}}.dump()<<'\n';return 1;}
}
