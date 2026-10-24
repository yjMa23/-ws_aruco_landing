// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
using Clock=std::chrono::steady_clock;
namespace
{
double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
void emit(const p::Json & record) {std::cout<<record.dump()<<'\n'<<std::flush;if(!std::cout.good()) {throw std::runtime_error("output failed");}}
p::Json spec(const aruco_precision_landing_cpp::incremental_halfspace_offline::Specification & s)
{return {{"first",s.first},{"reference",s.reference},{"offset",s.offset},{"amplitude",s.amplitude},{"frequency",s.frequency},{"radius",s.radius},{"harmonic",s.harmonic},{"product_factor",s.product_factor},{"scale",s.scale}};}
}
/** @brief 同一真实快照后78条积压的唯一配对；离线数学时钟，不提供命令采用资格。 */
int main(int argc,char ** argv)
{
  const auto start=Clock::now();
  try {
    if(argc!=2) {throw std::invalid_argument("ORIGINAL_FRAMES_REQUIRED");}std::ifstream input(argv[1]);p::Json frames;input>>frames;
    if(frames.size()!=194) {throw std::invalid_argument("ORIGINAL194_REQUIRED");}
    std::array<p::History,6> initial,pending;
    for(int i=0;i<194;++i) {const auto & f=frames.at(i);if(f.at("id")!=i||f.at("episode")!=0||f.at("tick")!=i||f.at("time")!=1000.+i*.05||f.at("recapture")!=0) {throw std::invalid_argument("ORIGINAL_FRAME_IDENTITY");}
      if(f.at("available").get<int>()==1) {for(int j=0;j<6;++j) {(i<=100?initial[j]:pending[j]).push_back({f.at("time"),f.at("values").at(j),f.at("errors").at(j)});}}
    }
    std::array<double,2> initialization{},append{},prediction{};std::array<int,2> leaves{};std::array<p::Json,2> axes{p::Json::array(),p::Json::array()};
    for(int axis=0;axis<6;++axis) {
      if(initial[axis].size()!=93||pending[axis].size()!=78) {throw std::invalid_argument("ORIGINAL_SAMPLE_COVERAGE");}
      std::string stage="snapshot";std::array<std::unique_ptr<p::Axis>,2> models;
      for(int mode=0;mode<2;++mode) {
        const auto begin=Clock::now();models[mode]=std::make_unique<p::Axis>(axis,initial[axis],1005.,[&,mode](p::Json event){emit({{"record","event"},{"mode",mode},{"stage",stage},{"axis",axis},{"payload",event}});},true,true,[&,mode](const p::ProposalView & v) {
          if(stage=="snapshot"&&v.coefficients) {return;}
          emit({{"record","model"},{"mode",mode},{"stage",stage},{"axis",v.axis},{"leaf",v.leaf},{"samples",v.samples},{"rhs_revision",v.revision},{"observed",v.observed},
            {"coefficients",v.coefficients},{"queries_accepted",v.queries_accepted},{"spec",spec(v.spec)},{"problem",{{"columns",v.problem.columns},{"a",v.problem.a},{"b",v.problem.b}}},{"results",v.results}});
        });
        const auto snapshot=models[mode]->predict(1005.,true,true);if(!snapshot.at("complete").get<bool>()) {throw std::runtime_error("SNAPSHOT_PREDICTION_FAILURE");}initialization[mode]+=elapsed(begin);
      }
      stage="final";
      for(int mode=0;mode<2;++mode) {
        const auto begin=Clock::now();std::size_t calls=0;
        if(mode==0) {for(const auto & x:pending[axis]) {models[mode]->append(x);}}
        else {calls=models[mode]->append_many(pending[axis]);leaves[mode]+=calls;}
        const double app=elapsed(begin);append[mode]+=app;const auto predicted=Clock::now();auto result=models[mode]->predict(1009.65,true,true);const double pred=elapsed(predicted);prediction[mode]+=pred;
        emit({{"record","axis"},{"mode",mode},{"axis",axis},{"pending_samples",pending[axis].size()},{"append_api_calls",mode==0?78:1},{"bulk_leaf_appends",mode==1?p::Json(calls):p::Json(nullptr)},{"append_s",app},{"prediction_s",pred},{"result",result}});
        if(!result.at("complete").get<bool>()) {throw std::runtime_error("CURRENT_PREDICTION_FAILURE");}axes[mode].push_back(std::move(result));
      }
    }
    aruco_precision_landing_cpp::native_continuous_offline::Envelope envelope;std::array<double,2> continuous{};
    for(int mode=0;mode<2;++mode) {const auto begin=Clock::now();const auto value=p::continuous_snapshot(axes[mode],1009.65,envelope,true);continuous[mode]=elapsed(begin);emit({{"record","continuous"},{"mode",mode},{"value",value},{"continuous_s",continuous[mode]}});}
    emit({{"record","summary"},{"models",275},{"samples_initial",93},{"samples_pending",78},{"new_physical_rows",42900},{"bulk_append_calls",leaves[1]},
      {"initialization_s",initialization},{"append_s",append},{"prediction_s",prediction},{"continuous_s",continuous},{"before_summary_s",elapsed(start)},
      {"H_s",0},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}});
  }catch(const std::exception & e) {std::cerr<<p::Json{{"error",e.what()}}.dump()<<'\n';return 1;}
}
