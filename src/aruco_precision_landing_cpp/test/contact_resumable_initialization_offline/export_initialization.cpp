// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_persistent_forest_offline/persistent_axis.hpp"
#include <algorithm>
#include <cstdint>
#include <ctime>
#include <iostream>
#include <stdexcept>
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
namespace
{
std::int64_t now()
{
  timespec value{};if(::clock_gettime(CLOCK_MONOTONIC,&value)!=0) {throw std::runtime_error("monotonic clock failed");}
  return value.tv_sec*1000000000LL+value.tv_nsec;
}
void emit(const p::Json & record,bool flush=false)
{
  std::cout<<record.dump()<<'\n';if(flush) {std::cout.flush();}if(!std::cout.good()) {throw std::runtime_error("output failed");}
}
}
/** @brief 真实20Hz交付的原194观测初始化开发探针；快照始终H0，不追平或产生命令。 */
int main()
{
  int id=-1,axis=0,ready_id=-1,steps=0,nodes=0;std::array<p::History,6> history;std::array<std::unique_ptr<p::Axis>,6> axes;
  std::array<std::size_t,6> snapshot_sizes{};std::int64_t previous_send=-1;
  try {
    std::string line;
    while(std::getline(std::cin,line)) {
      const auto received=now();const auto envelope=p::Json::parse(line);const auto & frame=envelope.at("frame");
      const int next=frame.at("id");const double observed=frame.at("time");const std::int64_t sent=envelope.at("send_start_ns"),scheduled=envelope.at("scheduled_ns");
      if(next!=id+1||next>=194||frame.at("episode")!=0||frame.at("tick")!=next||!std::isfinite(observed)||observed!=1000.+next*.05||sent<scheduled||sent<=previous_send||received<sent||frame.at("values").size()!=6||frame.at("errors").size()!=6||frame.at("recapture")!=0) {throw std::invalid_argument("causal frame identity");}
      id=next;previous_send=sent;const int available=frame.at("available");if(available!=0&&available!=1) {throw std::invalid_argument("availability");}
      emit({{"record","initialization_frame_start"},{"id",id},{"origin",observed},{"scheduled_ns",scheduled},{"send_start_ns",sent},{"receive_ns",received},{"H_s",0}});
      if(available) {for(int j=0;j<6;++j) {
        const double value=frame.at("values").at(j),error=frame.at("errors").at(j);
        if(!std::isfinite(value)||!std::isfinite(error)||error<=0.) {throw std::invalid_argument("observation");}
        history[j].push_back({observed,value,error});
      }}
      if(id==100) {for(int j=0;j<6;++j) {
        snapshot_sizes[j]=history[j].size();axes[j]=std::make_unique<p::Axis>(j,history[j],observed,[&](p::Json event) {
          if(event.at("record")=="bootstrap_node") {++nodes;}
          // 原证据绑定构造快照；当前执行帧由frame_start单独记录，不能冒充已追平观测。
          event["episode"]=0;event["frame_id"]=100;event["tick"]=100;event["observed_clock"]=1005.;event["axis_generation"]=0;emit(event);
        },true,true,p::ProposalSink{},true);
      }}
      int slice_steps=0;std::int64_t active_ns=0,max_step_ns=0;
      while(id>=100&&axis<6&&now()<received+35000000LL) {
        const auto start=now();axes[axis]->initialize_step();const auto duration=now()-start;active_ns+=duration;max_step_ns=std::max(max_step_ns,duration);++slice_steps;++steps;
        if(axes[axis]->initialized()) {++axis;if(axis==6) {ready_id=id;}}
      }
      const std::array<std::size_t,6> sizes{history[0].size(),history[1].size(),history[2].size(),history[3].size(),history[4].size(),history[5].size()};
      const auto completed=now();emit({{"record","initialization_frame"},{"id",id},{"origin",observed},{"scheduled_ns",scheduled},{"send_start_ns",sent},{"receive_ns",received},{"completed_ns",completed},
        {"slice_steps",slice_steps},{"active_init_ns",active_ns},{"max_step_ns",max_step_ns},{"completed_axes",axis},{"received_history_sizes",sizes},{"snapshot_history_sizes",snapshot_sizes},
        {"snapshot_id",id>=100?p::Json(100):p::Json(nullptr)},{"snapshot_observed",id>=100?p::Json(1005.):p::Json(nullptr)},
        {"all_snapshot_initialized",axis==6},{"reason",id<100?"WAIT_SNAPSHOT":axis<6?"INITIALIZING":"SNAPSHOT_INITIALIZED_NOT_CAUGHT_UP"},
        {"native_work_miss",completed-scheduled>50000000LL},{"H_s",0},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}},true);
    }
    if(id!=193) {throw std::runtime_error("incomplete original194 input");}
    emit({{"record","initialization_summary"},{"frames",194},{"snapshot_ready_id",ready_id},{"nodes",nodes},{"steps",steps},{"completed_axes",axis},{"H_s",0},{"source_gate_pass",false},{"full_offline_goal_pass",false}},true);
  }catch(const std::exception & e) {std::cerr<<p::Json{{"record","exception"},{"id",id},{"reason",e.what()}}.dump()<<'\n';return 1;}
}
