// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "continuous_snapshot.hpp"
#include "journal.hpp"
#include <chrono>
#include <iostream>
#include <memory>
#include <utility>
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
int main(int argc,char ** argv)
{
  int episode=-1,tick=-1,id=-1;double observed_clock=0.;std::array<int,6> generation{};
  try {
    const bool cbor=argc==2 && std::string(argv[1])=="--current-state-taylor-cbor-proof";
    const bool current=cbor || (argc==2 && std::string(argv[1])=="--current-state-taylor");
    const bool products=argc==1 || current;
    if(!products && (argc!=2 || std::string(argv[1])!="--rhs-only")) {throw std::invalid_argument("unsupported development source mode");}
    aruco_precision_landing_cpp::prediction_journal_offline::Writer journal(std::cout,cbor);
    const auto setup=Clock::now();aruco_precision_landing_cpp::native_continuous_offline::Envelope envelope;
    p::Json setup_record={{"record","setup"},{"envelope_construct_s",elapsed(setup)},{"observation_rhs_contraction",true},{"H_s",0}};
    if(products) {setup_record["posterior_product_bounds"]=true;}
    if(current) {setup_record["current_state_taylor"]=true;}
    journal.write(std::move(setup_record),true);
    std::array<p::History,6> history;std::array<std::unique_ptr<p::Axis>,6> axes;
    auto sink=[&](p::Json record) {
      const int axis=record["axis"];record["episode"]=episode;record["frame_id"]=id;record["tick"]=tick;record["observed_clock"]=observed_clock;record["axis_generation"]=generation[axis];journal.write(std::move(record));
    };
    std::string line;std::size_t frames=0,valid=0,bootstraps=0,recaptures=0;
    while(std::getline(std::cin,line)) {
      const auto start=Clock::now();const auto frame=p::Json::parse(line);const int next_episode=frame["episode"],next_tick=frame["tick"],next_id=frame["id"];
      const double time=frame["time"];const bool available=frame["available"].get<int>()==1,recapture=frame["recapture"].get<int>()==1;
      if(next_episode!=episode) {
        if(next_episode!=episode+1 || next_tick!=0 || (episode>=0 && tick!=600)) {throw std::invalid_argument("episode order");}
        episode=next_episode;tick=-1;generation.fill(0);for(auto & h:history) {h.clear();}for(auto & a:axes) {a.reset();}
      }
      if(next_tick!=tick+1 || next_id!=id+1 || !std::isfinite(time) || time<1000. || time>1030. || frame["values"].size()!=6 || frame["errors"].size()!=6) {throw std::invalid_argument("stream frame identity");}
      if(available) {for(int j=0;j<6;++j) {if(!std::isfinite(frame["values"][j].get<double>()) || !std::isfinite(frame["errors"][j].get<double>()) || frame["errors"][j].get<double>()<=0.) {throw std::invalid_argument("invalid observation");}}}
      tick=next_tick;id=next_id;observed_clock=time;++frames;const auto parsed=Clock::now();double initialize_s=0.;
      if(recapture) {if(!available) {throw std::invalid_argument("recapture without sample");}history[3].clear();axes[3].reset();++generation[3];++recaptures;}
      if(available) {
        for(int j=0;j<6;++j) {
          const aruco_precision_landing_cpp::incremental_halfspace_offline::Measurement value{time,frame["values"][j],frame["errors"][j]};
          if(!history[j].empty() && value.time<=history[j].back().time) {throw std::invalid_argument("noncausal sample time");}
          history[j].push_back(value);if(axes[j]) {axes[j]->append(value);}
        }
      }
      const auto appended=Clock::now();
      if(tick>=100) {for(int j=0;j<6;++j) {
          if(!axes[j] && history[j].size()>=4) {const auto before=Clock::now();axes[j]=std::make_unique<p::Axis>(j,history[j],time,sink,true,products);initialize_s+=elapsed(before);++bootstraps;}
      }}
      const auto initialized=Clock::now();const bool proof=tick==100 || tick==300 || tick==400 || tick==600;bool ready=tick>=100;p::Json predictions=p::Json::array();
      if(tick>=100) {for(int j=0;j<6;++j) {
          if(axes[j]) {auto result=axes[j]->predict(time,proof,current);ready&=result["complete"].get<bool>();predictions.push_back(std::move(result));}
          else {ready=false;predictions.push_back({{"complete",false},{"reason","YAW_REACQUIRE"},{"H_s",0}});}
      }}
      const auto predicted=Clock::now();p::Json continuous=nullptr;if(ready) {continuous=p::continuous_snapshot(predictions,time,envelope,proof);++valid;}
      const auto completed=Clock::now();p::Json published=predictions;
      if(!proof) {for(auto & axis:published) {axis.erase("retained");}}
      journal.write(p::Json{{"record","frame"},{"id",id},{"episode",episode},{"tick",tick},{"origin",time},{"available",available},{"recapture",recapture},{"generation",generation},{"samples",{history[0].size(),history[1].size(),history[2].size(),history[3].size(),history[4].size(),history[5].size()}},{"ready",ready},{"proof_snapshot",proof},{"axes",published},{"continuous",continuous},{"parse_s",std::chrono::duration<double>(parsed-start).count()},{"append_s",std::chrono::duration<double>(appended-parsed).count()},{"initialize_s",initialize_s},{"predict_s",std::chrono::duration<double>(predicted-initialized).count()},{"continuous_s",std::chrono::duration<double>(completed-predicted).count()},{"H_s",0},{"not_actual_control_or_plant",true}},true);
      const double through_flush=elapsed(start);journal.write(p::Json{{"record","frame_timing"},{"id",id},{"through_frame_json_flush_s",through_flush},{"includes_initialization",initialize_s>0.},{"ready",ready},{"H_s",0}},true);
    }
    if(episode!=4 || tick!=600 || frames!=3005) {throw std::invalid_argument("incomplete original five task stream");}
    journal.write(p::Json{{"record","summary"},{"frames",frames},{"ready_frames",valid},{"axis_bootstraps",bootstraps},{"yaw_recaptures",recaptures},{"H_s",0},{"full_source_gate_pass",false},{"not_actual_control_or_plant",true}},true);
  }catch(const std::exception & e) {std::cerr<<p::Json{{"record","exception"},{"episode",episode},{"tick",tick},{"id",id},{"message",e.what()}}.dump()<<'\n';return 1;}
}
