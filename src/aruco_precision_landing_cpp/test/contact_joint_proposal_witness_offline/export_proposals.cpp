// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "continuous_snapshot.hpp"
#include "mean.hpp"
#include <cstdio>
#include <fcntl.h>
#include <map>
#include <tuple>
#include <unistd.h>
#include <chrono>
#include <iostream>
#include <memory>
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
int main(int argc,char ** argv)
{
  int episode=-1,tick=-1,id=-1;double observed_clock=0.;std::array<int,6> generation{};
  try {
    const bool current=true,products=true;
    if(argc>2) {throw std::invalid_argument("usage: export_proposals [NEW_PROPOSAL_FILE]");}
    std::unique_ptr<FILE,decltype(&std::fclose)> proposals(nullptr,std::fclose);
    if(argc==2) {const int fd=::open(argv[1],O_WRONLY|O_CREAT|O_EXCL,0664);if(fd<0) {throw std::runtime_error("proposal file must be new");}
      FILE * stream=::fdopen(fd,"wb");if(!stream) {::close(fd);throw std::runtime_error("proposal fdopen failed");}proposals.reset(stream);}
    struct Pending {aruco_precision_landing_cpp::native_support_offline::Problem problem;std::vector<std::vector<double>> points;p::Json data;};
    std::map<std::tuple<int,int,int,int>,Pending> pending;
    p::ProposalSink proposal_sink;
    if(proposals) {proposal_sink=[&](const p::ProposalView & v) {
      const auto key=std::make_tuple(episode,v.axis,generation[v.axis],v.leaf);const auto & s=v.spec;
      p::Json data={{"key",{episode,v.axis,generation[v.axis],v.leaf}},{"frame_id",id},{"observed",v.observed},{"samples",v.samples},{"rhs_revision",v.revision},
        {"queries_accepted",v.queries_accepted},{"points",v.points},{"results",v.results},
        {"spec",{{"first",s.first},{"reference",s.reference},{"offset",s.offset},{"amplitude",s.amplitude},{"frequency",s.frequency},{"radius",s.radius},{"harmonic",s.harmonic},{"product_factor",s.product_factor},{"scale",s.scale}}}};
      auto write=[&](p::Json record) {const std::string literal=record.dump()+"\n";
        if(std::fwrite(literal.data(),1,literal.size(),proposals.get())!=literal.size() || std::fflush(proposals.get())!=0) {throw std::runtime_error("proposal output failed");}};
      if(v.coefficients) {
        pending[key]={v.problem,v.points,data};
        if(id==100 || id==193) {data["record"]="coefficient_proposals";data["problem"]={{"columns",v.problem.columns},{"a",v.problem.a},{"b",v.problem.b}};write(std::move(data));}
        return;
      }
      if(id!=100 && id!=193) {return;}
      using namespace aruco_precision_landing_cpp::joint_proposal_witness_offline;
      Result result;p::Json source=nullptr;
      if(v.spec.harmonic) {
        const auto it=pending.find(key);
        if(it==pending.end()) {result.reason="MISSING_CURRENT_COEFFICIENT_PROPOSALS";}
        else {
          const auto & original=it->second;auto old_spec=original.data.at("spec"),new_spec=data.at("spec");old_spec.erase("amplitude");new_spec.erase("amplitude");
          if(original.data.at("samples")!=v.samples || original.data.at("observed")!=v.observed || original.data.at("rhs_revision").get<std::size_t>()>v.revision || original.data.at("frame_id").get<int>()>id || old_spec!=new_spec) {result.reason="SOURCE_CONTEXT_MISMATCH";}
          else {source=original.data;source["problem"]={{"columns",original.problem.columns},{"a",original.problem.a},{"b",original.problem.b}};
            result=certify_mean(original.problem,v.problem,original.points,v.queries_accepted&&original.data.at("queries_accepted").get<bool>(),Clock::now()+std::chrono::seconds(1));}
        }
      } else {source=data;source["problem"]={{"columns",v.problem.columns},{"a",v.problem.a},{"b",v.problem.b}};
        result=certify_mean(v.problem,v.problem,v.points,v.queries_accepted,Clock::now()+std::chrono::seconds(1));}
      data["problem"]={{"columns",v.problem.columns},{"a",v.problem.a},{"b",v.problem.b}};
      write({{"record","witness_candidate"},{"target",data},{"source",source},{"valid",result.valid},{"reason",result.reason},{"mean",result.point},
        {"maximum_residual",{result.maximum_residual.lo,result.maximum_residual.hi}},{"maximum_row",result.maximum_row},{"mean_total_s",result.total_s},{"source_gate_pass",false}});
    };}
    const auto setup=Clock::now();aruco_precision_landing_cpp::native_continuous_offline::Envelope envelope;
    p::Json setup_record={{"record","setup"},{"envelope_construct_s",elapsed(setup)},{"observation_rhs_contraction",true},{"H_s",0}};
    if(products) {setup_record["posterior_product_bounds"]=true;}
    if(current) {setup_record["current_state_taylor"]=true;}
    std::cout<<setup_record.dump()<<'\n'<<std::flush;
    std::array<p::History,6> history;std::array<std::unique_ptr<p::Axis>,6> axes;
    auto sink=[&](p::Json record) {
      const int axis=record["axis"];record["episode"]=episode;record["frame_id"]=id;record["tick"]=tick;record["observed_clock"]=observed_clock;record["axis_generation"]=generation[axis];std::cout<<record.dump()<<'\n';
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
          if(!axes[j] && history[j].size()>=4) {const auto before=Clock::now();axes[j]=std::make_unique<p::Axis>(j,history[j],time,sink,true,products,proposal_sink);initialize_s+=elapsed(before);++bootstraps;}
      }}
      const auto initialized=Clock::now();const bool proof=tick==100 || tick==300 || tick==400 || tick==600 || id==193;bool ready=tick>=100;p::Json predictions=p::Json::array();
      if(tick>=100) {for(int j=0;j<6;++j) {
          if(axes[j]) {auto result=axes[j]->predict(time,proof,current);ready&=result["complete"].get<bool>();predictions.push_back(std::move(result));}
          else {ready=false;predictions.push_back({{"complete",false},{"reason","YAW_REACQUIRE"},{"H_s",0}});}
      }}
      const auto predicted=Clock::now();p::Json continuous=nullptr;if(ready) {continuous=p::continuous_snapshot(predictions,time,envelope,proof);++valid;}
      const auto completed=Clock::now();p::Json published=predictions;
      if(!proof) {for(auto & axis:published) {axis.erase("retained");}}
      std::cout<<p::Json{{"record","frame"},{"id",id},{"episode",episode},{"tick",tick},{"origin",time},{"available",available},{"recapture",recapture},{"generation",generation},{"samples",{history[0].size(),history[1].size(),history[2].size(),history[3].size(),history[4].size(),history[5].size()}},{"ready",ready},{"proof_snapshot",proof},{"axes",published},{"continuous",continuous},{"parse_s",std::chrono::duration<double>(parsed-start).count()},{"append_s",std::chrono::duration<double>(appended-parsed).count()},{"initialize_s",initialize_s},{"predict_s",std::chrono::duration<double>(predicted-initialized).count()},{"continuous_s",std::chrono::duration<double>(completed-predicted).count()},{"H_s",0},{"not_actual_control_or_plant",true}}.dump()<<'\n'<<std::flush;
      const double through_flush=elapsed(start);std::cout<<p::Json{{"record","frame_timing"},{"id",id},{"through_frame_json_flush_s",through_flush},{"includes_initialization",initialize_s>0.},{"ready",ready},{"H_s",0}}.dump()<<'\n'<<std::flush;
    }
    if(episode!=0 || tick!=193 || frames!=194) {throw std::invalid_argument("incomplete original five task stream");}
    std::cout<<p::Json{{"record","summary"},{"frames",frames},{"ready_frames",valid},{"axis_bootstraps",bootstraps},{"yaw_recaptures",recaptures},{"H_s",0},{"full_source_gate_pass",false},{"not_actual_control_or_plant",true}}.dump()<<'\n'<<std::flush;
    if(proposals && (std::fflush(proposals.get())!=0 || ::fsync(::fileno(proposals.get()))!=0)) {throw std::runtime_error("proposal final fsync failed");}
  }catch(const std::exception & e) {std::cerr<<p::Json{{"record","exception"},{"episode",episode},{"tick",tick},{"id",id},{"message",e.what()}}.dump()<<'\n';return 1;}
}
