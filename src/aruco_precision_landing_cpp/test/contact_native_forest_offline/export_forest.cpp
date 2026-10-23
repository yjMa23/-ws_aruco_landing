// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "forest.hpp"
#include <chrono>
#include <iostream>
int main()
{
  namespace a=aruco_precision_landing_cpp::native_forest_offline;using Clock=std::chrono::steady_clock;
  const auto started=Clock::now();
  try {
    a::Json input;std::cin>>input;if(input["axes"].size()!=6) {throw std::invalid_argument("six axes required");}
    const double origin=input["origin"];int phase_failures=0,support_failures=0;bool complete=true;
    for(int axis=0;axis<6;++axis) {
      const auto & h=input["axes"][axis];if(h["times"].size()!=h["values"].size() || h["times"].size()!=h["errors"].size()) {throw std::invalid_argument("history dimensions");}
      a::History history;for(std::size_t i=0;i<h["times"].size();++i) {history.push_back({h["times"][i],h["values"][i],h["errors"][i]});}
      const auto emit=[](const a::Json & x) {auto out=x;out["record"]="node";std::cout<<out.dump()<<'\n';};
      auto result=a::solve_axis(axis,history,origin,emit);complete&=result["complete"].get<bool>();phase_failures+=result["phase_failures"].get<int>();support_failures+=result["support_backend_failures"].get<int>();
      result["record"]="axis";std::cout<<result.dump()<<'\n'<<std::flush;
    }
    const double elapsed=std::chrono::duration<double>(Clock::now()-started).count();
    std::cout<<a::Json{{"record","case"},{"complete",complete},{"phase_failures",phase_failures},{"support_backend_failures",support_failures},{"input_tree_refinement_support_nominal_json_flush_s",elapsed},{"H_s",0}}.dump()<<'\n'<<std::flush;
    return complete?(phase_failures || support_failures?2:0):1;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 3;}
}
