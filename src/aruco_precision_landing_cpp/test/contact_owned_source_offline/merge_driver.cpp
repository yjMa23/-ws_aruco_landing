// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "merge.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include <iostream>
/** @brief 原生合并全部六轴分区并构造原完整200cell包络；不授源或命令资格。 */
int main()
{
  namespace o=aruco_precision_landing_cpp::owned_source_offline;
  try {
    aruco_precision_landing_cpp::native_continuous_offline::Envelope envelope;std::string line;
    while(std::getline(std::cin,line)) {
      const auto input=o::Json::parse(line);const double origin=input.at("origin");o::Json axes=o::Json::array();
      for(int j=0;j<6;++j) {axes.push_back(o::merge_current(input.at("parts").at(j),j,origin));}
      auto continuous=aruco_precision_landing_cpp::persistent_forest_offline::continuous_snapshot(axes,origin,envelope,true);
      std::cout<<o::Json{{"record","merged_current"},{"id",input.at("id")},{"origin",origin},{"axes",axes},{"continuous",continuous},{"H_s",0},{"source_gate_pass",false}}.dump()<<'\n'<<std::flush;
      if(!std::cout.good()) {throw std::runtime_error("merge output failed");}
    }
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
