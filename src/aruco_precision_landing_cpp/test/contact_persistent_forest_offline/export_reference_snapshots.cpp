// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "continuous_snapshot.hpp"
#include <iostream>
int main()
{
  namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
  try {
    const aruco_precision_landing_cpp::native_continuous_offline::Envelope envelope;
    std::string line;int count=0;
    while(std::getline(std::cin,line)) {
      auto frame=p::Json::parse(line);auto & axes=frame["axes"];const double origin=frame["origin"];
      if(!frame["ready"].get<bool>() || axes.size()!=6) {throw std::invalid_argument("six ready parent axes required");}
      for(auto & axis:axes) {
        const auto curve=p::make_midpoint_reference(axis["lower"],axis["upper"],origin);
        axis["curve"]=curve;axis["nominal"]={{"valid",true},{"method","support_midpoint_hermite"},{"curve",curve}};
      }
      frame["continuous"]=p::continuous_snapshot(axes,origin,envelope,true);
      frame["reference_only_replay"]=true;std::cout<<frame.dump()<<'\n'<<std::flush;++count;
    }
    if(count!=20) {throw std::invalid_argument("expected20 original snapshots");}
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
