// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_support.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
namespace a = aruco_precision_landing_cpp::native_support_offline;
int main()
{
  const auto r=a::solve({1,{1.,-1.},{-.25,-.25}},{1.},false);
  const bool expected=r.status!=0 && !r.valid && std::isnan(r.certified_bound) && r.iterations<=100;
  std::cout<<std::setprecision(17)<<"{\"expected_backend_failure_handled\":"<<(expected?"true":"false")<<",\"status\":"<<r.status<<",\"iterations\":"<<r.iterations<<",\"valid\":"<<(r.valid?"true":"false")<<",\"bound_is_nan\":"<<(std::isnan(r.certified_bound)?"true":"false")<<",\"total_s\":"<<r.total_s<<",\"primal\":[";
  bool first=true;for(const auto * v:{&r.primal,&r.dual}) {if(!first) {std::cout<<"],\"dual\":[";}first=false;for(std::size_t i=0;i<v->size();++i) {if(i) {std::cout<<',';}if(std::isfinite((*v)[i])) {std::cout<<(*v)[i];}else {std::cout<<"null";}}}
  std::cout<<"]}\n";return expected?0:1;
}
