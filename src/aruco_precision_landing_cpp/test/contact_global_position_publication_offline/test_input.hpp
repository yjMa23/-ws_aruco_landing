// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "publication.hpp"
namespace test_input
{
namespace g=aruco_precision_landing_cpp::global_position_publication_offline;
inline g::Json source(bool harmonic=false,int first_axis_count=2)
{
  g::Json axes=g::Json::array(),refs=g::Json::array();for(int axis=0;axis<6;++axis) {g::Json models=g::Json::array();for(int leaf=0;leaf<(axis==0?first_axis_count:1);++leaf) {const int n=harmonic?7:2;std::vector<double> a(2*n*n,0.),b(2*n,1./1024.);for(int k=0;k<n;++k) {a[2*k*n+k]=1.;a[(2*k+1)*n+k]=-1.;}
      const g::Json spec={{"first",1000.},{"reference",1009.65},{"offset",0.},{"amplitude",harmonic?.01:0.},{"frequency",harmonic?1.:0.},{"radius",harmonic?1e-6:0.},{"product_factor",1.},{"harmonic",harmonic},{"scale",std::vector<double>(n,1.)}};
      models.push_back({{"id",axis*10+leaf},{"axis",axis},{"revision",9},{"observed",1009.65},{"samples",171},{"key",{0,axis,0,9+leaf}},{"interval",harmonic?g::Json({1.,1.}):g::Json(nullptr)},{"problem",{{"columns",n},{"a",a},{"b",b}}},{"spec",spec}});}
    axes.push_back({{"axis",axis},{"observed",1009.65},{"models",models}});refs.push_back({{"current_time",1009.65},{"curve",{{"kind","current_state_taylor"},{"mean_pva",{0.,0.,0.}}}}});}
  return {{"origin",1009.65},{"axes",axes},{"reference_axes",refs}};
}
inline g::Json owner(int axis=0,int local=0,int count=2)
{return {{"axis",axis},{"owner",local},{"count",count},{"model_ids",{axis*10+local}},{"original_leaf_ids",{9+local}}};}
inline auto deadline() {return g::Clock::now()+std::chrono::seconds(2);}
}
