// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "equilibrated.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
namespace aruco_precision_landing_cpp::native_forest_offline
{
namespace
{
double scale(const std::vector<double> & values)
{
  double maximum=0.;for(double v:values) {maximum=std::max(maximum,std::abs(v));}
  if(maximum==0. || !std::isfinite(maximum)) {return 1.;}
  const double factor=std::ldexp(1.,std::clamp(-std::ilogb(maximum),-500,500));
  for(double v:values) {const double x=v*factor;if(!std::isfinite(x) || x/factor!=v) {return 1.;}}
  return factor;
}
}
Retry retry_equilibrated(const native_support_offline::Problem & p,const std::vector<double> & q,bool phase)
{
  if(p.columns<1 || p.columns>7 || p.b.size()>2048 || p.a.size()!=p.b.size()*p.columns ||
    (phase && (p.b.empty() || !q.empty())) || (!phase && q.size()!=static_cast<std::size_t>(p.columns)) ||
    !std::all_of(p.a.begin(),p.a.end(),[](double v) {return std::isfinite(v);}) ||
    !std::all_of(p.b.begin(),p.b.end(),[](double v) {return std::isfinite(v);}) ||
    !std::all_of(q.begin(),q.end(),[](double v) {return std::isfinite(v);}))
  {throw std::invalid_argument("invalid equilibrated problem");}
  const auto begin=std::chrono::steady_clock::now();Retry out;auto normalized=p;
  for(std::size_t i=0;i<p.b.size();++i) {
    std::vector<double> row(p.a.begin()+i*p.columns,p.a.begin()+(i+1)*p.columns);row.push_back(p.b[i]);
    const double factor=scale(row);out.row_scales.push_back(factor);normalized.b[i]*=factor;
    for(int j=0;j<p.columns;++j) {normalized.a[i*p.columns+j]*=factor;}
  }
  out.objective_scale=phase?1.:scale(q);auto objective=q;for(double & x:objective) {x*=out.objective_scale;}
  out.raw=native_support_offline::solve(normalized,objective,phase);out.mapped=out.raw;
  if(out.raw.valid) {
    for(std::size_t i=0;i<out.mapped.dual.size();++i) {out.mapped.dual[i]=std::max(0.,out.raw.dual[i]*out.row_scales[i]/out.objective_scale);}
    try {out.mapped.certified_bound=native_support_offline::certify(p,out.mapped.dual,q,phase);}
    catch(const std::exception &) {out.mapped.valid=false;}
    if(phase) {out.mapped.primal.clear();}
  }
  out.whole_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();return out;
}
}
