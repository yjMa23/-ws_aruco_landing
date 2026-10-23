// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "cached_basis.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace aruco_precision_landing_cpp::cached_basis_offline
{
namespace
{
using I=joint_strip_offline::Interval;
bool finite(const std::vector<double> & x)
{return std::all_of(x.begin(),x.end(),[](double v) {return std::isfinite(v);});}
}
Cache::Cache(const native_support_offline::Problem & p,
  const std::vector<std::vector<double>> & seeds) : problem_(p)
{
  const int n=p.columns,m=p.b.size();
  if(n<1 || n>7 || m>2048 || p.a.size()!=p.b.size()*n || !finite(p.a) ||
    !finite(p.b) || seeds.size()>6) {throw std::invalid_argument("invalid cache problem");}
  for(const auto & seed:seeds) {
    if(seed.size()!=p.b.size() || !finite(seed) ||
      std::any_of(seed.begin(),seed.end(),[](double x) {return x<0.;}))
    {throw std::invalid_argument("invalid cache seed");}
    std::vector<int> order(m),rows;std::iota(order.begin(),order.end(),0);
    std::stable_sort(order.begin(),order.end(),[&](int a,int b) {return seed[a]>seed[b];});
    // 排序和数值秩只选候选；最终安全性始终由原行残差证书承担。
    Eigen::MatrixXd b;
    for(int row:order) {
      Eigen::MatrixXd trial(rows.size()+1,n);
      for(std::size_t i=0;i<rows.size();++i) {
        for(int j=0;j<n;++j) {trial(i,j)=p.a[rows[i]*n+j];}
      }
      for(int j=0;j<n;++j) {trial(rows.size(),j)=p.a[row*n+j];}
      if(trial.fullPivLu().rank()==trial.rows()) {rows.push_back(row);}
      if(static_cast<int>(rows.size())==n) {break;}
    }
    if(static_cast<int>(rows.size())!=n) {continue;}
    std::sort(rows.begin(),rows.end());
    if(std::any_of(bases_.begin(),bases_.end(),[&](const Basis & v) {return v.rows==rows;})) {continue;}
    b.resize(n,n);
    for(int i=0;i<n;++i) {for(int j=0;j<n;++j) {b(i,j)=p.a[rows[i]*n+j];}}
    const Eigen::MatrixXd inverse=b.inverse();
    if(inverse.allFinite()) {bases_.push_back({rows,inverse});}
  }
}

Bound Cache::support(const std::vector<double> & q) const
{
  const int n=problem_.columns;
  if(q.size()!=static_cast<std::size_t>(n) || !finite(q))
  {throw std::invalid_argument("invalid cache objective");}
  Bound best;best.bound=std::numeric_limits<double>::infinity();
  try {I box;for(double x:q) {box=box+I(std::abs(x));}best.bound=box.hi;}
  catch(const std::runtime_error &) {}
  const Eigen::Map<const Eigen::VectorXd> objective(q.data(),n);
  for(const auto & b:bases_) {
    const Eigen::VectorXd raw=b.inverse.transpose()*objective;
    if(!raw.allFinite()) {continue;}
    Bound candidate;candidate.size=n;std::array<I,7> columns{};I rhs;
    try {
      for(int i=0;i<n;++i) {
        const int row=b.rows[i];const double weight=std::max(0.,raw[i]);
        candidate.rows[i]=row;candidate.weights[i]=weight;
        rhs=rhs+I(weight)*I(problem_.b[row]);
        for(int j=0;j<n;++j) {columns[j]=columns[j]+I(weight)*I(problem_.a[row*n+j]);}
      }
      I bound=rhs;
      for(int j=0;j<n;++j) {bound=bound+I((I(q[j])-columns[j]).magnitude());}
      candidate.bound=bound.hi;
      if(candidate.bound<best.bound) {best=candidate;}
    } catch(const std::runtime_error &) {}
  }
  if(!std::isfinite(best.bound)) {throw std::runtime_error("no finite cache certificate");}
  return best;
}
}
