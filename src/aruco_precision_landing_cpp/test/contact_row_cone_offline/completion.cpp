// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "completion.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
namespace aruco_precision_landing_cpp::row_cone_offline
{
namespace
{
void need(bool ok) {if(!ok) {throw std::invalid_argument("ORIGINAL_ROW_COMPLETION_INPUT");}}
double coefficient(const native_support_offline::Problem & p,int row,int k)
{
  const int m=p.b.size();const double x=row<m?p.a[row*p.columns+k]:((row-m)/2==k?((row-m)%2?-1.:1.):0.);need(std::isfinite(x));return x;
}
}
std::vector<int> opposite_rows(const native_support_offline::Problem & p,int row)
{
  const int n=p.columns,m=p.b.size(),total=m+2*n;need((n==2||n==7)&&m<=2048&&p.a.size()==static_cast<std::size_t>(m*n)&&row>=0&&row<total);
  for(int j=std::max(0,row-3);j<std::min(total,row+4);++j) {if(j==row) {continue;}bool same=true;
    for(int k=0;k<n;++k) {same&=coefficient(p,j,k)==-coefficient(p,row,k);}if(same) {return {j};}}
  for(int first=std::max(0,row-3);first<=std::min(row,m-4);++first) {bool same=true;
    for(int k=0;k<n;++k) {std::array<double,4> values;for(int j=0;j<4;++j) {values[j]=coefficient(p,first+j,k);}std::sort(values.begin(),values.end());
      // 成对精确相反的binary64值在实数上严格相消，避免浮点求和的假零。
      same&=values[0]==-values[3]&&values[1]==-values[2];}
    if(same) {std::vector<int> out;for(int j=first;j<first+4;++j) {if(j!=row) {out.push_back(j);}}return out;}}
  return {};
}
Expansion expand_rows(const std::vector<int> & ids,const std::vector<double> & values,const std::vector<std::vector<int>> & opposites)
{
  Expansion out;expand_rows(ids,values,opposites,out);return out;
}
void expand_rows(const std::vector<int> & ids,const std::vector<double> & values,const std::vector<std::vector<int>> & opposites,Expansion & out)
{
  out.valid=false;need(&ids!=&out.rows&& &values!=&out.weights);out.rows.clear();out.weights.clear();
  need(!ids.empty()&&ids.size()<=7&&ids.size()==values.size()&&ids.size()==opposites.size());
  for(std::size_t k=0;k<ids.size();++k) {need(std::find(ids.begin(),ids.begin()+k,ids[k])==ids.begin()+k);}
  // 最多7族行各展开3项；同目标仍按原出现次序从+0累加，最后才排序，保持原map数值。
  std::array<std::pair<int,double>,21> weights{};std::size_t size=0;
  auto add=[&](int row,double value) {std::size_t j=0;for(;j<size&&weights[j].first!=row;++j) {}if(j==size) {weights[size++]={row,0.};}weights[j].second+=value;};
  for(std::size_t k=0;k<ids.size();++k) {need(ids[k]>=0&&std::isfinite(values[k]));if(values[k]==0.) {continue;}
    if(values[k]>0.) {add(ids[k],values[k]);}
    else {const auto & rows=opposites[k];if(rows.empty()) {return;}need(rows.size()==1||rows.size()==3);
      for(std::size_t j=0;j<rows.size();++j) {need(std::find(rows.begin(),rows.begin()+j,rows[j])==rows.begin()+j);}
      for(int row:rows) {need(row>=0);add(row,-values[k]);}}
  }
  std::sort(weights.begin(),weights.begin()+size,[](const auto & a,const auto & b){return a.first<b.first;});
  for(std::size_t j=0;j<size;++j) {if(!std::isfinite(weights[j].second)) {return;}}
  out.rows.reserve(size);out.weights.reserve(size);for(std::size_t j=0;j<size;++j) {const auto & item=weights[j];out.rows.push_back(item.first);out.weights.push_back(item.second);}out.valid=true;
}
}
