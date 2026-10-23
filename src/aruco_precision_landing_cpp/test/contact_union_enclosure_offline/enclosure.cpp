// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "enclosure.hpp"
#include <algorithm>
#include <cfenv>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>
#include <xmmintrin.h>

namespace aruco_precision_landing_cpp::union_enclosure_offline
{
namespace
{
void need(bool test) {if(!test) {throw std::runtime_error("UNION_CERTIFICATE_INVALID");}}
Box multiply(const Matrix & a,const Box & x)
{
  Box y(a.size());for(std::size_t i=0;i<a.size();++i) {
    need(a[i].size()==x.size());for(std::size_t j=0;j<x.size();++j) {y[i]=y[i]+a[i][j]*x[j];}}
  return y;
}
Box coordinates(const Model & m,const Box & x,bool inverse)
{
  const int n=m.problem.columns;Box z(n);const Interval c(m.cosine),s(m.sine),t(m.shift);
  if(inverse) {
    z[1]=x[1]/Interval(m.scale[1]);
    if(n==7) {
      const Interval d=c*c+s*s;need(d.lo>0.);
      z[2]=(c*(x[2]-t*x[5])+s*(x[3]-t*x[4]))/d/Interval(m.scale[2]);
      z[3]=(-s*(x[2]-t*x[5])+c*(x[3]-t*x[4]))/d/Interval(m.scale[3]);
      z[4]=(c*x[4]-s*x[5])/d/Interval(m.scale[4]);
      z[5]=-(s*x[4]+c*x[5])/d/Interval(m.scale[5]);z[6]=x[6];
    }
    Interval sum;for(int k=1;k<n;++k) {sum=sum+Interval(m.q0[k])*z[k];}
    z[0]=(x[0]-sum)/Interval(m.q0[0]);
  } else {
    for(int k=0;k<n;++k) {z[0]=z[0]+Interval(m.q0[k])*x[k];}
    z[1]=Interval(m.scale[1])*x[1];
    if(n==7) {
      const Interval e=Interval(m.scale[4])*x[4],f=-Interval(m.scale[5])*x[5];
      z[4]=c*e+s*f;z[5]=-s*e+c*f;
      z[2]=c*Interval(m.scale[2])*x[2]-s*Interval(m.scale[3])*x[3]+t*z[5];
      z[3]=s*Interval(m.scale[2])*x[2]+c*Interval(m.scale[3])*x[3]+t*z[4];z[6]=x[6];
    }
  }
  return z;
}
Leaf prepare(const Model & m)
{
  const int n=m.problem.columns;const auto & p=m.problem;const auto rows=p.b.size();
  need((n==2||n==7)&&rows<=2048&&p.a.size()==rows*n&&m.q0.size()==static_cast<std::size_t>(n)&&m.scale.size()==m.q0.size());
  need(m.axis>=0&&m.axis<6&&m.id>=0&&std::isfinite(m.shift)&&std::isfinite(m.cosine)&&std::isfinite(m.sine)&&m.q0[0]>0.);
  for(double a:m.q0) {need(std::isfinite(a));}for(double a:m.scale) {need(std::isfinite(a)&&a>0.);}
  Leaf leaf;leaf.model=m;Matrix original(rows,Box(n));leaf.rhs=p.b;
  for(std::size_t i=0;i<rows;++i) {Interval check(p.b[i]);(void)check;for(int k=0;k<n;++k) {original[i][k]=Interval(p.a[i*n+k]);}}
  leaf.original=contract(original,p.b,Box(n,Interval(-1.,1.)));
  leaf.forward=Matrix(n,Box(n));leaf.inverse=leaf.forward;
  // 逐基向量执行代数式，避免近似矩阵逆丢失包含性；所有零舍入也保留向外误差。
  for(int k=0;k<n;++k) {Box basis(n);basis[k]=Interval(1.);const auto f=coordinates(m,basis,false),r=coordinates(m,basis,true);
    for(int j=0;j<n;++j) {leaf.forward[j][k]=f[j];leaf.inverse[j][k]=r[j];}}
  leaf.projected=multiply(leaf.forward,leaf.original.box);
  for(int k=0;k<n;++k) {for(double sign:{1.,-1.}) {Box row(n);row[k]=Interval(sign);original.push_back(row);leaf.rhs.push_back(1.);}}
  leaf.rows=Matrix(original.size(),Box(n));
  for(std::size_t i=0;i<original.size();++i) {for(int k=0;k<n;++k) {for(int j=0;j<n;++j) {
      leaf.rows[i][k]=leaf.rows[i][k]+original[i][j]*leaf.inverse[j][k];}}}
  leaf.shifted=contract(leaf.rows,leaf.rhs,leaf.projected);return leaf;
}
}
Interval support(const Box & box,const Box & direction)
{
  need(box.size()==direction.size());Interval sum;
  for(std::size_t k=0;k<box.size();++k) {const auto term=box[k]*direction[k];sum=sum+Interval(term.hi);}
  return sum;
}
Contraction contract(const Matrix & rows,const std::vector<double> & rhs,const Box & box)
{
  need(rows.size()==rhs.size()&&!box.empty());Contraction out{box,std::vector<int>(box.size(),-1),std::vector<int>(box.size(),-1)};
  for(std::size_t i=0;i<rows.size();++i) {
    need(rows[i].size()==box.size());std::size_t k=0;
    for(std::size_t j=1;j<box.size();++j) {if(rows[i][j].magnitude()>rows[i][k].magnitude()) {k=j;}}
    const auto a=rows[i][k];if(a.lo<=0.&&a.hi>=0.) {continue;}
    Interval remainder(rhs[i]);for(std::size_t j=0;j<box.size();++j) {if(j!=k) {remainder=remainder-Interval((rows[i][j]*box[j]).lo);}}
    const auto value=remainder/a;
    if(a.lo>0.&&value.hi<out.box[k].hi) {out.box[k].hi=value.hi;out.upper[k]=static_cast<int>(i);}
    if(a.hi<0.&&value.lo>out.box[k].lo) {out.box[k].lo=value.lo;out.lower[k]=static_cast<int>(i);}
  }
  for(auto b:out.box) {need(b.lo<=b.hi&&std::isfinite(b.lo)&&std::isfinite(b.hi));}return out;
}
int Frame::tree(const std::vector<int> & members)
{
  Node node;node.id=static_cast<int>(nodes_.size());node.members=members;const auto & first=leaves_[members[0]];
  node.rows=first.rows;node.rhs=first.rhs;node.box=first.shifted.box;
  for(int id:members) {const auto & l=leaves_[id];for(std::size_t i=0;i<node.rows.size();++i) {
      node.rhs[i]=std::max(node.rhs[i],l.rhs[i]);for(std::size_t k=0;k<node.box.size();++k) {
        node.rows[i][k].lo=std::min(node.rows[i][k].lo,l.rows[i][k].lo);node.rows[i][k].hi=std::max(node.rows[i][k].hi,l.rows[i][k].hi);}}
    for(std::size_t k=0;k<node.box.size();++k) {node.box[k].lo=std::min(node.box[k].lo,l.shifted.box[k].lo);node.box[k].hi=std::max(node.box[k].hi,l.shifted.box[k].hi);}}
  const int id=node.id;nodes_.push_back(std::move(node));
  if(members.size()>1) {const auto middle=members.begin()+members.size()/2;
    const int left=tree(std::vector<int>(members.begin(),middle)),right=tree(std::vector<int>(middle,members.end()));
    nodes_[id].left=left;nodes_[id].right=right;}return id;
}
void Frame::synchronize(std::uint64_t generation,double observed,double now,double deadline,const std::vector<Model> & models)
{
  valid_=false;need(generation>generation_);generation_=generation;leaves_.clear();nodes_.clear();roots_.clear();
  need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0);
  need(std::isfinite(observed)&&std::isfinite(now)&&std::isfinite(deadline)&&observed>observed_&&now>=last_&&observed<=now&&now-observed<=.05&&now<=deadline);
  observed_=observed;last_=now;deadline_=deadline;need(!models.empty()&&models.size()<=4096);
  std::set<int> ids;std::map<std::tuple<int,int,std::size_t>,std::vector<int>> partitions;
  for(const auto & m:models) {need(ids.insert(m.id).second);const int index=static_cast<int>(leaves_.size());leaves_.push_back(prepare(m));
    partitions[{m.axis,m.problem.columns,m.problem.b.size()}].push_back(index);}
  for(auto & entry:partitions) {auto & ids_in=entry.second;std::sort(ids_in.begin(),ids_in.end(),[&](int a,int b){return leaves_[a].model.id<leaves_[b].model.id;});roots_.push_back(tree(ids_in));}
  valid_=true;
}
Bound Frame::bound(int id,const std::vector<Query> & queries,const std::vector<double> & weights,double now)
{
  try {
    need(valid_&&std::isfinite(now)&&now>=last_&&now-observed_<=.05&&now<=deadline_);last_=now;
    need(id>=0&&id<static_cast<int>(nodes_.size()));const auto & node=nodes_[id];const auto & model=leaves_[node.members[0]].model;
    need(weights.size()==node.rows.size());for(double w:weights) {need(std::isfinite(w)&&w>=0.);}
    std::map<int,const Query *> qmap;for(const auto & q:queries) {need(q.leaf>=0&&q.leaf<static_cast<int>(leaves_.size())&&qmap.emplace(q.leaf,&q).second);
      const auto & m=leaves_[q.leaf].model;need(m.axis==model.axis&&q.revision==m.revision&&q.q.size()==m.q0.size());for(double a:q.q) {need(std::isfinite(a));}}
    for(std::size_t i=0;i<leaves_.size();++i) {if(leaves_[i].model.axis==model.axis) {need(qmap.count(static_cast<int>(i))==1);}}
    Bound out;const auto n=node.box.size();Box hull;std::vector<Box> shifted;
    for(int member:node.members) {const auto & leaf=leaves_[member];const auto & q=*qmap.at(member);Box value(n);
      for(std::size_t k=0;k<n;++k) {for(std::size_t j=0;j<n;++j) {value[k]=value[k]+leaf.inverse[j][k]*Interval(q.q[j]);}}
      shifted.push_back(value);if(hull.empty()) {hull=value;}else {for(std::size_t k=0;k<n;++k) {hull[k].lo=std::min(hull[k].lo,value[k].lo);hull[k].hi=std::max(hull[k].hi,value[k].hi);}}}
    for(auto a:hull) {out.direction.emplace_back(a.midpoint());}out.constant=-std::numeric_limits<double>::infinity();
    for(std::size_t i=0;i<node.members.size();++i) {Box diff(n);for(std::size_t k=0;k<n;++k) {diff[k]=shifted[i][k]-out.direction[k];}
      out.constant=std::max(out.constant,(qmap.at(node.members[i])->constant+support(leaves_[node.members[i]].shifted.box,diff)).hi);}
    Interval rhs;out.residual=out.direction;for(std::size_t i=0;i<weights.size();++i) {if(weights[i]!=0.) {
      rhs=rhs+Interval(weights[i])*Interval(node.rhs[i]);for(std::size_t k=0;k<n;++k) {out.residual[k]=out.residual[k]-Interval(weights[i])*node.rows[i][k];}}}
    out.rhs=rhs.hi;out.upper=(rhs+support(node.box,out.residual)+Interval(out.constant)).hi;return out;
  } catch(...) {valid_=false;throw;}
}
}
