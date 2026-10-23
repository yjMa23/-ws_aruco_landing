// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "rows.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cfenv>
#include <cmath>
#include <limits>
#include <map>

namespace e=aruco_precision_landing_cpp::equivalent_rows_offline;
namespace
{
e::n::Problem pairs(const std::vector<double> & keys,const std::vector<double> & positive,
  const std::vector<double> & negative,int columns=2)
{
  e::n::Problem p;p.columns=columns;
  for(std::size_t i=0;i<keys.size();++i) {
    std::vector<double> row(columns);row[0]=1.;row[1]=keys[i];
    p.a.insert(p.a.end(),row.begin(),row.end());for(double x:row) {p.a.push_back(-x);}
    p.b.push_back(positive[i]);p.b.push_back(negative[i]);
  }return p;
}
void coefficient(e::n::Problem & p,int pair,int column,double value)
{p.a[2*pair*p.columns+column]=value;p.a[(2*pair+1)*p.columns+column]=-value;}
bool kept(const e::Result & result,int row)
{return std::find(result.retained.begin(),result.retained.end(),row)!=result.retained.end();}
double dot(const e::n::Problem & p,int row,const std::vector<double> & point)
{
  double value=0.;for(int j=0;j<p.columns;++j) {value+=p.a[row*p.columns+j]*point[j];}return value;
}
}

TEST(EquivalentRows,EmptySmallInputsAndOddTailAreRetained)
{
  for(int n:{2,7}) {
    const auto empty=e::build({n,{},{}},1.);EXPECT_TRUE(empty.retained.empty());
    EXPECT_TRUE(empty.attempts.empty());EXPECT_TRUE(std::isfinite(empty.construction_s));
    EXPECT_GE(empty.construction_s,0.);
  }
  auto p=pairs({0.,1.},{0.,10.},{0.,10.});p.a.insert(p.a.end(),{1.,2.});p.b.push_back(20.);
  const auto out=e::build(p,1.);EXPECT_EQ(out.pairs.size(),2u);EXPECT_TRUE(out.attempts.empty());
  EXPECT_EQ(out.retained,(std::vector<int>{0,1,2,3,4}));
}

TEST(EquivalentRows,PairPredicateUsesRealNegationAndProtectsMismatch)
{
  auto p=pairs({0.,1.,2.,3.},{0.,10.,10.,0.},{0.,0.,0.,0.},7);
  p.a[7+2]=0.;  // 原-0改成+0仍为同一精确实数，完整输入不被build改写。
  const auto original=p.a;const auto signed_zero=e::build(p,1.);
  EXPECT_EQ(signed_zero.pairs.size(),4u);EXPECT_FALSE(std::signbit(p.a[9]));
  EXPECT_EQ(p.a,original);
  p.a[3*7]=1.;const auto mismatch=e::build(p,1.);
  ASSERT_EQ(mismatch.pairs.size(),3u);EXPECT_EQ(mismatch.pairs[1].positive,4);
  EXPECT_TRUE(kept(mismatch,2));EXPECT_TRUE(kept(mismatch,3));
  coefficient(p,0,0,2.);const auto scale_mismatch=e::build(p,1.);
  EXPECT_TRUE(kept(scale_mismatch,0));EXPECT_TRUE(kept(scale_mismatch,1));
}

TEST(EquivalentRows,OnlySelectedKeysAdvanceTheMonotonePredicate)
{
  const auto p=pairs({0.,2.,1.,1.5,3.},{0.,10.,10.,10.,0.},{0.,0.,0.,0.,0.});
  const auto out=e::build(p,1.);ASSERT_EQ(out.pairs.size(),3u);
  EXPECT_EQ(out.pairs[0].positive,0);EXPECT_EQ(out.pairs[1].positive,2);EXPECT_EQ(out.pairs[2].positive,8);
  for(int id:{4,5,6,7}) {EXPECT_TRUE(kept(out,id));}
  const auto duplicate=e::build(pairs({0.,0.,1.},{0.,10.,0.},{0.,0.,0.}),1.);
  EXPECT_EQ(duplicate.pairs.size(),2u);EXPECT_TRUE(kept(duplicate,2));EXPECT_TRUE(kept(duplicate,3));
}

TEST(EquivalentRows,PositiveAndNegativeGraphsAreIndependentAndOrdered)
{
  const auto p=pairs({0.,1.,2.},{0.,10.,0.},{0.,0.,0.});const auto out=e::build(p,1.);
  ASSERT_EQ(out.attempts.size(),2u);const auto & a=out.attempts[0];const auto & b=out.attempts[1];
  EXPECT_EQ(a.sign,1);EXPECT_EQ(a.j,0);EXPECT_EQ(a.i,2);EXPECT_EQ(a.k,4);
  EXPECT_TRUE(a.accepted);EXPECT_EQ(a.reason,"IMPLIED");EXPECT_EQ(a.pop_order,1);
  EXPECT_EQ(b.sign,-1);EXPECT_EQ(b.j,1);EXPECT_EQ(b.i,3);EXPECT_EQ(b.k,5);
  EXPECT_FALSE(b.accepted);EXPECT_EQ(b.reason,"NOT_IMPLIED");EXPECT_EQ(b.pop_order,-1);
  EXPECT_EQ(out.retained,(std::vector<int>{0,1,3,4,5}));
}

TEST(EquivalentRows,RhsTighteningRequiresACompletelyNewGraph)
{
  auto p=pairs({0.,1.,2.},{0.,10.,0.},{0.,0.,0.});const auto old=e::build(p,1.);
  ASSERT_FALSE(kept(old,2));p.b[2]=-1.;const auto changed=e::build(p,1.);
  EXPECT_TRUE(kept(changed,2));EXPECT_EQ(changed.attempts.front().reason,"NOT_IMPLIED");
  EXPECT_FALSE(changed.attempts.front().accepted);EXPECT_TRUE(changed.attempts.front().has_bound);
}

TEST(EquivalentRows,StoredNonlinearColumnResidualControlsDeletion)
{
  auto p=pairs({0.,1.,2.},{0.,50.,0.},{0.,0.,0.},7);coefficient(p,1,2,100.);
  const auto failed=e::build(p,1.);ASSERT_EQ(failed.attempts.front().residual.size(),7u);
  EXPECT_GE(failed.attempts.front().defect.hi,100.);EXPECT_TRUE(kept(failed,2));
  p.b[2]=200.;const auto proved=e::build(p,1.);EXPECT_FALSE(kept(proved,2));
  EXPECT_TRUE(proved.attempts.front().accepted);
}

TEST(EquivalentRows,QuantizedWeightsHaveExactDyadicUnitSum)
{
  const auto out=e::build(pairs({0.,1.,3.},{0.,10.,0.},{0.,0.,0.}),1.);
  const auto & a=out.attempts.front();ASSERT_TRUE(a.weights_valid);
  EXPECT_EQ(a.theta,0x1.5555555555554p-1);
  const double t=2./3.;EXPECT_LE(a.theta,t);EXPECT_LT(t-a.theta,0x1p-52);
  // 两项都是[0,2^52]的精确整数，这里的整数和也精确可表示。
  const double x=std::ldexp(a.theta,52),y=std::ldexp(a.beta,52);
  EXPECT_EQ(x,std::floor(x));EXPECT_EQ(y,std::floor(y));EXPECT_EQ(x+y,0x1p52);
}

TEST(EquivalentRows,ZeroColumnsAndIndependentDefectSumUsePinnedOperationTree)
{
  auto p=pairs({0.,1.,2.},{3.,0x1.8000000000004p+1,3.},{0.,0.,0.},7);
  const auto out=e::build(p,1.);const auto & a=out.attempts.front();ASSERT_TRUE(a.accepted);
  EXPECT_EQ(a.defect.lo,0x1.5fffffffffffap-51);EXPECT_EQ(a.defect.hi,0x1.6000000000008p-51);
  EXPECT_EQ(a.upper.lo,0x1.7fffffffffffep+1);EXPECT_EQ(a.upper.hi,0x1.8000000000004p+1);
  ASSERT_EQ(a.residual.size(),7u);
  for(int j=2;j<7;++j) {
    EXPECT_EQ(a.residual[j].lo,-0x0.0000000000004p-1022);
    EXPECT_EQ(a.residual[j].hi,0x0.0000000000004p-1022);
  }
  // 若把每列D项逐个加到b和，固定输入会得到更大T并错过该删除。
  EXPECT_LT(a.upper.hi,0x1.800000000000bp+1);
}

TEST(EquivalentRows,LaterPoppedDependenciesHaveStrictlyGreaterGlobalOrder)
{
  const auto out=e::build(pairs({0.,1.,2.,3.,4.},{0.,10.,10.,10.,0.},{0.,0.,0.,0.,0.}),1.);
  std::map<int,int> order;int count=0;bool negative_seen=false;
  for(const auto & a:out.attempts) {
    if(a.sign==-1) {negative_seen=true;}else {EXPECT_FALSE(negative_seen);}
    if(a.accepted) {EXPECT_EQ(a.pop_order,++count);order[a.i]=a.pop_order;}
    else {EXPECT_EQ(a.pop_order,-1);}
  }
  ASSERT_EQ(count,3);ASSERT_GE(out.attempts.size(),2u);
  EXPECT_EQ(out.attempts[0].k,out.attempts[1].i);
  for(const auto & a:out.attempts) {if(a.accepted) {
      for(int dependency:{a.j,a.k}) {
        if(order.count(dependency)) {EXPECT_GT(order[dependency],a.pop_order);}
        else {EXPECT_TRUE(kept(out,dependency));}
      }
  }}
  EXPECT_EQ(out.retained,(std::vector<int>{0,1,3,5,7,8,9}));
}

TEST(EquivalentRows,FiniteExtremeKeyDifferenceFailureRetainsEveryRow)
{
  const double largest=std::numeric_limits<double>::max();
  const auto out=e::build(pairs({-largest,0.,largest},{0.,10.,0.},{0.,10.,0.}),1.);
  ASSERT_EQ(out.attempts.size(),2u);
  for(const auto & a:out.attempts) {
    EXPECT_EQ(a.reason,"WEIGHT_FAILURE");EXPECT_FALSE(a.weights_valid);EXPECT_FALSE(a.has_bound);
    EXPECT_FALSE(a.accepted);EXPECT_TRUE(a.residual.empty());EXPECT_EQ(a.defect.lo,0.);EXPECT_EQ(a.defect.hi,0.);
  }
  EXPECT_EQ(out.retained.size(),6u);
}

TEST(EquivalentRows,IntervalOverflowRetainsActualResidualAndDefectPrefixes)
{
  const double largest=std::numeric_limits<double>::max();
  auto p=pairs({0.,1.,2.},{0.,10.,0.},{0.,0.,0.},7);
  coefficient(p,0,2,-largest);coefficient(p,1,2,largest);coefficient(p,2,2,-largest);
  const auto residual=e::build(p,1.);const auto & r=residual.attempts.front();
  EXPECT_EQ(r.reason,"INTERVAL_FAILURE");EXPECT_TRUE(r.weights_valid);EXPECT_FALSE(r.has_bound);
  EXPECT_EQ(r.residual.size(),2u);EXPECT_EQ(residual.retained.size(),6u);
  p=pairs({0.,1.,2.},{0.,10.,0.},{0.,0.,0.},7);
  coefficient(p,1,2,largest/2.);coefficient(p,1,3,largest/2.);
  const auto defect=e::build(p,1.);const auto & d=defect.attempts.front();
  EXPECT_EQ(d.reason,"INTERVAL_FAILURE");EXPECT_EQ(d.residual.size(),4u);EXPECT_FALSE(d.has_bound);
  EXPECT_TRUE(std::isfinite(d.defect.hi));EXPECT_LT(d.defect.hi,largest);
  p=pairs({0.,1.,2.},{largest,10.,largest},{0.,0.,0.});
  const auto bound=e::build(p,1.);const auto & b=bound.attempts.front();
  EXPECT_EQ(b.reason,"INTERVAL_FAILURE");EXPECT_EQ(b.residual.size(),2u);EXPECT_FALSE(b.has_bound);
  EXPECT_FALSE(b.accepted);EXPECT_TRUE(kept(bound,2));
}

TEST(EquivalentRows,InvalidOriginalInputsRejectAndMaximumFiniteSizeIsAllowed)
{
  const auto p=pairs({0.,1.,2.},{0.,10.,0.},{0.,0.,0.});
  for(int n:{-1,0,1,3,8}) {auto bad=p;bad.columns=n;EXPECT_THROW(e::build(bad,1.),std::invalid_argument);}
  auto bad=p;bad.a.pop_back();EXPECT_THROW(e::build(bad,1.),std::invalid_argument);
  for(double x:{0.,-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()})
  {EXPECT_THROW(e::build(p,x),std::invalid_argument);}
  bad=p;bad.a[2]=std::numeric_limits<double>::quiet_NaN();EXPECT_THROW(e::build(bad,1.),std::invalid_argument);
  bad=p;bad.b[0]=std::numeric_limits<double>::infinity();EXPECT_THROW(e::build(bad,1.),std::invalid_argument);
  e::n::Problem limit;limit.columns=2;limit.a.resize(2062*2);limit.b.resize(2062);
  EXPECT_EQ(e::build(limit,1.).retained.size(),2062u);
  limit.a.resize(2063*2);limit.b.resize(2063);EXPECT_THROW(e::build(limit,1.),std::invalid_argument);
}

TEST(EquivalentRows,NonNearestEnvironmentIsRejectedWithoutMutation)
{
  const int original=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  EXPECT_THROW(e::build({2,{},{}},1.),std::runtime_error);
  ASSERT_EQ(std::fesetround(original),0);
}

TEST(EquivalentRows,EquivalentPhaseKeepsRealDeltaOutsideTheUnitBox)
{
  const auto p=pairs({0.,1.,2.},{3.,10.,3.},{100.,100.,100.});const auto out=e::build(p,1.);
  ASSERT_FALSE(kept(out,2));const std::vector<double> u{-1.,0.};const double delta=-4.;
  // row0及u0>=-1给delta>=-4；此点达到-4，给delta加单位盒会改变原phase最优值。
  for(int i=0;i<static_cast<int>(p.b.size());++i) {EXPECT_LE(dot(p,i,u)-delta,p.b[i]);}
  EXPECT_EQ(dot(p,0,u)-delta,p.b[0]);EXPECT_LT(delta,-1.);
  const auto & a=out.attempts.front();EXPECT_EQ(a.theta,.5);EXPECT_EQ(a.beta,.5);
  EXPECT_EQ((a.theta+a.beta)*delta,delta);
}

TEST(EquivalentRows,ExactEquivalenceDoesNotRemoveOriginalNumericFullRowGate)
{
  auto p=pairs({0.,1.,2.},{0.,100.+1e-12,0.},{1000.,1000.,1000.},7);
  coefficient(p,1,2,100.);const auto out=e::build(p,1.);ASSERT_FALSE(kept(out,2));
  const std::vector<double> u{0.,0.,1.+5e-10,0.,0.,0.,0.};
  EXPECT_LT(u[2]-1.,1e-9);
  for(int row:out.retained) {EXPECT_LE(dot(p,row,u)-p.b[row],1e-9);}
  EXPECT_GT(dot(p,2,u)-p.b[2],1e-9);
}
