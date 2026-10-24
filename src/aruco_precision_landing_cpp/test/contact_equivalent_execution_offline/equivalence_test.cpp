// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_joint_strip_offline/interval.hpp"
#include "../contact_row_cone_offline/completion.hpp"
#include <gtest/gtest.h>
#include <cerrno>
#include <cfenv>
#include <map>
#include <random>
namespace j=aruco_precision_landing_cpp::joint_strip_offline;
namespace c=aruco_precision_landing_cpp::row_cone_offline;
namespace
{
std::uint64_t bits(double x) {std::uint64_t b;std::memcpy(&b,&x,sizeof(b));return b;}
double value(std::uint64_t b) {double x;std::memcpy(&x,&b,sizeof(x));return x;}
/** @brief 单个邻点与原标准库逐位、errno、异常旗标比较；外层测试负责恢复环境。 */
void same_neighbor(double x,bool upward)
{
  std::feclearexcept(FE_ALL_EXCEPT);errno=EDOM;
  const double expected=std::nextafter(x,upward?INFINITY:-INFINITY);const int flags=std::fetestexcept(FE_ALL_EXCEPT),error=errno;
  std::feclearexcept(FE_ALL_EXCEPT);errno=EDOM;const double actual=j::neighbor(x,upward);
  EXPECT_EQ(bits(expected),bits(actual));EXPECT_EQ(flags,std::fetestexcept(FE_ALL_EXCEPT));EXPECT_EQ(error,errno);
}
}
TEST(EquivalentExecution,AllExponentEdgesAndRandomBitsKeepNextafterBitsAndEffects)
{
  std::fenv_t saved;std::fegetenv(&saved);const int saved_errno=errno;std::mt19937_64 random(193);
  for(int rounding:{FE_TONEAREST,FE_UPWARD,FE_DOWNWARD,FE_TOWARDZERO}) {
    ASSERT_EQ(std::fesetround(rounding),0);
    for(std::uint64_t exponent=0;exponent<2048;++exponent) {for(std::uint64_t fraction:{0ULL,1ULL,0xffffffffffffeULL,0xfffffffffffffULL}) {
      for(std::uint64_t sign:{0ULL,0x8000000000000000ULL}) {const double x=value(sign|(exponent<<52)|fraction);same_neighbor(x,false);same_neighbor(x,true);}}}
    for(int k=0;k<20000;++k) {const double x=value(random());same_neighbor(x,false);same_neighbor(x,true);}
  }
  std::fesetenv(&saved);errno=saved_errno;
}
TEST(EquivalentExecution,ExistingFlagsAndErrnoSurviveNormalInteriorPath)
{
  std::fenv_t saved;std::fegetenv(&saved);const int saved_errno=errno;std::feraiseexcept(FE_INVALID|FE_INEXACT);errno=EILSEQ;
  const auto expected=std::fetestexcept(FE_ALL_EXCEPT);EXPECT_EQ(bits(j::up(-1.)),bits(std::nextafter(-1.,INFINITY)));
  EXPECT_EQ(expected,std::fetestexcept(FE_ALL_EXCEPT));EXPECT_EQ(errno,EILSEQ);std::fesetenv(&saved);errno=saved_errno;
}
TEST(EquivalentExecution,ExpansionMatchesOriginalMapInEveryAccumulationAndOutputBit)
{
  std::mt19937_64 random(193);
  for(int trial=0;trial<5000;++trial) {const int n=1+random()%7;std::vector<int> ids;std::vector<double> values;std::vector<std::vector<int>> opposites;std::map<int,double> expected;
    for(int k=0;k<n;++k) {ids.push_back(k);const double v=std::ldexp(static_cast<double>(random()%1024),static_cast<int>(random()%40)-20)*(random()%2?-1.:1.);values.push_back(v);
      const int row=random()%12;opposites.push_back(random()%2?std::vector<int>{row}:std::vector<int>{row,(row+1)%12,(row+2)%12});
      if(v>0.) {expected[k]+=v;}else if(v<0.) {for(int r:opposites.back()) {expected[r]+=-v;}}}
    const auto out=c::expand_rows(ids,values,opposites);ASSERT_TRUE(out.valid);ASSERT_EQ(out.rows.size(),expected.size());std::size_t k=0;
    for(const auto & pair:expected) {EXPECT_EQ(out.rows[k],pair.first);EXPECT_EQ(bits(out.weights[k]),bits(pair.second));++k;}
  }
}
TEST(EquivalentExecution,All21ExpansionSlotsRetainEveryOriginalContribution)
{
  std::vector<int> ids;std::vector<double> values;std::vector<std::vector<int>> opposites;
  for(int k=0;k<7;++k) {ids.push_back(k);values.push_back(-1.);opposites.push_back({3*k+20,3*k+21,3*k+22});}
  const auto out=c::expand_rows(ids,values,opposites);ASSERT_TRUE(out.valid);ASSERT_EQ(out.rows.size(),21U);for(int k=0;k<21;++k) {EXPECT_EQ(out.rows[k],20+k);EXPECT_EQ(out.weights[k],1.);}
}
