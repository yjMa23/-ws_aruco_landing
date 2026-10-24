// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_joint_strip_offline/interval.hpp"
#include <gtest/gtest.h>
#include <cerrno>
#include <cfenv>
#include <csignal>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
namespace j=aruco_precision_landing_cpp::joint_strip_offline;
namespace
{
double (*volatile original)(double,double)=static_cast<double(*)(double,double)>(&std::nextafter);
std::uint64_t bits(double x) {std::uint64_t b;std::memcpy(&b,&x,sizeof(b));return b;}
double value(std::uint64_t b) {double x;std::memcpy(&x,&b,sizeof(x));return x;}
/** @brief 每个测试所有返回路径恢复原浮点环境与errno，避免污染旧安全门回归。 */
struct Restore
{
  std::fenv_t environment{};int error{errno};Restore() {std::fegetenv(&environment);}~Restore() {std::fesetenv(&environment);errno=error;}
};
struct Effects {std::uint64_t result;unsigned csr;int error;unsigned short control,status;};
Effects observe(double x,bool upward,unsigned csr,int error,bool standard)
{
  _mm_setcsr(csr);errno=error;volatile double input=x;const double out=standard?original(input,upward?INFINITY:-INFINITY):j::neighbor(input,upward);
  Effects result{bits(out),_mm_getcsr(),errno,0,0};asm volatile("fnstcw %0":"=m"(result.control));asm volatile("fnstsw %0":"=am"(result.status));return result;
}
void same(double x,bool upward,unsigned csr,int error)
{
  std::fenv_t initial;std::fegetenv(&initial);const auto a=observe(x,upward,csr,error,true);
  std::fesetenv(&initial);const auto b=observe(x,upward,csr,error,false);
  EXPECT_EQ(a.result,b.result);EXPECT_EQ(a.csr,b.csr);EXPECT_EQ(a.error,b.error);EXPECT_EQ(a.control,b.control);EXPECT_EQ(a.status,b.status);
}
/** @brief 子进程比较应触发的SSE陷阱，禁止core文件；父进程保留完整wait状态且不改环境。 */
int trap(bool standard,unsigned mask)
{
  const pid_t pid=fork();if(pid<0) {return -1;}if(pid==0) {const rlimit limit{0,0};setrlimit(RLIMIT_CORE,&limit);_mm_setcsr((0x1f80U|0x32U)&~mask);volatile double input=0.;
    volatile double out=standard?original(input,INFINITY):j::neighbor(input,true);(void)out;_exit(0);}
  int status=0;if(waitpid(pid,&status,0)!=pid) {return -1;}return status;
}
}
TEST(ZeroNeighbor,EveryStickyStateRoundingFlushModeSignDirectionAndErrnoMatchesLibm)
{
  Restore restore;
  for(int mode:{FE_TONEAREST,FE_UPWARD,FE_DOWNWARD,FE_TOWARDZERO}) {ASSERT_EQ(std::fesetround(mode),0);const unsigned rounding=_mm_getcsr()&0x6000;
    for(unsigned flags=0;flags<64;++flags) {for(unsigned flush:{0U,0x40U,0x8000U,0x8040U}) {for(auto sign:{0ULL,0x8000000000000000ULL}) {for(bool upward:{false,true}) {for(int error:{0,EDOM,ERANGE}) {same(value(sign),upward,0x1f80U|rounding|flags|flush,error);}}}}}
  }
}
TEST(ZeroNeighbor,NonzeroBoundaryNanAndNormalKeepCompleteState)
{
  Restore restore;
  const std::uint64_t inputs[]={1ULL,0x000fffffffffffffULL,0x0010000000000000ULL,0x0010000000000001ULL,0x3fe0000000000000ULL,0x7fefffffffffffffULL,0x7ff0000000000000ULL,0x7ff8000000000042ULL,0x7ff0000000000042ULL};
  for(int mode:{FE_TONEAREST,FE_UPWARD,FE_DOWNWARD,FE_TOWARDZERO}) {ASSERT_EQ(std::fesetround(mode),0);const unsigned rounding=_mm_getcsr()&0x6000;
    for(auto input:inputs) {for(auto sign:{0ULL,0x8000000000000000ULL}) {for(unsigned flags:{0U,0x3fU}) {for(bool upward:{false,true}) {same(value(input|sign),upward,0x1f80U|rounding|flags,EDOM);}}}}
  }
}
TEST(ZeroNeighbor,PreviouslyRaisedButUnmaskedExceptionsStillRaiseSigfpe)
{
  for(unsigned mask:{0x100U,0x800U,0x1000U}) {const int a=trap(true,mask),b=trap(false,mask);ASSERT_NE(a,-1);ASSERT_NE(b,-1);EXPECT_TRUE(WIFSIGNALED(a));EXPECT_TRUE(WIFSIGNALED(b));EXPECT_EQ(WTERMSIG(a),SIGFPE);EXPECT_EQ(WTERMSIG(b),SIGFPE);}
}
