// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#if defined(__x86_64__)
#include <xmmintrin.h>
#endif

namespace aruco_precision_landing_cpp::joint_strip_offline
{
/**
 * @brief 返回朝指定无穷方向的相邻binary64，保持位型、errno及完整浮点异常合同。
 * @param x 原浮点值；normal内部用整数推进，边界/非有限走标准库；显式实验构建另测固定平台已置且屏蔽异常的零等价路径。
 * @param upward true朝正无穷，false朝负无穷。
 * @return 与std::nextafter相同的值及边界副作用；不改变舍入模式，不抛异常。
 */
inline double neighbor(double x,bool upward)
{
  static_assert(sizeof(double)==sizeof(std::uint64_t)&&std::numeric_limits<double>::is_iec559,"binary64 required");
  std::uint64_t bits;std::memcpy(&bits,&x,sizeof(bits));const auto magnitude=bits&0x7fffffffffffffffULL;
  if(magnitude<=0x0010000000000000ULL||magnitude>=0x7fefffffffffffffULL) {
#if defined(CONTACT_ZERO_NEIGHBOR_EXPERIMENT) && defined(__x86_64__) && defined(__GLIBC__) && __GLIBC__==2 && __GLIBC_MINOR__==35
    if(magnitude==0) {const auto csr=_mm_getcsr();
      // libm零路径会重复置DE/UF/precision；三者已置且已屏蔽才可省指令，不能消去应触发的陷阱。
      if((csr&0x1932)==0x1932&&(csr&0xe040)==0) {bits=upward?1ULL:0x8000000000000001ULL;std::memcpy(&x,&bits,sizeof(x));return x;}}
#endif
    return std::nextafter(x,upward?std::numeric_limits<double>::infinity():-std::numeric_limits<double>::infinity());}
  if((bits>>63)==static_cast<std::uint64_t>(!upward)) {++bits;}else {--bits;}
  std::memcpy(&x,&bits,sizeof(x));return x;
}
inline double down(double x) {return neighbor(x,false);}
inline double up(double x) {return neighbor(x,true);}
/** @brief 有限binary64向外区间；基本运算沿用父条带算子的逐步nextafter合同。 */
struct Interval
{
  double lo,hi;
  Interval(double x=0.) : lo(x),hi(x) {if (!std::isfinite(x)) {throw std::runtime_error("nonfinite interval");}}
  Interval(double a,double b) : lo(a),hi(b)
  {if (!std::isfinite(a) || !std::isfinite(b) || a>b) {throw std::runtime_error("unbounded interval");}}
  double midpoint() const {return std::clamp(lo/2.+hi/2.,lo,hi);}
  double magnitude() const {return std::max(std::abs(lo),std::abs(hi));}
};
inline Interval operator+(Interval a,Interval b) {return {down(a.lo+b.lo),up(a.hi+b.hi)};}
inline Interval operator-(Interval a,Interval b) {return {down(a.lo-b.hi),up(a.hi-b.lo)};}
inline Interval operator-(Interval a) {return {-a.hi,-a.lo};}
inline Interval operator*(Interval a,Interval b)
{
  const std::array<double,4> x{a.lo*b.lo,a.lo*b.hi,a.hi*b.lo,a.hi*b.hi};
  return {down(*std::min_element(x.begin(),x.end())),up(*std::max_element(x.begin(),x.end()))};
}
inline Interval operator/(Interval a,Interval b)
{
  if (b.lo<=0. && b.hi>=0.) {throw std::runtime_error("interval divisor contains zero");}
  return a*Interval(down(1./b.hi),up(1./b.lo));
}
inline Interval square(Interval x)
{
  const double low=x.lo<=0. && x.hi>=0.?0.:std::max(0.,down(std::min(x.lo*x.lo,x.hi*x.hi)));
  return {low,up(std::max(x.lo*x.lo,x.hi*x.hi))};
}
inline Interval root(Interval x)
{
  if (x.hi<0.) {throw std::runtime_error("negative square root");}
  return {std::max(0.,down(std::sqrt(std::max(0.,x.lo)))),up(std::sqrt(x.hi))};
}
inline Interval factorial(int n)
{Interval value(1.);for (int i=2;i<=n;++i) {value=value*Interval(i);}return value;}

/** @brief Machin证书包围π/2并象限约简，区间Taylor外包sin/cos；失去小余角时保守返回[-1,1]。 */
inline std::array<Interval,2> sine_cosine(Interval x)
{
  constexpr double pi_half=0x1.921fb54442d18p+0;
  const double quotient=std::nearbyint(x.midpoint()/pi_half);
  if (std::abs(quotient)>1000000.) {return {Interval(-1.,1.),Interval(-1.,1.)};}
  const int k=static_cast<int>(quotient);const Interval r=x-Interval(k)*Interval(pi_half,up(pi_half));
  if (r.magnitude()>1.) {return {Interval(-1.,1.),Interval(-1.,1.)};}
  static const auto sin_coeff=[]() {
      std::array<Interval,10> c{};for (int j=0;j<10;++j) {c[j]=Interval(j%2?-1.:1.)/factorial(2*j+1);}return c;
    }();
  static const auto cos_coeff=[]() {
      std::array<Interval,11> c{};for (int j=0;j<11;++j) {c[j]=Interval(j%2?-1.:1.)/factorial(2*j);}return c;
    }();
  const Interval r2=square(r);Interval a=sin_coeff.back(),b=cos_coeff.back();
  for (int j=8;j>=0;--j) {a=a*r2+sin_coeff[j];}
  for (int j=9;j>=0;--j) {b=b*r2+cos_coeff[j];}
  const double es=(Interval(1.)/factorial(21)).hi,ec=(Interval(1.)/factorial(22)).hi;
  a=r*a+Interval(-es,es);b=b+Interval(-ec,ec);
  switch ((k%4+4)%4) {case 0:return {a,b};case 1:return {b,-a};case 2:return {-a,-b};default:return {-b,a};}
}
}
