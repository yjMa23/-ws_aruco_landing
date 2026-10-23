// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "strip_ellipsoid.hpp"
#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#if defined(__FAST_MATH__)
#error "Certified interval arithmetic forbids fast-math"
#endif

namespace aruco_precision_landing_cpp::strip_ellipsoid_offline
{
namespace
{
constexpr double inf=std::numeric_limits<double>::infinity();
double down(double x) {return std::nextafter(x,-inf);}
double up(double x) {return std::nextafter(x,inf);}
struct I
{
  double lo,hi;
  I(double x=0.) : lo(x),hi(x) {if (!std::isfinite(x)) {throw std::runtime_error("nonfinite interval");}}
  I(double a,double b) : lo(a),hi(b)
  {if (!std::isfinite(a) || !std::isfinite(b) || a>b) {throw std::runtime_error("unbounded interval");}}
};
I operator+(I a,I b) {return {down(a.lo+b.lo),up(a.hi+b.hi)};}
I operator-(I a,I b) {return {down(a.lo-b.hi),up(a.hi-b.lo)};}
I operator*(I a,I b)
{
  const std::array<double,4> v{a.lo*b.lo,a.lo*b.hi,a.hi*b.lo,a.hi*b.hi};
  return {down(*std::min_element(v.begin(),v.end())),up(*std::max_element(v.begin(),v.end()))};
}
I operator/(I a,I b)
{
  if (b.lo<=0. && b.hi>=0.) {throw std::runtime_error("interval division through zero");}
  return a*I(down(1./b.hi),up(1./b.lo));
}
I square(I a)
{
  const double lo=(a.lo<=0. && a.hi>=0.)?0.:down(std::min(a.lo*a.lo,a.hi*a.hi));
  return {std::max(0.,lo),up(std::max(a.lo*a.lo,a.hi*a.hi))};
}
double midpoint(I x) {return std::clamp(x.lo/2.+x.hi/2.,x.lo,x.hi);}
double radius(I x,double middle)
{
  const I delta=I(middle)-x;
  return up(std::max(std::abs(delta.lo),std::abs(delta.hi)));
}
bool spd(const Matrix & q)
{
  if (!q.allFinite() || !(q.array()==q.transpose().array()).all()) {return false;}
  std::array<std::array<I,6>,6> l{}; std::array<I,6> d{};
  for (int j=0;j<6;++j) {
    I value(q(j,j));
    for (int k=0;k<j;++k) {value=value-square(l[j][k])*d[k];}
    if (!(value.lo>0.)) {return false;} d[j]=value;l[j][j]=I(1.);
    for (int i=j+1;i<6;++i) {
      I v(q(i,j));for (int k=0;k<j;++k) {v=v-l[i][k]*l[j][k]*d[k];}
      l[i][j]=v/d[j];
    }
  }
  return true;
}
using IM=std::array<std::array<I,6>,6>;
double rounding_bound(const IM & exact, const Matrix & middle)
{
  double maximum=0.;
  for (int i=0;i<6;++i) {
    I row;
    for (int j=0;j<6;++j) {row=row+I(radius(exact[i][j],middle(i,j)));}
    maximum=std::max(maximum,row.hi);
  }
  return maximum;
}
double candidate_beta(const State & old,const Vector & a,double y,double epsilon)
{
  long double s=0.,d=y;
  for (int i=0;i<6;++i) {
    d-=static_cast<long double>(a[i])*old.center[i];
    for (int j=0;j<6;++j) {s+=static_cast<long double>(a[i])*old.shape(i,j)*a[j];}
  }
  const long double r=static_cast<long double>(epsilon)*epsilon;
  const long double c=6*(r-d*d)-s;
  if (c>=0.) {return 0.;}
  const long double aa=5*r*s*s,b=s*(d*d-s+11*r),discriminant=b*b-4*aa*c;
  if (!(aa>0.) || !(discriminant>=0.) || !std::isfinite(discriminant)) {throw std::runtime_error("beta root unbounded");}
  const long double delta=std::sqrt(discriminant);
  const double beta=static_cast<double>(b>=0.?(-2*c)/(b+delta):(-b+delta)/(2*aa));
  if (!std::isfinite(beta) || beta<0.) {throw std::runtime_error("beta not representable");}
  return beta;
}
}

bool arithmetic_mode_valid()
{
  volatile double tiny=std::numeric_limits<double>::denorm_min();volatile double twice=tiny+tiny;
  const double value=twice;std::uint64_t bits=0;std::memcpy(&bits,&value,sizeof(bits));
  return std::numeric_limits<double>::is_iec559 && std::fegetround()==FE_TONEAREST && bits==2;
}

std::optional<State> from_box(const Vector & center,const Vector & half_width)
{
  if (!arithmetic_mode_valid() || !center.allFinite() || !half_width.allFinite() || (half_width.array()<=0.).any()) {return std::nullopt;}
  try {
    State out;out.center=center;out.shape.setZero();
    for (int i=0;i<6;++i) {out.shape(i,i)=(I(6.)*square(I(half_width[i]))).hi;}
    return spd(out.shape)?std::optional<State>(out):std::nullopt;
  } catch (const std::runtime_error &) {return std::nullopt;}
}

Result update(const State & old,const Vector & a,double y,double epsilon)
{
  Result result;result.state=old;
  if (!arithmetic_mode_valid() || !old.center.allFinite() || !a.allFinite() || !std::isfinite(y) || !std::isfinite(epsilon) || epsilon<=0.) {return result;}
  try {
    if (!spd(old.shape)) {return result;}
    if ((a.array()==0.).all()) {result.status=std::abs(y)>epsilon?Status::kEmpty:Status::kUnchanged;return result;}
    result.status=Status::kFallback;result.beta=candidate_beta(old,a,y,epsilon);
    if (result.beta==0.) {result.status=Status::kUnchanged;return result;}
    std::array<I,6> w{},center{};I s,d(y);
    for (int i=0;i<6;++i) {
      for (int j=0;j<6;++j) {w[i]=w[i]+I(old.shape(i,j))*I(a[j]);}
      s=s+I(a[i])*w[i];d=d-I(a[i])*I(old.center[i]);
    }
    const I t=I(result.beta)/(I(1.)+I(result.beta)*s);
    const I k=I(1.)+I(result.beta)*square(I(epsilon))-t*square(d);
    result.k_lower=k.lo;result.k_upper=k.hi;
    if (k.hi<0.) {result.status=Status::kEmpty;return result;}
    if (k.lo<=0.) {return result;}
    State out;I error_square;IM exact{};Matrix middle;
    for (int i=0;i<6;++i) {
      center[i]=I(old.center[i])+t*d*w[i];out.center[i]=midpoint(center[i]);
      error_square=error_square+square(I(radius(center[i],out.center[i])));
      for (int j=0;j<=i;++j) {
        exact[i][j]=exact[j][i]=k*(I(old.shape(i,j))-t*w[i]*w[j]);
        middle(i,j)=middle(j,i)=midpoint(exact[i][j]);
      }
    }
    result.center_error_square=error_square.hi;
    const double row_error=rounding_bound(exact,middle);
    const I diagonal=I(1.+kEta)*I(row_error)+I(1.+1./kEta)*I(error_square.hi);
    IM target{};
    for (int i=0;i<6;++i) {for (int j=0;j<=i;++j) {
      target[i][j]=target[j][i]=I(1.+kEta)*I(middle(i,j))+(i==j?diagonal:I(0.));
      out.shape(i,j)=out.shape(j,i)=midpoint(target[i][j]);
    }}
    const double final_error=rounding_bound(target,out.shape);
    for (int i=0;i<6;++i) {out.shape(i,i)=up(out.shape(i,i)+final_error);}
    if (!out.center.allFinite() || !spd(out.shape)) {return result;}
    result.state=out;result.status=Status::kUpdated;return result;
  } catch (const std::runtime_error &) {if (result.status!=Status::kInvalid) {result.status=Status::kFallback;}return result;}
}

namespace
{
Support direction_support(const State & state,const Vector & direction)
{
  I mean,variance;
  for (int i=0;i<6;++i) {
    mean=mean+I(direction[i])*I(state.center[i]);
    for (int j=0;j<6;++j) {variance=variance+I(direction[i])*I(state.shape(i,j))*I(direction[j]);}
  }
  if (variance.hi<0.) {throw std::runtime_error("negative directional variance");}
  const double r=up(std::sqrt(variance.hi));return Support{down(mean.lo-r),up(mean.hi+r)};
}
}

std::optional<Support> support(const State & state,const Vector & direction)
{
  if (!arithmetic_mode_valid() || !state.center.allFinite() || !direction.allFinite()) {return std::nullopt;}
  try {
    if (!spd(state.shape)) {return std::nullopt;}
    return direction_support(state,direction);
  } catch (const std::runtime_error &) {return std::nullopt;}
}

std::optional<std::vector<Support>> support_batch(const State & state,
  const std::vector<Vector> & directions)
{
  if (!arithmetic_mode_valid() || !state.center.allFinite()) {return std::nullopt;}
  try {
    if (!spd(state.shape)) {return std::nullopt;}
    std::vector<Support> out;out.reserve(directions.size());
    for (const auto & direction:directions) {
      if (!direction.allFinite()) {return std::nullopt;}
      out.push_back(direction_support(state,direction));
    }
    return out;
  } catch (const std::runtime_error &) {return std::nullopt;}
}
}
