// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_continuous.hpp"
#include <cfenv>
#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp::native_continuous_offline
{
namespace
{
using I=Interval;
I power(I x,int n) {I out(1.);for(int k=0;k<n;++k) {out=out*x;}return out;}
int choose(int n,int k)
{int value=1;for(int j=1;j<=k;++j) {value=value*(n-j+1)/j;}return value;}
void rounding()
{if(std::fegetround()!=FE_TONEAREST) {throw std::runtime_error("nearest rounding required");}}
template<typename Coefficient>
I polynomial_range(const std::vector<Coefficient> & c,I left,I right)
{
  const int n=c.size()-1;const I step=right-left;std::vector<I> v(n+1);double lo=0.,hi=0.;
  for(int j=0;j<=n;++j) {
    for(int k=j;k<=n;++k) {v[j]=v[j]+I(c[k])*I(choose(k,j))*power(left,k-j)*power(step,j);}
  }
  for(int i=0;i<=n;++i) {
    I b;for(int j=0;j<=i;++j) {b=b+v[j]*I(choose(i,j))/I(choose(n,j));}
    if(i==0 || b.lo<lo) {lo=b.lo;}if(i==0 || b.hi>hi) {hi=b.hi;}
  }
  return {lo,hi};
}
struct Term {int side,order;std::vector<double> coefficients;};
const std::array<std::vector<Term>,3> terms{{
    {{0,0,{1,0,0,-10,15,-6}},{0,1,{0,1,0,-6,8,-3}},
      {0,2,{0,0,.5,-1.5,1.5,-.5}},{1,0,{0,0,0,10,-15,6}},
      {1,1,{0,0,0,-4,7,-3}},{1,2,{0,0,0,.5,-1,.5}}},
    {{0,1,{1,0,-3,2}},{0,2,{0,1,-2,1}},{1,1,{0,0,3,-2}},{1,2,{0,0,-1,1}}},
    {{0,2,{1,-1}},{1,2,{0,1}}}}};
}
HermiteReference::HermiteReference(const Centers & centers):centers_(centers)
{
  rounding();for(const auto & order:centers_) {for(double x:order) {
      if(!std::isfinite(x)) {throw std::invalid_argument("nonfinite reference center");}
  }}
  constexpr std::array<double,3> anchors{.05,.25,1.};
  for(int s=0;s<2;++s) {
    const I h=I(anchors[s+1])-I(anchors[s]),v(centers_[1][s]),a(centers_[2][s]);
    const std::array<I,3> defect{
      (I(centers_[0][s+1])-I(centers_[0][s]))-h*v-power(h,2)*a/I(2.),
      I(centers_[1][s+1])-v-h*a,I(centers_[2][s+1])-a};
    auto & c=coefficients_[s];c.resize(6);c[0]=I(centers_[0][s]);c[1]=h*v;c[2]=power(h,2)*a/I(2.);
    // 左端二次基线加端点缺陷，避免大常数端点的区间依赖膨胀。
    for(const auto & term:terms[0]) {if(term.side==1) {
        const I scale=defect[term.order]*power(h,term.order);
        for(std::size_t k=0;k<term.coefficients.size();++k) {c[k]=c[k]+scale*I(term.coefficients[k]);}
    }}
  }
}
Interval HermiteReference::piece(int s,int derivative,Interval tau) const
{
  constexpr std::array<double,3> anchors{.05,.25,1.};
  const I h=I(anchors[s+1])-I(anchors[s]),u=(tau-I(anchors[s]))/h;
  std::vector<I> c(6-derivative);const I denominator=power(h,derivative);
  for(int k=derivative;k<6;++k) {
    int factor=1;for(int j=0;j<derivative;++j) {factor*=k-j;}
    c[k-derivative]=coefficients_[s][k]*I(factor)/denominator;
  }
  return polynomial_range(c,I(u.lo),I(u.hi));
}
Interval HermiteReference::value(int derivative,Interval tau) const
{
  rounding();if(derivative<0 || derivative>6 || !std::isfinite(tau.lo) ||
    !std::isfinite(tau.hi) || tau.lo>tau.hi || tau.lo<0. || tau.hi>1.)
  {throw std::invalid_argument("invalid reference derivative or time");}
  if(derivative==6) {return I();}
  constexpr std::array<double,3> anchors{.05,.25,1.};
  if(derivative<3 && tau.lo==tau.hi) {for(int k=0;k<3;++k) {
      if(tau.lo==anchors[k]) {return I(centers_[derivative][k]);}
  }}
  if(tau.hi<.25 || (tau.hi==.25 && tau.lo<.25)) {return piece(0,derivative,tau);}
  if(tau.lo>.25 || (tau.lo==.25 && tau.hi>.25)) {return piece(1,derivative,tau);}
  const I a=piece(0,derivative,I(tau.lo,.25)),b=piece(1,derivative,I(.25,tau.hi));
  return I(std::min(a.lo,b.lo),std::max(a.hi,b.hi));
}
std::array<double,3> HermiteReference::derivative_caps456() const
{
  return {value(4,I(0.,1.)).magnitude(),value(5,I(0.,1.)).magnitude(),0.};
}
Envelope::Envelope()
{
  rounding();constexpr std::array<double,3> anchors{.05,.25,1.};
  constexpr std::array<double,3> denominator{720.,24.,2.};
  for(int k=0;k<200;++k) {
    auto & t=tables_[k];t.left=static_cast<double>(k)/200.;t.right=static_cast<double>(k+1)/200.;
    const int index=t.right<=anchors[1]?0:1;const I a(anchors[index]),b(anchors[index+1]);
    const I h=b-a,l=(I(t.left)-a)/h,r=(I(t.right)-a)/h;
    const I da(std::max((I(t.left)-a).magnitude(),(I(t.right)-a).magnitude()));
    const I db(std::max((I(t.left)-b).magnitude(),(I(t.right)-b).magnitude()));
    for(int j=0;j<3;++j) {
      for(const auto & term:terms[j]) {
        const I range=polynomial_range(term.coefficients,l,r)*power(h,term.order-j);
        t.weights[j].push_back({index+term.side,term.order,range});
      }
      t.remainder[j]=power(da*db,3-j)/I(denominator[j]);
    }
  }
}
std::array<Cell,200> Envelope::predict(const Input & input) const
{
  rounding();
  const auto nonnegative=[](double v) {return std::isfinite(v) && v>=0.;};
  if(!nonnegative(input.roll_rate_max) || !nonnegative(input.pitch_rate_max)) {
    throw std::invalid_argument("invalid rate cap");
  }
  for(int axis=0;axis<6;++axis) {
    for(double v:input.derivative_cap[axis]) {
      if(!nonnegative(v)) {throw std::invalid_argument("invalid derivative cap");}
    }
    for(const auto & order:input.anchor[axis]) {
      for(I v:order) {
        if(!std::isfinite(v.lo) || !std::isfinite(v.hi) || v.lo>v.hi) {
          throw std::invalid_argument("invalid anchor interval");
        }
      }
    }
  }
  std::array<Cell,200> result;
  for(int k=0;k<200;++k) {
    auto & cell=result[k];const auto & table=tables_[k];cell.left=table.left;cell.right=table.right;
    for(int axis=0;axis<6;++axis) {
      for(int j=0;j<3;++j) {
        I value;
        for(const auto & weight:table.weights[j]) {
          value=value+weight.value*input.anchor[axis][weight.order][weight.anchor];
        }
        // value/d1/d2分别消费六/五/四阶界；余项对称扩张，不是采样插值。
        const I error=I(input.derivative_cap[axis][2-j])*table.remainder[j];
        value=value+I(-error.hi,error.hi);cell.error[axis][j]=value;
      }
    }
    state_error_balls(cell,input.roll_rate_max,input.pitch_rate_max);
  }
  return result;
}
void state_error_balls(Cell & cell,double roll_rate_max,double pitch_rate_max)
{
    rounding();
    if(!std::isfinite(roll_rate_max) || !std::isfinite(pitch_rate_max) ||
      roll_rate_max<0. || pitch_rate_max<0.) {throw std::invalid_argument("invalid rate cap");}
    std::array<std::array<I,3>,6> radius;
    for(int axis=0;axis<6;++axis) {for(int j=0;j<3;++j) {
        const I value=cell.error[axis][j];
        if(!std::isfinite(value.lo) || !std::isfinite(value.hi) || value.lo>value.hi) {throw std::invalid_argument("invalid state error");}
        radius[axis][j]=I(value.magnitude())+I(2e-10);
    }}
    for(int j=0;j<2;++j) {
      I squared;for(int axis=0;axis<3;++axis) {squared=squared+joint_strip_offline::square(radius[axis][j]);}
      cell.balls[j]=joint_strip_offline::root(squared).hi;
    }
    I angle,rate;for(int axis=3;axis<6;++axis) {angle=angle+radius[axis][0];rate=rate+radius[axis][1];}
    rate=rate+(I(roll_rate_max)+I(pitch_rate_max))*radius[3][0]+
      I(pitch_rate_max)*radius[4][0]+I(2e-10);
    cell.balls[2]=angle.hi;cell.balls[3]=rate.hi;
}
}
