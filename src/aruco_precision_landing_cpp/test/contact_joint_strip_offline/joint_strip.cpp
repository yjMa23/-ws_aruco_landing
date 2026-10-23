// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "joint_strip.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace aruco_precision_landing_cpp::joint_strip_offline
{
namespace
{
using I=Interval;
using Rows=std::array<Row,3>;
Rows all_basis(I s,double w,bool harmonic)
{
  Rows out{};out[0][0]=I(1.);out[0][1]=s;out[1][1]=I(1.);
  if (!harmonic) {return out;}
  const auto sc=sine_cosine(I(w)*s);const I sn=sc[0],cs=sc[1],ww(w),w2=square(ww);
  out[0][2]=sn;out[0][3]=cs-I(1.);out[0][4]=s*cs;out[0][5]=-s*sn;
  out[1][2]=ww*cs;out[1][3]=-ww*sn;out[1][4]=cs-ww*s*sn;out[1][5]=-sn-ww*s*cs;
  out[2][2]=-w2*sn;out[2][3]=-w2*cs;out[2][4]=-I(2.)*ww*sn-w2*s*cs;out[2][5]=-I(2.)*ww*cs+w2*s*sn;
  return out;
}
ellipsoid::Vector mean_basis(double s,double w,int derivative,bool harmonic)
{
  ellipsoid::Vector out=ellipsoid::Vector::Zero();
  if (derivative==0) {out[0]=1.;out[1]=s;}else if (derivative==1) {out[1]=1.;}
  if (!harmonic) {return out;}
  const double sn=std::sin(w*s),cs=std::cos(w*s);
  if (derivative==0) {out.segment<4>(2)<<sn,cs-1.,s*cs,-s*sn;}
  else if (derivative==1) {out.segment<4>(2)<<w*cs,-w*sn,cs-w*s*sn,-sn-w*s*cs;}
  else {out.segment<4>(2)<<-w*w*sn,-w*w*cs,-2*w*sn-w*w*s*cs,-2*w*cs+w*w*s*sn;}
  return out;
}
double coefficient_pad(const Row & row,const ellipsoid::Vector & middle)
{
  I total;
  for (int j=0;j<6;++j) {total=total+I((row[j]-I(middle[j])).magnitude());}
  return total.hi;
}
Row normalized(const Row & physical,const Axis & axis)
{Row out{};for (int j=0;j<6;++j) {out[j]=physical[j]*I(axis.scale[j]);}return out;}
ellipsoid::Vector midpoints(const Row & row)
{ellipsoid::Vector a;for (int j=0;j<6;++j) {a[j]=row[j].midpoint();}return a;}
double amplitude(const Axis & axis,const Leaf & leaf)
{
  if (!axis.harmonic) {return 0.;}
  const auto & c=leaf.state.center;const auto & q=leaf.state.shape;
  const I center=root(square(I(c[2]))+square(I(c[3])));
  const I variance=root(I(q(2,2))+I(q(3,3)));
  return std::min(axis.amplitude,(I(axis.amplitude)*(center+variance)).hi);
}
void initialize(Axis & axis,int channel,double time,double value,double epsilon)
{
  axis=Axis();axis.harmonic=channel==2 || channel>=4;axis.amplitude=channel==2?1.:.35;
  axis.drift=channel<3?8.:channel==3?4.:3.;axis.reference=time;axis.offset=value;
  axis.scale<<epsilon,axis.drift,1.,1.,1.,1.;
  const auto initial=ellipsoid::from_box(ellipsoid::Vector::Zero(),ellipsoid::Vector::Ones());
  if (!initial) {throw std::runtime_error("initial box not certified");}
  if (!axis.harmonic) {axis.leaves.push_back({0.,0.,0.,0.,*initial,true});return;}
  std::vector<std::array<double,2>> intervals{{.1,3.}};
  for (int depth=0;depth<7;++depth) {
    std::vector<std::array<double,2>> children;
    for (const auto & interval:intervals) {
      const double middle=interval[0]/2.+interval[1]/2.;
      children.push_back({interval[0],middle});children.push_back({middle,interval[1]});
    }
    intervals=std::move(children);
  }
  // 每叶有独立频率尺度，scale[4:6]在方向/参数转换时补叶半径。
  axis.scale[2]=axis.scale[3]=axis.amplitude;axis.scale[4]=axis.scale[5]=axis.amplitude;
  for (const auto & interval:intervals) {
    const double center=interval[0]/2.+interval[1]/2.;
    const double radius=std::max((I(center)-I(interval[0])).hi,(I(interval[1])-I(center)).hi);
    axis.leaves.push_back({interval[0],interval[1],center,radius,*initial,true});
  }
}
Row normalized(const Row & physical,const Axis & axis,const Leaf & leaf)
{
  Row out=normalized(physical,axis);
  if (axis.harmonic) {out[4]=out[4]*I(leaf.radius);out[5]=out[5]*I(leaf.radius);}
  return out;
}
ellipsoid::Vector coefficients(const Axis & axis,const Leaf & leaf)
{
  ellipsoid::Vector out=axis.scale.cwiseProduct(leaf.state.center);
  if (axis.harmonic) {out[4]*=leaf.radius;out[5]*=leaf.radius;}
  return out;
}
void cut(Leaf & leaf,const ellipsoid::Vector & a,double y,double epsilon,UpdateReport & report)
{
  const auto result=ellipsoid::update(leaf.state,a,y,epsilon);++report.cuts[int(result.status)];
  if (result.status==ellipsoid::Status::kInvalid) {throw std::runtime_error("strip state uncertified");}
  if (result.status==ellipsoid::Status::kEmpty) {
    leaf.active=false;leaf.empty_direction=a;leaf.empty_y=y;leaf.empty_epsilon=epsilon;
    leaf.empty_beta=result.beta;leaf.empty_k_lower=result.k_lower;leaf.empty_k_upper=result.k_upper;
  }else {leaf.state=result.state;}
}
void measurement(Axis & axis,Leaf & leaf,std::size_t index,UpdateReport & report)
{
  const I s=I(axis.times[index])-I(axis.reference);const auto physical=all_basis(s,leaf.frequency,axis.harmonic)[0];
  const Row row=normalized(physical,axis,leaf);const auto a=midpoints(row);const I y=I(axis.values[index])-I(axis.offset);
  const I error=I(axis.epsilons[index])+I(remainder(s,leaf.radius,amplitude(axis,leaf),0))+
    I(coefficient_pad(row,a))+I((y-I(y.midpoint())).magnitude());
  cut(leaf,a,y.midpoint(),error.hi,report);
}
std::size_t count(const Axis & axis)
{return std::count_if(axis.leaves.begin(),axis.leaves.end(),[](const Leaf & leaf) {return leaf.active;});}
void ingest(Axis & axis,double time,double value,double epsilon,UpdateReport & report)
{
  axis.times.push_back(time);axis.values.push_back(value);axis.epsilons.push_back(epsilon);
  if (!axis.visit_remaining) {axis.visit_remaining=axis.times.size();}
  const std::size_t historical=--axis.visit_remaining;
  for (auto & leaf:axis.leaves) {
    if (!leaf.active) {continue;}
    measurement(axis,leaf,axis.times.size()-1,report);
    if (!leaf.active) {continue;}
    if (axis.harmonic) {measurement(axis,leaf,historical,report);}
    if (!leaf.active) {continue;}
    const int j=static_cast<int>(axis.times.size()%6);double cap=1.;
    if (axis.harmonic && j>=2) {cap=(I(amplitude(axis,leaf))/I(axis.amplitude)).hi;}
    if (cap>0.) {cut(leaf,ellipsoid::Vector::Unit(j),0.,cap,report);}
  }
  if (!count(axis)) {throw std::runtime_error("all frequency leaves strictly excluded");}
}
using IM=std::array<std::array<I,3>,3>;
using IV=std::array<I,3>;
IM multiply(const IM & a,const IM & b)
{IM out{};for (int i=0;i<3;++i) {for (int j=0;j<3;++j) {for (int k=0;k<3;++k) {out[i][j]=out[i][j]+a[i][k]*b[k][j];}}}return out;}
IV multiply(const IM & a,const IV & b)
{IV out{};for (int i=0;i<3;++i) {for (int j=0;j<3;++j) {out[i]=out[i]+a[i][j]*b[j];}}return out;}
I dot(const IV & a,const IV & b)
{I out;for (int i=0;i<3;++i) {out=out+a[i]*b[i];}return out;}
double gap_budget(const Point & point)
{
  const auto sy=sine_cosine(I(point.native_mean(3,0))),sr=sine_cosine(I(point.native_mean(4,0))),sp=sine_cosine(I(point.native_mean(5,0)));
  IM rz{{{sy[1],-sy[0],I(0.)},{sy[0],sy[1],I(0.)},{I(0.),I(0.),I(1.)}}};
  IM rx{{{I(1.),I(0.),I(0.)},{I(0.),sr[1],-sr[0]},{I(0.),sr[0],sr[1]}}};
  IM ry{{{sp[1],I(0.),sp[0]},{I(0.),I(1.),I(0.)},{-sp[0],I(0.),sp[1]}}};
  IM dz{{{-sy[0],-sy[1],I(0.)},{sy[1],-sy[0],I(0.)},{I(0.),I(0.),I(0.)}}};
  IM dx{{{I(0.),I(0.),I(0.)},{I(0.),-sr[0],-sr[1]},{I(0.),sr[1],-sr[0]}}};
  IM dy{{{-sp[0],I(0.),sp[1]},{I(0.),I(0.),I(0.)},{-sp[1],I(0.),-sp[0]}}};
  IM l{{{I(1.),I(0.),I(0.)},{I(0.),I(-1.),I(0.)},{I(0.),I(0.),I(-1.)}}};
  const auto r=multiply(l,multiply(rz,multiply(rx,ry)));
  const std::array<IM,3> derivatives{multiply(l,multiply(dz,multiply(rx,ry))),multiply(l,multiply(rz,multiply(dx,ry))),multiply(l,multiply(rz,multiply(rx,dy)))};
  IV normal{r[0][2],r[1][2],r[2][2]};I p2,a1;
  std::array<I,6> delta{};
  for (int i=0;i<6;++i) {delta[i]=point.bounds[i][0]-I(point.native_mean(i,0));if (i<3) {p2=p2+square(I(delta[i].magnitude()));}else {a1=a1+I(delta[i].magnitude());}}
  double maximum=0.;
  for (double x:{-.125,.125}) {for (double y:{-.132,.132}) {
    const IV foot{I(x),I(y),I(.005)};const auto arm=multiply(r,foot);I linear;
    for (int i=0;i<3;++i) {linear=linear-normal[i]*delta[i];IV derivative{derivatives[i][0][2],derivatives[i][1][2],derivatives[i][2][2]};linear=linear+dot(derivative,arm)*delta[i+3];}
    const I radius=root(square(I(x))+square(I(y))+square(I(.005)));
    const I error=I(linear.magnitude())+radius*square(a1)/I(2.)+a1*root(p2)+I(kPad);
    maximum=std::max(maximum,error.hi);
  }}
  return maximum;
}
}

Row basis(Interval s,double w,int derivative,bool harmonic)
{
  if (derivative<0 || derivative>2 || !std::isfinite(w)) {throw std::runtime_error("invalid basis request");}
  return all_basis(s,w,harmonic)[derivative];
}
double remainder(Interval s,double radius,double a,int derivative)
{
  if (derivative<0 || derivative>2 || !std::isfinite(radius) || !std::isfinite(a) || radius<0. || a<0.) {throw std::runtime_error("invalid Taylor input");}
  const I x(s.magnitude()),x2=square(x);const std::array<I,3> factors{x2,I(2.)*x+I(3.)*x2,I(2.)+I(12.)*x+I(9.)*x2};
  return (I(a)*square(I(radius))*factors[derivative]/I(2.)).hi;
}
std::array<double,3> angle_errors(double yaw,double roll)
{
  const I rho=root(I(3.))*I(.003);const double norm=(root(I(3.))*rho).hi;
  const auto sc=sine_cosine(I(yaw)-I(.010,.010)+I(0.,.020));
  const I support=I(sc[0].magnitude())+I(sc[1].magnitude());
  const double path=std::min((I(.35)+I(norm)).hi,(I(std::abs(roll))+I(.010)).hi);
  const auto rp=sine_cosine(I(path));const I tangent=rp[0]/rp[1];
  return {(rho*(I(1.)+tangent*support)+I(kPad)).hi,(rho*support+I(kPad)).hi,(rho*support/rp[1]+I(kPad)).hi};
}

UpdateReport Estimator::update(const relative::Observation & observation,
  const Eigen::Vector3d & body_velocity,double receive_s)
{
  UpdateReport report;report.generation=generation_;
  if (!ellipsoid::arithmetic_mode_valid() || !std::isfinite(observation.time_s) || !std::isfinite(receive_s) || receive_s<observation.time_s ||
    !observation.relative_position.allFinite() || !observation.body_position.allFinite() || !body_velocity.allFinite() ||
    !observation.deck_rotation.coeffs().allFinite() || std::abs(observation.deck_rotation.norm()-1.)>1e-10) {return report;}
  if (initialized_ && (observation.time_s<=last_ || receive_s<last_receive_)) {report.status=Status::kNonmonotonic;return report;}
  if (initialized_ && observation.time_s-first_time_>30.+1e-9) {report.status=Status::kOutside;return report;}
  const Eigen::Matrix3d l=(Eigen::Vector3d(1.,-1.,-1.)).asDiagonal();
  const auto m=(l*observation.deck_rotation.normalized().toRotationMatrix()).eval();
  const double roll=std::asin(std::clamp(m(2,1),-1.,1.)),pitch=std::atan2(-m(2,0),m(2,2));
  double yaw=std::atan2(-m(0,1),m(1,1));
  if (std::abs(roll)>.36 || std::abs(pitch)>.36) {failed_=true;report.status=Status::kOutside;return report;}
  try {
    auto next=axes_;const double first=initialized_?first_time_:observation.time_s;
    const Eigen::Vector3d p0=initialized_?first_body_:observation.body_position,v0=initialized_?first_velocity_:body_velocity;
    std::array<double,6> values{},errors{};const auto angular=angle_errors(yaw,roll);
    for (int i=0;i<3;++i) {
      const I value=I(observation.relative_position[i])+I(observation.body_position[i])-I(p0[i])-I(v0[i])*(I(observation.time_s)-I(first));
      values[i]=value.midpoint();errors[i]=(root(I(3.))*I(i==2?.015:.01)+I((value-I(values[i])).magnitude())+I(kPad)).hi;
    }
    bool recapture=false;
    if (initialized_) {
      if ((I(4.)*(I(observation.time_s)-I(last_))+I(.020)).hi>=0x1.921fb54442d18p+1) {recapture=true;}
      else {yaw+=2.*0x1.921fb54442d18p+1*std::round((last_yaw_-yaw)/(2.*0x1.921fb54442d18p+1));}
    }
    values[3]=yaw;values[4]=roll;values[5]=pitch;for (int i=0;i<3;++i) {errors[i+3]=angular[i];}
    for (int axis=0;axis<6;++axis) {
      if (!initialized_ || (recapture && axis==3)) {initialize(next[axis],axis,observation.time_s,values[axis],errors[axis]);}
      ingest(next[axis],observation.time_s,values[axis],errors[axis],report);
      report.samples[axis]=next[axis].times.size();report.retained[axis]=count(next[axis]);
    }
    axes_=std::move(next);first_time_=first;first_body_=p0;first_velocity_=v0;last_=observation.time_s;last_receive_=receive_s;last_yaw_=yaw;initialized_=true;
    generation_+=recapture;report.generation=generation_;report.status=recapture?Status::kYawRecaptured:Status::kAccepted;
  } catch (const std::runtime_error &) {failed_=true;report.status=Status::kNumerical;}
  return report;
}

std::optional<Snapshot> Estimator::snapshot(double now_s) const
{
  if (!initialized_ || failed_ || !std::isfinite(now_s) || now_s<last_receive_ || now_s-last_>1. || now_s-first_time_>30.+1e-9) {return std::nullopt;}
  for (const auto & axis:axes_) {if (axis.times.size()<20 || !count(axis)) {return std::nullopt;}}
  return Snapshot{axes_,now_s,first_time_,first_body_,first_velocity_,generation_};
}

std::optional<Interval> Estimator::joint_support(const Axis & axis,double origin,double tau,
  const Eigen::Vector3d & direction)
{
  if (!std::isfinite(origin) || !std::isfinite(tau) || tau<0. || tau>1. || !direction.allFinite()) {return std::nullopt;}
  try {
    bool any=false;I result;
    for (const auto & leaf:axis.leaves) {
      if (!leaf.active) {continue;}
      const I s=I(origin)+I(tau)-I(axis.reference);const auto rows=all_basis(s,leaf.frequency,axis.harmonic);Row combined{};I pad;
      for (int d=0;d<3;++d) {
        const Row row=normalized(rows[d],axis,leaf);for (int j=0;j<6;++j) {combined[j]=combined[j]+I(direction[d])*row[j];}
        pad=pad+I(std::abs(direction[d]))*I(remainder(s,leaf.radius,amplitude(axis,leaf),d));
      }
      const auto a=midpoints(combined);pad=pad+I(coefficient_pad(combined,a));const auto b=ellipsoid::support(leaf.state,a);
      if (!b) {return std::nullopt;}
      const I value=I(b->lower,b->upper)+I(direction[0])*I(axis.offset)+I(-pad.hi,pad.hi);
      result=any?I(std::min(result.lo,value.lo),std::max(result.hi,value.hi)):value;any=true;
    }
    return any?std::optional<I>(result):std::nullopt;
  } catch (const std::runtime_error &) {return std::nullopt;}
}

std::optional<std::vector<Point>> Estimator::predict(const Snapshot & snapshot,
  const std::vector<double> & horizons,const relative::Anchor & anchor)
{
  if (horizons.empty() || !std::isfinite(anchor.time_s) || anchor.time_s!=snapshot.origin || !anchor.position.allFinite() || !anchor.velocity.allFinite() ||
    !anchor.rotation.coeffs().allFinite() || std::abs(anchor.rotation.norm()-1.)>1e-10 || !anchor.omega.allFinite()) {return std::nullopt;}
  for (double tau:horizons) {if (!std::isfinite(tau) || tau<0. || tau>1.) {return std::nullopt;}}
  try {
    std::vector<Point> out(horizons.size());for (std::size_t k=0;k<out.size();++k) {out[k].tau=horizons[k];}
    for (int axis_index=0;axis_index<6;++axis_index) {
      const auto & axis=snapshot.axes[axis_index];bool any=false;I first_bounds;double best_width=std::numeric_limits<double>::infinity();const Leaf * best=nullptr;
      for (const auto & leaf:axis.leaves) {
        if (!leaf.active) {continue;}
        std::vector<ellipsoid::Vector> directions;std::vector<double> pads;
        const double cap=amplitude(axis,leaf);
        for (double tau:horizons) {
          const I s=I(snapshot.origin)+I(tau)-I(axis.reference);const auto rows=all_basis(s,leaf.frequency,axis.harmonic);
          for (int d=0;d<3;++d) {
            const auto row=normalized(rows[d],axis,leaf);const auto a=midpoints(row);directions.push_back(a);
            pads.push_back((I(coefficient_pad(row,a))+I(remainder(s,leaf.radius,cap,d))).hi);
          }
        }
        const I first=I(snapshot.origin)+I(.05)-I(axis.reference);const auto row=normalized(all_basis(first,leaf.frequency,axis.harmonic)[0],axis,leaf);const auto a=midpoints(row);
        directions.push_back(a);pads.push_back((I(coefficient_pad(row,a))+I(remainder(first,leaf.radius,cap,0))).hi);
        const auto bounds=ellipsoid::support_batch(leaf.state,directions);if (!bounds) {return std::nullopt;}
        for (std::size_t k=0;k<out.size();++k) {for (int d=0;d<3;++d) {
          const std::size_t index=3*k+d;const I value=I((*bounds)[index].lower,(*bounds)[index].upper)+I(d==0?axis.offset:0.)+I(-pads[index],pads[index]);
          auto & target=out[k].bounds[axis_index][d];target=any?I(std::min(target.lo,value.lo),std::max(target.hi,value.hi)):value;
        }}
        const I value=I(bounds->back().lower,bounds->back().upper)+I(axis.offset)+I(-pads.back(),pads.back());
        first_bounds=any?I(std::min(first_bounds.lo,value.lo),std::max(first_bounds.hi,value.hi)):value;
        if (value.hi-value.lo<best_width) {best_width=value.hi-value.lo;best=&leaf;}any=true;
      }
      if (!best) {return std::nullopt;}
      const auto coefficient=coefficients(axis,*best);const double first_s=(snapshot.origin+.05)-axis.reference;
      const double offset=first_bounds.midpoint()-(axis.offset+mean_basis(first_s,best->frequency,0,axis.harmonic).dot(coefficient));
      for (auto & point:out) {for (int d=0;d<3;++d) {
        const double s=(snapshot.origin+point.tau)-axis.reference;
        point.native_mean(axis_index,d)=mean_basis(s,best->frequency,d,axis.harmonic).dot(coefficient)+(d==0?axis.offset+offset:0.);
      }}
    }
    for (auto & point:out) {
      relative::State chart;Eigen::Matrix<double,6,1> second;const double s=(snapshot.origin+point.tau)-snapshot.first_time;
      chart.head<3>()=point.native_mean.col(0).head<3>()+snapshot.first_body+s*snapshot.first_velocity;
      chart.segment<3>(3)=point.native_mean.col(1).head<3>()+snapshot.first_velocity;
      chart.segment<3>(6)=point.native_mean.col(0).tail<3>();chart.tail<3>()=point.native_mean.col(1).tail<3>();
      second=point.native_mean.col(2);point.relative_mean=relative::relative_from_chart(chart,second,anchor,point.tau);
      point.ideal_gap_budget=gap_budget(point);point.ideal_gap_possible=point.ideal_gap_budget<.005;
    }
    return out;
  } catch (const std::runtime_error &) {return std::nullopt;}
}
}
