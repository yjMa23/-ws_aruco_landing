// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "observed_normal_slew.hpp"
#include "window_adapter.hpp"
#include "../contact_actual_contact_offline/contact_continuation.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <cfenv>
#include <functional>
#include <chrono>
#include <Eigen/QR>
#include <OsqpEigen/OsqpEigen.h>

namespace aruco_precision_landing_cpp::observed_normal_slew
{
namespace
{
constexpr double period=.05,band=.002,speed=.010;
void require(bool value,const char * reason)
{if(!value){throw std::invalid_argument(reason);}}
void valid_holds(const std::vector<double> & holds)
{
  require(!holds.empty()&&holds.size()<=18,"INVALID_HOLDS");
  for(double h:holds){require(std::isfinite(h)&&h>0.&&h<=period,"INVALID_HOLD");}
}
}

MeanState mean_at(const PolynomialMean & mean,double tau)
{
  require(std::isfinite(tau)&&tau>=0.&&tau<=1.,"MEAN_OUTSIDE_ORIGINAL_HORIZON");
  std::array<std::array<double,3>,6> value{};
  for(int axis=0;axis<6;++axis){
    for(double c:mean[axis]){require(std::isfinite(c),"INVALID_MEAN");}
    value[axis]={mean[axis][0]+mean[axis][1]*tau+.5*mean[axis][2]*tau*tau,
      mean[axis][1]+mean[axis][2]*tau,mean[axis][2]};
  }
  MeanState out;
  for(int j=0;j<3;++j){out.position[j]=value[j][0];out.velocity[j]=value[j][1];out.acceleration[j]=value[j][2];}
  const auto y=value[3],r=value[4],p=value[5];
  const Eigen::Matrix3d b=Eigen::Vector3d(1.,-1.,-1.).asDiagonal();
  const Eigen::Matrix3d z=Eigen::AngleAxisd(y[0],Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d x=Eigen::AngleAxisd(r[0],Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Matrix3d q=Eigen::AngleAxisd(p[0],Eigen::Vector3d::UnitY()).toRotationMatrix();
  out.rotation=b*z*x*q;
  const Eigen::Vector3d roll_axis=z.col(0),pitch_axis=z*x.col(1);
  const Eigen::Vector3d omega=Eigen::Vector3d::UnitZ()*y[1]+roll_axis*r[1]+pitch_axis*p[1];
  out.omega_ned=b*omega;
  out.alpha_ned=b*(Eigen::Vector3d::UnitZ()*y[2]+roll_axis*r[2]+pitch_axis*p[2]+
    y[1]*Eigen::Vector3d::UnitZ().cross(roll_axis)*r[1]+
    (y[1]*Eigen::Vector3d::UnitZ()+r[1]*roll_axis).cross(pitch_axis)*p[1]);
  Eigen::Matrix3d skew;const auto & w=out.omega_ned;
  skew<<0.,-w.z(),w.y(),w.z(),0.,-w.x(),-w.y(),w.x(),0.;
  out.rotation_derivative=skew*out.rotation;
  require(out.position.allFinite()&&out.velocity.allFinite()&&out.acceleration.allFinite()&&
    out.rotation.allFinite()&&out.omega_ned.allFinite()&&out.alpha_ned.allFinite(),"MEAN_OVERFLOW");
  return out;
}

FootProjection project_foot(const TerminalNominalState & state,const TerminalNominalParameters & m,
  const std::vector<double> & holds,double t,const MeanState & deck,int foot)
{
  valid_holds(holds);
  require(TerminalNominalModel::validate_state(state)&&TerminalNominalModel::validate_parameters(m)&&
    std::isfinite(t)&&t>=0.&&t<=1.&&foot>=0&&foot<4&&deck.rotation.allFinite()&&
    deck.rotation_derivative.allFinite()&&deck.position.allFinite()&&deck.velocity.allFinite(),"INVALID_PROJECTION");
  const auto r=state.orientation_body_frd_to_ned.normalized().toRotationMatrix();
  const Eigen::Vector3d thrust=r.col(2)/m.mass_kg,gravity=m.gravity_mps2*Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d y=state.position_com_ned_m+state.velocity_com_ned_mps*t+.5*gravity*t*t+
    r*(m.support_points_body_m[foot]-m.r_bg_body_m)-deck.position;
  const Eigen::Vector3d v=state.velocity_com_ned_mps+gravity*t-deck.velocity;
  const Eigen::Vector3d n=deck.rotation.col(2),ndot=deck.rotation_derivative.col(2);
  FootProjection out;out.gap_constant=n.dot(y);out.velocity_constant=n.dot(v)+ndot.dot(y);
  out.gap=out.velocity=Eigen::VectorXd::Zero(holds.size());double start=0.;
  for(std::size_t j=0;j<holds.size();++j){
    const double h=std::clamp(t-start,0.,holds[j]);
    const double k=h*(t-start-.5*h);
    out.gap[j]=-n.dot(thrust)*k;
    out.velocity[j]=-n.dot(thrust)*h-ndot.dot(thrust)*k;
    start+=holds[j];
  }
  require(out.gap.allFinite()&&out.velocity.allFinite()&&std::isfinite(out.gap_constant)&&
    std::isfinite(out.velocity_constant),"PROJECTION_OVERFLOW");
  return out;
}

Problem assemble(const TerminalNominalState & state,const TerminalNominalParameters & m,
  const TerminalNominalControl & previous,const PolynomialMean & mean,double origin,double time,
  const std::vector<double> & holds,int selected)
{
  valid_holds(holds);
  require(TerminalNominalModel::validate_control(previous)&&std::isfinite(origin)&&std::isfinite(time)&&
    time>=origin&&selected>=0&&selected<4,"INVALID_QP_INPUT");
  const int n=static_cast<int>(holds.size());Problem out;out.holds=holds;out.selected_foot=selected;
  Eigen::MatrixXd s=Eigen::MatrixXd::Zero(n,n);Eigen::VectorXd b=Eigen::VectorXd::Zero(n);
  for(int j=0;j<n;++j){const double delta=3.*holds[j]/period;s(j,j)=1./delta;
    if(j){s(j,j-1)=-1./delta;}else{b[j]=previous.collective_thrust_n/delta;}}
  out.P=2.*s.transpose()*s;out.q=-2.*s.transpose()*b;
  out.A=Eigen::MatrixXd::Zero(3*n+2,n);
  out.lower=Eigen::VectorXd::Constant(3*n+2,-1e30);out.upper=Eigen::VectorXd::Constant(3*n+2,1e30);
  for(int j=0;j<n;++j){out.A(j,j)=1./30.;out.lower[j]=0.;out.upper[j]=1.;
    const double center=j?0.:previous.collective_thrust_n/(3.*holds[0]/period);
    out.lower[n+j]=center-1.;out.upper[n+j]=center+1.;}
  out.A.block(n,0,n,n)=s;
  double elapsed=0.;
  for(int i=0;i<n;++i){
    elapsed+=holds[i];const auto deck=mean_at(mean,time-origin+elapsed);
    std::array<double,4> constants{};const auto common=project_foot(state,m,holds,elapsed,deck,0);
    for(int f=0;f<4;++f){const auto row=project_foot(state,m,holds,elapsed,deck,f);
      require(row.gap==common.gap,"FOOT_THRUST_COEFFICIENT_MISMATCH");constants[f]=row.gap_constant;}
    const int minimum=std::min_element(constants.begin(),constants.end())-constants.begin();
    out.gap_constants.push_back(constants);out.minimum_feet.push_back(minimum);
    out.A.row(2*n+i)=common.gap.transpose()/band;out.lower[2*n+i]=-constants[minimum]/band;
    if(i==n-1){require(constants[selected]==constants[minimum],"SELECTED_FOOT_NOT_LOWEST_AT_TARGET");
      out.upper[2*n+i]=out.lower[2*n+i];}
    if(i==n-1){
      const auto row=project_foot(state,m,holds,elapsed,deck,selected);
      out.A.row(3*n)=row.velocity.transpose()/speed;
      out.lower[3*n]=out.upper[3*n]=(-.005-row.velocity_constant)/speed;
      const double alignment=deck.rotation.col(2).dot(state.orientation_body_frd_to_ned.normalized().toRotationMatrix().col(2));
      require(alignment<-.5,"UNSAFE_THRUST_DIRECTION");
      out.preload=(m.mass_kg*m.gravity_mps2*deck.rotation(2,2)+.1)/alignment;
      require(std::isfinite(out.preload)&&out.preload>0.,"INVALID_PRELOAD");
      out.A(3*n+1,n-1)=1./30.;out.lower[3*n+1]=out.upper[3*n+1]=out.preload/30.;
    }
  }
  return out;
}

ContinuousForecast::ContinuousForecast(const Json & receipt,const ContactPredictionPacket & packet,
  const ContactOfflinePredictionValidator & validator,
  const std::function<bool(const Json &)> & continuous_validator):packet_(packet),validator_(validator),
  continuous_validator_(continuous_validator)
{
  for(const char * key:{"epoch","sequence","origin_s","observation_time_s","world_mean_pva",
    "proof_prefix_sha256","artifact_sha256"}){reference_[key]=receipt.at(key);}
  bool reference_valid=false;
  try{reference_valid=continuous_validator_&&continuous_validator_(reference_);}catch(...){reference_valid=false;}
  require(reference_valid,"CONTINUOUS_REFERENCE_IDENTITY_REJECTED");
  require(bool(validator_)&&current(),"SOURCE_VALIDATOR_REJECTED");
  const auto original=observed_static_offline::packet_from_receipt(receipt);
  require(observed_static_offline::receipt_detail::identity(packet_)==
    observed_static_offline::receipt_detail::identity(original),"CONTINUOUS_PACKET_RECEIPT_MISMATCH");
  ContactPredictionGuard guard(packet_.epoch,ContactPredictionClock::kSynthetic,
    ContactPredictionPurpose::kOfflineObservedBounded,{},validator_);
  require(guard.ingest(packet_,packet_.receive_time_s)==ContactPredictionStatus::kAccepted,
    "CONTINUOUS_PACKET_GUARD_REJECTED");
  mean_=receipt.at("world_mean_pva").get<PolynomialMean>();
  require(receipt.at("known_synthetic")==false&&receipt.at("GT_read")==false,"CONTINUOUS_SOURCE_DOMAIN");
  horizon_=packet_.channels[0].trusted_horizon_s;
  for(const auto & channel:packet_.channels){
    require(channel.scope==ContactPredictionScope::kOfflineBoundedContinuous&&
      channel.trusted_horizon_s==horizon_,"CONTINUOUS_CHANNEL_MISMATCH");
  }
  for(const auto & point:packet_.points){
    const auto & m=point.mean;const auto value=mean_at(mean_,m.relative_time_s);
    require((value.position-m.position_ned_m).cwiseAbs().maxCoeff()<2e-10&&
      (value.velocity-m.velocity_ned_mps).cwiseAbs().maxCoeff()<2e-10&&
      (value.acceleration-m.acceleration_ned_mps2).cwiseAbs().maxCoeff()<2e-10&&
      (value.rotation-m.orientation_deck_to_ned.toRotationMatrix()).cwiseAbs().maxCoeff()<2e-10&&
      (value.omega_ned-m.angular_velocity_ned_radps).cwiseAbs().maxCoeff()<2e-10&&
      (value.alpha_ned-m.angular_acceleration_ned_radps2).cwiseAbs().maxCoeff()<2e-10,
      "CONTINUOUS_MEAN_NODE_MISMATCH");
  }
  const auto prefix=receipt.at("proof_prefix_sha256").get<std::string>();
  require(prefix.size()==64&&prefix.find_first_not_of("0123456789abcdef")==std::string::npos,
    "CONTINUOUS_PROOF_IDENTITY");
  identity_={{"packet",observed_static_offline::receipt_detail::identity(packet_)},
    {"proof_prefix_sha256",prefix},{"world_mean_pva",mean_},
    {"continuous_reference",reference_},
    {"model","ORIGINAL_WORLD_QUADRATIC_B_RZ_YAW_RX_ROLL_RY_PITCH"}};
}

bool ContinuousForecast::current() const
{
  try{std::string reason;return validator_&&validator_(packet_,&reason)&&continuous_validator_&&
      continuous_validator_(reference_);}catch(...){return false;}
}

MeanState ContinuousForecast::at(double time) const
{
  require(std::isfinite(time)&&time>=origin()&&time-origin()<=horizon_,"CONTINUOUS_FORECAST_COVERAGE");
  return mean_at(mean_,time-origin());
}

namespace
{
using I=joint_strip_offline::Interval;
using V=std::array<I,3>;
using M=std::array<V,3>;
M product(const M & a,const M & b)
{M c{};for(int i=0;i<3;++i){for(int j=0;j<3;++j){for(int k=0;k<3;++k){c[i][j]=c[i][j]+a[i][k]*b[k][j];}}}return c;}
V product(const M & a,const V & b)
{V c{};for(int i=0;i<3;++i){for(int j=0;j<3;++j){c[i]=c[i]+a[i][j]*b[j];}}return c;}
I dot_column(const M & a,int column,const V & b)
{I c;for(int i=0;i<3;++i){c=c+a[i][column]*b[i];}return c;}
M unit_rotation(const Eigen::Quaterniond & q)
{
  const I w(q.w()),x(q.x()),y(q.y()),z(q.z());
  const I norm=joint_strip_offline::square(w)+joint_strip_offline::square(x)+
    joint_strip_offline::square(y)+joint_strip_offline::square(z);
  require(norm.lo>0.,"INTERVAL_INVALID_QUATERNION");
  return {{{I(1.)-I(2.)*(joint_strip_offline::square(y)+joint_strip_offline::square(z))/norm,I(2.)*(x*y-z*w)/norm,I(2.)*(x*z+y*w)/norm},
    {I(2.)*(x*y+z*w)/norm,I(1.)-I(2.)*(joint_strip_offline::square(x)+joint_strip_offline::square(z))/norm,I(2.)*(y*z-x*w)/norm},
    {I(2.)*(x*z-y*w)/norm,I(2.)*(y*z+x*w)/norm,I(1.)-I(2.)*(joint_strip_offline::square(x)+joint_strip_offline::square(y))/norm}}};
}
struct DeckBox {V p,v;M d,first;};
DeckBox deck_box(const PolynomialMean & mean,I tau)
{
  std::array<std::array<I,2>,6> a{};
  for(int j=0;j<6;++j){a[j]={I(mean[j][0])+I(mean[j][1])*tau+I(.5)*I(mean[j][2])*joint_strip_offline::square(tau),
    I(mean[j][1])+I(mean[j][2])*tau};}
  const auto y=joint_strip_offline::sine_cosine(a[3][0]),r=joint_strip_offline::sine_cosine(a[4][0]),p=joint_strip_offline::sine_cosine(a[5][0]);
  const I sy=y[0],cy=y[1],sr=r[0],cr=r[1],sp=p[0],cp=p[1];
  const M z{{{cy,-sy,I(0.)},{sy,cy,I(0.)},{I(0.),I(0.),I(1.)}}};
  const M x{{{I(1.),I(0.),I(0.)},{I(0.),cr,-sr},{I(0.),sr,cr}}};
  const M q{{{cp,I(0.),sp},{I(0.),I(1.),I(0.)},{-sp,I(0.),cp}}};
  M dz{{{-sy,-cy,I(0.)},{cy,-sy,I(0.)},{I(0.),I(0.),I(0.)}}};
  M dx{{{I(0.),I(0.),I(0.)},{I(0.),-sr,-cr},{I(0.),cr,-sr}}};
  M dq{{{-sp,I(0.),cp},{I(0.),I(0.),I(0.)},{-cp,I(0.),-sp}}};
  for(int i=0;i<3;++i){for(int j=0;j<3;++j){dz[i][j]=dz[i][j]*a[3][1];dx[i][j]=dx[i][j]*a[4][1];dq[i][j]=dq[i][j]*a[5][1];}}
  DeckBox out;out.d=product(product(z,x),q);
  const auto first=product(product(dz,x),q),second=product(product(z,dx),q),third=product(product(z,x),dq);
  for(int i=0;i<3;++i){out.p[i]=a[i][0];out.v[i]=a[i][1];
    for(int j=0;j<3;++j){out.first[i][j]=first[i][j]+second[i][j]+third[i][j];
      if(i>0){out.d[i][j]=-out.d[i][j];out.first[i][j]=-out.first[i][j];}}}
  return out;
}
struct FootBox {std::array<I,3> rho;I velocity;};
using FeetBox=std::array<FootBox,4>;
FeetBox flight_box(const TerminalNominalState & state,const TerminalNominalParameters & model,
  const PolynomialMean & mean,double origin,double time,const std::vector<double> & controls,
  const std::vector<double> & holds,I t)
{
  const auto r=unit_rotation(state.orientation_body_frd_to_ned);
  const auto deck=deck_box(mean,I(time)-I(origin)+t);V p{},v{};
  I thrust_position,thrust_velocity,start;const I point(t.lo);
  double thrust_min=std::numeric_limits<double>::infinity(),thrust_max=-thrust_min;
  for(std::size_t j=0;j<controls.size();++j){
    const I offset=point-start;const I h(std::clamp(offset.lo,0.,holds[j]),std::clamp(offset.hi,0.,holds[j]));
    // K为单调C1分段二次函数；逐端点外包避免把同一时间变量的相关性丢成负传播长度。
    auto coefficient=[&](double endpoint){const I dt=I(endpoint)-start;
      if(dt.hi<=0.){return I(0.);}
      const I part(std::clamp(dt.lo,0.,holds[j]),std::clamp(dt.hi,0.,holds[j]));
      const I value=part*(dt-I(.5)*part);return I(std::max(0.,value.lo),std::max(0.,value.hi));};
    const auto k=coefficient(t.lo);
    thrust_position=thrust_position+k*I(controls[j]);thrust_velocity=thrust_velocity+h*I(controls[j]);
    const I end=start+I(holds[j]);
    if(end.hi>=t.lo&&start.lo<=t.hi){thrust_min=std::min(thrust_min,controls[j]);thrust_max=std::max(thrust_max,controls[j]);}
    start=end;
  }
  require(std::isfinite(thrust_min)&&std::isfinite(thrust_max),"CONTINUOUS_HOLD_COVERAGE");
  const I delta(0.,(I(t.hi)-I(t.lo)).hi),force(thrust_min,thrust_max);
  for(int axis=0;axis<3;++axis){
    const I gravity(axis==2?model.gravity_mps2:0.);
    const I initial_velocity=I(state.velocity_com_ned_mps[axis])+gravity*point-r[axis][2]/I(model.mass_kg)*thrust_velocity;
    const I initial_position=I(state.position_com_ned_m[axis])+I(state.velocity_com_ned_mps[axis])*point+
      I(.5)*gravity*joint_strip_offline::square(point)-r[axis][2]/I(model.mass_kg)*thrust_position;
    const I acceleration=gravity-r[axis][2]/I(model.mass_kg)*force;
    p[axis]=initial_position+initial_velocity*delta+I(.5)*acceleration*joint_strip_offline::square(delta);
    v[axis]=initial_velocity+acceleration*delta-deck.v[axis];
  }
  FeetBox out{};
  for(int f=0;f<4;++f){V arm{};for(int k=0;k<3;++k){arm[k]=I(model.support_points_body_m[f][k])-I(model.r_bg_body_m[k]);}
    const auto rotated=product(r,arm);V y{};for(int k=0;k<3;++k){y[k]=p[k]+rotated[k]-deck.p[k];}
    for(int k=0;k<3;++k){out[f].rho[k]=dot_column(deck.d,k,y);}
    out[f].velocity=dot_column(deck.d,2,v)+dot_column(deck.first,2,y);
  }
  return out;
}
bool positive(const FeetBox & f)
{return std::all_of(f.begin(),f.end(),[](const auto & a){return a.rho[2].lo>0.;});}
bool negative(const FeetBox & f)
{return std::any_of(f.begin(),f.end(),[](const auto & a){return a.rho[2].hi<0.;});}
bool footprint_inside(const FeetBox & feet,const TerminalNominalParameters & model)
{
  for(const auto & foot:feet){if(foot.rho[0].magnitude()>model.deck_half_length_x_m||
    foot.rho[1].magnitude()>model.deck_half_width_y_m){return false;}}return true;
}
Json interval_report(double left,double right,const FeetBox & feet,const char * status)
{
  Json row={{"a",left},{"b",right},{"status",status},{"feet",Json::array()}};
  for(const auto & f:feet){row["feet"].push_back({{"rho",{{f.rho[0].lo,f.rho[0].hi},
      {f.rho[1].lo,f.rho[1].hi},{f.rho[2].lo,f.rho[2].hi}}},
      {"gap_dot",{f.velocity.lo,f.velocity.hi}}});}return row;
}
}

PlanAudit audit_plan(const TerminalNominalState & state,const TerminalNominalParameters & model,
  const TerminalNominalControl & previous,const ContinuousForecast & source,
  const std::vector<double> & requested,const std::vector<double> & holds,double time,double capture)
{
  PlanAudit out;
  try{
    require(std::fegetround()==FE_TONEAREST,"INTERVAL_REQUIRES_NEAREST_ROUNDING");
    require(source.current()&&requested.size()==holds.size()&&std::isfinite(capture)&&capture>=0.&&
      time>=capture+.020-1e-10,"CONTINUOUS_PLAN_IDENTITY");valid_holds(holds);
    source.at(time);source.at(capture+.900);
    auto prior=previous;double cursor=time;
    const auto add=[&](double request,double hold){
      const auto real=actual_contact::bounded_actual_position_control(prior,{request,Eigen::Vector3d::Zero()},hold,true);
      require(bool(real),"CONTINUOUS_PLAN_ACTUATOR_REJECTED");prior=*real;
      require(real->body_rate_sp_frd_radps==Eigen::Vector3d::Zero(),"CONTINUOUS_ZERO_RATE_NOT_REACHABLE");
      out.requested_plan.push_back(request);out.governed_plan.push_back(real->collective_thrust_n);out.holds.push_back(hold);cursor+=hold;
    };
    for(std::size_t j=0;j<holds.size();++j){add(requested[j],holds[j]);}
    require(cursor<=capture+.900+1e-10,"CONTINUOUS_PLAN_AFTER_WINDOW");
    while(cursor<capture+.900-1e-10){
      const auto d=source.at(cursor);const double alignment=d.rotation.col(2).dot(state.orientation_body_frd_to_ned.normalized().toRotationMatrix().col(2));
      require(alignment<-.5,"CONTINUOUS_TAIL_UNSAFE_ALIGNMENT");
      const double preload=(model.mass_kg*model.gravity_mps2*d.rotation(2,2)+.1)/alignment;
      add(preload,std::min(period,capture+.900-cursor));
    }
    const auto box=[&](double a,double b){return flight_box(state,model,source.mean(),source.origin(),time,out.governed_plan,out.holds,I(a,b));};
    require(positive(box(0.,0.)),"CONTINUOUS_INITIAL_CONTACT_UNSUPPORTED");
    constexpr double resolution=1e-10;
    std::function<int(double,double,int)> inspect;
    inspect=[&](double a,double b,int depth)->int{
      require(out.intervals.size()<4096,"CONTINUOUS_PROOF_RECORD_BUDGET");
      auto bounds=box(a,b);
      if(!footprint_inside(bounds,model)){
        if(depth<30&&b-a>resolution){const double mid=a+(b-a)/2.;const int left=inspect(a,mid,depth+1);return left?left:inspect(mid,b,depth+1);}
        out.reason="CONTINUOUS_FOOTPRINT_UNRESOLVED";out.intervals.push_back(interval_report(a,b,bounds,"REJECTED"));return -1;
      }
      if(positive(bounds)){out.intervals.push_back(interval_report(a,b,bounds,"STRICTLY_PRECONTACT"));return 0;}
      bool monotone=true;
      for(const auto & f:bounds){if(f.rho[2].lo<=0.&&f.velocity.hi>=0.){monotone=false;}}
      if(monotone&&positive(box(a,a))&&negative(box(b,b))){
        out.intervals.push_back(interval_report(a,b,bounds,"MONOTONE_ROOT_ISOLATION"));
        for(int k=0;k<40&&b-a>resolution;++k){
          const double mid=a+(b-a)/2.;const auto value=box(mid,mid);
          if(positive(value)){a=mid;}else if(negative(value)){b=mid;}
          else{
            const double left=std::max(a,mid-resolution/2.),right=std::min(b,mid+resolution/2.);
            if(positive(box(left,left))&&negative(box(right,right))){a=left;b=right;break;}
            break;
          }
        }
        bounds=box(a,b);require(b-a<=4.*resolution,"CONTINUOUS_ROOT_PRECISION_UNRESOLVED");
        out.first_lower=joint_strip_offline::down(time+a);out.first_upper=joint_strip_offline::up(time+b);
        out.velocity_lower=0.;out.velocity_upper=-std::numeric_limits<double>::infinity();
        for(const auto & f:bounds){if(f.rho[2].lo<=0.){
          out.velocity_lower=std::min(out.velocity_lower,f.velocity.lo);out.velocity_upper=std::max(out.velocity_upper,f.velocity.hi);}}
        out.intervals.push_back(interval_report(a,b,bounds,"FIRST_CONTACT_BRACKET"));
        if(out.first_lower<capture+.020||out.first_upper>capture+.900||
          out.velocity_lower<-.010||out.velocity_upper>0.){out.reason="CONTINUOUS_FIRST_CONTACT_REJECTED";return -1;}
        return 1;
      }
      if(depth>=30||b-a<=resolution){out.reason="CONTINUOUS_ROOT_SIGN_UNRESOLVED";
        out.intervals.push_back(interval_report(a,b,bounds,"REJECTED"));return -1;}
      const double mid=a+(b-a)/2.;const int left=inspect(a,mid,depth+1);return left?left:inspect(mid,b,depth+1);
    };
    const double end=std::min(cursor,capture+.900)-time;double a=0.;
    while(a<end){double b=std::min(end,a+.005);
      // 零点可能恰在原cell边界；先连入相邻cell取得严格两侧符号，再隔离，不改变物理首触窗。
      while(!positive(box(a,b))&&!negative(box(b,b))&&b<end){b=std::min(end,b+.005);}
      const int status=inspect(a,b,0);
      if(status){out.valid=status>0;if(out.valid){out.reason="CONTINUOUS_NOMINAL_FIRST_CONTACT_ENCLOSED";}return out;}a=b;}
    out.reason="CONTINUOUS_NO_FIRST_CONTACT";
  }catch(const std::exception & error){out.reason=error.what();}
  return out;
}

namespace
{
template<typename T> Json vector_json(const Eigen::MatrixBase<T> & values)
{Json out=Json::array();for(int i=0;i<values.size();++i){out.push_back(values[i]);}return out;}
Json matrix_json(const Eigen::MatrixXd & values)
{Json out=Json::array();for(int i=0;i<values.rows();++i){out.push_back(vector_json(values.row(i).transpose()));}return out;}
Json problem_json(const Problem & p)
{
  return {{"P",matrix_json(p.P)},{"q",vector_json(p.q)},{"A",matrix_json(p.A)},
    {"lower",vector_json(p.lower)},{"upper",vector_json(p.upper)},{"holds",p.holds},
    {"selected_foot",p.selected_foot},{"preload",p.preload},
    {"gap_constants",p.gap_constants},{"minimum_feet",p.minimum_feet}};
}
Json audit_json(const PlanAudit & a)
{
  return {{"valid",a.valid},{"reason",a.reason},{"first_lower",a.first_lower},{"first_upper",a.first_upper},
    {"velocity_lower",a.velocity_lower},{"velocity_upper",a.velocity_upper},
    {"requested_plan",a.requested_plan},{"governed_plan",a.governed_plan},{"holds",a.holds},{"intervals",a.intervals}};
}
bool solve(const Problem & p,Json & evidence,std::vector<double> & plan)
{
  OsqpEigen::Solver solver;solver.settings()->setVerbosity(false);solver.settings()->setWarmStart(false);
  solver.settings()->setAdaptiveRho(false);solver.settings()->setAbsoluteTolerance(1e-9);
  solver.settings()->setRelativeTolerance(1e-9);solver.settings()->setMaxIteration(20000);solver.settings()->setPolish(true);
  const int n=p.P.rows();solver.data()->setNumberOfVariables(n);solver.data()->setNumberOfConstraints(p.A.rows());
  Eigen::SparseMatrix<double> ps=p.P.sparseView(),as=p.A.sparseView();
  auto q=p.q,lower=p.lower,upper=p.upper;
  const auto begin=std::chrono::steady_clock::now();
  if(!solver.data()->setHessianMatrix(ps)||!solver.data()->setGradient(q)||!solver.data()->setLinearConstraintsMatrix(as)||
    !solver.data()->setLowerBound(lower)||!solver.data()->setUpperBound(upper)||!solver.initSolver()){
    evidence["reason"]="QP_SETUP_FAILED";return false;
  }
  const auto code=solver.solveProblem();evidence["solve_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
  evidence["status"]=int(solver.getStatus());evidence["iterations"]=int(solver.solver()->info->iter);
  if(code!=OsqpEigen::ErrorExitFlag::NoError||solver.getStatus()!=OsqpEigen::Status::Solved){
    if(solver.getStatus()==OsqpEigen::Status::PrimalInfeasible&&solver.solver()->solution&&solver.solver()->solution->prim_inf_cert){
      evidence["certificate"]=vector_json(Eigen::Map<Eigen::VectorXd>(solver.solver()->solution->prim_inf_cert,p.A.rows()));}
    evidence["reason"]="QP_NOT_SOLVED";return false;
  }
  const Eigen::VectorXd x=solver.getSolution(),y=solver.getDualSolution();
  require(x.allFinite()&&y.allFinite(),"QP_NONFINITE");const Eigen::VectorXd ax=p.A*x;
  const double violation=std::max({0.,(p.lower-ax).maxCoeff(),(ax-p.upper).maxCoeff()});
  const double stationarity=(p.P*x+p.q+p.A.transpose()*y).cwiseAbs().maxCoeff();
  evidence["x"]=vector_json(x);evidence["y"]=vector_json(y);evidence["primal_violation"]=violation;
  evidence["stationarity"]=stationarity;
  if(violation>1e-8||stationarity>1e-8){evidence["reason"]="QP_NUMERICAL_AUDIT_FAILED";return false;}
  plan.assign(x.data(),x.data()+x.size());return true;
}

Json candidate(const TerminalNominalState & state,const TerminalNominalParameters & model,
  const TerminalNominalControl & previous,const ContinuousForecast & source,double time,double capture,int n,int foot)
{
  std::vector<double> holds(n,period);holds[0]=.03;
  Json out={{"N",n},{"target",capture+period*n},{"valid",false},{"reason","NO_SUFFICIENT_WITNESS"},{"holds",holds}};
  try{
    const auto p=assemble(state,model,previous,source.mean(),source.origin(),time,holds,foot);
    out["problem"]=problem_json(p);std::vector<double> prefix;auto prior=previous;
    while(prior.collective_thrust_n>p.preload&&prefix.size()<std::size_t(n-3)){
      const double dt=holds[prefix.size()];const double demand=std::max(std::numeric_limits<double>::min(),prior.collective_thrust_n-3.*dt/period);
      const auto actual=actual_contact::bounded_actual_position_control(prior,{demand,Eigen::Vector3d::Zero()},dt,true);
      require(bool(actual),"PREFIX_ACTUATOR_REJECTED");prior=*actual;prefix.push_back(actual->collective_thrust_n);
    }
    out["prefix"]=prefix;const int k=3+prefix.size();Eigen::MatrixXd b=Eigen::MatrixXd::Zero(k,n);Eigen::VectorXd value=Eigen::VectorXd::Zero(k);
    const std::array<int,3> rows{3*n-1,3*n,3*n+1};
    for(int i=0;i<3;++i){b.row(i)=p.A.row(rows[i]);value[i]=p.lower[rows[i]];}
    for(int i=0;i<int(prefix.size());++i){b(3+i,i)=1./30.;value[3+i]=prefix[i]/30.;}
    Eigen::MatrixXd system=Eigen::MatrixXd::Zero(n+k,n+k);system.topLeftCorner(n,n)=p.P;
    system.topRightCorner(n,k)=b.transpose();system.bottomLeftCorner(k,n)=b;
    Eigen::VectorXd rhs(n+k);rhs.head(n)=-p.q;rhs.tail(k)=value;
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(system);
    require(qr.rank()==n+k,"KKT_RANK_DEFICIENT");const Eigen::VectorXd result=qr.solve(rhs);
    require(result.allFinite(),"KKT_NONFINITE");const Eigen::VectorXd x=result.head(n);
    out["x"]=vector_json(x);out["multipliers"]=vector_json(result.tail(k));
    std::vector<double> requests(x.data(),x.data()+n),governed;prior=previous;
    for(int i=0;i<n;++i){const auto u=actual_contact::bounded_actual_position_control(prior,{requests[i],Eigen::Vector3d::Zero()},holds[i],true);
      require(bool(u),"ACTUATOR_REJECTED");prior=*u;governed.push_back(u->collective_thrust_n);}
    const Eigen::Map<const Eigen::VectorXd> real(governed.data(),n);const Eigen::VectorXd ax=p.A*real;
    const double residual=(b*real-value).cwiseAbs().maxCoeff();double middle=std::numeric_limits<double>::infinity();
    for(int i=2*n;i<3*n-1;++i){middle=std::min(middle,ax[i]-p.lower[i]);}
    out["terminal_residual"]=residual;out["minimum_gap_margin"]=middle;out["governed_plan"]=governed;
    require(residual<=1e-8&&middle>=0.,"NO_SUFFICIENT_ENDPOINT_WITNESS");
    const auto audit=audit_plan(state,model,previous,source,requests,holds,time,capture);
    out["continuous"]=audit_json(audit);require(audit.valid,audit.reason.c_str());
    out["valid"]=true;out["reason"]="CONTINUOUS_NOMINAL_WITNESS";
  }catch(const std::exception & error){out["reason"]=error.what();}
  return out;
}
}

std::optional<TerminalNominalControl> Controller::request(const TerminalNominalState & state,
  const Eigen::Vector3d & omega,const ContinuousForecast & source,const TerminalNominalParameters & model,
  const TerminalNominalControl & previous,double time,double capture,double hold,bool confirmed)
{
  evidence_={{"mode","FAIL"},{"reason",""},{"time",time},{"capture",capture},{"hold",hold},
    {"window",Json::array()},{"runtime_qualified",false},{"uncertainty_set_modified",false},
    {"continuation_witness_scope","NOMINAL_CONTINUOUS_SOURCE_MEAN_ONLY"}};
  auto & e=evidence_;
  try{
    require(confirmed&&source.current()&&TerminalNominalModel::validate_parameters(model)&&
      TerminalNominalModel::validate_state(state)&&TerminalNominalModel::validate_control(previous)&&omega.allFinite()&&
      std::isfinite(time)&&std::isfinite(capture)&&capture>=0.&&std::isfinite(hold)&&hold>0.&&hold<=period&&
      time>=capture+.020-1e-10&&time+hold<=capture+1.+1e-10,"INVALID_INPUT");
    source.at(time+hold);const auto deck=source.at(time);
    const auto old=TerminalNominalModel::pack_control(previous);
    require(old[0]>=0.&&old[0]<=30.&&(old.tail<3>().cwiseAbs().array()<=1.5).all(),"INVALID_PREVIOUS");
    const auto r=state.orientation_body_frd_to_ned.normalized().toRotationMatrix();
    const double alignment=deck.rotation.col(2).dot(r.col(2));require(alignment<-.5,"UNSAFE_THRUST_DIRECTION");
    double gap=std::numeric_limits<double>::infinity();int selected=0;
    for(int f=0;f<4;++f){const Eigen::Vector3d p=deck.rotation.transpose()*(state.position_com_ned_m+
        r*(model.support_points_body_m[f]-model.r_bg_body_m)-deck.position);
      require(p.allFinite()&&std::abs(p.x())<=model.deck_half_length_x_m&&std::abs(p.y())<=model.deck_half_width_y_m,"INVALID_FOOTPRINT");
      if(p.z()<gap){gap=p.z();selected=f;}}
    require(gap>=-band,"UNSUPPORTED_PENETRATION");
    require(have_history_||(std::abs(time-(capture+.020))<=1e-10&&std::abs(hold-.030)<=1e-10),"MISSING_INITIAL_ACK");
    require(!have_history_||(std::abs(time-expected_at_)<=1e-10&&
      TerminalNominalModel::pack_control(previous)==TerminalNominalModel::pack_control(expected_cache_)),"ACTUAL_CACHE_OR_TIME_MISMATCH");
    require((previous.body_rate_sp_frd_radps.cwiseAbs().array()<=.15*(hold/period)).all(),"ZERO_RATE_NOT_REACHABLE");
    e["source_identity"]=source.identity();e["state"]=vector_json(TerminalNominalModel::pack_state(state));
    e["omega"]=vector_json(omega);e["previous"]=vector_json(old);e["physical"]=vector_json(TerminalNominalModel::pack_parameters(model));
    if(!target_){
      require(gap>0.,"INITIAL_CONTACT_UNSUPPORTED");foot_=selected;
      for(int n=3;n<=18;++n){auto w=candidate(state,model,previous,source,time,capture,n,foot_);
        if(w.at("valid").get<bool>()&&!target_){target_=w.at("target").get<double>();capture_=capture;}
        e["window"].push_back(std::move(w));}
      require(bool(target_),"NO_EXPLICIT_REACHABLE_WINDOW");
    }
    require(capture==capture_,"CAPTURE_CHANGED");e["target"]=*target_;e["selected_foot"]=foot_;
    const bool reached=time>=*target_||(have_history_&&tail_.empty()&&std::abs(time-*target_)<=1e-10);
    const bool post=preload_||reached||gap<=0.;
    if(!post&&expected_){
      const double error=std::max((TerminalNominalModel::pack_state(state)-TerminalNominalModel::pack_state(*expected_)).cwiseAbs().maxCoeff(),omega.cwiseAbs().maxCoeff());
      e["model_error"]=error;require(error<=1e-9,"NOMINAL_HISTORY_MISMATCH");
    }
    std::vector<double> h{hold},plan;
    if(post){
      e["mode"]="PRELOAD";const double preload=(model.mass_kg*model.gravity_mps2*deck.rotation(2,2)+.1)/alignment;
      require(std::isfinite(preload)&&preload>0.,"INVALID_PRELOAD");plan={preload};
    }else{
      double cursor=time+hold;require(cursor<=*target_+1e-10,"HOLD_CROSSES_TARGET");
      while(cursor<*target_-1e-10){const double dt=std::min(period,*target_-cursor);h.push_back(dt);cursor+=dt;require(h.size()<=18,"HORIZON_TOO_LONG");}
      const int n=h.size();
      if(n<3){
        require(tail_.size()==h.size()&&tail_holds_.size()==h.size(),"MISSING_ORDERED_TAIL");
        for(int i=0;i<n;++i){require(std::abs(h[i]-tail_holds_[i])<=1e-10,"TAIL_TIME_MISMATCH");}
        plan=tail_;e["mode"]="TAIL";e["tail_source_time"]=tail_time_;e["tail_source_identity"]=tail_source_;
      }else{
        e["mode"]="SOLVE";const auto p=assemble(state,model,previous,source.mean(),source.origin(),time,h,foot_);
        e["problem"]=problem_json(p);if(!solve(p,e,plan)){return std::nullopt;}
      }
      const auto audit=audit_plan(state,model,previous,source,plan,h,time,capture);e["continuous"]=audit_json(audit);
      require(audit.valid,audit.reason.c_str());
    }
    const TerminalNominalControl requested{plan.front(),Eigen::Vector3d::Zero()};
    const auto governed=actual_contact::bounded_actual_position_control(previous,requested,hold,true);
    require(bool(governed),"ACTUAL_ACTUATOR_REJECTED");
    e["holds"]=h;e["raw_plan"]=plan;e["requested"]=vector_json(TerminalNominalModel::pack_control(requested));
    e["governed"]=vector_json(TerminalNominalModel::pack_control(*governed));
    if(post){preload_=true;expected_.reset();tail_.clear();tail_holds_.clear();}
    else{
      expected_=state;const Eigen::Vector3d acceleration=model.gravity_mps2*Eigen::Vector3d::UnitZ()-governed->collective_thrust_n/model.mass_kg*r.col(2);
      expected_->position_com_ned_m+=state.velocity_com_ned_mps*hold+.5*acceleration*hold*hold;
      expected_->velocity_com_ned_mps+=acceleration*hold;
      tail_=plan;tail_.erase(tail_.begin());tail_holds_=h;tail_holds_.erase(tail_holds_.begin());
      if(e.at("mode")=="SOLVE"){tail_time_=time;tail_source_=source.identity();}
    }
    expected_at_=time+hold;expected_cache_=*governed;have_history_=true;return requested;
  }catch(const std::exception & error){e["reason"]=error.what();return std::nullopt;}
}
}
