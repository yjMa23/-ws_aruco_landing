// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "static_energy_dwell.hpp"
#include <algorithm>
#include <cfenv>
#include <cmath>
#include <iomanip>
#include <limits>
#include <stdexcept>
namespace aruco_precision_landing_cpp::static_energy_dwell
{
namespace
{
using I=Interval;
double down(double x){return std::nextafter(x,-std::numeric_limits<double>::infinity());}
double up(double x){return std::nextafter(x,std::numeric_limits<double>::infinity());}
I checked(double lo,double hi)
{if(!std::isfinite(lo)||!std::isfinite(hi)||lo>hi){throw std::domain_error("nonfinite interval");}return {lo,hi};}
I point(double x){return checked(x,x);}
I operator+(I a,I b){return checked(down(a.lo+b.lo),up(a.hi+b.hi));}
I operator-(I a,I b){return checked(down(a.lo-b.hi),up(a.hi-b.lo));}
I operator*(I a,I b)
{const std::array<double,4> p{a.lo*b.lo,a.lo*b.hi,a.hi*b.lo,a.hi*b.hi};return checked(down(*std::min_element(p.begin(),p.end())),up(*std::max_element(p.begin(),p.end())));}
I operator/(I a,I b)
{if(b.lo<=0.&&b.hi>=0.){throw std::domain_error("zero divisor");}return a*checked(down(1./b.hi),up(1./b.lo));}
I square(I a)
{const double lo=a.lo<=0.&&a.hi>=0.?0.:std::max(0.,down(std::min(a.lo*a.lo,a.hi*a.hi)));return checked(lo,up(std::max(a.lo*a.lo,a.hi*a.hi)));}
I root(I a)
{if(a.lo<0.){throw std::domain_error("negative sqrt");}return checked(std::max(0.,down(std::sqrt(a.lo))),up(std::sqrt(a.hi)));}
I absolute(I a)
{return checked(a.lo<=0.&&a.hi>=0.?0.:std::min(std::abs(a.lo),std::abs(a.hi)),std::max(std::abs(a.lo),std::abs(a.hi)));}
I maximum(I a,I b){return checked(std::max(a.lo,b.lo),std::max(a.hi,b.hi));}
I minimum(I a,I b){return checked(std::min(a.lo,b.lo),std::min(a.hi,b.hi));}
template<std::size_t N>I norm(const std::array<I,N> & a)
{I sum=point(0.);for(auto v:a){sum=sum+square(v);}
  // 平方和在精确实数中非负；只收紧向下舍入产生的负下界，不减小上界。
  sum.lo=std::max(0.,sum.lo);return root(sum);}
}  // namespace
Evidence certify(const Input & in)
{
  Evidence out;const auto fail=[&](const char * s){out.reason=s;return out;};
  const auto keep=[&](const char * name,I x){out.bounds.emplace(name,x);return x;};
  try{
    if(std::fegetround()!=FE_TONEAREST){return fail("UNSUPPORTED_ROUNDING_MODE");}
    for(double v:in.state){if(!std::isfinite(v)){return fail("INVALID_STATE");}}
    for(double v:in.physical){if(!std::isfinite(v)){return fail("INVALID_PHYSICAL");}}
    for(double v:in.contact){if(!std::isfinite(v)){return fail("INVALID_CONTACT");}}
    for(double v:in.deck_origin){if(!std::isfinite(v)){return fail("INVALID_ORIGIN");}}
    if(!std::isfinite(in.begin)||!std::isfinite(in.end)||!std::isfinite(in.capture)||in.capture<0.||
      !std::isfinite(in.state_radius)||in.state_radius<2e-9||!std::isfinite(in.time_radius)||in.time_radius<1e-10){return fail("INVALID_OR_SHRUNK_BUDGET");}
    if(in.end!=in.capture+1.){return fail("INCOMPLETE_ORIGINAL_END");}
    if(!in.contacted){return fail("NO_ACTUAL_POSTCONTACT_HISTORY");}
    if(in.motion_mode!=0){return fail("UNSUPPORTED_MOTION");}
    const auto & p=in.physical;const auto & c=in.contact;
    if(p[0]<=0.||p[1]<=0.||p[2]<=0.||p[3]<=0.||p[4]<=0.||p[29]<=0.||p[30]<=0.||
      c[0]<=0.||c[1]<=0.||c[2]<0.||c[3]<=0.||c[4]<=0.){return fail("INVALID_MODEL");}
    if(p[5]!=0.||p[6]!=0.||p[7]!=0.||p[17]>=0.||p[18]>=0.||
      p[17]!=-p[20]||p[17]!=p[23]||p[20]!=p[26]||
      p[18]!=p[21]||p[18]!=-p[24]||p[24]!=p[27]||
      p[19]!=p[22]||p[19]!=p[25]||p[19]!=p[28]){return fail("UNSUPPORTED_GEOMETRY_OR_INERTIA");}
    double cursor=in.begin;I t_min=point(30.),t_max=point(0.);
    for(const auto & h:in.holds){
      if(!std::isfinite(h.begin)||!std::isfinite(h.end)||h.begin!=cursor||h.end<=h.begin||h.end>in.end){return fail("INVALID_HOLD_COVERAGE");}
      for(double v:h.control){if(!std::isfinite(v)){return fail("INVALID_CONTROL");}}
      if(h.control[0]<=0.||h.control[0]>30.){return fail("CONTROL_BOX_REJECTED");}
      if(h.control[1]!=0.||h.control[2]!=0.||h.control[3]!=0.){return fail("UNSUPPORTED_NONZERO_RATE");}
      t_min=minimum(t_min,point(h.control[0]));t_max=maximum(t_max,point(h.control[0]));cursor=h.end;
    }
    if(in.holds.empty()||cursor!=in.end){return fail("INVALID_HOLD_COVERAGE");}
    keep("T_min",t_min);keep("T_max",t_max);
    const I one=point(1.),two=point(2.),four=point(4.),half=point(.5),rho=point(.10),delta=point(.1);
    const I time_pad=two*point(in.time_radius),base=point(in.end)-point(in.begin);
    const I duration=keep("duration",checked(down(base.lo-time_pad.hi),up(base.hi+time_pad.hi)));
    if(duration.lo<.100){return fail("LESS_THAN_REQUIRED_CONTINUOUS_TIME");}
    const I m=point(p[0]),g=point(p[1]),k=point(c[0]),damping=point(c[1]);
    const I rx=point(-p[8]),ry=point(-p[9]),rz=point(p[19])-point(p[10]);
    keep("mean_arm_x",rx);keep("mean_arm_y",ry);keep("mean_arm_z",rz);
    if(rz.lo<=0.){return fail("UNSUPPORTED_MEAN_ARM");}
    const I sx=keep("S_x",four*square(point(p[17]))),sy=keep("S_y",four*square(point(p[18])));
    const I cone=one-square(rho),c0=keep("convexity_subtraction",delta*rz/(cone*root(cone)));
    const I qx=keep("Q_x",k*sx-c0),qy=keep("Q_y",k*sy-c0),lambda=keep("lambda",minimum(qx,qy));
    if(lambda.lo<=0.){return fail("CONVEXITY_NOT_PROVEN");}
    const I hx=delta*rx,hy=delta*ry;
    if((lambda*rho-norm(std::array<I,2>{hx,hy})).lo<=0.){return fail("INTERIOR_MINIMUM_NOT_PROVEN");}
    const I bstar=keep("beta_star_bound",norm(std::array<I,2>{hx/qx,hy/qy}));
    const I inertia_min=minimum(point(p[2]),minimum(point(p[3]),point(p[4])));
    const I V=keep("V",root(two/m)),W=keep("W",root(two/inertia_min)),H=keep("H",root(two/lambda));
    const I arm_span=keep("arm_span",norm(std::array<I,2>{point(p[17]),point(p[18])}));
    std::array<std::array<I,3>,4> arms;I arm_max=point(0.);
    for(int j=0;j<4;++j){for(int a=0;a<3;++a){arms[j][a]=point(p[17+3*j+a])-point(p[8+a]);}arm_max=maximum(arm_max,norm(arms[j]));}
    keep("arm_max",arm_max);
    const I inv_sqrt_2k=one/root(two*k),D=keep("D",delta/four-k*arm_span*bstar);
    const I K=keep("K",k*(inv_sqrt_2k+arm_span*H)+damping*(V+arm_max*W));
    if(D.lo<=0.||K.lo<=0.){return fail("CONTACT_SUPPORT_CAP_NOT_PROVEN");}
    const I cap=keep("energy_cap",square(D/(two*K))),bcap=keep("beta_cap",bstar+H*root(cap));
    if(bcap.hi>=rho.lo){return fail("CAP_OUTSIDE_CONVEX_CONE");}
    std::array<I,13> x;for(int j=0;j<13;++j){x[j]=checked(down(in.state[j]-in.state_radius),up(in.state[j]+in.state_radius));}
    const I qnorm2=keep("initial_q_norm_squared",square(x[6])+square(x[7])+square(x[8])+square(x[9]));
    if(qnorm2.lo<=1e-24||x[6].lo<=0.){return fail("UNSUPPORTED_QUATERNION");}
    std::array<std::array<I,3>,3> R;
    R[0]={one-two*(square(x[8])+square(x[9]))/qnorm2,two*(x[7]*x[8]-x[9]*x[6])/qnorm2,two*(x[7]*x[9]+x[8]*x[6])/qnorm2};
    R[1]={two*(x[7]*x[8]+x[9]*x[6])/qnorm2,one-two*(square(x[7])+square(x[9]))/qnorm2,two*(x[8]*x[9]-x[7]*x[6])/qnorm2};
    R[2]={two*(x[7]*x[9]-x[8]*x[6])/qnorm2,two*(x[8]*x[9]+x[7]*x[6])/qnorm2,one-two*(square(x[7])+square(x[8]))/qnorm2};
    const I bx=keep("initial_beta_x",R[2][0]),by=keep("initial_beta_y",R[2][1]),bz=keep("initial_beta_z",R[2][2]);
    const I initial_beta=keep("initial_beta_norm",norm(std::array<I,2>{bx,by}));
    if(initial_beta.hi>=rho.lo||bz.lo<=0.){return fail("INITIAL_OUTSIDE_CONVEX_CONE");}
    const I eta=keep("initial_eta",x[2]-point(in.deck_origin[2])+bx*rx+by*ry+bz*rz-delta/(four*k));
    const I coefficient=keep("initial_attitude_remainder_coefficient",c0/two-delta*rz/(one+bz));
    if(coefficient.lo<0.){return fail("INITIAL_ENERGY_DECOMPOSITION_NOT_PROVEN");}
    const I translation=half*m*(square(x[3])+square(x[4])+square(x[5]));
    const I rotation=half*(point(p[2])*square(x[10])+point(p[3])*square(x[11])+point(p[4])*square(x[12]));
    const I attitude=half*(qx*square(bx+hx/qx)+qy*square(by+hy/qy))+coefficient*(square(bx)+square(by));
    const I energy=keep("initial_energy",translation+rotation+two*k*square(eta)+attitude);
    if(energy.lo<0.){return fail("INITIAL_ENERGY_NOT_NONNEGATIVE");}
    const I weight=m*g-delta;
    const I ez=keep("vertical_force_error",maximum(absolute(weight-t_min),absolute(weight-t_max))+t_max*square(bcap)/(one+root(cone)));
    const I C=keep("C",V*(t_max*bstar+ez)),L=keep("L",V*t_max*H),denominator=keep("comparison_denominator",one-L*duration/two);
    if(denominator.lo<=0.){return fail("COMPARISON_DENOMINATOR_NOT_POSITIVE");}
    const I Y=keep("sqrt_energy_enclosure",(root(energy)+C*duration/two)/denominator),energy_enclosure=keep("energy_enclosure",square(Y));
    const I energy_margin=keep("energy_cap_margin",cap-energy_enclosure);
    if(energy_margin.lo<=0.){return fail("ENERGY_BOOTSTRAP_NOT_CLOSED");}
    const I beta=keep("beta_enclosure",bstar+H*Y),velocity=keep("velocity_enclosure",V*Y),omega=keep("omega_enclosure",W*Y);
    const I max_foot_velocity=keep("foot_velocity_enclosure",(V+arm_max*W)*Y);
    const I gap_error=(inv_sqrt_2k+arm_span*H)*Y+arm_span*bstar;
    const I gap=keep("gap_absolute_enclosure",delta/(four*k)+gap_error);
    const I penetration=keep("penetration_lower",delta/(four*k)-gap_error);
    const I fn_each=keep("single_foot_force_lower",delta/four-k*gap_error-damping*max_foot_velocity);
    const I fn_total=keep("total_force_lower",delta-four*k*inv_sqrt_2k*Y-four*damping*(V+norm(std::array<I,3>{rx,ry,rz})*W)*Y);
    const I theta0=keep("initial_attitude_enclosure",two*norm(std::array<I,3>{x[7],x[8],x[9]})/x[6]);
    const I theta=keep("attitude_enclosure",theta0+omega*duration),travel=keep("foot_travel_enclosure",max_foot_velocity*duration);
    I margin_x=point(p[29]),margin_y=point(p[30]);
    for(int j=0;j<4;++j){
      for(int a=0;a<2;++a){I position=x[a]-point(in.deck_origin[a]);for(int b=0;b<3;++b){position=position+R[a][b]*arms[j][b];}
        const I margin=point(p[29+a])-absolute(position)-travel;if(a==0){margin_x=minimum(margin_x,margin);}else{margin_y=minimum(margin_y,margin);}}
    }
    keep("footprint_x_margin",margin_x);keep("footprint_y_margin",margin_y);
    if(beta.hi>=rho.lo||penetration.lo<=0.||fn_each.lo<=0.||margin_x.lo<0.||margin_y.lo<0.){return fail("CONTINUOUS_SUPPORT_NOT_PROVEN");}
    if(fn_total.lo<.02||gap.hi>.002||max_foot_velocity.hi>.010||max_foot_velocity.hi>.020||theta.hi>.10||omega.hi>.20){return fail("ORIGINAL_QUIET_GATE_NOT_PROVEN");}
    out.qualified=true;out.reason="CONDITIONAL_CONTINUOUS_ODE_DWELL_CERTIFIED";return out;
  }catch(const std::domain_error &){return fail("INTERVAL_DOMAIN_REJECTED");}
}
void write_evidence(std::ostream & out,const std::string & name,const Evidence & e)
{
  out << std::setprecision(17)<<"{\"name\":"<<std::quoted(name)<<",\"qualified\":"<<(e.qualified?"true":"false")<<",\"reason\":"<<std::quoted(e.reason)<<",\"bounds\":{";
  bool first=true;for(const auto & item:e.bounds){if(!first){out<<',';}first=false;out<<std::quoted(item.first)<<":{\"lo\":"<<item.second.lo<<",\"hi\":"<<item.second.hi<<'}';}
  out<<"},\"full_5m_exact_ODE_proven\":false,\"observed_initial_ball_proven\":false,\"landing_success\":null,\"GOAL\":\"ACTIVE\"}\n";
}
}  // namespace aruco_precision_landing_cpp::static_energy_dwell
