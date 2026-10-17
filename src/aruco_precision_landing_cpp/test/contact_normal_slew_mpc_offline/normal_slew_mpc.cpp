// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "normal_slew_mpc.hpp"
#include <OsqpEigen/OsqpEigen.h>
#include <algorithm>
#include <Eigen/QR>
#include <cmath>
#include <chrono>
#include <limits>
namespace aruco_precision_landing_cpp::normal_slew
{
namespace
{
constexpr double period=.05,band=.002,speed=.010,goal_velocity=-.005;
constexpr double audit=1e-8,model_budget=1e-9,clock_budget=1e-10;
using Control=TerminalNominalControl;
std::optional<double> first_root(double g,double v,double acceleration,double h)
{
  if(g<=0.){return 0.;}
  if(acceleration==0.){
    if(v<0.){const double t=-g/v;if(t>=0.&&t<=h){return t;}}return std::nullopt;
  }
  const double a=.5*acceleration,discriminant=v*v-4.*a*g;
  if(discriminant<0.){return std::nullopt;}
  const double q=-.5*(v+std::copysign(std::sqrt(discriminant),v));
  double best=std::numeric_limits<double>::infinity();
  for(double t:{q/a,q==0.?std::numeric_limits<double>::infinity():g/q}){
    if(t>=0.&&t<=h){best=std::min(best,t);}
  }
  return std::isfinite(best)?std::optional<double>{best}:std::nullopt;
}
bool footprint(const TerminalNominalState & x,const TerminalDeckNode & deck,
  const TerminalNominalParameters & m,const Eigen::Vector3d & acceleration,double h)
{
  const auto r=x.orientation_body_frd_to_ned.toRotationMatrix();
  const auto d=deck.orientation_deck_up_to_ned.toRotationMatrix();
  for(const auto & support:m.support_points_body_m){
    const Eigen::Vector3d p=d.transpose()*(x.position_com_ned_m+r*(support-m.r_bg_body_m)-deck.position_ned_m);
    const Eigen::Vector3d v=d.transpose()*x.velocity_com_ned_mps,a=d.transpose()*acceleration;
    for(int k=0;k<2;++k){
      const double limit=k==0?m.deck_half_length_x_m:m.deck_half_width_y_m;
      double vertex=0.;if(a[k]!=0.){vertex=std::clamp(-v[k]/a[k],0.,h);}
      for(double t:{0.,h,vertex}){
        if(std::abs(p[k]+v[k]*t+.5*a[k]*t*t)>limit){return false;}
      }
    }
  }
  return true;
}
void advance(TerminalNominalState & x,const Eigen::Vector3d & acceleration,double h)
{x.position_com_ned_m+=x.velocity_com_ned_mps*h+.5*acceleration*h*h;x.velocity_com_ned_mps+=acceleration*h;}
void assemble(Evidence & e,const TerminalNominalState & measured,const TerminalDeckNode & deck,
  const TerminalNominalParameters & m,const Control & previous,const std::vector<double> & h,double gap,double pre)
{
  const auto r=measured.orientation_body_frd_to_ned.toRotationMatrix(),d=deck.orientation_deck_up_to_ned.toRotationMatrix();
  const double alignment=d.col(2).dot(r.col(2));
  const int n=static_cast<int>(h.size());
  Eigen::MatrixXd s=Eigen::MatrixXd::Zero(n,n);Eigen::VectorXd b=Eigen::VectorXd::Zero(n);
  for(int j=0;j<n;++j){const double delta=3.*h[j]/period;s(j,j)=1./delta;if(j){s(j,j-1)=-1./delta;}else{b[j]=previous.collective_thrust_n/delta;}}
  e.P=2.*s.transpose()*s;e.q=-2.*s.transpose()*b;
  e.A=Eigen::MatrixXd::Zero(3*n+2,n);e.lower=Eigen::VectorXd::Constant(3*n+2,-OsqpEigen::INFTY);e.upper=Eigen::VectorXd::Constant(3*n+2,OsqpEigen::INFTY);
  for(int j=0;j<n;++j){e.A(j,j)=1./30.;e.lower[j]=0.;e.upper[j]=1.;}
  e.A.block(n,0,n,n)=s;
  for(int j=0;j<n;++j){const double center=j?0.:previous.collective_thrust_n/(3.*h[0]/period);e.lower[n+j]=center-1.;e.upper[n+j]=center+1.;}
  const double velocity=d.col(2).dot(measured.velocity_com_ned_mps),c=-alignment/m.mass_kg,g=m.gravity_mps2*d(2,2);
  double t=0.;
  for(int i=0;i<n;++i){
    t+=h[i];double start=0.;const int row=2*n+i;
    for(int j=0;j<=i;++j){e.A(row,j)=c*h[j]*(t-start-.5*h[j])/band;start+=h[j];}
    const double constant=(gap+velocity*t+.5*g*t*t)/band;e.lower[row]=-constant;if(i==n-1){e.upper[row]=-constant;}
  }
  t=0.;for(double dt:h){t+=dt;}
  for(int j=0;j<n;++j){e.A(3*n,j)=c*h[j]/speed;}
  e.lower[3*n]=e.upper[3*n]=(goal_velocity-velocity-g*t)/speed;
  e.A(3*n+1,n-1)=1./30.;e.lower[3*n+1]=e.upper[3*n+1]=pre/30.;
}
bool solve(Evidence & e)
{
  const int n=static_cast<int>(e.P.rows());
  OsqpEigen::Solver solver;solver.settings()->setVerbosity(false);solver.settings()->setWarmStart(false);solver.settings()->setAdaptiveRho(false);
  solver.settings()->setAbsoluteTolerance(1e-9);solver.settings()->setRelativeTolerance(1e-9);solver.settings()->setMaxIteration(20000);solver.settings()->setPolish(true);
  solver.data()->setNumberOfVariables(n);solver.data()->setNumberOfConstraints(3*n+2);
  Eigen::SparseMatrix<double> ps=e.P.sparseView(),as=e.A.sparseView();
  const auto started=std::chrono::steady_clock::now();
  if(!solver.data()->setHessianMatrix(ps)||!solver.data()->setGradient(e.q)||!solver.data()->setLinearConstraintsMatrix(as)||!solver.data()->setLowerBound(e.lower)||!solver.data()->setUpperBound(e.upper)||!solver.initSolver()){e.reason="QP_SETUP_FAILED";return false;}
  const auto code=solver.solveProblem();e.solve_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();e.status=static_cast<int>(solver.getStatus());e.iterations=static_cast<int>(solver.solver()->info->iter);
  if(e.status==3&&solver.solver()->solution&&solver.solver()->solution->prim_inf_cert){
    e.certificate.resize(e.A.rows());for(int i=0;i<e.A.rows();++i){e.certificate[i]=solver.solver()->solution->prim_inf_cert[i];}
  }
  if(code!=OsqpEigen::ErrorExitFlag::NoError||solver.getStatus()!=OsqpEigen::Status::Solved){e.reason="QP_NOT_SOLVED";return false;}
  e.x=solver.getSolution();e.y=solver.getDualSolution();if(!e.x.allFinite()||!e.y.allFinite()){e.reason="QP_NONFINITE";return false;}
  const Eigen::VectorXd value=e.A*e.x;
  e.primal_violation=std::max({0.,(e.lower-value).maxCoeff(),(value-e.upper).maxCoeff()});
  e.stationarity=(e.P*e.x+e.q+e.A.transpose()*e.y).cwiseAbs().maxCoeff();
  if(e.primal_violation>audit||e.stationarity>audit){e.reason="QP_NUMERICAL_AUDIT_FAILED";return false;}
  return true;
}
bool predict_first(Evidence & e,const TerminalNominalState & measured,const TerminalDeckNode & deck,
  const TerminalNominalParameters & m,const Control & previous,const std::vector<double> & plan,
  const std::vector<double> & h,double time,double capture,double gap,double pre)
{
  const auto r=measured.orientation_body_frd_to_ned.toRotationMatrix(),d=deck.orientation_deck_up_to_ned.toRotationMatrix();
  Control prior=previous;TerminalNominalState predicted=measured;double cursor=time;
  const Eigen::Vector3d gravity=m.gravity_mps2*Eigen::Vector3d::UnitZ();
  auto inspect=[&](double requested,double dt)->bool{
    const auto u=actual_contact::bounded_actual_position_control(prior,{requested,Eigen::Vector3d::Zero()},dt,true);if(!u){return false;}
    const Eigen::Vector3d acceleration=gravity-u->collective_thrust_n/m.mass_kg*r.col(2);
    const double velocity=d.col(2).dot(predicted.velocity_com_ned_mps),normal_a=d.col(2).dot(acceleration);
    const auto root=first_root(gap,velocity,normal_a,dt);
    if(!footprint(predicted,deck,m,acceleration,root?*root:dt)){return false;}
    e.governed_plan.push_back(u->collective_thrust_n);
    if(root){e.first_s=cursor+*root;e.first_velocity_mps=velocity+normal_a*(*root);}
    gap+=velocity*dt+.5*normal_a*dt*dt;advance(predicted,acceleration,dt);cursor+=dt;prior=*u;return true;
  };
    for(std::size_t j=0;j<plan.size();++j){if(!inspect(plan[j],h[j])){e.reason="PREDICTED_FOOTPRINT_OR_ACTUATOR_REJECTED";return false;}if(e.first_s>=0.){break;}}
    while(e.first_s<0.&&cursor<capture+.900-clock_budget){const double dt=std::min(period,capture+.900-cursor);if(!inspect(pre,dt)){e.reason="PRELOAD_TAIL_REJECTED";return false;}}
    if(e.first_s<capture+.020||e.first_s>capture+.900||e.first_velocity_mps>0.||std::abs(e.first_velocity_mps)>speed){e.reason="PREDICTED_FIRST_CONTACT_REJECTED";return false;}
  return true;
}
std::vector<WindowCandidate> window_candidates(const TerminalNominalState & measured,
  const TerminalDeckNode & deck,const TerminalNominalParameters & m,const Control & previous,
  double time,double capture,double gap,double pre)
{
  std::vector<WindowCandidate> candidates;
  for(int n=3;n<=18;++n){
    WindowCandidate w;w.target_s=capture+period*n;w.holds=std::vector<double>(n,period);w.holds[0]=.03;
    Evidence q;assemble(q,measured,deck,m,previous,w.holds,gap,pre);
    Control prior=previous;
    while(prior.collective_thrust_n>pre&&w.prefix.size()<static_cast<std::size_t>(n-3)){
      const double downward=std::max(std::numeric_limits<double>::min(),prior.collective_thrust_n-3.*w.holds[w.prefix.size()]/period);
      const auto u=actual_contact::bounded_actual_position_control(prior,{downward,Eigen::Vector3d::Zero()},w.holds[w.prefix.size()],true);
      if(!u){break;}w.prefix.push_back(u->collective_thrust_n);prior=*u;
    }
    const int k=3+static_cast<int>(w.prefix.size());Eigen::MatrixXd b=Eigen::MatrixXd::Zero(k,n);Eigen::VectorXd value(k);
    b.row(0)=q.A.row(3*n-1);b.row(1)=q.A.row(3*n);b.row(2)=q.A.row(3*n+1);
    value.head<3>() << q.lower[3*n-1],q.lower[3*n],q.lower[3*n+1];
    for(int j=0;j<k-3;++j){b(3+j,j)=1./30.;value[3+j]=w.prefix[j]/30.;}
    Eigen::MatrixXd system=Eigen::MatrixXd::Zero(n+k,n+k);system.topLeftCorner(n,n)=q.P;
    system.topRightCorner(n,k)=b.transpose();system.bottomLeftCorner(k,n)=b;
    Eigen::VectorXd rhs(n+k);rhs.head(n)=-q.q;rhs.tail(k)=value;
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(system);
    if(qr.rank()!=n+k){w.reason="KKT_RANK_DEFICIENT";candidates.push_back(std::move(w));continue;}
    const Eigen::VectorXd answer=qr.solve(rhs);w.x=answer.head(n);w.multipliers=answer.tail(k);
    if(!answer.allFinite()){w.reason="KKT_NONFINITE";candidates.push_back(std::move(w));continue;}
    for(int j=0;j<n;++j){w.raw_plan.push_back(w.x[j]);}
    std::vector<double> governed;prior=previous;
    for(int j=0;j<n;++j){const auto u=actual_contact::bounded_actual_position_control(prior,{w.x[j],Eigen::Vector3d::Zero()},w.holds[j],true);if(!u){break;}governed.push_back(u->collective_thrust_n);prior=*u;}
    if(governed.size()!=w.holds.size()){w.reason="ACTUATOR_REJECTED";candidates.push_back(std::move(w));continue;}
    const Eigen::Map<const Eigen::VectorXd> real(governed.data(),n);
    w.terminal_residual=(b*real-value).cwiseAbs().maxCoeff();
    const Eigen::VectorXd raw_value=q.A*w.x,real_value=q.A*real;
    w.raw_min_inequality=std::numeric_limits<double>::infinity();w.minimum_middle_gap=std::numeric_limits<double>::infinity();
    for(int j=0;j<3*n-1;++j){w.raw_min_inequality=std::min({w.raw_min_inequality,raw_value[j]-q.lower[j],q.upper[j]-raw_value[j]});}
    for(int j=0;j<n-1;++j){w.minimum_middle_gap=std::min(w.minimum_middle_gap,real_value[2*n+j]-q.lower[2*n+j]);}
    if(w.terminal_residual>audit||w.minimum_middle_gap<0.){w.reason="NO_SUFFICIENT_ENDPOINT_WITNESS";candidates.push_back(std::move(w));continue;}
    Evidence prediction;
    if(!predict_first(prediction,measured,deck,m,previous,w.raw_plan,w.holds,time,capture,gap,pre)){w.reason=prediction.reason;candidates.push_back(std::move(w));continue;}
    w.valid=true;w.reason="NUMERICAL_NOMINAL_WITNESS";w.first_s=prediction.first_s;w.first_velocity_mps=prediction.first_velocity_mps;w.governed_plan=std::move(governed);
    candidates.push_back(std::move(w));
  }
  return candidates;
}
}  // namespace
Evidence audit_fixed_plan(const TerminalNominalState & measured,const TerminalDeckNode & deck,
  const TerminalNominalParameters & m,const Control & previous,const std::vector<double> & holds,double time)
{
  Evidence e;e.mode="FIXED_AUDIT";e.time_s=time;e.holds=holds;
  if(!TerminalNominalModel::validate_state(measured)||!TerminalNominalModel::validate_parameters(m)||!TerminalNominalModel::validate_deck_node(deck)||!TerminalNominalModel::validate_control(previous)||holds.size()<3||holds.size()>18){e.reason="INVALID_QP_INPUT";return e;}
  for(double h:holds){if(!std::isfinite(h)||h<=0.||h>period){e.reason="INVALID_QP_HOLD";return e;}}
  const auto r=measured.orientation_body_frd_to_ned.toRotationMatrix(),d=deck.orientation_deck_up_to_ned.toRotationMatrix();double gap=std::numeric_limits<double>::infinity();
  for(const auto & point:m.support_points_body_m){gap=std::min(gap,(d.transpose()*(measured.position_com_ned_m+r*(point-m.r_bg_body_m)-deck.position_ned_m)).z());}
  const double alignment=d.col(2).dot(r.col(2)),pre=(m.mass_kg*m.gravity_mps2*d(2,2)+.1)/alignment;
  assemble(e,measured,deck,m,previous,holds,gap,pre);solve(e);e.target_s=time;for(double h:holds){e.target_s+=h;}return e;
}
std::optional<Control> Controller::request(
  const TerminalNominalState & measured,const Eigen::Vector3d & omega,
  const TerminalDeckNode & deck,const TerminalNominalParameters & m,
  const Control & previous,double time,double capture,double hold,bool confirmed)
{
  evidence_=Evidence{};auto & e=evidence_;e.time_s=time;
  const auto fail=[&](const char * reason)->std::optional<Control>{e.reason=reason;return std::nullopt;};
  if(!confirmed||!TerminalNominalModel::validate_parameters(m)||!TerminalNominalModel::validate_state(measured)||
    !TerminalNominalModel::validate_deck_node(deck)||!TerminalNominalModel::validate_control(previous)||!omega.allFinite()||
    !std::isfinite(time)||!std::isfinite(capture)||capture<0.||!std::isfinite(hold)||hold<=0.||hold>period||
    time<capture+.020-clock_budget||time+hold>capture+1.+clock_budget||
    deck.velocity_ned_mps.squaredNorm()!=0.||deck.angular_velocity_deck_radps.squaredNorm()!=0.){return fail("INVALID_INPUT");}
  const auto old=TerminalNominalModel::pack_control(previous);
  if(old[0]<0.||old[0]>30.||(old.tail<3>().cwiseAbs().array()>1.5).any()){return fail("INVALID_PREVIOUS");}
  const auto r=measured.orientation_body_frd_to_ned.toRotationMatrix(),d=deck.orientation_deck_up_to_ned.toRotationMatrix();
  const double alignment=d.col(2).dot(r.col(2));
  if((d.col(2)+Eigen::Vector3d::UnitZ()).squaredNorm()!=0.||alignment>=-.5){return fail("UNSUPPORTED_GEOMETRY");}
  const double pre=(m.mass_kg*m.gravity_mps2*d(2,2)+.1)/alignment;
  if(!std::isfinite(pre)||pre<=0.){return fail("INVALID_PRELOAD");}
  double gap=std::numeric_limits<double>::infinity();
  for(const auto & point:m.support_points_body_m){
    const Eigen::Vector3d p=d.transpose()*(measured.position_com_ned_m+r*(point-m.r_bg_body_m)-deck.position_ned_m);
    if(!p.allFinite()||std::abs(p.x())>m.deck_half_length_x_m||std::abs(p.y())>m.deck_half_width_y_m){return fail("INVALID_FOOTPRINT");}
    gap=std::min(gap,p.z());
  }
  if(gap< -band){return fail("UNSUPPORTED_PENETRATION");}
  if(!have_history_&&(std::abs(time-(capture+.020))>clock_budget||std::abs(hold-.030)>clock_budget)){return fail("MISSING_INITIAL_ACK");}
  if(have_history_&&(std::abs(time-expected_at_)>clock_budget||TerminalNominalModel::pack_control(previous)!=TerminalNominalModel::pack_control(expected_cache_))){return fail("ACTUAL_CACHE_OR_TIME_MISMATCH");}
  if((previous.body_rate_sp_frd_radps.cwiseAbs().array()>(Eigen::Vector3d::Constant(.15)*(hold/period)).array()).any()){return fail("ZERO_RATE_NOT_REACHABLE");}
  if(!target_){
    if(gap<=0.){return fail("INITIAL_CONTACT_UNSUPPORTED");}
    e.window=window_candidates(measured,deck,m,previous,time,capture,gap,pre);
    for(const auto & w:e.window){if(w.valid&&!target_){target_=w.target_s;capture_=capture;}}
    if(!target_){return fail("NO_EXPLICIT_REACHABLE_WINDOW");}
  }
  if(capture!=capture_){return fail("CAPTURE_CHANGED");}
  const double target=*target_;e.target_s=target;
  const bool reached=time>=target||(have_history_&&tail_.empty()&&std::abs(time-target)<=clock_budget);
  const bool post=preload_||reached||gap<=0.;
  if(!post&&expected_){
    e.model_error=(TerminalNominalModel::pack_state(measured)-TerminalNominalModel::pack_state(*expected_)).cwiseAbs().maxCoeff();
    e.model_error=std::max(e.model_error,omega.cwiseAbs().maxCoeff());
    if(e.model_error>model_budget){return fail("NOMINAL_HISTORY_MISMATCH");}
  }
  std::vector<double> h,plan;
  if(post){e.mode="PRELOAD";h={hold};plan={pre};}
  else{
    h={hold};double cursor=time+hold;
    if(cursor>target+clock_budget){return fail("HOLD_CROSSES_TARGET");}
    while(cursor<target-clock_budget){const double dt=std::min(period,target-cursor);h.push_back(dt);cursor+=dt;if(h.size()>18){return fail("HORIZON_TOO_LONG");}}
    const int n=static_cast<int>(h.size());
    if(n<3){
      if(tail_.size()!=h.size()||tail_holds_.size()!=h.size()){return fail("MISSING_ORDERED_TAIL");}
      for(int j=0;j<n;++j){if(std::abs(tail_holds_[j]-h[j])>clock_budget){return fail("TAIL_TIME_MISMATCH");}}
      plan=tail_;e.mode="TAIL";e.tail_source_s=tail_source_;
    }else{
      e.mode="SOLVE";e.tail_source_s=time;assemble(e,measured,deck,m,previous,h,gap,pre);
      if(!solve(e)){return std::nullopt;}for(int j=0;j<n;++j){plan.push_back(e.x[j]);}
    }
  }
  e.holds=h;e.raw_plan=plan;
  if(!post&&!predict_first(e,measured,deck,m,previous,plan,h,time,capture,gap,pre)){return std::nullopt;}
  e.requested=Control{plan.front(),Eigen::Vector3d::Zero()};
  e.governed=actual_contact::bounded_actual_position_control(previous,*e.requested,hold,true);if(!e.governed){return fail("ACTUAL_ACTUATOR_REJECTED");}
  const Eigen::Vector3d gravity=m.gravity_mps2*Eigen::Vector3d::UnitZ();
  if(post){preload_=true;expected_.reset();tail_.clear();tail_holds_.clear();}
  else{
    expected_=measured;advance(*expected_,gravity-e.governed->collective_thrust_n/m.mass_kg*r.col(2),hold);
    tail_=plan;tail_.erase(tail_.begin());tail_holds_=h;tail_holds_.erase(tail_holds_.begin());if(e.mode=="SOLVE"){tail_source_=time;}
  }
  expected_at_=time+hold;expected_cache_=*e.governed;have_history_=true;
  return e.requested;
}
void write_evidence(std::ostream & out,const Evidence & e)
{
  out << std::setprecision(17);
  const auto matrix=[&](const Eigen::MatrixXd & m){out << '[';for(int i=0;i<m.rows();++i){if(i){out << ',';}out << '[';for(int j=0;j<m.cols();++j){if(j){out << ',';}out << m(i,j);}out << ']';}out << ']';};
  out << "{\"kind\":\"NORMAL_SLEW_REQUEST\",\"time\":" << e.time_s << ",\"target\":" << e.target_s << ",\"mode\":" << std::quoted(e.mode) << ",\"reason\":" << std::quoted(e.reason)
    << ",\"tail_source\":" << e.tail_source_s << ",\"model_error\":" << e.model_error << ",\"solve_s\":" << e.solve_s << ",\"status\":" << e.status << ",\"iterations\":" << e.iterations
    << ",\"primal_violation\":" << e.primal_violation << ",\"stationarity\":" << e.stationarity << ",\"predicted_first\":" << e.first_s << ",\"predicted_first_velocity\":" << e.first_velocity_mps;
  for(const auto & item:std::array<std::pair<const char *,const std::vector<double> *>,3>{{{"holds",&e.holds},{"raw_plan",&e.raw_plan},{"governed_plan",&e.governed_plan}}}){out << ",\"" << item.first << "\":";actual_contact::array(out,*item.second);}
  out << ",\"P\":";matrix(e.P);out << ",\"A\":";matrix(e.A);
  for(const auto & item:std::array<std::pair<const char *,const Eigen::VectorXd *>,6>{{{"q",&e.q},{"lower",&e.lower},{"upper",&e.upper},{"x",&e.x},{"y",&e.y},{"certificate",&e.certificate}}}){
    out << ",\"" << item.first << "\":";actual_contact::array(out,*item.second);
  }
  out << ",\"window\":[";
  for(std::size_t i=0;i<e.window.size();++i){if(i){out << ',';}const auto & w=e.window[i];
    out << "{\"target\":" << w.target_s << ",\"valid\":" << w.valid << ",\"reason\":" << std::quoted(w.reason)
      << ",\"terminal_residual\":" << w.terminal_residual << ",\"raw_min_inequality\":" << w.raw_min_inequality << ",\"minimum_middle_gap\":" << w.minimum_middle_gap
      << ",\"first\":" << w.first_s << ",\"first_velocity\":" << w.first_velocity_mps;
    for(const auto & item:std::array<std::pair<const char *,const std::vector<double> *>,4>{{{"holds",&w.holds},{"prefix",&w.prefix},{"raw_plan",&w.raw_plan},{"governed_plan",&w.governed_plan}}}){out << ",\"" << item.first << "\":";actual_contact::array(out,*item.second);}
    out << ",\"x\":";actual_contact::array(out,w.x);out << ",\"multipliers\":";actual_contact::array(out,w.multipliers);out << '}';
  }
  out << ']';
  out << ",\"requested\":";if(e.requested){actual_contact::array(out,TerminalNominalModel::pack_control(*e.requested));}else{out << "null";}
  out << ",\"governed\":";if(e.governed){actual_contact::array(out,TerminalNominalModel::pack_control(*e.governed));}else{out << "null";}out << "}\n";
}
}  // namespace aruco_precision_landing_cpp::normal_slew
